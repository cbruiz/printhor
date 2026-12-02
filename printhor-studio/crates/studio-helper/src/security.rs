//! Who may talk to the helper. Any web page the user opens can send requests to `127.0.0.1`, so
//! every request goes through [guard]:
//!
//! 1. the `Host` header must name the helper itself (`127.0.0.1:<port>` or `localhost:<port>`): a
//!    page that rebinds its own DNS name to 127.0.0.1 is refused;
//! 2. a browser request must come from an allowed `Origin` (the studio's own address);
//! 3. the token must be in the [TOKEN_HEADER] header.
//!
//! The token header makes the browser send a CORS preflight first. [guard] answers it for any
//! origin (with `Access-Control-Allow-Private-Network` when Chrome asks for it), and the request
//! that follows is refused here when its origin is not allowed, with CORS headers: the page can
//! then tell the user how to allow it instead of finding nothing. Nothing runs for such a request.
//!
//! Requests without an `Origin` (curl, scripts) need the token only.

use std::path::Path;

use axum::extract::{Request, State};
use axum::http::{HeaderMap, HeaderValue, Method, StatusCode, header};
use axum::middleware::Next;
use axum::response::{IntoResponse, Response};
use studio_core::helper::{ApiError, TOKEN_HEADER};

use crate::{Failure, Shared};

/// A new random token: 128 bits, hex
pub fn new_token() -> String {
    let mut bytes = [0u8; 16];
    getrandom::fill(&mut bytes).expect("the OS random source is available");
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// The token saved in `path`, or a new one saved there (readable by the user only)
pub fn load_or_create_token(path: &Path, renew: bool) -> std::io::Result<String> {
    if !renew
        && let Ok(text) = std::fs::read_to_string(path)
        && is_valid_token(text.trim())
    {
        return Ok(text.trim().to_string());
    }
    let token = new_token();
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    std::fs::write(path, format!("{token}\n"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))?;
    }
    Ok(token)
}

pub fn is_valid_token(token: &str) -> bool {
    token.len() >= 16 && token.chars().all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
}

/// Compares without an early exit (the time does not tell how much of the token matched)
fn same_token(given: &[u8], expected: &[u8]) -> bool {
    if given.len() != expected.len() {
        return false;
    }
    given.iter().zip(expected).fold(0u8, |acc, (a, b)| acc | (a ^ b)) == 0
}

/// An origin as the browser sends it: `scheme://host[:port]`, no path
pub fn normalize_origin(origin: &str) -> String {
    origin.trim().trim_end_matches('/').to_ascii_lowercase()
}

fn header_str<'a>(headers: &'a HeaderMap, name: &str) -> Option<&'a str> {
    headers.get(name).and_then(|v| v.to_str().ok())
}

fn cors(response: &mut Response, origin: &str) {
    let headers = response.headers_mut();
    if let Ok(value) = HeaderValue::from_str(origin) {
        headers.insert(header::ACCESS_CONTROL_ALLOW_ORIGIN, value);
    }
    headers.append(header::VARY, HeaderValue::from_static("Origin"));
}

pub async fn guard(State(state): State<Shared>, request: Request, next: Next) -> Response {
    let config = &state.config;
    let headers = request.headers();

    let host = header_str(headers, "host").unwrap_or_default().to_ascii_lowercase();
    let allowed_hosts = [format!("127.0.0.1:{}", config.port), format!("localhost:{}", config.port)];
    if !allowed_hosts.contains(&host) {
        return Failure::new(StatusCode::FORBIDDEN, ApiError::new("host", format!("unexpected Host `{host}`")))
            .into_response();
    }

    let origin = header_str(headers, "origin").map(normalize_origin);

    if request.method() == Method::OPTIONS {
        let mut response = StatusCode::NO_CONTENT.into_response();
        if let Some(origin) = &origin {
            cors(&mut response, origin);
            let h = response.headers_mut();
            h.insert(header::ACCESS_CONTROL_ALLOW_METHODS, HeaderValue::from_static("GET, POST, DELETE"));
            h.insert(
                header::ACCESS_CONTROL_ALLOW_HEADERS,
                HeaderValue::from_static("x-printhor-studio-token, x-printhor-studio-lang, content-type"),
            );
            h.insert(header::ACCESS_CONTROL_MAX_AGE, HeaderValue::from_static("600"));
            // Private Network Access (older Chrome): a public page may reach the loopback
            if header_str(headers, "access-control-request-private-network") == Some("true") {
                h.insert("access-control-allow-private-network", HeaderValue::from_static("true"));
            }
        }
        return response;
    }

    let given = header_str(headers, TOKEN_HEADER).unwrap_or_default();
    let mut response = if let Some(origin) = origin.as_ref().filter(|o| !config.allowed_origins.contains(o)) {
        Failure::new(
            StatusCode::FORBIDDEN,
            ApiError::new(
                "origin",
                format!("this page ({origin}) is not allowed: restart the helper with --allow-origin {origin}"),
            ),
        )
        .into_response()
    } else if same_token(given.as_bytes(), config.token.as_bytes()) {
        next.run(request).await
    } else {
        let message = if given.is_empty() { "the token is missing" } else { "wrong token" };
        Failure::new(StatusCode::UNAUTHORIZED, ApiError::new("token", message)).into_response()
    };
    if let Some(origin) = &origin {
        cors(&mut response, origin);
    }
    response.headers_mut().insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    response
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokens() {
        let a = new_token();
        assert_eq!(a.len(), 32);
        assert!(is_valid_token(&a) && a != new_token());
        assert!(same_token(a.as_bytes(), a.as_bytes()));
        assert!(!same_token(b"abc", b"abd") && !same_token(b"abc", b"ab"));
        assert!(!is_valid_token("short") && !is_valid_token("0123456789abcdef 0"));
        assert_eq!(normalize_origin("HTTP://127.0.0.1:8080/"), "http://127.0.0.1:8080");
    }

    #[test]
    fn token_file() {
        let dir = std::env::temp_dir().join(format!("studio-helper-token-{}", new_token()));
        let path = dir.join("helper-token");
        let first = load_or_create_token(&path, false).unwrap();
        assert_eq!(load_or_create_token(&path, false).unwrap(), first);
        let renewed = load_or_create_token(&path, true).unwrap();
        assert_ne!(renewed, first);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        }
        let _ = std::fs::remove_dir_all(dir);
    }
}
