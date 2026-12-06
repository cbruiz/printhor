//! The helper's HTTP API end to end, in process: who may call it (host, origin, token, CORS
//! preflight), the checks of a configuration, and builds run by a stand-in for cargo (a shell
//! script) that logs, fails, hangs or produces an ELF.

use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use axum::Router;
use axum::body::Body;
use axum::http::{HeaderMap, Method, Request, StatusCode};
use http_body_util::BodyExt;
use studio_core::catalog::ParamValue;
use studio_core::helper::{ApiError, BuildState, BuildStatus, Health, PicotoolRun, SandboxUsage, TOKEN_HEADER};
use studio_core::{BuildSpec, Catalog};
use studio_helper::sandbox::Sandbox;
use studio_helper::{AppState, Config, router};
use tower::ServiceExt;

const TOKEN: &str = "0123456789abcdef0123456789abcdef";
const ORIGIN: &str = "http://127.0.0.1:8080";
const HOST: &str = "127.0.0.1:7878";

fn catalog() -> Arc<Catalog> {
    let path = studio_extract::studio_catalog_dir().join("catalog.json");
    Arc::new(Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a catalog"))
}

/// A scratch checkout: `<dir>/printhor` (where cargo runs) and the stand-in cargo script
fn scratch(name: &str, script: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("studio-helper-{name}-{}", studio_helper::security::new_token()));
    std::fs::create_dir_all(dir.join("printhor")).unwrap();
    let cargo = dir.join("fake-cargo");
    std::fs::write(&cargo, format!("#!/bin/sh\n{script}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&cargo, std::fs::Permissions::from_mode(0o755)).unwrap();
    }
    dir
}

fn app(dir: &Path) -> Router {
    app_with(dir, None)
}

fn app_with(dir: &Path, sandbox: Option<Arc<Sandbox>>) -> Router {
    router(AppState::new(Config {
        printhor_dir: dir.to_path_buf(),
        target_root: dir.join("target"),
        token: TOKEN.into(),
        port: 7878,
        allowed_origins: vec![ORIGIN.into()],
        cargo: OsString::from(dir.join("fake-cargo")),
        sandbox,
        catalog: Some(catalog()),
        check_targets: false,
    }))
}

struct Reply {
    status: StatusCode,
    headers: HeaderMap,
    body: Vec<u8>,
}

impl Reply {
    fn text(&self) -> String {
        String::from_utf8_lossy(&self.body).into_owned()
    }

    fn json<T: serde::de::DeserializeOwned>(&self) -> T {
        serde_json::from_slice(&self.body).unwrap_or_else(|e| panic!("{e}: {}", self.text()))
    }

    fn header(&self, name: &str) -> Option<&str> {
        self.headers.get(name).and_then(|v| v.to_str().ok())
    }
}

async fn call(app: &Router, method: Method, uri: &str, headers: &[(&str, &str)], body: Option<String>) -> Reply {
    let mut request = Request::builder().method(method).uri(uri);
    for (k, v) in headers {
        request = request.header(*k, *v);
    }
    let request = request.body(body.map(Body::from).unwrap_or_else(Body::empty)).unwrap();
    let response = app.clone().oneshot(request).await.unwrap();
    let status = response.status();
    let headers = response.headers().clone();
    let body = response.into_body().collect().await.unwrap().to_bytes().to_vec();
    Reply { status, headers, body }
}

/// A request of the studio: right host, origin and token
async fn api(app: &Router, method: Method, uri: &str, body: Option<String>) -> Reply {
    call(app, method, uri, &[("host", HOST), ("origin", ORIGIN), (TOKEN_HEADER, TOKEN)], body).await
}

fn spec() -> BuildSpec {
    // An FDM printer, composed as the app does (the board's preset plus the purpose)
    let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
    spec.set_purpose(&catalog(), studio_core::machine::Purpose::Fdm);
    spec
}

async fn wait_finished(app: &Router, id: &str) -> BuildStatus {
    for _ in 0..200 {
        let status: BuildStatus = api(app, Method::GET, &format!("/api/builds/{id}"), None).await.json();
        if status.state.is_finished() {
            return status;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    panic!("the build did not finish");
}

/// The events of a finished build's log stream: (event, data)
fn events(text: &str) -> Vec<(String, String)> {
    text.split("\n\n")
        .filter_map(|block| {
            let mut event = None;
            let mut data = Vec::new();
            for line in block.lines() {
                if let Some(v) = line.strip_prefix("event:") {
                    event = Some(v.trim().to_string());
                } else if let Some(v) = line.strip_prefix("data:") {
                    data.push(v.strip_prefix(' ').unwrap_or(v).to_string());
                }
            }
            event.map(|e| (e, data.join("\n")))
        })
        .collect()
}

#[tokio::test]
async fn host_origin_and_token() {
    let dir = scratch("guard", "exit 0");
    let app = app(&dir);

    // A page that rebinds its DNS name to 127.0.0.1
    let r = call(&app, Method::GET, "/api/health", &[("host", "evil.example:7878"), (TOKEN_HEADER, TOKEN)], None).await;
    assert_eq!(r.status, StatusCode::FORBIDDEN);
    assert_eq!(r.json::<ApiError>().code, "host");

    // Another site, even with the token: refused before anything runs, and told how to allow it
    let evil = "https://evil.example";
    let r = call(&app, Method::GET, "/api/health", &[("host", HOST), ("origin", evil), (TOKEN_HEADER, TOKEN)], None).await;
    assert_eq!(r.status, StatusCode::FORBIDDEN);
    let error: ApiError = r.json();
    assert_eq!(error.code, "origin");
    assert!(error.message.contains("--allow-origin https://evil.example"));
    assert_eq!(r.header("access-control-allow-origin"), Some(evil));
    let r = call(&app, Method::POST, "/api/builds", &[("host", HOST), ("origin", evil), (TOKEN_HEADER, TOKEN)], Some(spec().to_json())).await;
    assert_eq!((r.status, r.json::<ApiError>().code.as_str()), (StatusCode::FORBIDDEN, "origin"));

    // The preflight of the studio, with Chrome's private network request
    let r = call(
        &app,
        Method::OPTIONS,
        "/api/builds",
        &[
            ("host", HOST),
            ("origin", ORIGIN),
            ("access-control-request-method", "POST"),
            ("access-control-request-headers", TOKEN_HEADER),
            ("access-control-request-private-network", "true"),
        ],
        None,
    )
    .await;
    assert_eq!(r.status, StatusCode::NO_CONTENT);
    assert_eq!(r.header("access-control-allow-origin"), Some(ORIGIN));
    assert_eq!(r.header("access-control-allow-private-network"), Some("true"));
    assert!(r.header("access-control-allow-headers").unwrap().contains(TOKEN_HEADER));

    // No token, a wrong one: refused, but readable by the studio (CORS headers)
    let r = call(&app, Method::GET, "/api/health", &[("host", HOST), ("origin", ORIGIN)], None).await;
    assert_eq!(r.status, StatusCode::UNAUTHORIZED);
    assert_eq!(r.json::<ApiError>().code, "token");
    assert_eq!(r.header("access-control-allow-origin"), Some(ORIGIN));
    let r = call(&app, Method::GET, "/api/health", &[("host", HOST), (TOKEN_HEADER, "0123456789abcdef0123456789abcdee")], None).await;
    assert_eq!(r.status, StatusCode::UNAUTHORIZED);

    // The studio, and a script (no origin) with the token
    let r = api(&app, Method::GET, "/api/health", None).await;
    assert_eq!(r.status, StatusCode::OK, "{}", r.text());
    let health: Health = r.json();
    assert_eq!(health.api, studio_core::helper::API_VERSION);
    assert!(health.current.is_none());
    assert_eq!(r.header("cache-control"), Some("no-store"));
    let r = call(&app, Method::GET, "/api/catalog", &[("host", "localhost:7878"), (TOKEN_HEADER, TOKEN)], None).await;
    assert_eq!(r.status, StatusCode::OK);
    assert!(r.json::<Catalog>().board("skr_mini_e3_v3").is_some());

    assert_eq!(api(&app, Method::GET, "/nope", None).await.status, StatusCode::NOT_FOUND);
    assert_eq!(api(&app, Method::GET, "/api/builds/x-1", None).await.status, StatusCode::NOT_FOUND);
    let _ = std::fs::remove_dir_all(dir);
}

#[tokio::test]
async fn configurations_are_checked() {
    let dir = scratch("checks", "exit 0");
    let app = app(&dir);
    let post = |body: String| {
        let app = app.clone();
        async move { api(&app, Method::POST, "/api/builds", Some(body)).await }
    };

    let r = post("not json".into()).await;
    assert_eq!((r.status, r.json::<ApiError>().code.as_str()), (StatusCode::BAD_REQUEST, "invalid-spec"));

    let r = post(BuildSpec::new("nope", "nope").to_json()).await;
    assert_eq!(r.status, StatusCode::BAD_REQUEST);
    assert!(r.json::<ApiError>().message.contains("unknown board"));

    let mut unknown_feature = spec();
    unknown_feature.extra_features.push("with-everything".into());
    let r = post(unknown_feature.to_json()).await;
    assert_eq!(r.status, StatusCode::BAD_REQUEST);
    assert!(r.json::<ApiError>().message.contains("with-everything"), "{}", r.text());

    // Only catalog parameters reach the environment, with values of their type
    let mut bad_value = spec();
    bad_value.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("40000; rm -rf /".into()));
    let r = post(bad_value.to_json()).await;
    assert_eq!(r.status, StatusCode::BAD_REQUEST);
    let mut unknown_param = spec();
    unknown_param.overrides.insert("RUSTC_WRAPPER".into(), ParamValue::Scalar("/bin/sh".into()));
    let r = post(unknown_param.to_json()).await;
    assert_eq!(r.status, StatusCode::BAD_REQUEST);
    assert!(r.json::<ApiError>().message.contains("RUSTC_WRAPPER"));

    let mut defmt = spec();
    defmt.extra_features.push("with-defmt".into());
    defmt.defmt_log = Some("printhor=trace".into());
    let r = post(defmt.to_json()).await;
    assert_eq!(r.status, StatusCode::BAD_REQUEST);
    assert!(r.json::<ApiError>().message.contains("DEFMT_LOG"), "{}", r.text());

    // A blocking problem of the validator (the sampling must stay below the step clock)
    let mut timing = spec();
    timing.overrides.insert("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY".into(), ParamValue::Scalar("50000".into()));
    let r = post(timing.to_json()).await;
    assert_eq!(r.status, StatusCode::BAD_REQUEST);
    assert!(!r.json::<ApiError>().details.is_empty(), "{}", r.text());
    let _ = std::fs::remove_dir_all(dir);
}

#[cfg(unix)]
#[tokio::test]
async fn a_build_streams_its_log_and_gives_the_elf() {
    // Logs on stderr, checks its arguments and environment, writes an ELF and reports it as cargo does
    let dir = scratch(
        "ok",
        r#"echo "   Compiling printhor-hwa-common v0.0.5" >&2
echo "args: $*" >&2
echo "speed x: $DEFAULT_MAX_SPEED_PS_X, pkg: ${CARGO_PKG_NAME:-none}, progress: $CARGO_TERM_PROGRESS_WHEN" >&2
echo "cwd: $(basename "$PWD")" >&2
printf '\177ELF-fake-firmware' > "$CARGO_TARGET_DIR/printhor.elf"
echo '{"reason":"compiler-artifact","target":{"name":"printhor-hwa-common"},"executable":null}'
echo "{\"reason\":\"compiler-artifact\",\"target\":{\"name\":\"printhor\"},\"executable\":\"$CARGO_TARGET_DIR/printhor.elf\"}"
echo '{"reason":"build-finished","success":true}'"#,
    );
    std::fs::create_dir_all(dir.join("target").join("skr_mini_e3_v3")).unwrap();
    let app = app(&dir);
    let mut spec = spec();
    spec.overrides.insert("DEFAULT_MAX_SPEED_PS".into(), ParamValue::Vector([("x".to_string(), "450".to_string())].into()));

    let r = api(&app, Method::POST, "/api/builds", Some(spec.to_json())).await;
    assert_eq!(r.status, StatusCode::ACCEPTED, "{}", r.text());
    let started: BuildStatus = r.json();
    assert_eq!(started.fingerprint, spec.fingerprint());
    // A float parameter is passed as a float literal (`const_env` would take `450` as an integer)
    assert!(started.command.contains("DEFAULT_MAX_SPEED_PS_X=450.0 "), "{}", started.command);

    // The log follows the build to its end
    let r = api(&app, Method::GET, &format!("/api/builds/{}/log", started.id), None).await;
    assert_eq!(r.status, StatusCode::OK);
    assert_eq!(r.header("content-type"), Some("text/event-stream"));
    let events = events(&r.text());
    let lines: Vec<&str> = events.iter().filter(|(e, _)| e == "line").map(|(_, d)| d.as_str()).collect();
    assert_eq!(events.first().map(|e| e.0.as_str()), Some("status"));
    let last: BuildStatus = serde_json::from_str(&events.last().unwrap().1).unwrap();
    assert_eq!(last.state, BuildState::Succeeded, "{lines:#?}");
    assert!(lines.iter().any(|l| l.contains("Compiling printhor-hwa-common")));
    // Fine-grained features: the board alone, then explicit features (the kinematics too)
    assert!(lines.iter().any(|l| l.contains("--features skr_mini_e3_v3,")
        && l.contains("with-motion-cartessian-kinematics")
        && !l.contains("skr_mini_e3_v3_fdm")
        && l.contains("--message-format=json-render-diagnostics")));
    assert!(lines.contains(&"speed x: 450.0, pkg: none, progress: never"), "{lines:#?}");
    assert!(lines.contains(&"cwd: printhor"));
    assert!(!lines.iter().any(|l| l.contains("reason")), "cargo's JSON stays out of the log");
    assert!(lines.last().unwrap().starts_with("Built printhor-skr_mini_e3_v3-"));

    // Resuming from a line
    let r = api(&app, Method::GET, &format!("/api/builds/{}/log?from={}", started.id, last.log_lines - 1), None).await;
    assert_eq!(events_lines(&r.text()), vec![lines.last().unwrap().to_string()]);

    let r = api(&app, Method::GET, &format!("/api/builds/{}/elf", started.id), None).await;
    assert_eq!(r.status, StatusCode::OK);
    assert_eq!(r.body, b"\x7fELF-fake-firmware");
    assert!(r.header("content-disposition").unwrap().contains(last.elf_name.as_deref().unwrap()));
    assert_eq!(last.elf_size, Some(18));

    // Forgetting it
    assert_eq!(api(&app, Method::DELETE, &format!("/api/builds/{}", started.id), None).await.status, StatusCode::OK);
    assert_eq!(api(&app, Method::GET, &format!("/api/builds/{}", started.id), None).await.status, StatusCode::NOT_FOUND);
    let _ = std::fs::remove_dir_all(dir);
}

fn events_lines(text: &str) -> Vec<String> {
    events(text).into_iter().filter(|(e, _)| e == "line").map(|(_, d)| d).collect()
}

#[cfg(unix)]
#[tokio::test]
async fn a_failed_build_says_why() {
    let dir = scratch(
        "fail",
        r#"echo "   Compiling printhor v0.0.5" >&2
echo "error[E0425]: cannot find value \`I2C_FREQUENCY\` in this scope" >&2
echo "error: could not compile \`printhor\` (bin \"printhor\") due to 1 previous error" >&2
exit 101"#,
    );
    let app = app(&dir);
    let started: BuildStatus = api(&app, Method::POST, "/api/builds", Some(spec().to_json())).await.json();
    let done = wait_finished(&app, &started.id).await;
    assert_eq!(done.state, BuildState::Failed);
    assert_eq!(done.error.as_deref(), Some("error[E0425]: cannot find value `I2C_FREQUENCY` in this scope"));
    let r = api(&app, Method::GET, &format!("/api/builds/{}/elf", started.id), None).await;
    assert_eq!((r.status, r.json::<ApiError>().code.as_str()), (StatusCode::CONFLICT, "not-ready"));

    // Success without an ELF where cargo said
    let dir2 = scratch("noelf", "exit 0");
    let app2 = self::app(&dir2);
    let started: BuildStatus = api(&app2, Method::POST, "/api/builds", Some(spec().to_json())).await.json();
    let done = wait_finished(&app2, &started.id).await;
    assert_eq!(done.state, BuildState::Failed);
    assert!(done.error.unwrap().starts_with("cannot read the ELF"));
    let _ = std::fs::remove_dir_all(dir);
    let _ = std::fs::remove_dir_all(dir2);
}

#[cfg(unix)]
#[tokio::test]
async fn one_build_at_a_time_and_cancel() {
    // A long build, with a compiler child in the same process group
    let dir = scratch("cancel", "echo \"   Compiling slowly\" >&2\nsleep 30 &\nwait");
    let app = app(&dir);
    let started: BuildStatus = api(&app, Method::POST, "/api/builds", Some(spec().to_json())).await.json();
    assert_eq!(started.state, BuildState::Running);

    let r = api(&app, Method::POST, "/api/builds", Some(spec().to_json())).await;
    assert_eq!(r.status, StatusCode::CONFLICT);
    let busy: ApiError = r.json();
    assert_eq!((busy.code.as_str(), busy.build.map(|b| b.id)), ("busy", Some(started.id.clone())));
    let health: Health = api(&app, Method::GET, "/api/health", None).await.json();
    assert_eq!(health.current.map(|b| b.id), Some(started.id.clone()));

    let t = std::time::Instant::now();
    assert_eq!(api(&app, Method::DELETE, &format!("/api/builds/{}", started.id), None).await.status, StatusCode::OK);
    let done = wait_finished(&app, &started.id).await;
    assert_eq!(done.state, BuildState::Cancelled);
    assert!(t.elapsed() < Duration::from_secs(5), "cancelled in {:?}", t.elapsed());

    // The next one may start
    let r = api(&app, Method::POST, "/api/builds", Some(spec().to_json())).await;
    assert_eq!(r.status, StatusCode::ACCEPTED);
    let next: BuildStatus = r.json();
    api(&app, Method::DELETE, &format!("/api/builds/{}", next.id), None).await;
    wait_finished(&app, &next.id).await;
    let _ = std::fs::remove_dir_all(dir);
}

#[tokio::test]
async fn sandbox_usage_and_cleaning() {
    let dir = scratch("sandbox", "exit 0");
    // Without a sandbox (--system-toolchain)
    let reply = api(&app(&dir), Method::GET, "/api/sandbox", None).await;
    assert_eq!((reply.status, reply.json::<ApiError>().code.as_str()), (StatusCode::NOT_FOUND, "no-sandbox"));

    let sandbox = Arc::new(Sandbox::open(&dir.join("sandbox")).unwrap());
    let board = sandbox.builds_for(&dir).join("skr_mini_e3_v3");
    std::fs::create_dir_all(&board).unwrap();
    std::fs::write(board.join("printhor"), vec![0u8; 4096]).unwrap();
    std::fs::create_dir_all(sandbox.cargo_home().join("registry")).unwrap();
    std::fs::write(sandbox.cargo_home().join("registry").join("crate.rs"), vec![0u8; 100]).unwrap();
    let app = app_with(&dir, Some(sandbox.clone()));

    let reply = api(&app, Method::GET, "/api/sandbox", None).await;
    assert_eq!(reply.status, StatusCode::OK, "{}", reply.text());
    let usage: SandboxUsage = reply.json();
    let bytes = |u: &SandboxUsage, id: &str| u.parts.iter().find(|p| p.id == id).map(|p| p.bytes).unwrap();
    assert_eq!((bytes(&usage, "builds"), bytes(&usage, "sources"), bytes(&usage, "toolchains")), (4096, 100, 0));
    assert!(usage.total >= 4196);
    let health: Health = api(&app, Method::GET, "/api/health", None).await.json();
    assert_eq!(health.sandbox.unwrap().dir, sandbox.root().display().to_string());

    // Not while installing
    let guard = sandbox.lock.clone().try_lock_owned().unwrap();
    let reply = api(&app, Method::DELETE, "/api/sandbox/builds", None).await;
    assert_eq!((reply.status, reply.json::<ApiError>().code.as_str()), (StatusCode::CONFLICT, "busy"));
    drop(guard);

    let reply = api(&app, Method::DELETE, "/api/sandbox/builds", None).await;
    assert_eq!(reply.status, StatusCode::OK, "{}", reply.text());
    let usage: SandboxUsage = reply.json();
    assert_eq!((bytes(&usage, "builds"), bytes(&usage, "sources")), (0, 100));
    assert!(!board.exists());
    let reply = api(&app, Method::DELETE, "/api/sandbox/everything", None).await;
    assert_eq!(reply.status, StatusCode::BAD_REQUEST);
    let _ = std::fs::remove_dir_all(&dir);
}

/// picotool from the sandbox, played by a script: `info` succeeds once `reboot` ran (the board
/// went into BOOTSEL mode), `load` logs what it writes
#[cfg(unix)]
#[tokio::test]
async fn picotool_flashes_an_rp2040_board() {
    use std::os::unix::fs::PermissionsExt;
    let dir = scratch("picotool", "exit 0");
    let sandbox = Arc::new(Sandbox::open(&dir.join("sandbox")).unwrap());
    let program = sandbox.picotool();
    std::fs::create_dir_all(program.parent().unwrap()).unwrap();
    let state = dir.join("bootsel");
    std::fs::write(
        &program,
        format!(
            "#!/bin/sh\ncase \"$1\" in\n\
             version) echo 'picotool v2.3.1 (test)';;\n\
             info) [ -f {state} ];;\n\
             reboot) echo \"reboot $*\"; touch {state};;\n\
             load) echo \"Loading into Flash: $*\"; echo 'Verifying Flash: OK'; echo 'The device was rebooted to start the application.';;\n\
             esac\n",
            state = state.display()
        ),
    )
    .unwrap();
    std::fs::set_permissions(&program, std::fs::Permissions::from_mode(0o755)).unwrap();
    let app = app_with(&dir, Some(sandbox));
    let elf = Some(String::from_utf8_lossy(b"\x7fELF\x01\x01\x01").into_owned() + &"\0".repeat(60));

    let health: Health = api(&app, Method::GET, "/api/health", None).await.json();
    assert_eq!(health.picotool.as_deref(), Some("picotool v2.3.1 (test)"));

    let reply = api(&app, Method::POST, "/api/picotool/load?board=skr_pico_v1", elf.clone()).await;
    assert_eq!(reply.status, StatusCode::OK, "{}", reply.text());
    let run: PicotoolRun = reply.json();
    assert!(run.ok, "{run:?}");
    let log = run.log.join("\n");
    assert!(log.contains("reboot reboot -u -f --vid 0xc0de --pid 0xcafe"), "{log}");
    assert!(log.contains("Verifying Flash: OK") && log.contains("Loading into Flash: load -v -x -t elf "), "{log}");
    assert!(std::fs::read_dir(dir.join("sandbox/downloads")).unwrap().next().is_none(), "the ELF is removed");

    // A published build (its BIN image): the boot stage 2, then the vector table (stack, reset)
    let mut bin = vec![0u8; 512];
    bin[256..260].copy_from_slice(&0x2004_2000u32.to_le_bytes());
    bin[260..264].copy_from_slice(&0x1000_0101u32.to_le_bytes());
    let run: PicotoolRun = api(&app, Method::POST, "/api/picotool/load?board=skr_pico_v1", Some(String::from_utf8(bin).unwrap())).await.json();
    let log = run.log.join("\n");
    assert!(run.ok && log.contains("load -v -x -t bin ") && log.contains(".bin -o 0x10000000"), "{log}");
    assert!(std::fs::read_dir(dir.join("sandbox/downloads")).unwrap().next().is_none(), "the BIN is removed");

    // Already in BOOTSEL mode: no reboot
    let run: PicotoolRun = api(&app, Method::POST, "/api/picotool/reboot?board=skr_pico_v1", None).await.json();
    assert!(run.ok && run.log.iter().any(|l| l.contains("already")), "{run:?}");

    // Not an RP2040, not a firmware (a UF2 image, a file without the vector table)
    let reply = api(&app, Method::POST, "/api/picotool/load?board=skr_mini_e3_v3", elf).await;
    assert_eq!((reply.status, reply.json::<ApiError>().code.as_str()), (StatusCode::BAD_REQUEST, "invalid-spec"));
    for body in ["UF2\n", "not a firmware"] {
        let reply = api(&app, Method::POST, "/api/picotool/load?board=skr_pico_v1", Some(body.into())).await;
        assert_eq!(reply.status, StatusCode::BAD_REQUEST, "{body}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
