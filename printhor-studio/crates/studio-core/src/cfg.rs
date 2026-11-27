//! `cfg(...)` predicates, as written in the sources (`#[cfg(...)]`, `cfg_if!` branches).
//!
//! Only what the printhor sources test is evaluated: `feature = "..."`, `target_arch` and
//! `target_os`. Any other predicate (`test`, `board = "..."`, `debug_assertions`...) is false: those
//! never select a firmware default.

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::collections::BTreeSet;
use std::fmt;

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum CfgExpr {
    All(Vec<CfgExpr>),
    Any(Vec<CfgExpr>),
    Not(Box<CfgExpr>),
    /// `key = "value"`
    KeyValue(String, String),
    /// A bare name (`test`, `debug_assertions`)
    Name(String),
}

/// What a `cfg` is evaluated against: the features of one crate and the target
#[derive(Clone, Debug)]
pub struct CfgEnv<'a> {
    pub features: &'a BTreeSet<String>,
    pub target_arch: String,
    pub target_os: String,
}

impl CfgExpr {
    pub fn feature(name: &str) -> Self {
        CfgExpr::KeyValue("feature".into(), name.into())
    }

    /// `all(a, b)`, flattening nested `all`s. An empty list is `None` (always true)
    pub fn all(items: impl IntoIterator<Item = CfgExpr>) -> Option<Self> {
        let mut flat = Vec::new();
        for item in items {
            match item {
                CfgExpr::All(inner) => flat.extend(inner),
                other => flat.push(other),
            }
        }
        match flat.len() {
            0 => None,
            1 => flat.pop(),
            _ => Some(CfgExpr::All(flat)),
        }
    }

    pub fn negate(self) -> Self {
        match self {
            CfgExpr::Not(inner) => *inner,
            other => CfgExpr::Not(Box::new(other)),
        }
    }

    pub fn eval(&self, env: &CfgEnv) -> bool {
        match self {
            CfgExpr::All(items) => items.iter().all(|e| e.eval(env)),
            CfgExpr::Any(items) => items.iter().any(|e| e.eval(env)),
            CfgExpr::Not(inner) => !inner.eval(env),
            CfgExpr::KeyValue(key, value) => match key.as_str() {
                "feature" => env.features.contains(value),
                "target_arch" => env.target_arch == *value,
                "target_os" => env.target_os == *value,
                _ => false,
            },
            CfgExpr::Name(_) => false,
        }
    }

    /// The features this expression tests
    pub fn features(&self) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        self.collect_features(&mut out);
        out
    }

    fn collect_features(&self, out: &mut BTreeSet<String>) {
        match self {
            CfgExpr::All(items) | CfgExpr::Any(items) => items.iter().for_each(|e| e.collect_features(out)),
            CfgExpr::Not(inner) => inner.collect_features(out),
            CfgExpr::KeyValue(key, value) if key == "feature" => {
                out.insert(value.clone());
            }
            _ => {}
        }
    }

    /// Parses the inside of `cfg(...)` (e.g. `all(feature = "a", not(target_os = "none"))`)
    pub fn parse(input: &str) -> Result<Self, CfgParseError> {
        let mut parser = Parser { input, pos: 0 };
        let expr = parser.expr()?;
        parser.skip_ws();
        if parser.pos != input.len() {
            return Err(parser.error("unexpected trailing input"));
        }
        Ok(expr)
    }
}

impl fmt::Display for CfgExpr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fn list(f: &mut fmt::Formatter<'_>, name: &str, items: &[CfgExpr]) -> fmt::Result {
            write!(f, "{name}(")?;
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    write!(f, ", ")?;
                }
                write!(f, "{item}")?;
            }
            write!(f, ")")
        }
        match self {
            CfgExpr::All(items) => list(f, "all", items),
            CfgExpr::Any(items) => list(f, "any", items),
            CfgExpr::Not(inner) => write!(f, "not({inner})"),
            CfgExpr::KeyValue(key, value) => write!(f, "{key} = \"{value}\""),
            CfgExpr::Name(name) => write!(f, "{name}"),
        }
    }
}

impl Serialize for CfgExpr {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_string())
    }
}

impl<'de> Deserialize<'de> for CfgExpr {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = String::deserialize(deserializer)?;
        CfgExpr::parse(&text).map_err(serde::de::Error::custom)
    }
}

#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("invalid cfg expression at {position}: {message} (in `{input}`)")]
pub struct CfgParseError {
    pub input: String,
    pub position: usize,
    pub message: String,
}

struct Parser<'a> {
    input: &'a str,
    pos: usize,
}

impl Parser<'_> {
    fn error(&self, message: &str) -> CfgParseError {
        CfgParseError { input: self.input.to_string(), position: self.pos, message: message.to_string() }
    }

    fn skip_ws(&mut self) {
        while let Some(c) = self.input[self.pos..].chars().next() {
            if c.is_whitespace() {
                self.pos += c.len_utf8();
            } else {
                break;
            }
        }
    }

    fn peek(&mut self) -> Option<char> {
        self.skip_ws();
        self.input[self.pos..].chars().next()
    }

    fn expect(&mut self, c: char) -> Result<(), CfgParseError> {
        if self.peek() == Some(c) {
            self.pos += c.len_utf8();
            Ok(())
        } else {
            Err(self.error(&format!("expected `{c}`")))
        }
    }

    fn ident(&mut self) -> Result<String, CfgParseError> {
        self.skip_ws();
        let start = self.pos;
        while let Some(c) = self.input[self.pos..].chars().next() {
            if c.is_ascii_alphanumeric() || c == '_' {
                self.pos += 1;
            } else {
                break;
            }
        }
        if start == self.pos {
            return Err(self.error("expected an identifier"));
        }
        Ok(self.input[start..self.pos].to_string())
    }

    fn string(&mut self) -> Result<String, CfgParseError> {
        self.expect('"')?;
        let start = self.pos;
        while let Some(c) = self.input[self.pos..].chars().next() {
            if c == '"' {
                let value = self.input[start..self.pos].to_string();
                self.pos += 1;
                return Ok(value);
            }
            self.pos += c.len_utf8();
        }
        Err(self.error("unterminated string"))
    }

    fn list(&mut self) -> Result<Vec<CfgExpr>, CfgParseError> {
        self.expect('(')?;
        let mut items = Vec::new();
        loop {
            if self.peek() == Some(')') {
                self.pos += 1;
                return Ok(items);
            }
            items.push(self.expr()?);
            match self.peek() {
                Some(',') => self.pos += 1,
                Some(')') => {}
                _ => return Err(self.error("expected `,` or `)`")),
            }
        }
    }

    fn expr(&mut self) -> Result<CfgExpr, CfgParseError> {
        let name = self.ident()?;
        match (name.as_str(), self.peek()) {
            ("all", Some('(')) => Ok(CfgExpr::All(self.list()?)),
            ("any", Some('(')) => Ok(CfgExpr::Any(self.list()?)),
            ("not", Some('(')) => {
                let mut items = self.list()?;
                if items.len() != 1 {
                    return Err(self.error("`not` takes exactly one predicate"));
                }
                Ok(CfgExpr::Not(Box::new(items.pop().unwrap())))
            }
            (_, Some('=')) => {
                self.pos += 1;
                Ok(CfgExpr::KeyValue(name, self.string()?))
            }
            _ => Ok(CfgExpr::Name(name)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn env(features: &BTreeSet<String>) -> CfgEnv<'_> {
        CfgEnv { features, target_arch: "arm".into(), target_os: "none".into() }
    }

    fn set(items: &[&str]) -> BTreeSet<String> {
        items.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn parses_and_displays_round_trip() {
        let text = r#"all(feature = "with-motion", not(any(feature = "a-b", target_os = "none")), test)"#;
        let expr = CfgExpr::parse(text).unwrap();
        assert_eq!(expr.to_string(), text);
        assert_eq!(CfgExpr::parse(&expr.to_string()).unwrap(), expr);
    }

    #[test]
    fn tolerates_whitespace_and_trailing_commas() {
        let expr = CfgExpr::parse(" any( feature=\"x\" , feature = \"y\", ) ").unwrap();
        assert_eq!(expr, CfgExpr::Any(vec![CfgExpr::feature("x"), CfgExpr::feature("y")]));
    }

    #[test]
    fn rejects_malformed_input() {
        assert!(CfgExpr::parse("all(feature = \"x\"").is_err());
        assert!(CfgExpr::parse("feature = x").is_err());
        assert!(CfgExpr::parse("not(a, b)").is_err());
        assert!(CfgExpr::parse("a b").is_err());
    }

    #[test]
    fn evaluates_features_and_target() {
        let features = set(&["with-motion", "with-x-axis"]);
        let env = env(&features);
        let check = |text: &str| CfgExpr::parse(text).unwrap().eval(&env);
        assert!(check(r#"feature = "with-motion""#));
        assert!(!check(r#"feature = "with-hot-end""#));
        assert!(check(r#"all(feature = "with-motion", target_arch = "arm", target_os = "none")"#));
        assert!(check(r#"not(feature = "with-motion-core-xy-kinematics")"#));
        assert!(check(r#"any(feature = "nope", feature = "with-x-axis")"#));
        // Unknown predicates never hold
        assert!(!check("test"));
        assert!(!check(r#"board = "skr_mini_e3_v3""#));
    }

    #[test]
    fn combinators_flatten_and_simplify() {
        let a = CfgExpr::feature("a");
        let b = CfgExpr::feature("b");
        assert_eq!(CfgExpr::all([]), None);
        assert_eq!(CfgExpr::all([a.clone()]), Some(a.clone()));
        let nested = CfgExpr::all([CfgExpr::All(vec![a.clone(), b.clone()]), a.clone().negate()]).unwrap();
        assert_eq!(nested.to_string(), r#"all(feature = "a", feature = "b", not(feature = "a"))"#);
        assert_eq!(a.clone().negate().negate(), a);
        assert_eq!(nested.features(), set(&["a", "b"]));
    }

    #[test]
    fn serializes_as_a_string() {
        let expr = CfgExpr::parse(r#"not(feature = "x")"#).unwrap();
        let json = serde_json::to_string(&expr).unwrap();
        assert_eq!(json, r#""not(feature = \"x\")""#);
        assert_eq!(serde_json::from_str::<CfgExpr>(&json).unwrap(), expr);
    }
}
