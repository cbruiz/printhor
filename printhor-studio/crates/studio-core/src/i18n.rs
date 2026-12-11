//! Languages of the studio. English is the source language: every text is written in English in
//! the code, and is its own key in the translation tables (`i18n/<code>.json`, one per language,
//! `{"English text": "translation"}`). A text without a translation shows in English.
//!
//! - [t!](crate::t!): a text (or a template with `{name}` placeholders) in the current language;
//! - [n!](crate::n!): marks a text translated later (`&'static str` labels in tables), with [tr] where shown;
//! - [tr]: the translation of a text known at run time (catalog labels and help).
//!
//! The current language is per thread ([set_lang], [with_lang]): the web app sets it once, the
//! helper for the request it answers. A test checks that every text marked in the sources and every
//! text of the catalog has a translation in every table, and that no table keeps unused entries.
//!
//! Adding a language: a variant in [Lang], its table in `i18n/`, and its arm in `table`.

use std::cell::Cell;
use std::collections::HashMap;
use std::fmt::Display;
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Lang {
    #[default]
    En,
    Es,
}

impl Lang {
    pub const ALL: [Lang; 2] = [Lang::En, Lang::Es];

    /// The BCP 47 code (`en`, `es`)
    pub fn code(&self) -> &'static str {
        match self {
            Lang::En => "en",
            Lang::Es => "es",
        }
    }

    /// Its name in itself (for the language picker)
    pub fn name(&self) -> &'static str {
        match self {
            Lang::En => "English",
            Lang::Es => "Español",
        }
    }

    /// The language of a code or a locale (`es`, `es-ES`, `es_AR`); `None` when not available
    pub fn from_code(code: &str) -> Option<Lang> {
        let primary = code.trim().split(['-', '_']).next().unwrap_or_default().to_ascii_lowercase();
        Lang::ALL.into_iter().find(|l| l.code() == primary)
    }

    /// The first available language of a list in order of preference (`navigator.languages`, an
    /// `Accept-Language` header: `es-ES,es;q=0.9,en;q=0.8`), else English
    pub fn negotiate<'a>(preferred: impl IntoIterator<Item = &'a str>) -> Lang {
        preferred
            .into_iter()
            .flat_map(|item| item.split(','))
            .find_map(|item| Lang::from_code(item.split(';').next().unwrap_or_default()))
            .unwrap_or_default()
    }
}

thread_local! {
    static CURRENT: Cell<Lang> = const { Cell::new(Lang::En) };
}

/// Sets the language of this thread
pub fn set_lang(lang: Lang) {
    CURRENT.with(|c| c.set(lang));
}

pub fn lang() -> Lang {
    CURRENT.with(|c| c.get())
}

/// Runs `f` with the texts in `lang` (then restores the language of the thread)
pub fn with_lang<T>(lang: Lang, f: impl FnOnce() -> T) -> T {
    let previous = self::lang();
    set_lang(lang);
    let result = f();
    set_lang(previous);
    result
}

/// The translations of a language (`None` for English, the source)
fn table(lang: Lang) -> Option<&'static HashMap<String, String>> {
    static ES: OnceLock<HashMap<String, String>> = OnceLock::new();
    match lang {
        Lang::En => None,
        Lang::Es => Some(ES.get_or_init(|| parse(include_str!("../i18n/es.json")))),
    }
}

/// The raw table of a language (the coverage test)
pub fn source(lang: Lang) -> Option<&'static str> {
    match lang {
        Lang::En => None,
        Lang::Es => Some(include_str!("../i18n/es.json")),
    }
}

fn parse(json: &str) -> HashMap<String, String> {
    serde_json::from_str(json).unwrap_or_default()
}

/// The translation of `text` in the current language (`text` itself when it has none)
pub fn tr(text: &str) -> String {
    table(lang())
        .and_then(|t| t.get(text))
        .filter(|t| !t.is_empty())
        .cloned()
        .unwrap_or_else(|| text.to_string())
}

/// A translated template with its `{name}` placeholders replaced
pub fn trf(template: &str, args: &[(&str, &dyn Display)]) -> String {
    let mut text = tr(template);
    for (name, value) in args {
        text = text.replace(&format!("{{{name}}}"), &value.to_string());
    }
    text
}

/// A text in the current language: `t!("Load firmware")`, or a template with named values:
/// `t!("Wrote {file} to {folder}", file = name, folder = done.folder)`
#[macro_export]
macro_rules! t {
    ($text:literal) => {
        $crate::i18n::tr($text)
    };
    ($text:literal, $($name:ident = $value:expr),+ $(,)?) => {
        $crate::i18n::trf($text, &[$((stringify!($name), &$value as &dyn ::std::fmt::Display)),+])
    };
}

/// Marks a text to translate where it is shown (with [tr]): `n!("Tools")` is `"Tools"`
#[macro_export]
macro_rules! n {
    ($text:literal) => {
        $text
    };
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::collections::BTreeSet;
    use std::path::{Path, PathBuf};

    #[test]
    fn languages() {
        assert_eq!(Lang::from_code("es-ES"), Some(Lang::Es));
        assert_eq!(Lang::from_code("en_GB"), Some(Lang::En));
        assert_eq!(Lang::from_code("fr"), None);
        assert_eq!(Lang::negotiate(["fr-FR,es;q=0.9,en;q=0.8"]), Lang::Es);
        assert_eq!(Lang::negotiate(["de", "fr"]), Lang::En);
        assert_eq!(Lang::negotiate(["en-US", "es"]), Lang::En);
    }

    #[test]
    fn translates_with_placeholders() {
        assert_eq!(t!("Checks"), "Checks");
        with_lang(Lang::Es, || {
            assert_eq!(t!("Checks"), "Comprobaciones");
            assert_eq!(tr("no such text, kept as is"), "no such text, kept as is");
        });
        assert_eq!(lang(), Lang::En);
        let n = 3;
        assert_eq!(trf("{n} of {m}", &[("n", &n), ("m", &"four")]), "3 of four");
    }

    /// Decodes a Rust string literal starting at `chars[i]` (just after the opening quote): its
    /// value and the position after the closing quote
    fn literal(chars: &[char], mut i: usize) -> Option<(String, usize)> {
        let mut out = String::new();
        while i < chars.len() {
            match chars[i] {
                '"' => return Some((out, i + 1)),
                '\\' => {
                    i += 1;
                    match *chars.get(i)? {
                        'n' => out.push('\n'),
                        't' => out.push('\t'),
                        '"' => out.push('"'),
                        '\\' => out.push('\\'),
                        '\'' => out.push('\''),
                        '0' => out.push('\0'),
                        // A line continuation skips the line break and the indentation
                        '\n' | '\r' => {
                            while chars.get(i + 1).is_some_and(|c| c.is_whitespace()) {
                                i += 1;
                            }
                        }
                        'u' => {
                            let close = chars[i..].iter().position(|c| *c == '}')? + i;
                            let hex: String = chars[i + 2..close].iter().collect();
                            out.push(char::from_u32(u32::from_str_radix(&hex, 16).ok()?)?);
                            i = close;
                        }
                        other => out.push(other),
                    }
                }
                c => out.push(c),
            }
            i += 1;
        }
        None
    }

    /// The texts of `t!("…")` and `n!("…")` in a source file
    pub fn marked(source: &str) -> Vec<String> {
        let chars: Vec<char> = source.chars().collect();
        let mut out = Vec::new();
        let mut i = 0;
        while i + 3 < chars.len() {
            let is_macro = (chars[i] == 't' || chars[i] == 'n')
                && chars[i + 1] == '!'
                && chars[i + 2] == '('
                && (i == 0 || !(chars[i - 1].is_alphanumeric() || chars[i - 1] == '_'));
            if is_macro {
                let mut j = i + 3;
                while chars.get(j).is_some_and(|c| c.is_whitespace()) {
                    j += 1;
                }
                if chars.get(j) == Some(&'"')
                    && let Some((text, end)) = literal(&chars, j + 1)
                {
                    out.push(text);
                    i = end;
                    continue;
                }
            }
            i += 1;
        }
        out
    }

    fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
        for entry in std::fs::read_dir(dir).unwrap().flatten() {
            let path = entry.path();
            if path.is_dir() {
                rust_files(&path, out);
            } else if path.extension().is_some_and(|e| e == "rs") {
                out.push(path);
            }
        }
    }

    /// Every text the studio shows: marked in the sources of the core, the web app and the helper,
    /// and the labels and help of the catalog
    pub fn all_texts() -> BTreeSet<String> {
        let crates = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
        let mut files = Vec::new();
        for krate in ["studio-core", "studio-web", "studio-helper"] {
            rust_files(&crates.join(krate).join("src"), &mut files);
        }
        let mut texts: BTreeSet<String> = BTreeSet::new();
        for file in files {
            if file.ends_with("i18n.rs") {
                continue;
            }
            texts.extend(marked(&std::fs::read_to_string(&file).unwrap()));
        }
        let catalog = crates.parent().unwrap().join("catalog").join("catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(catalog).unwrap()).unwrap();
        texts.extend(crate::catalog::translatable_texts(&catalog));
        texts
    }

    #[test]
    fn marked_texts_are_found() {
        let source = "let a = t!(\"One {n}\", n = 1); let b = n!(\"Two \\u{2014} \\\n            lines\"); not_t!(\"x\")";
        assert_eq!(marked(source), vec!["One {n}".to_string(), "Two \u{2014} lines".to_string()]);
    }

    /// Every text has a translation in every language, and the tables keep no stale entries
    #[test]
    fn every_text_is_translated() {
        let texts = all_texts();
        for lang in Lang::ALL {
            let Some(source) = source(lang) else { continue };
            let table: HashMap<String, String> = serde_json::from_str(source).expect("a JSON object of strings");
            let missing: Vec<&String> = texts.iter().filter(|t| table.get(*t).is_none_or(|v| v.is_empty())).collect();
            let unused: Vec<&String> = table.keys().filter(|k| !texts.contains(*k)).collect();
            assert!(
                missing.is_empty() && unused.is_empty(),
                "i18n/{}.json: {} missing, {} unused\nmissing:\n{}\nunused:\n{}",
                lang.code(),
                missing.len(),
                unused.len(),
                missing.iter().map(|t| serde_json::to_string(t).unwrap()).collect::<Vec<_>>().join("\n"),
                unused.iter().map(|t| serde_json::to_string(t).unwrap()).collect::<Vec<_>>().join("\n"),
            );
            // The placeholders of a template survive its translation
            for (key, value) in &table {
                let names = |s: &str| {
                    let mut v: Vec<String> = s.split('{').skip(1).filter_map(|p| p.split_once('}').map(|(n, _)| n.to_string())).filter(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')).collect();
                    v.sort();
                    v
                };
                assert_eq!(names(key), names(value), "placeholders of {key:?} in {}", lang.code());
            }
        }
    }
}
