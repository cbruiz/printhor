//! The glossary: the MCU resources (pins, timers, DMA channels, peripherals) a board takes, and the
//! features that take them. Read from the board code (`board_source` of `catalog/boards.toml`): every
//! `p.<RESOURCE>` of the embassy peripherals, with the `#[cfg(feature = "...")]` and `cfg_if!`
//! conditions around it.

use std::collections::{BTreeMap, BTreeSet};
use std::str::FromStr;

use proc_macro2::{Delimiter, TokenStream, TokenTree};
use studio_core::catalog::PeripheralUse;

/// Resources of the core every board takes (not wired to anything: left out of the glossary)
const INTERNAL: [&str; 4] = ["SCB", "SYST", "IWDG", "WATCHDOG"];

/// The resources a board source takes, with the features under which it takes them
pub fn scan(board: &str, source: &str) -> Result<Vec<PeripheralUse>, String> {
    let tokens = TokenStream::from_str(source).map_err(|e| e.to_string())?;
    let mut found: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut always: BTreeSet<String> = BTreeSet::new();
    let mut roles: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    walk(tokens, &[], None, &mut Found { features: &mut found, always: &mut always, roles: &mut roles });
    let mut out: Vec<PeripheralUse> = found
        .into_iter()
        .filter(|(r, _)| !INTERNAL.contains(&r.as_str()))
        .map(|(resource, features)| PeripheralUse {
            board: board.to_string(),
            // Taken by the board whatever the features: no feature to link
            features: if always.contains(&resource) { Vec::new() } else { features.into_iter().collect() },
            roles: roles.get(&resource).map(|r| r.iter().cloned().collect()).unwrap_or_default(),
            resource,
        })
        .collect();
    out.sort_by(|a, b| a.resource.cmp(&b.resource));
    Ok(out)
}

/// The features a `cfg(...)` switches on (`feature = "x"`, inside `any` and `all`; not the ones under
/// a `not`: they switch it off)
fn cfg_features(tokens: TokenStream, out: &mut Vec<String>) {
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    for (i, tree) in trees.iter().enumerate() {
        if matches!(tree, TokenTree::Group(_)) && matches!(i.checked_sub(1).and_then(|j| trees.get(j)), Some(TokenTree::Ident(id)) if id == "not") {
            continue;
        }
        match tree {
            TokenTree::Group(g) => cfg_features(g.stream(), out),
            TokenTree::Ident(id) if id == "feature" => {
                if let (Some(TokenTree::Punct(p)), Some(TokenTree::Literal(lit))) = (trees.get(i + 1), trees.get(i + 2))
                    && p.as_char() == '='
                {
                    out.push(lit.to_string().trim_matches('"').to_string());
                }
            }
            _ => {}
        }
    }
}

/// The features of an attribute `#[cfg(...)]` (the group after `#`), if it is one
fn attribute_cfg(tree: &TokenTree) -> Option<Vec<String>> {
    let TokenTree::Group(group) = tree else { return None };
    if group.delimiter() != Delimiter::Bracket {
        return None;
    }
    let mut inner = group.stream().into_iter();
    match (inner.next(), inner.next()) {
        (Some(TokenTree::Ident(id)), Some(TokenTree::Group(args))) if id == "cfg" => {
            let mut features = Vec::new();
            cfg_features(args.stream(), &mut features);
            Some(features)
        }
        _ => None,
    }
}

struct Found<'a> {
    features: &'a mut BTreeMap<String, BTreeSet<String>>,
    always: &'a mut BTreeSet<String>,
    /// What the code makes of it: the binding (`let probe_pwm = ...`) or field (`probe: ...`) it ends in
    roles: &'a mut BTreeMap<String, BTreeSet<String>>,
}

/// Names that say nothing of the function: generic bindings and wrappers
const VAGUE: [&str; 12] = ["p", "_p", "config", "cfg", "pin", "pins", "device", "dev", "hwi", "hwa", "_", "peripherals"];

fn walk(tokens: TokenStream, conds: &[String], outer_role: Option<&str>, found: &mut Found) {
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    // The binding or field of the current statement (until `;` or `,`), else the enclosing one
    let mut role: Option<String> = None;
    // Inside generic arguments (`Peri<'static, AnyPin>`): their commas do not end the statement
    let mut angle = 0usize;
    // A cfg waiting for its block (`if #[cfg(..)] { }`, `#[cfg(..)] { }`) or its statement
    let mut pending: Option<Vec<String>> = None;
    // A cfg on a statement (or a field, an argument): until the next `;` or `,` of this level
    let mut statement: Option<Vec<String>> = None;
    let mut i = 0;
    while i < trees.len() {
        let tree = &trees[i];
        // `#[cfg(...)]`
        if let TokenTree::Punct(p) = tree
            && p.as_char() == '#'
            && let Some(features) = trees.get(i + 1).and_then(attribute_cfg)
        {
            pending = Some(features);
            i += 2;
            continue;
        }
        match tree {
            TokenTree::Ident(id) if id == "else" => {
                // The branch when the features are off: no feature of its own
                pending = Some(Vec::new());
            }
            TokenTree::Punct(p) if p.as_char() == '<' => angle += 1,
            // Not the arrows `=>` and `->`
            TokenTree::Punct(p)
                if p.as_char() == '>'
                    && !matches!(i.checked_sub(1).and_then(|j| trees.get(j)), Some(TokenTree::Punct(q)) if (q.as_char() == '=' || q.as_char() == '-') && q.spacing() == proc_macro2::Spacing::Joint) =>
            {
                angle = angle.saturating_sub(1)
            }
            TokenTree::Punct(p) if p.as_char() == ',' && angle > 0 => {}
            TokenTree::Punct(p) if p.as_char() == ';' || p.as_char() == ',' => {
                angle = 0;
                statement = None;
                pending = None;
                role = None;
            }
            // `let name =` / `let mut name =`
            TokenTree::Ident(id) if id == "let" => {
                let mut j = i + 1;
                if matches!(trees.get(j), Some(TokenTree::Ident(m)) if m == "mut") {
                    j += 1;
                }
                if let Some(TokenTree::Ident(name)) = trees.get(j) {
                    let name = name.to_string();
                    if !VAGUE.contains(&name.as_str()) {
                        role = Some(name);
                    }
                }
            }
            // `field: value` (one colon, not a path `a::b`) of a struct literal
            TokenTree::Ident(id)
                if matches!(trees.get(i + 1), Some(TokenTree::Punct(c)) if c.as_char() == ':' && c.spacing() == proc_macro2::Spacing::Alone)
                    && !matches!(trees.get(i.wrapping_sub(1)), Some(TokenTree::Punct(c)) if c.as_char() == ':')
                    && role.is_none() =>
            {
                let name = id.to_string();
                if !VAGUE.contains(&name.as_str()) {
                    role = Some(name);
                }
            }
            TokenTree::Group(group) => {
                // The innermost condition is the most specific one: it replaces the outer ones (an
                // `any(fans, heaters)` around the pin of one fan). One that switches nothing on (an
                // `else`, a `not(...)`) keeps them
                if group.delimiter() == Delimiter::Brace
                    && let Some(features) = pending.take()
                {
                    let inner = narrowed(conds, &features);
                    walk(group.stream(), &inner, role.as_deref().or(outer_role), found);
                } else {
                    if let Some(features) = pending.take() {
                        statement = Some(features);
                    }
                    let inner = narrowed(conds, statement.as_deref().unwrap_or_default());
                    walk(group.stream(), &inner, role.as_deref().or(outer_role), found);
                }
            }
            TokenTree::Ident(id) if id == "p" => {
                if let (Some(TokenTree::Punct(dot)), Some(TokenTree::Ident(resource))) = (trees.get(i + 1), trees.get(i + 2))
                    && dot.as_char() == '.'
                {
                    let name = resource.to_string();
                    if name.chars().next().is_some_and(|c| c.is_ascii_uppercase()) {
                        if let Some(features) = pending.take() {
                            statement = Some(features);
                        }
                        let features = narrowed(conds, statement.as_deref().unwrap_or_default());
                        if features.is_empty() {
                            found.always.insert(name.clone());
                        }
                        if let Some(r) = role.as_deref().or(outer_role) {
                            found.roles.entry(name.clone()).or_default().insert(r.to_string());
                        }
                        found.features.entry(name).or_default().extend(features);
                    }
                    i += 3;
                    continue;
                }
            }
            _ => {
                // An attribute applies to what follows it: a statement, until `;` or `,`
                if let Some(features) = pending.take() {
                    statement = Some(features);
                }
            }
        }
        i += 1;
    }
}

/// The conditions inside a cfg. One that names no feature (`else`, `not(...)`) keeps the outer
/// ones; one that picks among them (the fan of an `any(fans, heaters)`) replaces them; one that
/// adds others (an axis inside `with-trinamic`: both are needed) joins them
fn narrowed(outer: &[String], inner: &[String]) -> Vec<String> {
    if inner.is_empty() {
        outer.to_vec()
    } else if inner.iter().all(|f| outer.contains(f)) {
        inner.to_vec()
    } else {
        let mut all = outer.to_vec();
        all.extend(inner.iter().filter(|f| !outer.contains(f)).cloned());
        all
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resources_and_their_features() {
        let source = r#"
            fn init(p: Peripherals) {
                let watchdog = Wdg::new(p.IWDG);
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-serial-port-1")] {
                        let uart = Uart::new(p.USART1, p.PA10, p.PA9, p.DMA2_CH2);
                    } else {
                        let other = p.PB1;
                    }
                }
                #[cfg(feature = "with-z-axis")]
                let z_endstop: Peri<'static, AnyPin> = match ON_PROBE {
                    true => p.PIN_22.into(),
                    false => p.PIN_25.into(),
                };
                #[cfg(feature = "with-ps-on")]
                let ps_on = make!("PSOn", Strategy, Pin::new(p.PA4, Level::Low, Speed::Low));
                let always = p.PC13; // a comment: p.PZ9
                cfg_if::cfg_if! {
                    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                        let pwm = Pwm::new(p.TIM15);
                    }
                }
                cfg_if::cfg_if! {
                    if #[cfg(any(feature = "with-fan-layer", feature = "with-hot-end"))] {
                        let pwm_tim3 = Pwm::new(
                            p.TIM3,
                            {
                                #[cfg(feature = "with-fan-layer")]
                                { Some(PwmPin::new(p.PC6)) }
                                #[cfg(not(feature = "with-fan-layer"))]
                                { None }
                            },
                        );
                    }
                }
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-trinamic")] {
                        let trinamic_uart = Uart::new(
                            #[cfg(feature = "with-x-axis")]
                            Flex::new(p.PA6),
                        );
                    }
                }
                let board = Board {
                    #[cfg(feature = "with-probe")]
                    probe: p.TIM3,
                    led: p.PA5,
                };
            }
        "#;
        let uses = scan("b", source).unwrap();
        let get = |r: &str| uses.iter().find(|u| u.resource == r).map(|u| u.features.clone());
        assert_eq!(get("USART1"), Some(vec!["with-serial-port-1".to_string()]));
        assert_eq!(get("PA9"), Some(vec!["with-serial-port-1".to_string()]));
        assert_eq!(get("PA4"), Some(vec!["with-ps-on".to_string()]), "a cfg on a statement with commas inside");
        assert_eq!(get("PC13"), Some(vec![]), "always taken");
        assert_eq!(get("PB1"), Some(vec![]), "the else branch");
        assert_eq!(get("TIM15"), Some(vec!["with-hot-bed".to_string(), "with-hot-end".to_string()]));
        assert_eq!(get("PA5"), Some(vec![]), "the next field is not");
        assert_eq!(get("IWDG"), None, "core resources are left out");
        assert_eq!(get("PZ9"), None, "comments are not code");
        assert_eq!(get("PC6"), Some(vec!["with-fan-layer".to_string()]), "the innermost cfg, not the any() around");
        assert_eq!(get("PA6"), Some(vec!["with-trinamic".to_string(), "with-x-axis".to_string()]), "another condition joins");
        assert_eq!(get("TIM3"), Some(vec!["with-fan-layer".to_string(), "with-hot-end".to_string(), "with-probe".to_string()]));
        let roles = |r: &str| uses.iter().find(|u| u.resource == r).map(|u| u.roles.clone()).unwrap_or_default();
        assert_eq!(roles("PA4"), vec!["ps_on".to_string()]);
        assert_eq!(get("PIN_25"), Some(vec!["with-z-axis".to_string()]), "a comma of generic arguments");
        assert_eq!(roles("PIN_25"), vec!["z_endstop".to_string()]);
        assert_eq!(roles("USART1"), vec!["uart".to_string()]);
        assert!(roles("TIM3").contains(&"probe".to_string()), "a field");
        assert_eq!(roles("PA5"), vec!["led".to_string()]);
        assert!(roles("IWDG").is_empty());
    }
}
