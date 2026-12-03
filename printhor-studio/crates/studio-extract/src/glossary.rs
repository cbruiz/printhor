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

/// The resources a board source takes, with the features under which it takes them (the
/// constructors of the HAL only: see [scan_with])
pub fn scan(board: &str, source: &str) -> Result<Vec<PeripheralUse>, String> {
    scan_with(board, source, &[])
}

/// [scan], with the sources of the crates the board code calls (its board crate, hwa-common): the
/// parameters of their constructors tell what each resource passed to them is for
pub fn scan_with(board: &str, source: &str, crates: &[String]) -> Result<Vec<PeripheralUse>, String> {
    let tokens = TokenStream::from_str(source).map_err(|e| e.to_string())?;
    let mut constructors = Constructors::new(source);
    constructors.read(source);
    for text in crates {
        constructors.read(text);
    }
    let mut found: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut always: BTreeSet<String> = BTreeSet::new();
    let mut roles: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut signals: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut pulls: BTreeMap<String, String> = BTreeMap::new();
    let mut levels: BTreeMap<String, String> = BTreeMap::new();
    let mut state = Found {
        features: &mut found,
        always: &mut always,
        roles: &mut roles,
        signals: &mut signals,
        pulls: &mut pulls,
        pull: None,
        levels: &mut levels,
        level: None,
        constructors: &constructors,
    };
    walk(tokens, &[], None, &[], &mut state);
    let mut out: Vec<PeripheralUse> = found
        .into_iter()
        .filter(|(r, _)| !INTERNAL.contains(&r.as_str()))
        .map(|(resource, features)| PeripheralUse {
            board: board.to_string(),
            // Taken by the board whatever the features: no feature to link
            features: if always.contains(&resource) { Vec::new() } else { features.into_iter().collect() },
            roles: roles.get(&resource).map(|r| r.iter().cloned().collect()).unwrap_or_default(),
            signals: signals.get(&resource).map(|r| r.iter().cloned().collect()).unwrap_or_default(),
            pull: pulls.get(&resource).cloned(),
            level: levels.get(&resource).cloned(),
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
    /// The signal of the resource: the parameters of the constructors it is passed to, outer first
    /// and `/` separated (`rx`, `tx_dma`, `ch1/pwm_out`, `cs/output`)
    signals: &'a mut BTreeMap<String, BTreeSet<String>>,
    /// The internal resistor of the input pins (`up`, `down`, `none`): the `Pull::X` argument of
    /// the constructor they are passed to
    pulls: &'a mut BTreeMap<String, String>,
    /// The `Pull::X` of the constructor call being walked
    pull: Option<String>,
    /// The level the output pins start at (`low`, `high`): the `Level::X` argument of the
    /// constructor they are passed to
    levels: &'a mut BTreeMap<String, String>,
    /// The `Level::X` of the constructor call being walked
    level: Option<String>,
    constructors: &'a Constructors,
}

/// The value of an enum a constructor call takes (`Pull::Down`, `embassy_stm32::gpio::Level::Low`),
/// by its variant: `values` maps the variants to what is kept
fn enum_argument(tokens: TokenStream, ty: &str, values: &[(&str, &str)]) -> Option<String> {
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    trees.windows(4).find_map(|w| match w {
        [TokenTree::Ident(t), TokenTree::Punct(a), TokenTree::Punct(b), TokenTree::Ident(kind)]
            if t == ty && a.as_char() == ':' && b.as_char() == ':' =>
        {
            let kind = kind.to_string();
            values.iter().find(|(v, _)| *v == kind).map(|(_, out)| out.to_string())
        }
        _ => None,
    })
}

/// The internal resistor a constructor call sets: its `Pull::Up`, `Pull::Down` or `Pull::None`
/// argument, as `up`, `down`, `none`
fn pull_argument(tokens: TokenStream) -> Option<String> {
    enum_argument(tokens, "Pull", &[("Up", "up"), ("Down", "down"), ("None", "none")])
}

/// The level an output starts at: the `Level::Low` or `Level::High` argument of its constructor,
/// as `low`, `high`
fn level_argument(tokens: TokenStream) -> Option<String> {
    enum_argument(tokens, "Level", &[("Low", "low"), ("High", "high")])
}

/// The parameters of the HAL constructors (embassy) the board code passes resources to, by type
/// and function, with the signal of each (empty: the peripheral itself, a configuration...). As the
/// embassy versions printhor uses (embassy-stm32 0.6, embassy-rp 0.10): a constructor whose
/// parameters change gets the signals of the new ones here
const STM32: &[(&str, &str, &[&str])] = &[
    ("Uart", "new", &["", "rx", "tx", "tx_dma", "rx_dma"]),
    ("Uart", "new_blocking", &["", "rx", "tx"]),
    ("BufferedUart", "new", &["", "rx", "tx"]),
    ("Spi", "new", &["", "sck", "mosi", "miso", "tx_dma", "rx_dma"]),
    ("Spi", "new_blocking", &["", "sck", "mosi", "miso"]),
    ("I2c", "new", &["", "scl", "sda", "tx_dma", "rx_dma"]),
    ("I2c", "new_blocking", &["", "scl", "sda"]),
    ("Driver", "new", &["", "", "dp", "dm"]),
    ("Driver", "new_fs", &["", "", "dp", "dm"]),
    ("SimplePwm", "new", &["", "ch1", "ch2", "ch3", "ch4"]),
    ("PwmPin", "new", &["pwm_out"]),
    ("Output", "new", &["output"]),
    ("Input", "new", &["input"]),
    ("Flex", "new", &["io"]),
    ("ExtiInput", "new", &["input_exti", "exti"]),
];
const RP: &[(&str, &str, &[&str])] = &[
    ("Uart", "new", &["", "tx", "rx", "", "tx_dma", "rx_dma"]),
    ("Uart", "new_blocking", &["", "tx", "rx"]),
    ("BufferedUart", "new", &["", "tx", "rx"]),
    ("Spi", "new", &["", "sck", "mosi", "miso", "tx_dma", "rx_dma"]),
    ("Spi", "new_blocking", &["", "sck", "mosi", "miso"]),
    ("I2c", "new_async", &["", "scl", "sda"]),
    ("I2c", "new_blocking", &["", "scl", "sda"]),
    ("Pwm", "new_output_a", &["", "pwm_a"]),
    ("Pwm", "new_output_b", &["", "pwm_b"]),
    ("Pwm", "new_output_ab", &["", "pwm_a", "pwm_b"]),
    ("Channel", "new_pin", &["analog"]),
    ("Output", "new", &["output"]),
    ("Input", "new", &["input"]),
    ("Flex", "new", &["io"]),
];

/// The parameters of the constructors a board calls: the HAL ones ([STM32], [RP]) and the ones of
/// the crates read ([Constructors::read]), with the type aliases of those (`device::TrinamicUart`
/// is an `embassy_stm32::usart::Uart`)
struct Constructors {
    hal: &'static [(&'static str, &'static str, &'static [&'static str])],
    /// (type, function) → the names of its parameters
    local: BTreeMap<(String, String), Vec<String>>,
    aliases: BTreeMap<String, String>,
}

/// Parameters that are the peripheral, a bus, a setting or a group: not a signal
const NOT_SIGNALS: [&str; 22] = [
    "peri", "uart", "inner", "usb", "tim", "slice", "slices", "config", "irq", "spi", "i2c", "bus", "adc", "sdio", "flash", "driver",
    "baud_rate", "frequency", "self", "cfg", "pin", "pins",
];

impl Constructors {
    fn new(source: &str) -> Constructors {
        let hal = if source.contains("embassy_rp::") { RP } else { STM32 };
        Constructors { hal, local: BTreeMap::new(), aliases: BTreeMap::new() }
    }

    /// Reads the constructors (`impl T { fn f(a: A, b: B) }`) and the type aliases of a source
    fn read(&mut self, source: &str) {
        if let Ok(tokens) = TokenStream::from_str(source) {
            self.read_tokens(tokens);
        }
    }

    fn read_tokens(&mut self, tokens: TokenStream) {
        let trees: Vec<TokenTree> = tokens.into_iter().collect();
        let mut i = 0;
        while i < trees.len() {
            match &trees[i] {
                // `type A = path::B<..>;`
                TokenTree::Ident(id) if id == "type" => {
                    if let (Some(TokenTree::Ident(alias)), Some(TokenTree::Punct(eq))) = (trees.get(i + 1), trees.get(i + 2))
                        && eq.as_char() == '='
                    {
                        let mut angle = 0usize;
                        let mut last: Option<String> = None;
                        let mut j = i + 3;
                        while let Some(t) = trees.get(j) {
                            match t {
                                TokenTree::Punct(p) if p.as_char() == ';' && angle == 0 => break,
                                TokenTree::Punct(p) if p.as_char() == '<' => angle += 1,
                                TokenTree::Punct(p) if p.as_char() == '>' => angle = angle.saturating_sub(1),
                                TokenTree::Ident(id) if angle == 0 => last = Some(id.to_string()),
                                _ => {}
                            }
                            j += 1;
                        }
                        if let Some(target) = last
                            && target != alias.to_string()
                        {
                            self.aliases.insert(alias.to_string(), target);
                        }
                        i = j;
                        continue;
                    }
                }
                // `impl<..> T<..> [for U<..>] { .. }`
                TokenTree::Ident(id) if id == "impl" => {
                    let mut angle = 0usize;
                    let mut ty: Option<String> = None;
                    // The bounds after `where` name other types
                    let mut bounds = false;
                    let mut j = i + 1;
                    while let Some(t) = trees.get(j) {
                        match t {
                            TokenTree::Group(g) if g.delimiter() == Delimiter::Brace && angle == 0 => {
                                if let Some(ty) = &ty {
                                    self.read_impl(ty, g.stream());
                                }
                                break;
                            }
                            TokenTree::Punct(p) if p.as_char() == '<' => angle += 1,
                            TokenTree::Punct(p) if p.as_char() == '>' => angle = angle.saturating_sub(1),
                            TokenTree::Ident(id) if id == "where" => bounds = true,
                            TokenTree::Ident(id) if angle == 0 && !bounds && id != "for" => ty = Some(id.to_string()),
                            _ => {}
                        }
                        j += 1;
                    }
                    i = j + 1;
                    continue;
                }
                TokenTree::Group(g) => self.read_tokens(g.stream()),
                _ => {}
            }
            i += 1;
        }
    }

    fn read_impl(&mut self, ty: &str, body: TokenStream) {
        let trees: Vec<TokenTree> = body.into_iter().collect();
        for (i, t) in trees.iter().enumerate() {
            let TokenTree::Ident(id) = t else { continue };
            if id != "fn" {
                continue;
            }
            let Some(TokenTree::Ident(name)) = trees.get(i + 1) else { continue };
            // The parameters: the first parenthesis after the name (past its generics)
            let Some(params) = trees[i + 2..].iter().find_map(|t| match t {
                TokenTree::Group(g) if g.delimiter() == Delimiter::Parenthesis => Some(g.stream()),
                _ => None,
            }) else {
                continue;
            };
            let names: Vec<String> = arguments(params)
                .into_iter()
                .map(|arg| {
                    arg.into_iter()
                        .find_map(|t| match t {
                            TokenTree::Ident(id) if id != "mut" => Some(id.to_string()),
                            _ => None,
                        })
                        .unwrap_or_default()
                })
                .filter(|n| n != "self")
                .collect();
            self.local.entry((ty.to_string(), name.to_string())).or_insert(names);
        }
    }

    /// The signal of each argument of a call `ty::function(..)`, if the constructor is known
    fn signals(&self, ty: &str, function: &str) -> Option<Vec<String>> {
        let mut names = vec![ty.to_string()];
        let mut current = ty.to_string();
        // Aliases of aliases, a few deep
        for _ in 0..4 {
            match self.aliases.get(&current) {
                Some(next) if !names.contains(next) => {
                    names.push(next.clone());
                    current = next.clone();
                }
                _ => break,
            }
        }
        // The HAL first: the board crates name their own types differently
        for name in names.iter().rev() {
            if let Some((_, _, params)) = self.hal.iter().find(|(t, f, _)| t == name && *f == function) {
                return Some(params.iter().map(|p| p.to_string()).collect());
            }
        }
        names.iter().find_map(|name| self.local.get(&(name.clone(), function.to_string()))).map(|params| {
            params
                .iter()
                .map(|p| {
                    let p = p.trim_start_matches('_');
                    if NOT_SIGNALS.contains(&p) || p.ends_with("peripheral") { String::new() } else { p.to_string() }
                })
                .collect()
        })
    }
}

/// The arguments of a call (or the parameters of a function): split at the commas of the top level,
/// without the attributes (`#[cfg(..)]`, kept on both sides alike)
fn arguments(tokens: TokenStream) -> Vec<Vec<TokenTree>> {
    let mut out = vec![Vec::new()];
    let mut angle = 0usize;
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    let mut i = 0;
    while i < trees.len() {
        let t = &trees[i];
        match t {
            TokenTree::Punct(p) if p.as_char() == '#' && matches!(trees.get(i + 1), Some(TokenTree::Group(g)) if g.delimiter() == Delimiter::Bracket) => {
                i += 2;
                continue;
            }
            TokenTree::Punct(p) if p.as_char() == '<' => angle += 1,
            TokenTree::Punct(p) if p.as_char() == '>' && !matches!(i.checked_sub(1).and_then(|j| trees.get(j)), Some(TokenTree::Punct(q)) if (q.as_char() == '=' || q.as_char() == '-') && q.spacing() == proc_macro2::Spacing::Joint) => {
                angle = angle.saturating_sub(1)
            }
            TokenTree::Punct(p) if p.as_char() == ',' && angle == 0 => {
                out.push(Vec::new());
                i += 1;
                continue;
            }
            _ => {}
        }
        if let Some(last) = out.last_mut() {
            last.push(t.clone());
        }
        i += 1;
    }
    out.retain(|a| !a.is_empty());
    out
}

/// The arguments of a call with their attributes (for the walk: a `#[cfg(..)]` on an argument)
fn arguments_with_attributes(tokens: TokenStream) -> Vec<TokenStream> {
    let mut out: Vec<Vec<TokenTree>> = vec![Vec::new()];
    let mut angle = 0usize;
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    for (i, t) in trees.iter().enumerate() {
        match t {
            TokenTree::Punct(p) if p.as_char() == '<' => angle += 1,
            TokenTree::Punct(p) if p.as_char() == '>' && !matches!(i.checked_sub(1).and_then(|j| trees.get(j)), Some(TokenTree::Punct(q)) if (q.as_char() == '=' || q.as_char() == '-') && q.spacing() == proc_macro2::Spacing::Joint) => {
                angle = angle.saturating_sub(1)
            }
            TokenTree::Punct(p) if p.as_char() == ',' && angle == 0 => {
                out.push(Vec::new());
                continue;
            }
            _ => {}
        }
        if let Some(last) = out.last_mut() {
            last.push(t.clone());
        }
    }
    out.retain(|a| !a.is_empty());
    out.into_iter().map(|a| a.into_iter().collect()).collect()
}

/// The common start of names (`serial_port_1_tx_device`, `serial_port_1_rx_device` →
/// `serial_port_1`): the role of the pair a tuple binding takes
fn common_role(names: &[String]) -> Option<String> {
    let words: Vec<Vec<&str>> = names.iter().map(|n| n.split('_').collect()).collect();
    let first = words.first()?;
    let common: Vec<&str> = first
        .iter()
        .enumerate()
        .take_while(|(i, w)| words.iter().all(|ws| ws.get(*i) == Some(*w)))
        .map(|(_, w)| *w)
        .collect();
    let role = common.join("_");
    (!role.is_empty() && !VAGUE.contains(&role.as_str())).then_some(role)
}

/// Names that say nothing of the function: generic bindings and wrappers
const VAGUE: [&str; 12] = ["p", "_p", "config", "cfg", "pin", "pins", "device", "dev", "hwi", "hwa", "_", "peripherals"];

fn walk(tokens: TokenStream, conds: &[String], outer_role: Option<&str>, signals: &[String], found: &mut Found) {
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
                match trees.get(j) {
                    Some(TokenTree::Ident(name)) => {
                        let name = name.to_string();
                        if !VAGUE.contains(&name.as_str()) {
                            role = Some(name);
                        }
                    }
                    // `let (a_tx, a_rx) =`: what the names share
                    Some(TokenTree::Group(g)) if g.delimiter() == Delimiter::Parenthesis => {
                        let names: Vec<String> = g
                            .stream()
                            .into_iter()
                            .filter_map(|t| match t {
                                TokenTree::Ident(id) if id != "mut" => Some(id.to_string()),
                                _ => None,
                            })
                            .collect();
                        role = common_role(&names);
                    }
                    _ => {}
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
                    walk(group.stream(), &inner, role.as_deref().or(outer_role), signals, found);
                } else {
                    if let Some(features) = pending.take() {
                        statement = Some(features);
                    }
                    let inner = narrowed(conds, statement.as_deref().unwrap_or_default());
                    // A call of a known constructor `T::f(..)`: each argument gets the signal of its
                    // parameter
                    let call = (group.delimiter() == Delimiter::Parenthesis && i >= 4)
                        .then(|| match (&trees[i - 4], &trees[i - 3], &trees[i - 2], &trees[i - 1]) {
                            (TokenTree::Ident(ty), TokenTree::Punct(a), TokenTree::Punct(b), TokenTree::Ident(f))
                                if a.as_char() == ':' && b.as_char() == ':' =>
                            {
                                found.constructors.signals(&ty.to_string(), &f.to_string())
                            }
                            _ => None,
                        })
                        .flatten();
                    match call {
                        Some(params) => {
                            // The constructor of a peripheral (its first parameter): what the outer
                            // calls name is the whole peripheral, not a signal of its pins
                            let outer: &[String] = if params.first().is_some_and(String::is_empty) { &[] } else { signals };
                            // The pins passed to `Input::new(pin, Pull::Down)` get its resistor
                            let pull = pull_argument(group.stream());
                            let inherited = found.pull.clone();
                            let outer_pull = std::mem::replace(&mut found.pull, pull.or(inherited));
                            // ... and the outputs of `Output::new(pin, Level::Low, ...)`, their level
                            let level = level_argument(group.stream());
                            let inherited = found.level.clone();
                            let outer_level = std::mem::replace(&mut found.level, level.or(inherited));
                            for (k, arg) in arguments_with_attributes(group.stream()).into_iter().enumerate() {
                                let mut inner_signals = outer.to_vec();
                                if let Some(signal) = params.get(k).filter(|p| !p.is_empty()) {
                                    inner_signals.push(signal.clone());
                                }
                                walk(arg, &inner, role.as_deref().or(outer_role), &inner_signals, found);
                            }
                            found.pull = outer_pull;
                            found.level = outer_level;
                        }
                        None => walk(group.stream(), &inner, role.as_deref().or(outer_role), signals, found),
                    }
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
                        if !signals.is_empty() {
                            found.signals.entry(name.clone()).or_default().insert(signals.join("/"));
                        }
                        if let Some(pull) = &found.pull {
                            found.pulls.entry(name.clone()).or_insert_with(|| pull.clone());
                        }
                        if let Some(level) = &found.level {
                            found.levels.entry(name.clone()).or_insert_with(|| level.clone());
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

    /// What each resource is for: the parameter of the HAL constructor (or of the board crate) it is
    /// passed to, and the binding of a tuple
    #[test]
    fn the_signal_of_each_resource() {
        let source = r#"
            fn init(p: Peripherals) {
                let (serial_port_1_tx_device, serial_port_1_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART1, p.PA10, p.PA9,
                    p.DMA2_CH3, p.DMA2_CH2,
                    BoardIrqs,
                    cfg,
                ).expect("Ready").split();
                let spi = device::Spi::new(p.SPI1, p.PA5, p.PA7, p.PA6, p.DMA1_CH3, p.DMA1_CH2, cfg);
                let card = SPIAdapter::new(spi, embassy_stm32::gpio::Output::new(p.PA4, Level::High, Speed::VeryHigh));
                let pwm_tim3 = SimplePwm::new(p.TIM3, Some(PwmPin::new(p.PC6, OutputType::PushPull)), None, None, None, hz, mode);
                let usb = io::SerialUsbDevice::new(embassy_stm32::usb::Driver::new(p.USB, UsbIrqs, p.PA12, p.PA11));
            }
        "#;
        let board_crate = r#"
            pub type Spi = embassy_stm32::spi::Spi<'static, embassy_stm32::mode::Async>;
            impl<H, PIN> SPIAdapter<H, PIN> where PIN: OutputPin {
                pub fn new(spi: H, cs: PIN) -> Self { todo!() }
            }
            impl SerialUsbDevice {
                pub fn new(driver: Driver) -> Self { todo!() }
            }
        "#;
        let uses = scan_with("b", source, &[board_crate.to_string()]).unwrap();
        let signals = |r: &str| uses.iter().find(|u| u.resource == r).map(|u| u.signals.clone()).unwrap_or_default();
        let roles = |r: &str| uses.iter().find(|u| u.resource == r).map(|u| u.roles.clone()).unwrap_or_default();
        assert_eq!(signals("PA10"), vec!["rx"]);
        assert_eq!(signals("PA9"), vec!["tx"]);
        assert_eq!(signals("DMA2_CH3"), vec!["tx_dma"]);
        assert_eq!(signals("DMA2_CH2"), vec!["rx_dma"]);
        assert!(signals("USART1").is_empty(), "the peripheral itself");
        assert_eq!(roles("PA10"), vec!["serial_port_1"], "what the tuple binding shares");
        assert_eq!((signals("PA5"), signals("PA7"), signals("PA6")), (vec!["sck".into()], vec!["mosi".into()], vec!["miso".into()]), "through the alias");
        assert_eq!(signals("PA4"), vec!["cs/output"], "a parameter of the board crate, then the HAL");
        assert_eq!(signals("PC6"), vec!["ch1/pwm_out"]);
        assert_eq!((signals("PA12"), signals("PA11")), (vec!["dp".into()], vec!["dm".into()]), "not the wrapper of the peripheral");
    }

    /// The internal resistor of the inputs: the `Pull::X` argument of their constructor, only for
    /// the pins passed to it
    #[test]
    fn the_pull_of_each_input() {
        let source = r#"
            fn init(p: Peripherals) {
                let pins = StepActuator {
                    x_endstop_pin: embassy_stm32::gpio::Input::new(p.PA15, embassy_stm32::gpio::Pull::Down),
                    y_endstop_pin: Input::new(p.PA12, Pull::Up),
                    z_endstop_pin: Input::new(p.PA11, Pull::None),
                    x_step_pin: Output::new(p.PE3, Level::Low, Speed::VeryHigh),
                };
            }
        "#;
        let uses = scan("b", source).unwrap();
        let pull = |r: &str| uses.iter().find(|u| u.resource == r).and_then(|u| u.pull.clone());
        assert_eq!(pull("PA15").as_deref(), Some("down"));
        assert_eq!(pull("PA12").as_deref(), Some("up"));
        assert_eq!(pull("PA11").as_deref(), Some("none"));
        assert_eq!(pull("PE3"), None, "an output has no pull");
        let level = |r: &str| uses.iter().find(|u| u.resource == r).and_then(|u| u.level.clone());
        assert_eq!(level("PE3").as_deref(), Some("low"));
        assert_eq!(level("PA15"), None, "an input has no level");
    }
}
