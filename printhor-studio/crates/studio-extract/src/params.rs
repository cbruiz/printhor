//! Build-time parameters found in the sources.
//!
//! A crate is walked from its root file through its `mod` declarations (`#[path]` is not used in
//! printhor and not supported), so every definition carries the `cfg` context it is compiled in:
//! the `#[cfg(...)]` attributes of the item and of the enclosing modules, impls and traits, and the
//! `cfg_if!` branches (an `else if` / `else` branch carries the negation of the earlier ones).
//!
//! Two forms are recognized:
//! - `#[const_env::env_item("NAME")] const X: T = literal;` → a scalar parameter `NAME`
//! - a const whose expression contains `make_vector_real!` / `make_vector!` / `make_real!` with a
//!   leading `env = "NAME"` → a vector (one value per axis, `NAME_<AXIS>`) or a real parameter
//!
//! Vector defaults keep the keys of the macro: the lower-case axes and, for `all = v`, the key
//! `all`, which means "every axis not listed" (the macro does not know the enabled axes, so neither
//! does the catalog: the consumer applies `all` to the axes of the build).
//!
//! Items under `#[cfg(test)]` are skipped.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use proc_macro2::TokenStream;
use quote::ToTokens;
use studio_core::catalog::{ParamDefinition, ParamKind, ParamValue};
use studio_core::cfg::CfgExpr;
use syn::parse::{ParseStream, Parser};
use syn::visit::Visit;
use syn::{Attribute, Expr, ImplItem, Item, Lit, Macro, Meta, TraitItem, Type};

/// A parameter definition found in the sources
#[derive(Clone, Debug, PartialEq)]
pub struct Found {
    pub name: String,
    pub kind: ParamKind,
    pub definition: ParamDefinition,
}

/// Walks the sources of one or more crates
pub struct Walker {
    checkout: PathBuf,
    krate: String,
    pub found: Vec<Found>,
    pub warnings: Vec<String>,
    pub visited: BTreeSet<PathBuf>,
}

/// Where the walk is: the file (for definitions and warnings) and the directory of its child modules
#[derive(Clone)]
struct Scope {
    rel_file: String,
    mod_dir: PathBuf,
}

#[derive(Clone, Copy, Debug)]
enum Level {
    Item,
    Impl,
    Trait,
}

impl Walker {
    pub fn new(checkout: &Path) -> Self {
        Self {
            checkout: checkout.to_path_buf(),
            krate: String::new(),
            found: Vec::new(),
            warnings: Vec::new(),
            visited: BTreeSet::new(),
        }
    }

    /// Walks a crate from its root file (`src/lib.rs`, `src/bin/x.rs`...)
    pub fn walk_crate(&mut self, krate: &str, root: &Path) {
        self.krate = krate.to_string();
        let mod_dir = root.parent().unwrap_or(Path::new(".")).to_path_buf();
        self.walk_file(root, mod_dir, &[]);
    }

    /// Walks a source text as if it were the root file `rel_file` of `krate` (tests)
    pub fn walk_source(&mut self, krate: &str, rel_file: &str, source: &str) {
        self.krate = krate.to_string();
        let scope = Scope { rel_file: rel_file.to_string(), mod_dir: self.checkout.join(rel_file).with_file_name("") };
        match syn::parse_file(source) {
            Ok(file) => self.walk_items(&file.items, &scope, &[]),
            Err(e) => self.warn(&scope, e.span().start().line, &format!("parse error: {e}")),
        }
    }

    fn rel(&self, path: &Path) -> String {
        path.strip_prefix(&self.checkout).unwrap_or(path).display().to_string()
    }

    fn warn(&mut self, scope: &Scope, line: usize, message: &str) {
        self.warnings.push(format!("{}:{}: {}", scope.rel_file, line, message));
    }

    fn walk_file(&mut self, file: &Path, mod_dir: PathBuf, cfg: &[CfgExpr]) {
        if !self.visited.insert(file.to_path_buf()) {
            return;
        }
        let scope = Scope { rel_file: self.rel(file), mod_dir };
        let source = match std::fs::read_to_string(file) {
            Ok(s) => s,
            Err(e) => {
                self.warn(&scope, 0, &format!("can not read: {e}"));
                return;
            }
        };
        match syn::parse_file(&source) {
            Ok(ast) => self.walk_items(&ast.items, &scope, cfg),
            Err(e) => self.warn(&scope, e.span().start().line, &format!("parse error: {e}")),
        }
    }

    /// The context extended with the `#[cfg]` attributes. `None`: the item is test-only
    fn with_attrs(&mut self, scope: &Scope, cfg: &[CfgExpr], attrs: &[Attribute]) -> Option<Vec<CfgExpr>> {
        let mut out = cfg.to_vec();
        for attr in attrs {
            if !attr.path().is_ident("cfg") {
                continue;
            }
            let Meta::List(list) = &attr.meta else { continue };
            let text = list.tokens.to_string();
            match CfgExpr::parse(&text) {
                Ok(expr) => {
                    if is_test_only(&expr) {
                        return None;
                    }
                    out.push(expr);
                }
                Err(e) => {
                    let line = attr.pound_token.span.start().line;
                    self.warn(scope, line, &format!("unsupported cfg `{text}` ({e}): taken as false"));
                    out.push(CfgExpr::Name("unsupported".into()));
                }
            }
        }
        Some(out)
    }

    fn walk_items(&mut self, items: &[Item], scope: &Scope, cfg: &[CfgExpr]) {
        for item in items {
            match item {
                Item::Const(c) => self.check_const(scope, cfg, &c.attrs, &c.ident, &c.ty, Some(&c.expr)),
                Item::Mod(m) => {
                    let Some(cfg) = self.with_attrs(scope, cfg, &m.attrs) else { continue };
                    if m.attrs.iter().any(|a| a.path().is_ident("path")) {
                        let line = m.ident.span().start().line;
                        self.warn(scope, line, &format!("`#[path]` on `mod {}` is not supported: skipped", m.ident));
                        continue;
                    }
                    let child_dir = scope.mod_dir.join(m.ident.to_string());
                    if let Some((_, items)) = &m.content {
                        let inner = Scope { rel_file: scope.rel_file.clone(), mod_dir: child_dir };
                        self.walk_items(items, &inner, &cfg);
                    } else {
                        let flat = scope.mod_dir.join(format!("{}.rs", m.ident));
                        let nested = child_dir.join("mod.rs");
                        if flat.is_file() {
                            self.walk_file(&flat, child_dir, &cfg);
                        } else if nested.is_file() {
                            self.walk_file(&nested, child_dir, &cfg);
                        } else {
                            let line = m.ident.span().start().line;
                            self.warn(scope, line, &format!("module `{}` not found", m.ident));
                        }
                    }
                }
                Item::Impl(i) => {
                    let Some(cfg) = self.with_attrs(scope, cfg, &i.attrs) else { continue };
                    for ii in &i.items {
                        self.walk_impl_item(ii, scope, &cfg);
                    }
                }
                Item::Trait(t) => {
                    let Some(cfg) = self.with_attrs(scope, cfg, &t.attrs) else { continue };
                    for ti in &t.items {
                        self.walk_trait_item(ti, scope, &cfg);
                    }
                }
                Item::Macro(m) if is_cfg_if(&m.mac) => {
                    let Some(cfg) = self.with_attrs(scope, cfg, &m.attrs) else { continue };
                    self.walk_cfg_if(&m.mac, Level::Item, scope, &cfg);
                }
                _ => {}
            }
        }
    }

    fn walk_impl_item(&mut self, item: &ImplItem, scope: &Scope, cfg: &[CfgExpr]) {
        match item {
            ImplItem::Const(c) => self.check_const(scope, cfg, &c.attrs, &c.ident, &c.ty, Some(&c.expr)),
            ImplItem::Macro(m) if is_cfg_if(&m.mac) => {
                if let Some(cfg) = self.with_attrs(scope, cfg, &m.attrs) {
                    self.walk_cfg_if(&m.mac, Level::Impl, scope, &cfg);
                }
            }
            _ => {}
        }
    }

    fn walk_trait_item(&mut self, item: &TraitItem, scope: &Scope, cfg: &[CfgExpr]) {
        match item {
            TraitItem::Const(c) => {
                let expr = c.default.as_ref().map(|(_, e)| e);
                self.check_const(scope, cfg, &c.attrs, &c.ident, &c.ty, expr)
            }
            TraitItem::Macro(m) if is_cfg_if(&m.mac) => {
                if let Some(cfg) = self.with_attrs(scope, cfg, &m.attrs) {
                    self.walk_cfg_if(&m.mac, Level::Trait, scope, &cfg);
                }
            }
            _ => {}
        }
    }

    fn walk_cfg_if(&mut self, mac: &Macro, level: Level, scope: &Scope, cfg: &[CfgExpr]) {
        let line = mac.path.segments.last().map(|s| s.ident.span().start().line).unwrap_or(0);
        let chains = match parse_cfg_if.parse2(mac.tokens.clone()) {
            Ok(chains) => chains,
            Err(e) => {
                self.warn(scope, line, &format!("unsupported cfg_if! syntax: {e}"));
                return;
            }
        };
        for chain in chains {
            // The negations of the earlier branches of this chain
            let mut previous: Vec<CfgExpr> = Vec::new();
            for branch in chain {
                let mut context = cfg.to_vec();
                context.extend(previous.iter().cloned().map(CfgExpr::negate));
                let condition = if branch.is_else {
                    None
                } else {
                    let Some(with) = self.with_attrs(scope, &[], &branch.attrs) else {
                        // A test-only branch: its body is skipped, its negation applies to the rest
                        previous.push(CfgExpr::Name("test".into()));
                        continue;
                    };
                    CfgExpr::all(with)
                };
                if let Some(c) = &condition {
                    context.push(c.clone());
                }
                self.walk_body(branch.body, level, scope, &context);
                if let Some(c) = condition {
                    previous.push(c);
                }
            }
        }
    }

    fn walk_body(&mut self, body: TokenStream, level: Level, scope: &Scope, cfg: &[CfgExpr]) {
        let line = body.clone().into_iter().next().map(|t| t.span().start().line).unwrap_or(0);
        // The expected level first, then the others (a `cfg_if!` may hold any kind of item)
        let order = match level {
            Level::Item => [Level::Item, Level::Impl, Level::Trait],
            Level::Impl => [Level::Impl, Level::Item, Level::Trait],
            Level::Trait => [Level::Trait, Level::Impl, Level::Item],
        };
        let mut first_error = None;
        for level in order {
            let result = match level {
                Level::Item => parse_many::<Item>(body.clone()).map(|items| self.walk_items(&items, scope, cfg)),
                Level::Impl => parse_many::<ImplItem>(body.clone())
                    .map(|items| items.iter().for_each(|i| self.walk_impl_item(i, scope, cfg))),
                Level::Trait => parse_many::<TraitItem>(body.clone())
                    .map(|items| items.iter().for_each(|i| self.walk_trait_item(i, scope, cfg))),
            };
            match result {
                Ok(()) => return,
                Err(e) => {
                    first_error.get_or_insert(e);
                }
            }
        }
        if let Some(e) = first_error {
            self.warn(scope, line, &format!("cfg_if! branch not parsed: {e}"));
        }
    }

    fn check_const(
        &mut self,
        scope: &Scope,
        cfg: &[CfgExpr],
        attrs: &[Attribute],
        ident: &syn::Ident,
        ty: &Type,
        expr: Option<&Expr>,
    ) {
        let Some(cfg) = self.with_attrs(scope, cfg, attrs) else { return };
        let line = ident.span().start().line;
        let const_name = ident.to_string();
        let docs = doc_text(attrs);
        let krate = self.krate.clone();
        let definition = |default: ParamValue| ParamDefinition {
            krate: krate.clone(),
            file: scope.rel_file.clone(),
            line,
            cfg: CfgExpr::all(cfg.clone()),
            default,
            docs: docs.clone(),
        };

        if let Some(env) = env_item_name(attrs) {
            if env != const_name {
                self.warn(scope, line, &format!("env_item(\"{env}\") on const {const_name}: the names differ"));
            }
            let default = expr.map(scalar_text).unwrap_or_default();
            let found = Found {
                name: env,
                kind: ParamKind::Scalar { ty: type_text(ty) },
                definition: definition(ParamValue::Scalar(default)),
            };
            self.found.push(found);
            return;
        }

        let Some(expr) = expr else { return };
        let mut finder = MacroFinder::default();
        finder.visit_expr(expr);
        let Some(call) = finder.found else { return };
        let (kind, default) = match call.macro_name.as_str() {
            "make_real" => {
                let value = call.positional.first().cloned().unwrap_or_default();
                (ParamKind::Scalar { ty: "Real".into() }, ParamValue::Scalar(value))
            }
            name => {
                let ty = if name == "make_vector_real" { "Real".to_string() } else { vector_element(ty) };
                (ParamKind::Vector { ty }, ParamValue::Vector(call.keyed.into_iter().collect()))
            }
        };
        let found = Found { name: call.env, kind, definition: definition(default) };
        self.found.push(found);
    }
}

fn is_test_only(expr: &CfgExpr) -> bool {
    match expr {
        CfgExpr::Name(n) => n == "test",
        CfgExpr::All(items) => items.iter().any(is_test_only),
        _ => false,
    }
}

fn is_cfg_if(mac: &Macro) -> bool {
    mac.path.segments.last().is_some_and(|s| s.ident == "cfg_if")
}

fn parse_many<T: syn::parse::Parse>(tokens: TokenStream) -> syn::Result<Vec<T>> {
    let parser = |input: ParseStream| {
        let mut items = Vec::new();
        while !input.is_empty() {
            items.push(input.parse::<T>()?);
        }
        Ok(items)
    };
    parser.parse2(tokens)
}

struct Branch {
    attrs: Vec<Attribute>,
    body: TokenStream,
    is_else: bool,
}

/// `if #[cfg(a)] { .. } else if #[cfg(b)] { .. } else { .. }`, possibly several chains
fn parse_cfg_if(input: ParseStream) -> syn::Result<Vec<Vec<Branch>>> {
    let mut chains = Vec::new();
    while !input.is_empty() {
        let mut chain = Vec::new();
        let _ = input.parse::<Option<syn::Token![if]>>()?;
        loop {
            let attrs = input.call(Attribute::parse_outer)?;
            let content;
            syn::braced!(content in input);
            chain.push(Branch { attrs, body: content.parse()?, is_else: false });
            if input.parse::<Option<syn::Token![else]>>()?.is_some() {
                if input.parse::<Option<syn::Token![if]>>()?.is_some() {
                    continue;
                }
                let content;
                syn::braced!(content in input);
                chain.push(Branch { attrs: Vec::new(), body: content.parse()?, is_else: true });
            }
            break;
        }
        chains.push(chain);
    }
    Ok(chains)
}

/// `#[const_env::env_item("NAME")]` → `NAME`
fn env_item_name(attrs: &[Attribute]) -> Option<String> {
    attrs.iter().find_map(|attr| {
        let last = attr.path().segments.last()?;
        if last.ident != "env_item" {
            return None;
        }
        attr.parse_args::<syn::LitStr>().ok().map(|l| l.value())
    })
}

fn doc_text(attrs: &[Attribute]) -> String {
    let lines: Vec<String> = attrs
        .iter()
        .filter(|a| a.path().is_ident("doc"))
        .filter_map(|a| match &a.meta {
            Meta::NameValue(nv) => match &nv.value {
                Expr::Lit(syn::ExprLit { lit: Lit::Str(s), .. }) => Some(s.value()),
                _ => None,
            },
            _ => None,
        })
        .map(|l| l.strip_prefix(' ').unwrap_or(&l).trim_end().to_string())
        .collect();
    lines.join("\n").trim().to_string()
}

fn lit_text(lit: &Lit) -> String {
    match lit {
        Lit::Str(s) => s.value(),
        Lit::Int(i) => i.base10_digits().to_string(),
        Lit::Float(f) => f.base10_digits().to_string(),
        Lit::Bool(b) => b.value.to_string(),
        Lit::Char(c) => c.value().to_string(),
        other => other.to_token_stream().to_string(),
    }
}

/// The text of a value expression: literals without separators nor suffixes, negative literals
/// joined (`-17.3`), anything else as its tokens
fn expr_text(expr: &Expr) -> String {
    match expr {
        Expr::Lit(l) => lit_text(&l.lit),
        Expr::Unary(u) if matches!(u.op, syn::UnOp::Neg(_)) => format!("-{}", expr_text(&u.expr)),
        Expr::Paren(p) => expr_text(&p.expr),
        Expr::Group(g) => expr_text(&g.expr),
        other => other.to_token_stream().to_string(),
    }
}

/// The default of a scalar: the literal, unwrapping `const { .. }` blocks and `make_real!(x)`
fn scalar_text(expr: &Expr) -> String {
    let block = match expr {
        Expr::Const(c) => Some(&c.block),
        Expr::Block(b) => Some(&b.block),
        _ => None,
    };
    if let Some(block) = block {
        match block.stmts.last() {
            Some(syn::Stmt::Expr(inner, None)) => return scalar_text(inner),
            Some(syn::Stmt::Macro(m)) => return macro_scalar_text(&m.mac).unwrap_or_else(|| expr_text(expr)),
            _ => {}
        }
    }
    if let Expr::Macro(m) = expr
        && let Some(text) = macro_scalar_text(&m.mac)
    {
        return text;
    }
    expr_text(expr)
}

fn macro_scalar_text(mac: &Macro) -> Option<String> {
    let name = mac.path.segments.last()?.ident.to_string();
    if name != "make_real" {
        return None;
    }
    let args = parse_macro_args(mac.tokens.clone()).ok()?;
    args.positional.first().cloned()
}

fn type_text(ty: &Type) -> String {
    match ty {
        Type::Path(p) => {
            let Some(last) = p.path.segments.last() else { return ty.to_token_stream().to_string() };
            match &last.arguments {
                syn::PathArguments::AngleBracketed(args) => {
                    let inner: Vec<String> = args
                        .args
                        .iter()
                        .map(|a| match a {
                            syn::GenericArgument::Type(t) => type_text(t),
                            other => other.to_token_stream().to_string(),
                        })
                        .collect();
                    format!("{}<{}>", last.ident, inner.join(", "))
                }
                _ => last.ident.to_string(),
            }
        }
        Type::Reference(r) => format!("&{}", type_text(&r.elem)),
        other => other.to_token_stream().to_string().replace(' ', ""),
    }
}

/// The element type of `TVector<T>`
fn vector_element(ty: &Type) -> String {
    if let Type::Path(p) = ty
        && let Some(last) = p.path.segments.last()
        && let syn::PathArguments::AngleBracketed(args) = &last.arguments
        && let Some(syn::GenericArgument::Type(inner)) = args.args.first()
    {
        return type_text(inner);
    }
    type_text(ty)
}

/// The arguments of `make_vector_real!(env = "N", x = 1.0, all = 2.0)` / `make_real!(env = "N", 1.0)`
#[derive(Default)]
struct MacroArgs {
    env: Option<String>,
    keyed: Vec<(String, String)>,
    positional: Vec<String>,
}

fn parse_macro_args(tokens: TokenStream) -> syn::Result<MacroArgs> {
    let parser = |input: ParseStream| {
        let mut args = MacroArgs::default();
        while !input.is_empty() {
            if input.peek(syn::Ident) && input.peek2(syn::Token![=]) && !input.peek2(syn::Token![==]) {
                let key: syn::Ident = input.parse()?;
                input.parse::<syn::Token![=]>()?;
                let value: Expr = input.parse()?;
                if key == "env" {
                    match &value {
                        Expr::Lit(syn::ExprLit { lit: Lit::Str(s), .. }) => args.env = Some(s.value()),
                        _ => return Err(syn::Error::new(key.span(), "`env` takes a string literal")),
                    }
                } else {
                    args.keyed.push((key.to_string(), expr_text(&value)));
                }
            } else {
                let value: Expr = input.parse()?;
                args.positional.push(expr_text(&value));
            }
            if input.is_empty() {
                break;
            }
            input.parse::<syn::Token![,]>()?;
        }
        Ok(args)
    };
    parser.parse2(tokens)
}

struct MacroCall {
    macro_name: String,
    env: String,
    keyed: Vec<(String, String)>,
    positional: Vec<String>,
}

/// Finds the first `make_vector_real!` / `make_vector!` / `make_real!` with an `env = ...`
#[derive(Default)]
struct MacroFinder {
    found: Option<MacroCall>,
}

impl<'ast> Visit<'ast> for MacroFinder {
    fn visit_macro(&mut self, mac: &'ast Macro) {
        if self.found.is_some() {
            return;
        }
        let Some(name) = mac.path.segments.last().map(|s| s.ident.to_string()) else { return };
        if !matches!(name.as_str(), "make_vector_real" | "make_vector" | "make_real") {
            return;
        }
        if let Ok(args) = parse_macro_args(mac.tokens.clone())
            && let Some(env) = args.env
        {
            self.found = Some(MacroCall { macro_name: name, env, keyed: args.keyed, positional: args.positional });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use studio_core::cfg::CfgEnv;

    const BOARD: &str = r#"
use printhor_hwa_common as hwa;

pub struct Contract;
impl HwiContract for Contract {
    /// Machine name
    #[const_env::env_item("MACHINE_TYPE")]
    const MACHINE_TYPE: &'static str = "SKR";

    #[cfg(feature = "with-serial-usb")]
    #[const_env::env_item("SERIAL_USB_PACKET_SIZE")]
    const SERIAL_USB_PACKET_SIZE: usize = 64;

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=600.0, y=600.0)
                    };
                }
                else if #[cfg(feature = "with-motion-delta-kinematics")] {
                    compile_error!("Not yet implemented");
                }
                else {
                    /// The cartesian speeds
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=-20.5)
                    };
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)
                    };
                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", all = 16)
                    };
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 40_000;
                    const NOT_A_PARAM: u32 = 3;
                }
            }
        }
    }

    #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
    const SERIAL_PORT2_BAUD_RATE: u32 = 115200;
}

#[cfg(test)]
mod tests {
    #[const_env::env_item("ONLY_IN_TESTS")]
    const ONLY_IN_TESTS: u32 = 1;
}
"#;

    fn walk() -> Walker {
        let mut walker = Walker::new(Path::new("/checkout"));
        walker.walk_source("printhor-hwi_test", "hwi-boards/test/src/lib.rs", BOARD);
        walker
    }

    fn defs<'a>(walker: &'a Walker, name: &str) -> Vec<&'a Found> {
        walker.found.iter().filter(|f| f.name == name).collect()
    }

    fn set(items: &[&str]) -> BTreeSet<String> {
        items.iter().map(|s| s.to_string()).collect()
    }

    fn active(found: &Found, features: &BTreeSet<String>) -> bool {
        let env = CfgEnv { features, target_arch: "arm".into(), target_os: "none".into() };
        found.definition.cfg.as_ref().map(|c| c.eval(&env)).unwrap_or(true)
    }

    #[test]
    fn scalars_with_docs_types_and_normalized_literals() {
        let w = walk();
        let machine = defs(&w, "MACHINE_TYPE");
        assert_eq!(machine.len(), 1);
        assert_eq!(machine[0].kind, ParamKind::Scalar { ty: "&str".into() });
        assert_eq!(machine[0].definition.default, ParamValue::Scalar("SKR".into()));
        assert_eq!(machine[0].definition.docs, "Machine name");
        assert_eq!(machine[0].definition.cfg, None);
        assert_eq!(machine[0].definition.krate, "printhor-hwi_test");
        assert_eq!(machine[0].definition.file, "hwi-boards/test/src/lib.rs");
        assert_eq!(machine[0].definition.line, 8);

        let step = defs(&w, "STEP_PLANNER_CLOCK_FREQUENCY");
        assert_eq!(step[0].definition.default, ParamValue::Scalar("40000".into()));
        assert_eq!(step[0].kind, ParamKind::Scalar { ty: "u32".into() });

        let usb = defs(&w, "SERIAL_USB_PACKET_SIZE");
        assert_eq!(usb[0].definition.cfg.as_ref().unwrap().to_string(), r#"feature = "with-serial-usb""#);
        assert!(defs(&w, "NOT_A_PARAM").is_empty());
        assert!(defs(&w, "ONLY_IN_TESTS").is_empty(), "cfg(test) items are skipped");
    }

    #[test]
    fn nested_cfg_if_branches_carry_the_negations() {
        let w = walk();
        let speed = defs(&w, "DEFAULT_MAX_SPEED_PS");
        assert_eq!(speed.len(), 2);
        let core_xy = set(&["with-motion", "with-motion-core-xy-kinematics"]);
        let cartesian = set(&["with-motion"]);
        let delta = set(&["with-motion", "with-motion-delta-kinematics"]);
        let active_in = |features: &BTreeSet<String>| speed.iter().filter(|f| active(f, features)).count();
        assert!(active(speed[0], &core_xy) && !active(speed[1], &core_xy));
        assert!(!active(speed[0], &cartesian) && active(speed[1], &cartesian));
        assert_eq!(active_in(&delta), 0);
        assert_eq!(active_in(&set(&[])), 0);
        assert_eq!(
            speed[1].definition.cfg.as_ref().unwrap().to_string(),
            r#"all(feature = "with-motion", not(feature = "with-motion-core-xy-kinematics"), not(feature = "with-motion-delta-kinematics"))"#
        );
    }

    #[test]
    fn vector_and_real_macros() {
        let w = walk();
        let speed = defs(&w, "DEFAULT_MAX_SPEED_PS");
        assert_eq!(speed[1].kind, ParamKind::Vector { ty: "Real".into() });
        let ParamValue::Vector(values) = &speed[1].definition.default else { panic!("a vector") };
        assert_eq!(values.get("x").map(String::as_str), Some("500.0"));
        assert_eq!(values.get("z").map(String::as_str), Some("-20.5"));
        assert_eq!(speed[1].definition.docs, "The cartesian speeds");

        let travel = defs(&w, "DEFAULT_TRAVEL_SPEED_PS");
        assert_eq!(travel[0].kind, ParamKind::Scalar { ty: "Real".into() });
        assert_eq!(travel[0].definition.default, ParamValue::Scalar("300.0".into()));

        let micro = defs(&w, "DEFAULT_MICRO_STEPS_PER_AXIS");
        assert_eq!(micro[0].kind, ParamKind::Vector { ty: "u16".into() });
        let ParamValue::Vector(values) = &micro[0].definition.default else { panic!("a vector") };
        assert_eq!(values.get("all").map(String::as_str), Some("16"));
    }

    #[test]
    fn mismatched_env_item_is_reported() {
        let w = walk();
        assert_eq!(defs(&w, "SERIAL_PORT1_BAUD_RATE").len(), 1, "keyed by the env name");
        assert!(
            w.warnings.iter().any(|m| m.contains("env_item(\"SERIAL_PORT1_BAUD_RATE\") on const SERIAL_PORT2_BAUD_RATE")),
            "{:?}",
            w.warnings
        );
        assert_eq!(w.warnings.len(), 1, "{:?}", w.warnings);
    }

    #[test]
    fn parse_errors_are_warnings() {
        let mut walker = Walker::new(Path::new("/checkout"));
        walker.walk_source("c", "src/lib.rs", "fn broken( {");
        assert_eq!(walker.warnings.len(), 1);
        assert!(walker.warnings[0].starts_with("src/lib.rs:"));
    }
}
