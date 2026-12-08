extern crate proc_macro;
use proc_macro::TokenStream;
use quote::quote;
use syn::parse::{Parse, ParseStream};
use syn::{Expr, LitStr, Token, TypePath, parse_macro_input};

//#region "The make_static_ref macro"

struct StaticInstanceParserInput {
    instance_name: LitStr,
    _comma1: Token![,],
    var_type: TypePath,
    _comma2: Token![,],
    owned_instance: Expr,
}

impl Parse for StaticInstanceParserInput {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let instance_name = input.parse()?;
        let _comma1 = input.parse()?;
        let var_type = input.parse()?;
        let _comma2 = input.parse()?;
        let owned_instance = input.parse()?;
        let _ = input.parse::<Token![,]>();
        Ok(StaticInstanceParserInput {
            instance_name,
            _comma1,
            var_type,
            _comma2,
            owned_instance,
        })
    }
}

/// Declares a static variable in .bss and returns a mutable reference to it.
///
/// This macro uses a wrapped implementation over the `static-cell` crate.
///
/// Syntax: [make_static_ref!] ( `instance_name`, `var_type`, `owned_instance` )
///
/// # Params
///
/// * `instance_name` - A `&str` literal for tracking purposes
/// * `var_type` - The type of the variable. Type must have the Size trait.
/// * `owned_instance` - The instance of the previous `var_type` to initialize the static.
///
/// # Usage
/// ```rust
/// use printhor_hwa_common_macros::make_static_ref;
/// // Or the convenient export of `printhor_hwa_common`
///
/// struct MyObject;
/// impl MyObject {
///     pub const fn new() -> Self { Self {} }
/// }
///
/// let instance: &'static mut MyObject = make_static_ref!(
///     "DummyStaticObject",
///     MyObject,
///     MyObject::new()
/// );
/// ```
#[proc_macro]
pub fn make_static_ref(input: TokenStream) -> TokenStream {
    let StaticInstanceParserInput {
        instance_name,
        var_type,
        owned_instance,
        ..
    } = parse_macro_input!(input as StaticInstanceParserInput);

    TokenStream::from(quote! {
        {
            #[cfg_attr(not(target_arch = "aarch64"), unsafe(link_section = ".bss"))]
            #[link_name = #instance_name]
            static CELL_INSTANCE: printhor_hwa_utils::StaticCell<#var_type> = printhor_hwa_utils::StaticCell::new();
            match printhor_hwa_utils::stack_allocation_increment(core::mem::size_of::<printhor_hwa_utils::StaticCell<#var_type>>()) {
                Ok(_num_bytes) => {
                    printhor_hwa_utils::debug!("Statically allocated {} bytes for {}", _num_bytes, #instance_name);
                    CELL_INSTANCE.init(#owned_instance)
                }
                Err(_num_bytes) => {
                    printhor_hwa_utils::error!("Unable to allocated {} bytes for {} (actual: {})",
                        _num_bytes, #instance_name,
                        printhor_hwa_utils::stack_allocation_get(),
                    );
                    panic!("Unable to allocated {} bytes for {} (actual: {})",
                        _num_bytes, #instance_name,
                        printhor_hwa_utils::stack_allocation_get(),
                    )
                }
            }

        }
    })
}

//#endregion

//#region "The make_static_sync_controller macro"

struct StaticSyncControllerParserInput {
    instance_name: LitStr,
    _comma1: Token![,],
    mutex_strategy_type: TypePath,
    _comma2: Token![,],
    owned_instance: Expr,
}

impl Parse for StaticSyncControllerParserInput {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let instance_name = input.parse()?;
        let _comma1 = input.parse()?;
        let mutex_strategy_type = input.parse()?;
        let _comma2 = input.parse()?;
        let owned_instance = input.parse()?;
        let _ = input.parse::<Token![,]>();
        Ok(crate::StaticSyncControllerParserInput {
            instance_name,
            _comma1,
            mutex_strategy_type,
            _comma2,
            owned_instance,
        })
    }
}

/// Declares an instance of printhor_hwa_common::StaticSyncController, which holds
/// a static reference of given resource wrapped into a `MutexStrategy` implementation.
/// The resource is allocated in .bss section.
///
/// This macro uses a wrapped implementation over the `static-cell` crate.
///
/// Syntax: [crate::make_static_sync_controller!] ( `instance_name`, `strategy_type`, `owned_instance` )
///
/// # Params
///
/// * `instance_name` - A `&str` literal for tracking purposes
/// * `strategy_type` - A concrete type implementing printhor_hwa_common::SyncMutexStrategy trait.
/// * `owned_instance` - The instance of the resource content.
///
/// # Usage
/// ```rust
/// use printhor_hwa_common as hwa;
/// use hwa::make_static_sync_controller;
///
/// // Or the convenient export of `printhor_hwa_common`
///
/// struct MyObject;
/// impl MyObject {
///     pub const fn new() -> Self { Self {} }
/// }
///
/// let controller = hwa::make_static_sync_controller!(
///     "DummyController",
///     hwa::SyncStandardStrategy<hwa::SyncCsMutexType, MyObject>,
///     MyObject::new()
/// );
/// ```
#[proc_macro]
pub fn make_static_sync_controller(input: TokenStream) -> TokenStream {
    let crate::StaticSyncControllerParserInput {
        instance_name,
        mutex_strategy_type,
        owned_instance,
        ..
    } = parse_macro_input!(input as StaticSyncControllerParserInput);

    let expanded = quote! {
        {
            type M = <#mutex_strategy_type as printhor_hwa_utils::SyncMutexStrategy>::SyncMutexType;
            type D = <#mutex_strategy_type as printhor_hwa_utils::SyncMutexStrategy>::Resource;

            #[cfg_attr(not(target_arch = "aarch64"), unsafe(link_section = ".bss"))]
            #[link_name = #instance_name]
            static CELL_INSTANCE: printhor_hwa_utils::StaticCell<printhor_hwa_utils::SyncMutex<M, D>> = printhor_hwa_utils::StaticCell::new();

            match printhor_hwa_utils::stack_allocation_increment(core::mem::size_of::<printhor_hwa_utils::StaticCell<printhor_hwa_utils::SyncMutex<M, D>>>()) {
                Ok(_num_bytes) => {
                    printhor_hwa_utils::debug!("Statically allocated {} bytes for {}", _num_bytes, #instance_name);
                    let controller: printhor_hwa_utils::StaticSyncController<#mutex_strategy_type> = printhor_hwa_utils::StaticSyncController::new(
                        <#mutex_strategy_type> :: new(
                            CELL_INSTANCE.init(
                                printhor_hwa_utils::SyncMutex::new(core::cell::RefCell::new(#owned_instance))
                            )
                        )
                    );
                    controller
                }
                Err(_num_bytes) => {
                    printhor_hwa_utils::error!("Unable to allocated {} bytes for {} (actual: {})",
                        _num_bytes, #instance_name,
                        printhor_hwa_utils::stack_allocation_get(),
                    );
                    panic!("Unable to allocated {} bytes for {} (actual: {})",
                        _num_bytes, #instance_name,
                        printhor_hwa_utils::stack_allocation_get(),
                    )
                }
            }
        }
    };
    TokenStream::from(expanded)
}

//#endregion

//#region "The make_static_async_controller macro"

struct StaticAsyncControllerParserInput {
    instance_name: LitStr,
    _comma1: Token![,],
    mutex_strategy_type: TypePath,
    _comma2: Token![,],
    owned_instance: Expr,
}

impl Parse for StaticAsyncControllerParserInput {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let instance_name = input.parse()?;
        let _comma1 = input.parse()?;
        let mutex_strategy_type = input.parse()?;
        let _comma2 = input.parse()?;
        let owned_instance = input.parse()?;
        let _ = input.parse::<Token![,]>();
        Ok(StaticAsyncControllerParserInput {
            instance_name,
            _comma1,
            mutex_strategy_type,
            _comma2,
            owned_instance,
        })
    }
}

/// Declares an instance of printhor_hwa_common::StaticAsyncController, which holds
/// a static reference of given resource wrapped into a printhor_hwa_common::AsyncMutexStrategy implementation.
/// The resource is allocated in .bss section.
///
/// This macro uses a wrapped implementation over the `static-cell` crate.
///
/// Syntax: [make_static_async_controller!] ( `instance_name`, `strategy_type`, `owned_instance` )
///
/// # Params
///
/// * `instance_name` - A `&str` literal for tracking purposes
/// * `strategy_type` - A concrete type implementing printhor_hwa_utils::AsyncMutexStrategy trait.
/// * `owned_instance` - The instance of the resource content.
///
/// # Usage
/// ```rust
/// use printhor_hwa_common as hwa;
/// use hwa::make_static_async_controller;
///
/// // Or the convenient export of `printhor_hwa_common`
///
/// struct MyObject;
/// impl MyObject {
///     pub const fn new() -> Self { Self {} }
/// }
///
/// let controller = make_static_async_controller!(
///     "DummyController",
///     hwa::AsyncHoldableStrategy<hwa::AsyncNoopMutexType, MyObject>,
///     MyObject::new()
/// );
/// ```
#[proc_macro]
pub fn make_static_async_controller(input: TokenStream) -> TokenStream {
    let StaticAsyncControllerParserInput {
        instance_name,
        mutex_strategy_type,
        owned_instance,
        ..
    } = parse_macro_input!(input as StaticAsyncControllerParserInput);

    let expanded = quote! {
        {
            type M = <#mutex_strategy_type as printhor_hwa_utils::AsyncMutexStrategy>::AsyncMutexType;
            type D = <#mutex_strategy_type as printhor_hwa_utils::AsyncMutexStrategy>::Resource;

            #[cfg_attr(not(target_arch = "aarch64"), unsafe(link_section = ".bss"))]
            #[link_name = #instance_name]
            static CELL_INSTANCE: printhor_hwa_utils::StaticCell<printhor_hwa_utils::AsyncMutex<M, D>> = printhor_hwa_utils::StaticCell::new();

            match printhor_hwa_utils::stack_allocation_increment(core::mem::size_of::<printhor_hwa_utils::StaticCell<printhor_hwa_utils::AsyncMutex<M, D>>>()) {
                Ok(_num_bytes) => {
                    printhor_hwa_utils::debug!("Statically allocated {} bytes for {}", _num_bytes, #instance_name);
                    let controller: printhor_hwa_utils::StaticAsyncController<#mutex_strategy_type> = printhor_hwa_utils::StaticAsyncController::new(
                        <#mutex_strategy_type> :: new(
                            CELL_INSTANCE.init(
                                printhor_hwa_utils::AsyncMutex::new(#owned_instance)
                            )
                        )
                    );
                    controller
                }
                Err(_num_bytes) => {
                    printhor_hwa_utils::error!("Unable to allocated {} bytes for {} (actual: {})",
                        _num_bytes, #instance_name,
                        printhor_hwa_utils::stack_allocation_get(),
                    );
                    panic!("Unable to allocated {} bytes for {} (actual: {})",
                        _num_bytes, #instance_name,
                        printhor_hwa_utils::stack_allocation_get(),
                    )
                }
            }
        }
    };
    TokenStream::from(expanded)
}

//#endregion

//#region "The log sink macro"

/// A sink utility to discard logs if no log feature is enabled.
#[proc_macro]
pub fn no_log(_input: TokenStream) -> TokenStream {
    TokenStream::from(quote! {
        {
        }
    })
}

//#endregion

//#region "The TVector macro(s)"

/// The axes of a `TVector`, in the order of `TVector::from_coords`
const VALID_AXES: [&str; 13] = [
    "e", "x", "y", "z", "a", "b", "c", "i", "j", "k", "u", "v", "w",
];

struct KeyValue {
    key: syn::Ident,
    _eq_token: Token![=],
    value: Expr,
}

/// Parses a `key = value` pair
impl Parse for KeyValue {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        Ok(KeyValue {
            key: input.parse()?,
            _eq_token: input.parse()?,
            value: input.parse()?,
        })
    }
}

struct KeyValueList(Vec<KeyValue>);

impl Parse for KeyValueList {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let mut key_values = Vec::new();
        while !input.is_empty() {
            key_values.push(input.parse()?);
            if input.peek(Token![,]) {
                let _ = input.parse::<Token![,]>();
            }
        }
        Ok(KeyValueList(key_values))
    }
}

/// The numeric kind of the coordinates of a constant
#[derive(Clone, Copy, Debug, PartialEq)]
enum NumberKind {
    /// A `Real` (`make_real!`): a float literal
    Real,
    /// An integer literal (`make_vector!`: u16 micro-steps, currents...)
    Integer,
}

/// The variable overriding the `axis` coordinate of the vector constant overridden by `prefix`:
/// `<PREFIX>_<AXIS>` (e.g. `DEFAULT_MAX_SPEED_PS_X`)
fn axis_env_var(prefix: &str, axis: &str) -> String {
    format!("{}_{}", prefix, axis.to_uppercase())
}

/// Validates the value of a build-time override and normalizes it to the text of a Rust literal.
///
/// Only plain decimal numbers are accepted (no exponent, no suffix): `[+-]digits[.digits]`, with
/// `_` separators (dropped). A [NumberKind::Real] without a decimal point gets `.0` (so `600` is
/// `600.0`); otherwise the digits are kept exactly as written: no round trip through a binary float,
/// which matters for the 128-bit fixed point backend (`dec!`).
fn normalize_override(var: &str, raw: &str, kind: NumberKind) -> Result<String, String> {
    let invalid = || {
        format!(
            "invalid value `{}` for the build-time override {}: expected {}",
            raw,
            var,
            match kind {
                NumberKind::Real => "a decimal number (e.g. 600, -17.3)",
                NumberKind::Integer => "an integer number (e.g. 16)",
            }
        )
    };
    let text: String = raw.trim().chars().filter(|c| *c != '_').collect();
    let (negative, unsigned) = match text.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, text.strip_prefix('+').unwrap_or(&text)),
    };
    let (int_part, frac_part) = match unsigned.split_once('.') {
        Some((i, f)) => (i, Some(f)),
        None => (unsigned, None),
    };
    let all_digits = |s: &str| s.chars().all(|c| c.is_ascii_digit());
    if !all_digits(int_part) || !frac_part.is_none_or(all_digits) {
        return Err(invalid());
    }
    if int_part.is_empty() && frac_part.is_none_or(|f| f.is_empty()) {
        return Err(invalid());
    }
    let sign = if negative { "-" } else { "" };
    match kind {
        NumberKind::Integer => {
            if frac_part.is_some() || int_part.is_empty() {
                return Err(invalid());
            }
            Ok(format!("{}{}", sign, int_part))
        }
        NumberKind::Real => {
            let int_part = if int_part.is_empty() { "0" } else { int_part };
            let frac_part = match frac_part {
                Some(f) if !f.is_empty() => f,
                _ => "0",
            };
            Ok(format!("{}{}.{}", sign, int_part, frac_part))
        }
    }
}

/// The normalized override of `var` (see [normalize_override]), if `read_env` gives one
fn read_override(
    var: &str,
    kind: NumberKind,
    read_env: &dyn Fn(&str) -> Option<String>,
) -> Result<Option<String>, String> {
    match read_env(var) {
        Some(raw) => normalize_override(var, &raw, kind).map(Some),
        None => Ok(None),
    }
}

/// The build-time environment of the crate being compiled (the variables set by cargo, `[env]`
/// of `.cargo/config.toml` included)
fn process_env(var: &str) -> Option<String> {
    std::env::var(var).ok()
}

/// Splits the optional leading `env = "NAME"` argument from the `axis = value` pairs
fn split_env_arg(pairs: Vec<KeyValue>) -> syn::Result<(Option<LitStr>, Vec<KeyValue>)> {
    let mut env = None;
    let mut rest = Vec::with_capacity(pairs.len());
    for (idx, pair) in pairs.into_iter().enumerate() {
        if pair.key == "env" {
            if idx != 0 {
                return Err(syn::Error::new(
                    pair.key.span(),
                    "`env = \"NAME\"` must be the first argument",
                ));
            }
            match pair.value {
                Expr::Lit(syn::ExprLit {
                    lit: syn::Lit::Str(name),
                    ..
                }) => env = Some(name),
                other => {
                    return Err(syn::Error::new_spanned(
                        other,
                        "`env` expects the name of the variable as a string literal",
                    ));
                }
            }
        } else {
            rest.push(pair);
        }
    }
    Ok((env, rest))
}

/// `let _ = option_env!("VAR");` for each variable: rustc records them as environment dependencies
/// of the crate (dep-info), so cargo rebuilds it when one of them changes (as `const_env` does)
fn env_tracking(vars: &[String]) -> proc_macro2::TokenStream {
    quote! {
        #( let _ = option_env!(#vars); )*
    }
}

/// The shared expansion of [make_vector] and [make_vector_real].
///
/// The arguments are `axis = value` pairs, optionally preceded by `env = "NAME"` and with an
/// `all = value` key (the value of every axis not listed). With `env = "NAME"`, the variable
/// `NAME_<AXIS>` overrides (or adds) the value of that axis at build time
fn expand_vector(
    input: TokenStream,
    kind: NumberKind,
    vector_type: proc_macro2::TokenStream,
) -> TokenStream {
    let KeyValueList(pairs) = match syn::parse::<KeyValueList>(input) {
        Ok(parsed) => parsed,
        Err(err) => return err.to_compile_error().into(),
    };
    let (env, pairs) = match split_env_arg(pairs) {
        Ok(split) => split,
        Err(err) => return err.to_compile_error().into(),
    };

    let mut all_value: Option<Expr> = None;
    let mut values: std::collections::HashMap<String, Expr> = std::collections::HashMap::new();
    for pair in pairs {
        let axis_name = pair.key.to_string();
        if axis_name == "all" {
            all_value = Some(pair.value);
            continue;
        }
        if !VALID_AXES.contains(&axis_name.as_str()) {
            return syn::Error::new(
                pair.key.span(),
                format!(
                    "Unexpected key `{}`, expected `env`, `all` or one of: {}",
                    axis_name,
                    VALID_AXES.join(", ")
                ),
            )
            .to_compile_error()
            .into();
        }
        values.insert(axis_name, pair.value);
    }

    let mut tracked_vars = Vec::new();
    let mut coords = Vec::with_capacity(VALID_AXES.len());
    for axis in VALID_AXES {
        let mut value = values.remove(axis).or_else(|| all_value.clone());
        if let Some(prefix) = &env {
            let var = axis_env_var(&prefix.value(), axis);
            match read_override(&var, kind, &process_env) {
                Ok(Some(text)) => match syn::parse_str::<Expr>(&text) {
                    Ok(expr) => value = Some(expr),
                    Err(err) => {
                        return syn::Error::new(prefix.span(), format!("{}: {}", var, err))
                            .to_compile_error()
                            .into();
                    }
                },
                Ok(None) => {}
                Err(msg) => {
                    return syn::Error::new(prefix.span(), msg)
                        .to_compile_error()
                        .into();
                }
            }
            tracked_vars.push(var);
        }
        coords.push(match (value, kind) {
            (None, _) => quote! { None },
            (Some(v), NumberKind::Real) => quote! { Some(hwa::make_real!( #v)) },
            (Some(v), NumberKind::Integer) => quote! { Some(#v) },
        });
    }

    let [e, x, y, z, a, b, c, i, j, k, u, v, w] =
        <[proc_macro2::TokenStream; 13]>::try_from(coords)
            .unwrap_or_else(|_| unreachable!("one coordinate per axis"));

    let vector = quote! {
        #vector_type::from_coords(
            #[cfg(feature="with-e-axis")] #e,
            //
            #[cfg(feature="with-x-axis")] #x,
            #[cfg(feature="with-y-axis")] #y,
            #[cfg(feature="with-z-axis")] #z,
            //
            #[cfg(feature="with-a-axis")] #a,
            #[cfg(feature="with-b-axis")] #b,
            #[cfg(feature="with-c-axis")] #c,
            //
            #[cfg(feature="with-i-axis")] #i,
            #[cfg(feature="with-j-axis")] #j,
            #[cfg(feature="with-k-axis")] #k,
            //
            #[cfg(feature="with-u-axis")] #u,
            #[cfg(feature="with-v-axis")] #v,
            #[cfg(feature="with-w-axis")] #w,
        )
    };

    if env.is_some() {
        let tracking = env_tracking(&tracked_vars);
        quote! {
            {
                #tracking
                #vector
            }
        }
        .into()
    } else {
        vector.into()
    }
}

/// Syntactic sugar for creating const vectors (integer coordinates, e.g. `TVector<u16>`):
/// `make_vector!(x=8, y=8, z=8, e=8)`.
///
/// - `all = value` sets every axis not listed: `make_vector!(all=10)`.
/// - A leading `env = "NAME"` makes each axis overridable at build time by the environment
///   variable `NAME_<AXIS>` (`NAME_X`, `NAME_E`...), also an axis not listed (the override adds
///   it). The value is an integer literal. Cargo rebuilds the crate when one of the variables
///   changes. See hwi-boards/README.md, "Build-time overrides"
#[proc_macro]
pub fn make_vector(input: TokenStream) -> TokenStream {
    expand_vector(
        input,
        NumberKind::Integer,
        quote! { printhor_hwa_common::math::TVector },
    )
}

/// Syntactic sugar for creating const real vectors: `make_vector_real!(x=600.0, y=600.0)`.
///
/// - `all = value` sets every axis not listed: `make_vector_real!(all=1.0)`.
/// - A leading `env = "NAME"` makes each axis overridable at build time by the environment
///   variable `NAME_<AXIS>` (`NAME_X`, `NAME_E`...), also an axis not listed (the override adds
///   it). The value is a decimal number (`600`, `-17.3`). Cargo rebuilds the crate when one of the
///   variables changes. See hwi-boards/README.md, "Build-time overrides"
#[proc_macro]
pub fn make_vector_real(input: TokenStream) -> TokenStream {
    expand_vector(input, NumberKind::Real, quote! { hwa::math::TVector })
}

/// The arguments of [make_real]: `[env = "NAME",] <float literal>`
struct RealArgs {
    env: Option<LitStr>,
    number: syn::LitFloat,
}

impl Parse for RealArgs {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let mut env = None;
        if input.peek(syn::Ident) && input.peek2(Token![=]) {
            let key: syn::Ident = input.parse()?;
            if key != "env" {
                return Err(syn::Error::new(
                    key.span(),
                    "expected `env = \"NAME\",` or a float literal",
                ));
            }
            input.parse::<Token![=]>()?;
            env = Some(input.parse::<LitStr>()?);
            input.parse::<Token![,]>()?;
        }
        let number = input.parse()?;
        let _ = input.parse::<Option<Token![,]>>()?;
        Ok(RealArgs { env, number })
    }
}

/// The bits of a decimal literal (`[-]digits[.digits][e[±]digits]`) as a Q31.32 fixed point value
/// (the `fixed-point-i64-impl` backend): value·2^32, rounded to the nearest (ties away from zero).
/// An error out of its range (±2^31)
#[cfg_attr(not(any(feature = "fixed-point-i64-impl", test)), allow(dead_code))]
fn q32_bits(literal: &str) -> Result<i64, String> {
    let malformed = || format!("malformed real literal `{literal}`");
    let (negative, text) = match literal.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, literal),
    };
    let (mantissa, exponent) = match text.find(['e', 'E']) {
        Some(at) => (&text[..at], text[at + 1..].parse::<i32>().map_err(|_| malformed())?),
        None => (text, 0),
    };
    let (int_digits, frac_digits) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    if int_digits.is_empty() && frac_digits.is_empty() {
        return Err(malformed());
    }
    // digits·10^exp10. Beyond 27 significant digits (2^96 > 10^28.9: digits·2^32 fits a u128) the
    // others are rounded off: far below the resolution
    let mut digits: u128 = 0;
    let mut exp10 = exponent;
    let mut significant = 0;
    let mut rest_rounds_up = false;
    let mut dropped = false;
    for (k, c) in int_digits.chars().chain(frac_digits.chars()).enumerate() {
        let d = c.to_digit(10).ok_or_else(malformed)? as u128;
        let is_frac = k >= int_digits.len();
        if significant < 27 {
            digits = digits * 10 + d;
            if digits != 0 {
                significant += 1;
            }
            if is_frac {
                exp10 -= 1;
            }
        } else {
            if !dropped {
                rest_rounds_up = d >= 5;
                dropped = true;
            }
            if !is_frac {
                exp10 += 1;
            }
        }
    }
    if rest_rounds_up {
        digits += 1;
    }
    let out_of_range = || format!("real literal `{literal}` out of the Q31.32 range (±2^31)");
    let magnitude: u128 = if exp10 >= 0 {
        let scale = 10u128.checked_pow(exp10 as u32).ok_or_else(out_of_range)?;
        digits
            .checked_mul(scale)
            .and_then(|v| v.checked_mul(1 << 32))
            .ok_or_else(out_of_range)?
    } else if -exp10 > 38 {
        // Below 10^27 / 10^39: zero
        0
    } else {
        let scale = 10u128.pow((-exp10) as u32);
        ((digits << 32) + scale / 2) / scale
    };
    let limit = match negative {
        true => 1u128 << 63,
        false => (1u128 << 63) - 1,
    };
    if magnitude > limit {
        return Err(out_of_range());
    }
    Ok(match negative {
        true => (magnitude as i128).wrapping_neg() as i64,
        false => magnitude as i64,
    })
}

fn real_from_literal(number: &syn::LitFloat) -> proc_macro2::TokenStream {
    cfg_if::cfg_if! {
        if #[cfg(feature="fixed-point-128-impl")] {
            quote! {
                hwa::math::Real::from_fixed(rust_decimal_macros::dec!(#number))
            }
        }
        else if #[cfg(feature="float-point-f64-impl")] {
            quote! {
                hwa::math::Real::from_f64(#number)
            }
        }
        else if #[cfg(feature="fixed-point-i64-impl")] {
            // The bits of the Q31.32 value, computed here: exact (rounded to the nearest unit) and
            // const, without parsing at run time
            match q32_bits(number.base10_digits()) {
                Ok(bits) => {
                    let bits = proc_macro2::Literal::i64_suffixed(bits);
                    quote! {
                        hwa::math::Real::from_bits(#bits)
                    }
                }
                Err(message) => syn::Error::new(number.span(), message).to_compile_error(),
            }
        }
        else {
            // assuming #[cfg(feature="float-point-f32-impl")]
            quote! {
                hwa::math::Real::from_f32(#number)
            }
        }
    }
}

fn do_make_real(input: TokenStream) -> TokenStream {
    let RealArgs { env, number } = match syn::parse::<RealArgs>(input) {
        Ok(args) => args,
        Err(err) => return err.to_compile_error().into(),
    };
    match env {
        None => real_from_literal(&number).into(),
        Some(name) => {
            let var = name.value();
            let number = match read_override(&var, NumberKind::Real, &process_env) {
                Ok(Some(text)) => match syn::parse_str::<syn::LitFloat>(&text) {
                    Ok(lit) => lit,
                    Err(err) => {
                        return syn::Error::new(name.span(), format!("{}: {}", var, err))
                            .to_compile_error()
                            .into();
                    }
                },
                Ok(None) => number,
                Err(msg) => return syn::Error::new(name.span(), msg).to_compile_error().into(),
            };
            let tracking = env_tracking(&[var]);
            let real = real_from_literal(&number);
            quote! {
                {
                    #tracking
                    #real
                }
            }
            .into()
        }
    }
}

#[proc_macro]
/// Syntactic sugar for creating const optional real literals
pub fn make_optional_real(input: TokenStream) -> TokenStream {
    let expanded = if input.is_empty() {
        quote! {None}
    } else {
        let number: syn::LitFloat = syn::parse(input).unwrap();
        quote! {Some( hwa::make_real!(#number))}
    };

    expanded.into()
}

#[proc_macro]
/// Syntactic sugar for creating const real literals: `make_real!(300.0)`.
///
/// A leading `env = "NAME"` makes it overridable at build time by the environment variable `NAME`
/// (a decimal number): `make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)`. Cargo rebuilds the
/// crate when the variable changes. See hwi-boards/README.md, "Build-time overrides"
pub fn make_real(input: TokenStream) -> TokenStream {
    do_make_real(input)
}

//#endregion

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn q32_literals_are_rounded_to_the_nearest_unit() {
        assert_eq!(q32_bits("0.0"), Ok(0));
        assert_eq!(q32_bits("-0.0"), Ok(0));
        assert_eq!(q32_bits("1.0"), Ok(1 << 32));
        assert_eq!(q32_bits("-2.5"), Ok(-(5 << 31)));
        // 0.1·2^32 = 429496729.6
        assert_eq!(q32_bits("0.1"), Ok(429_496_730));
        assert_eq!(q32_bits("-0.1"), Ok(-429_496_730));
        assert_eq!(q32_bits("3.14159265358979323846264338327950288"), Ok(13_493_037_705));
        assert_eq!(q32_bits("1e-3"), Ok(4_294_967));
        assert_eq!(q32_bits("2.5E2"), Ok(250 << 32));
        assert_eq!(q32_bits("1e-40"), Ok(0));
        assert_eq!(q32_bits("1000000.0"), Ok(1_000_000 << 32));
        assert_eq!(q32_bits("-2147483648.0"), Ok(i64::MIN));
        assert!(q32_bits("2147483648.0").is_err());
        assert!(q32_bits("1e10").is_err());
        assert!(q32_bits("1.x").is_err());
    }

    #[test]
    fn axis_variable_names() {
        assert_eq!(
            axis_env_var("DEFAULT_MAX_SPEED_PS", "x"),
            "DEFAULT_MAX_SPEED_PS_X"
        );
        assert_eq!(
            axis_env_var("TRINAMIC_RUN_CURRENT_MA", "e"),
            "TRINAMIC_RUN_CURRENT_MA_E"
        );
    }

    #[test]
    fn real_overrides_are_normalized_to_float_literals() {
        let real = |raw| normalize_override("V", raw, NumberKind::Real);
        assert_eq!(real("600").unwrap(), "600.0");
        assert_eq!(real("600.").unwrap(), "600.0");
        assert_eq!(real(" -17.3 ").unwrap(), "-17.3");
        assert_eq!(real("+4.8").unwrap(), "4.8");
        assert_eq!(real(".5").unwrap(), "0.5");
        assert_eq!(real("-0").unwrap(), "-0.0");
        assert_eq!(real("100_000").unwrap(), "100000.0");
        // The digits are kept as written (no binary float round trip): exact with `dec!`
        assert_eq!(
            real("5.8125000000000000001").unwrap(),
            "5.8125000000000000001"
        );
    }

    #[test]
    fn integer_overrides_are_kept_as_written() {
        let int = |raw| normalize_override("V", raw, NumberKind::Integer);
        assert_eq!(int("16").unwrap(), "16");
        assert_eq!(int(" 800 ").unwrap(), "800");
        assert_eq!(int("-3").unwrap(), "-3");
        assert!(int("16.0").is_err());
        assert!(int("").is_err());
    }

    #[test]
    fn invalid_overrides_name_the_variable_and_the_value() {
        for raw in [
            "", "-", ".", "abc", "1e3", "12f32", "1.2.3", "0x10", "--1", "1 2",
        ] {
            let err =
                normalize_override("DEFAULT_MAX_SPEED_PS_X", raw, NumberKind::Real).expect_err(raw);
            assert!(err.contains("DEFAULT_MAX_SPEED_PS_X"), "{}", err);
            assert!(err.contains(&format!("`{}`", raw)), "{}", err);
        }
    }

    #[test]
    fn overrides_are_read_from_the_given_environment() {
        let env = |var: &str| match var {
            "SPEED_X" => Some("250".to_string()),
            "SPEED_Y" => Some("fast".to_string()),
            _ => None,
        };
        assert_eq!(
            read_override("SPEED_X", NumberKind::Real, &env).unwrap(),
            Some("250.0".to_string())
        );
        assert_eq!(
            read_override("SPEED_Z", NumberKind::Real, &env).unwrap(),
            None
        );
        assert!(read_override("SPEED_Y", NumberKind::Real, &env).is_err());
    }

    #[test]
    fn normalized_overrides_parse_as_rust_literals() {
        for raw in ["600", "-17.3", "0.11", ".5"] {
            let text = normalize_override("V", raw, NumberKind::Real).unwrap();
            assert!(syn::parse_str::<syn::LitFloat>(&text).is_ok(), "{}", text);
            assert!(syn::parse_str::<Expr>(&text).is_ok(), "{}", text);
        }
        let text = normalize_override("V", "16", NumberKind::Integer).unwrap();
        assert!(syn::parse_str::<syn::LitInt>(&text).is_ok());
    }
}
