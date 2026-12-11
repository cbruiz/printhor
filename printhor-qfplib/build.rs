//! `cfg(qfplib_asm)`: the target runs the library, written for the ARMv6-M (Thumb-1: Cortex-M0,
//! M0+; the ARMv8-M Baseline of the Cortex-M23 has the same instructions). Arm targets do not tell
//! their architecture version apart with `cfg(target_feature)` on a stable toolchain: the target's
//! name does.
//!
//! With it, the library's source (`asm/qfplib-m0-full.s`, as released) is written to `OUT_DIR` in
//! the syntax of LLVM's assembler, which `global_asm!` uses. GNU as, the library's assembler,
//! accepts three spellings that LLVM's does not. Each one is rewritten into an equivalent that
//! encodes the same instruction (the same machine code, checked against GNU as: see the README):
//! - `ldr rX,=#imm`, the literal pool load, as `ldr rX,=imm`.
//! - `rsbs rX,#0`, the two-operand negation, as `rsbs rX,rX,#0`.
//! - `adr rX,label±offset`: the label and the offset are given a local name of their own
//!   (`.set .Lqfp_adrN,label±offset`), and `adr rX,.Lqfp_adrN` takes it.

use std::fmt::Write;

const SOURCE: &str = "asm/qfplib-m0-full.s";

fn main() {
    println!("cargo::rustc-check-cfg=cfg(qfplib_asm)");
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-changed={SOURCE}");
    let target = std::env::var("TARGET").unwrap_or_default();
    if !(target.starts_with("thumbv6m-") || target.starts_with("thumbv8m.base-")) {
        return;
    }
    println!("cargo::rustc-cfg=qfplib_asm");
    let source = std::fs::read_to_string(SOURCE).expect("the library's source (asm/qfplib-m0-full.s)");
    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").expect("OUT_DIR"));
    std::fs::write(out.join("qfplib-m0-full.s"), llvm_syntax(&source)).expect("the source in OUT_DIR");
}

/// The source in the syntax of LLVM's assembler (see the crate's build script documentation)
fn llvm_syntax(source: &str) -> String {
    let mut out = String::with_capacity(source.len() + 1024);
    let mut aliases = 0;
    for line in source.lines() {
        // `@` starts a comment, also right after an operand (`adr r4,rsqrtapp-4@ first four ...`)
        let (code, comment) = line.split_at(line.find('@').unwrap_or(line.len()));
        let mut words = code.trim().splitn(2, char::is_whitespace);
        let mnemonic = words.next().unwrap_or("");
        let operands: Vec<&str> = words.next().unwrap_or("").split(',').map(str::trim).collect();
        match (mnemonic, operands.as_slice()) {
            ("ldr", [rd, literal]) if literal.starts_with("=#") => {
                let _ = write!(out, " ldr {rd},={}", &literal[2..]);
            }
            ("rsbs", [rd, "#0"]) => {
                let _ = write!(out, " rsbs {rd},{rd},#0");
            }
            ("adr", [rd, label]) if label.contains(['+', '-']) => {
                let _ = write!(out, " .set .Lqfp_adr{aliases},{label}\n adr {rd},.Lqfp_adr{aliases}");
                aliases += 1;
            }
            _ => {
                out.push_str(line);
                out.push('\n');
                continue;
            }
        }
        if !comment.is_empty() {
            out.push(' ');
            out.push_str(comment);
        }
        out.push('\n');
    }
    out
}
