//! Printhor Studio: the Progressive Web App.
//!
//! Client-side rendered with Leptos and bundled by Trunk (`trunk serve` / `trunk build --release`).
//! The service worker (`sw.js`) keeps it working offline; the model and the logic live in
//! `studio-core`.

// `t!` and `n!`: the texts in the language of the app (studio_core::i18n)
#[macro_use]
extern crate studio_core;

mod app;
mod console;
mod glue;
mod footprint_ui;
mod helper;
mod icons;
mod importer;
mod pages;
mod prebuilt;
mod route;
mod schematic;
mod storage;
mod version;

fn main() {
    console_error_panic_hook::set_once();
    leptos::mount::mount_to_body(app::App);
}
