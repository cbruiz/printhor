//! Step 7: load the built firmware, check it against the board, and write it where the board's
//! flashing method takes it (SD card, USB drive) with the steps to follow. Then the board console
//! (see `crate::console`): identify the firmware, apply and check the runtime settings. An RP2040
//! board can also be flashed over USB by the local helper's picotool.

use leptos::prelude::*;
use leptos::task::spawn_local;
use std::sync::Arc;
use studio_core::catalog::FlashMethod;
use studio_core::flash::{BrowserAction, method_label, plan, write_notes};
use studio_core::helper::ProbeStep;
use studio_core::image::{FileKind, Firmware, detect};
use studio_core::validate::{Severity, check_image_size, flash_bank_issue};
use wasm_bindgen::JsCast;

use crate::app::{LoadedFile, use_studio};
use crate::console::{ConsolePanel, reboot_to_bootsel};
use crate::glue;
use crate::helper::{run_picotool, run_probe_rs};
use crate::pages::{IndexEntry, Issues, PageHead, RouteLink, SectionIndex, SyncStatus};
use crate::route::{Route, Step};

#[component]
pub fn FlashPage() -> impl IntoView {
    let studio = use_studio();
    let load = move |ev: leptos::ev::Event| {
        let Some(input) = ev.target().and_then(|t| t.dyn_into::<web_sys::HtmlInputElement>().ok()) else { return };
        spawn_local(async move {
            match glue::read_file(&input).await {
                Ok(Some((name, bytes))) => studio.firmware.set(Some(LoadedFile { name, bytes: Arc::new(bytes), fingerprint: None })),
                Ok(None) => {}
                Err(error) => studio.notify(t!("Could not read the file: {error}", error = error)),
            }
        });
    };
    let board = move || {
        let catalog = studio.catalog.get()?;
        let id = studio.spec.with(|s| s.as_ref().map(|s| s.board.clone()))?;
        catalog.board(&id).cloned()
    };
    let analysis = move || {
        let board = board()?;
        let file = studio.firmware.get()?;
        let firmware = match detect(&file.bytes) {
            FileKind::Elf => Firmware::from_elf(&file.bytes),
            // A BIN image (a prebuilt firmware): at the application base of the board, its static
            // RAM and the end of its code as its build description tells them
            FileKind::Bin => {
                let told = studio.prebuilt.with(|p| p.as_ref().filter(|p| p.file_name == file.name).map(|p| (p.static_ram, p.code)));
                let (static_ram, code) = told.unwrap_or_default();
                Firmware::from_bin(&file.bytes, &board.memory, static_ram).map(|fw| fw.with_code_size(&board.memory, code))
            }
            FileKind::Uf2 => {
                return Some(view! {
                    <p class="muted">
                        {t!("This is a UF2 image: load the ELF produced by the build (or the BIN image of a prebuilt \
                         firmware) instead, so the app can check it against the board and produce the right image for each \
                         method.")}
                    </p>
                }
                .into_any());
            }
        };
        Some(match firmware {
            Ok(fw) => {
                let report = fw.size_report(&board.memory);
                let size = check_image_size(&board, report.flash_bytes as usize);
                let ok = size.severity != Severity::Error;
                // STM32G0B1: code past the first flash bank, where the prefetch fails across banks
                let bank = flash_bank_issue(&board, u64::from(report.flash_bytes), report.code_bytes.map(u64::from))
                    .map(|issue| view! { <Issues issues=vec![issue] /> });
                let methods = board
                    .flash
                    .iter()
                    .enumerate()
                    .map(|(n, method)| view! { <MethodCard index=n method=method.clone() firmware=fw.clone() /> })
                    .collect_view();
                view! {
                    <section class="panel" id="section-firmware" data-spy>
                        <header class="panel-head"><h2>{file.name.clone()}</h2></header>
                        <div class="panel-body">
                        <dl class="facts">
                            <dt>{t!("Flash")}</dt>
                            <dd>{t!("{used} of {capacity} bytes", used = report.flash_bytes, capacity = report.flash_capacity)}</dd>
                            <dt>{t!("Static RAM")}</dt>
                            <dd>
                                {if fw.static_ram_known() {
                                    t!("{used} of {capacity} bytes", used = report.ram_bytes, capacity = report.ram_capacity)
                                } else {
                                    t!("unknown (a BIN image without its build description) of {capacity} bytes", capacity = report.ram_capacity)
                                }}
                            </dd>
                            <dt>{t!("Entry point")}</dt>
                            <dd><code>{format!("{:#010x}", fw.entry)}</code></dd>
                        </dl>
                        <p class=if ok { "ok small" } else { "field-error small" }>{size.message}</p>
                        {bank}
                        </div>
                    </section>
                    {methods}
                }
                .into_any()
            }
            Err(error) => view! { <p class="field-error">{t!("Not a firmware for this board: {error}", error = error)}</p> }.into_any(),
        })
    };
    let entries = Signal::derive(move || {
        let mut entries = vec![IndexEntry::new("load", t!("Firmware"), None)];
        if studio.firmware.with(|f| f.is_some()) {
            entries.push(IndexEntry::new("method-0", t!("Flash it"), None));
        }
        entries.push(IndexEntry::new("console", t!("Board console"), None));
        entries
    });
    view! {
        <PageHead title=Step::Flash.label() />
        <div class="with-index">
        <SectionIndex step=Step::Flash entries=entries />
        <div class="sections">
        <section class="panel" id="section-load" data-spy>
            <header class="panel-head"><h2>{t!("Firmware")}</h2></header>
            <div class="panel-body">
            <SyncStatus step=Step::Flash />
            {move || match studio.firmware.get() {
                Some(f) => view! {
                    <p class="small firmware-loaded">{t!("Firmware:")} " " <code>{f.name}</code></p>
                }
                .into_any(),
                // Normally the firmware is the one the helper built in the previous step
                None => view! {
                    <div class="no-firmware" id="no-firmware">
                        <p>
                            {t!(
                                "There is no firmware to flash yet. Build it first in the previous step, \
                                 6 \u{b7} Review & build: the local helper builds it in its sandbox and it arrives here by itself."
                            )}
                        </p>
                        <RouteLink route=Route::section(Step::Review, "build") class="btn btn-primary">
                            {t!("Go to Review & build \u{2192}")}
                        </RouteLink>
                    </div>
                }
                .into_any(),
            }}
            // A firmware built by hand: the advanced view only
            <Show when=move || studio.advanced.get()>
                <div class="load-by-hand" id="load-by-hand">
                    <p class="muted small">
                        {t!(
                            "Advanced: load a firmware ELF built by hand (target/<triple>/<profile>/printhor), or the BIN \
                             image of a published build. It stays in this browser; nothing is uploaded."
                        )}
                    </p>
                    <label class="btn">
                        {t!("Load firmware\u{2026}")}
                        <input type="file" name="firmware-file" class="hidden" on:change=load />
                    </label>
                </div>
            </Show>
            {move || board().map(|b| view! { <p class="muted small">{format!("Board: {} \u{b7} {}", b.label, b.mcu)}</p> })}
            </div>
        </section>
        {analysis}
        <ConsolePanel />
        </div>
        </div>
    }
}

#[component]
fn MethodCard(index: usize, method: FlashMethod, firmware: Firmware) -> impl IntoView {
    let studio = use_studio();
    let label = method_label(&method);
    let uf2 = matches!(&method, FlashMethod::MassStorage { format: studio_core::catalog::ImageFormat::Uf2 { .. }, .. });
    // After a write: where, and what was on the card
    let written = RwSignal::new(None::<(String, Vec<String>)>);
    let method_for_notes = method.clone();
    let method_for_picker = method.clone();
    let content = move || {
        let catalog = studio.catalog.get()?;
        let id = studio.spec.with(|s| s.as_ref().map(|s| s.board.clone()))?;
        let board = catalog.board(&id)?.clone();
        let sd_image = studio.spec.with(|s| s.as_ref().and_then(|s| s.sd_image.clone()));
        Some(match plan(&board, &method, &firmware, sd_image.as_deref()) {
            Ok(plan) => {
                let steps = plan.steps.iter().map(|s| view! { <li>{s.clone()}</li> }).collect_view();
                let bytes = Arc::new(plan.bytes);
                let file_name = plan.file_name.clone();
                let write_label = t!("Write {file}\u{2026}", file = plan.file_name);
                let download_label = t!("Download {file} ({bytes} bytes)", file = plan.file_name, bytes = bytes.len());
                let action = match plan.action {
                    BrowserAction::WriteToFolder => {
                        let (bytes2, file_name2) = (bytes.clone(), file_name.clone());
                        let method = method_for_notes.clone();
                        let write = move |_| {
                            let (bytes, file_name, method) = (bytes.clone(), file_name.clone(), method.clone());
                            spawn_local(async move {
                                match glue::write_file_to_folder(&file_name, &bytes).await {
                                    Ok(Some(done)) => {
                                        let notes = write_notes(&method, &file_name, done.replaced, &done.others);
                                        studio.notify(t!("Wrote {file} to {folder}", file = file_name, folder = done.folder));
                                        // A UF2 image on the BOOTSEL drive: the board writes it and starts it
                                        // at once (an SD card waits for the next start: "Mark done")
                                        if uf2 {
                                            studio.record_flash();
                                        }
                                        written.set(Some((t!("Wrote {file} to {folder}.", file = file_name, folder = done.folder), notes)));
                                    }
                                    Ok(None) => {}
                                    Err(error) => studio.notify(t!("Could not write {file}: {error}", file = file_name, error = error)),
                                }
                            });
                        };
                        view! {
                            <div class="row-actions">
                                {glue::supports_folder_access()
                                    .then(|| {
                                        view! {
                                            <button class="btn btn-primary" on:click=write>
                                                {write_label}
                                            </button>
                                        }
                                    })}
                                <button class="btn" on:click=move |_| glue::download(&file_name2, &bytes2, "application/octet-stream")>
                                    {download_label}
                                </button>
                            </div>
                        }
                        .into_any()
                    }
                    BrowserAction::Esptool => view! { <p class="muted small">{t!("Flashing over Web Serial comes with phase 6.")}</p> }.into_any(),
                    // An image to take to another tool (probe-rs with a BIN image)
                    BrowserAction::None if !bytes.is_empty() => {
                        let (bytes, file_name) = (bytes.clone(), file_name.clone());
                        view! {
                            <div class="row-actions">
                                <button class="btn" on:click=move |_| glue::download(&file_name, &bytes, "application/octet-stream")>
                                    {download_label}
                                </button>
                            </div>
                        }
                        .into_any()
                    }
                    BrowserAction::None => view! { <span></span> }.into_any(),
                };
                // A running printhor with the USB reset interface reboots into the UF2 boot loader
                let reboot = board.usb.filter(|u| uf2 && u.reset_interface && glue::usb_supported()).map(|usb| {
                    view! {
                        <div class="row-actions">
                            <button
                                class="btn"
                                id="usb-bootsel"
                                on:click=move |_| reboot_to_bootsel(studio, usb)
                            >
                                {t!("Reboot into BOOTSEL")}
                            </button>
                        </div>
                    }
                });
                let result = move || {
                    written.get().map(|(done, notes)| {
                        view! {
                            <p class="ok small write-result">{done}</p>
                            {(!notes.is_empty()).then(|| view! {
                                <ul class="small note write-notes">
                                    {notes.into_iter().map(|n| view! { <li>{n}</li> }).collect_view()}
                                </ul>
                            })}
                        }
                    })
                };
                // The helper's picotool does it all: reboot into BOOTSEL, write, verify, start
                let board_id = board.id.clone();
                let picotool = move || {
                    let helper = studio.helper;
                    let health = helper.health().filter(|h| uf2 && h.can_run_picotool())?;
                    let (load_board, reboot_board) = (board_id.clone(), board_id.clone());
                    let busy = move || helper.picotool_busy.get();
                    let reset = board.usb.is_some_and(|u| u.reset_interface);
                    let log = move || {
                        helper.picotool_run.get().map(|run| {
                            let lines = run.log.iter().map(|l| view! { <div>{l.clone()}</div> }).collect_view();
                            view! {
                                <p class=if run.ok { "ok small picotool-result" } else { "field-error small picotool-result" }>
                                    {run.message.clone()}
                                </p>
                                {(!run.log.is_empty()).then(|| view! {
                                    <details class="picotool-log" open=!run.ok>
                                        <summary class="small muted">{t!("picotool output")}</summary>
                                        <div class="log small">{lines}</div>
                                    </details>
                                })}
                            }
                        })
                    };
                    Some(view! {
                        <div class="picotool-flash" id="picotool-flash">
                            <p class="small">
                                <strong>{t!("Or let the local helper do it over USB (picotool)")}</strong>
                                {if reset {
                                    t!(": it reboots a running printhor into BOOTSEL, writes and verifies the firmware and \
                                     starts it. No button to press, no drive to pick.")
                                } else {
                                    t!(": it writes and verifies the firmware into a board in BOOTSEL mode and starts it.")
                                }}
                            </p>
                            {health.picotool.is_none().then(|| view! {
                                <p class="small muted">{t!("The helper downloads picotool into its sandbox the first time.")}</p>
                            })}
                            <div class="row-actions">
                                <button
                                    class="btn btn-primary"
                                    id="picotool-load"
                                    disabled=move || busy().is_some()
                                    title=move || busy().is_some().then(|| t!("Wait: the helper is flashing or rebooting the board."))
                                    on:click=move |_| {
                                        if let Some(file) = studio.firmware.get_untracked() {
                                            run_picotool(studio, load_board.clone(), Some(file.bytes.clone()));
                                        }
                                    }
                                >
                                    {move || if busy() == Some("load") { t!("Flashing\u{2026}") } else { t!("Flash over USB with the helper") }}
                                </button>
                                {(reset && !glue::usb_supported()).then(|| view! {
                                    <button
                                        class="btn"
                                        id="picotool-reboot"
                                        disabled=move || busy().is_some()
                                        title=move || busy().is_some().then(|| t!("Wait: the helper is flashing or rebooting the board."))
                                        on:click=move |_| run_picotool(studio, reboot_board.clone(), None)
                                    >
                                        {move || if busy() == Some("reboot") { t!("Rebooting\u{2026}") } else { t!("Reboot into BOOTSEL (helper)") }}
                                    </button>
                                })}
                            </div>
                            {log}
                        </div>
                    })
                };
                // A board with a debug probe: the helper's probe-rs writes, verifies and starts it
                let probe_board = board.id.clone();
                let is_probe = matches!(&method_for_notes, FlashMethod::Probe { .. });
                let probe_rs = move || {
                    let helper = studio.helper;
                    let health = helper.health().filter(|_| is_probe)?;
                    let board = probe_board.clone();
                    let busy = move || helper.probe_busy.get();
                    // While it flashes: the steps (done, the current one with its share done) and the time
                    let progress = move || {
                        let progress = helper.probe_progress.get().filter(|_| busy())?;
                        let current = progress.step?;
                        let mut steps = vec![ProbeStep::Connecting, ProbeStep::Erasing, ProbeStep::Programming, ProbeStep::Verifying, ProbeStep::Restarting];
                        if current == ProbeStep::Reading {
                            steps.insert(1, ProbeStep::Reading);
                        }
                        let items = steps
                            .into_iter()
                            .map(|step| {
                                let (class, mark) = match step.cmp(&current) {
                                    std::cmp::Ordering::Less => ("done", "\u{2714} "),
                                    std::cmp::Ordering::Equal => ("current", "\u{25b6} "),
                                    std::cmp::Ordering::Greater => ("pending", ""),
                                };
                                let percent = (step == current).then_some(progress.percent).flatten().map(|p| format!(" {p} %"));
                                view! { <li class=class>{mark}{probe_step_label(step)}{percent}</li> }
                            })
                            .collect_view();
                        let seconds = progress.elapsed_ms / 1000;
                        Some(view! {
                            <div class="probe-progress" id="probe-rs-progress">
                                <ol class="probe-steps small">{items}</ol>
                                {match progress.percent {
                                    Some(p) => view! { <progress max="100" value=p.to_string()></progress> }.into_any(),
                                    None => view! { <progress></progress> }.into_any(),
                                }}
                                <p class="small muted">{t!("{step} \u{b7} {seconds} s", step = probe_step_label(current), seconds = seconds)}</p>
                            </div>
                        })
                    };
                    let log = move || {
                        helper.probe_run.get().map(|run| {
                            let lines = run.log.iter().map(|l| view! { <div>{l.clone()}</div> }).collect_view();
                            view! {
                                <p class=if run.ok { "ok small picotool-result" } else { "field-error small picotool-result" }>
                                    {run.message.clone()}
                                </p>
                                {(!run.log.is_empty()).then(|| view! {
                                    <details class="picotool-log" open=!run.ok>
                                        <summary class="small muted">{t!("probe-rs output")}</summary>
                                        <div class="log small">{lines}</div>
                                    </details>
                                })}
                            }
                        })
                    };
                    Some(view! {
                        <div class="picotool-flash" id="probe-rs-flash">
                            <p class="small">
                                <strong>{t!("Or let the local helper do it (probe-rs)")}</strong>
                                {t!(": with the debug probe plugged into the computer and wired to the SWD header of the board, it \
                                 writes and verifies the firmware and restarts the board.")}
                            </p>
                            {match &health.probe_rs {
                                Some(version) => view! { <p class="small muted">{t!("The helper runs {version}.", version = version.clone())}</p> }.into_any(),
                                None => view! {
                                    <p class="small warn-text">
                                        {t!("The helper has no probe-rs: install it with cargo install probe-rs-tools --locked (it finds it in PATH or in ~/.cargo/bin).")}
                                    </p>
                                }.into_any(),
                            }}
                            <div class="row-actions">
                                <button
                                    class="btn btn-primary"
                                    id="probe-rs-download"
                                    disabled=busy
                                    title=move || busy().then(|| t!("Wait: the helper is flashing the board."))
                                    on:click=move |_| {
                                        if let Some(file) = studio.firmware.get_untracked() {
                                            run_probe_rs(studio, board.clone(), file.bytes.clone());
                                        }
                                    }
                                >
                                    {move || if busy() { t!("Flashing\u{2026}") } else { t!("Flash with the debug probe (helper)") }}
                                </button>
                            </div>
                            {progress}
                            {log}
                        </div>
                    })
                };
                view! {
                    <ol class="steps">{steps}</ol>
                    {reboot}
                    {action}
                    {result}
                    {picotool}
                    {probe_rs}
                }
                .into_any()
            }
            Err(error) => view! { <p class="field-error small">{error.to_string()}</p> }.into_any(),
        })
    };
    let picker = matches!(&method_for_picker, FlashMethod::SdCard { variants, .. } if !variants.is_empty())
        .then(|| view! { <SdImagePicker /> });
    view! {
        <section class="panel method" id=format!("section-method-{index}") data-spy>
            <header class="panel-head"><h2>{label}</h2></header>
            <div class="panel-body">{picker}{content}</div>
        </section>
    }
}

/// The SD card image name, when the bootloader of the board looks for one or another by the board
/// variant (the MKS Robin Nano: `Robin_nano35.bin` or `Robin_nano43.bin`, by the display). Kept in
/// the configuration
#[component]
pub fn SdImagePicker() -> impl IntoView {
    let studio = use_studio();
    let variants = move || {
        let catalog = studio.catalog.get()?;
        let id = studio.spec.with(|s| s.as_ref().map(|s| s.board.clone()))?;
        catalog.board(&id)?.flash.iter().find_map(|m| match m {
            FlashMethod::SdCard { variants, .. } if !variants.is_empty() => Some(variants.clone()),
            _ => None,
        })
    };
    let current = move || studio.with_resolved(|r| r.sd_image().map(|i| i.file_name)).flatten();
    move || {
        variants().map(|variants| {
            view! {
                <div class="sd-image-picker">
                    <span class="small" aria-hidden="true">{t!("Image on the SD card, by the display of the board:")}</span>
                    <div class="segmented" role="group" aria-label=t!("Image on the SD card, by the display of the board:")>
                        {variants
                            .into_iter()
                            .map(|v| {
                                let (name, chosen) = (v.file_name.clone(), v.file_name.clone());
                                let active = move || current().as_deref() == Some(name.as_str());
                                let pressed = active.clone();
                                view! {
                                    <button
                                        class:active=active
                                        aria-pressed=move || pressed().to_string()
                                        on:click=move |_| {
                                            let chosen = chosen.clone();
                                            studio.update_spec(|s| s.sd_image = Some(chosen));
                                        }
                                    >
                                        {studio_core::i18n::tr(&v.label)}
                                        " \u{b7} "
                                        <code>{v.file_name}</code>
                                    </button>
                                }
                            })
                            .collect_view()}
                    </div>
                </div>
            }
        })
    }
}

/// What a step of the flashing through a debug probe does
fn probe_step_label(step: ProbeStep) -> String {
    match step {
        ProbeStep::Connecting => t!("Connecting to the probe and the chip"),
        ProbeStep::Reading => t!("Reading the flash to keep"),
        ProbeStep::Erasing => t!("Erasing"),
        ProbeStep::Programming => t!("Programming"),
        ProbeStep::Verifying => t!("Verifying"),
        ProbeStep::Restarting => t!("Restarting the board"),
    }
}
