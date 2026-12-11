// Thin glue to the browser APIs that web-sys lacks or keeps behind unstable flags (File System
// Access, the install prompt, the service worker life cycle). Bound from src/glue.rs. Every
// function feature-detects: the PWA falls back to downloads on browsers without these APIs.

// ---- Fetch ----

export async function fetch_text(url) {
  const response = await fetch(url, { cache: "no-cache" });
  if (!response.ok) {
    throw new Error(`${url}: HTTP ${response.status}`);
  }
  return await response.text();
}

// The bytes of a file of another site that allows it (CORS): the prebuilt firmwares
export async function fetch_bytes(url) {
  const response = await fetch(url, { cache: "no-cache" });
  if (!response.ok) {
    throw new Error(`${url}: HTTP ${response.status}`);
  }
  return new Uint8Array(await response.arrayBuffer());
}

// ---- Local helper (studio-helper on 127.0.0.1, see src/helper.rs) ----

const TOKEN_HEADER = "X-Printhor-Studio-Token";
/// The language of the texts the helper answers with (`x-printhor-studio-lang`)
const LANG_HEADER = "X-Printhor-Studio-Lang";
let language = "en";

/// The language of the app: the page (`<html lang>`) and the helper requests
export function set_language(code) {
  language = code;
  document.documentElement.lang = code;
}

/// Some text of the page is selected (a click that ends a selection must not act)
export function has_text_selection() {
  const selection = window.getSelection();
  return !!selection && selection.type === "Range" && selection.toString().trim().length > 0;
}

/// The languages of the browser, in order of preference (`navigator.languages`)
export function browser_languages() {
  return (navigator.languages && navigator.languages.length ? navigator.languages : [navigator.language || "en"]).join(",");
}

/// The operating system of the browser: "windows", "macos" or "linux" (the default)
export function host_os() {
  const platform = ((navigator.userAgentData && navigator.userAgentData.platform) || navigator.platform || navigator.userAgent || "").toLowerCase();
  if (platform.includes("mac") || platform.includes("iphone") || platform.includes("ipad")) return "macos";
  if (platform.includes("win")) return "windows";
  return "linux";
}

/// A request to the helper: {status, body} (text). Rejects only when the helper cannot be reached
/// (not running, or a CORS refusal)
export async function helper_request(url, method, token, body) {
  const init = { method, headers: { [TOKEN_HEADER]: token, [LANG_HEADER]: language }, cache: "no-store" };
  if (body !== undefined && body !== null) {
    init.headers["Content-Type"] = "application/json";
    init.body = body;
  }
  const response = await fetch(url, init);
  return { status: response.status, body: await response.text() };
}

/// Sends bytes to the helper (a firmware to flash): the answer as text
export async function helper_upload(url, token, bytes) {
  const response = await fetch(url, {
    method: "POST",
    headers: { [TOKEN_HEADER]: token, [LANG_HEADER]: language, "Content-Type": "application/octet-stream" },
    body: bytes,
    cache: "no-store",
  });
  return { status: response.status, body: await response.text() };
}

/// The bytes of a helper resource (the ELF of a build)
export async function helper_bytes(url, token) {
  const response = await fetch(url, { headers: { [TOKEN_HEADER]: token, [LANG_HEADER]: language }, cache: "no-store" });
  if (!response.ok) {
    throw new Error(`HTTP ${response.status}: ${await response.text()}`);
  }
  return new Uint8Array(await response.arrayBuffer());
}

/// Follows a stream of server-sent events. EventSource cannot send the token header, so this reads
/// the stream with fetch. Calls on_events with an array of [event, data] per chunk received, then
/// on_end with null (the stream ended) or an error message. Returns a function that stops it
export function helper_stream(url, token, on_events, on_end) {
  const controller = new AbortController();
  (async () => {
    try {
      const response = await fetch(url, {
        headers: { [TOKEN_HEADER]: token, [LANG_HEADER]: language, Accept: "text/event-stream" },
        cache: "no-store",
        signal: controller.signal,
      });
      if (!response.ok) {
        throw new Error(`HTTP ${response.status}: ${await response.text()}`);
      }
      const reader = response.body.pipeThrough(new TextDecoderStream()).getReader();
      let buffer = "";
      for (;;) {
        const { value, done } = await reader.read();
        if (done) {
          break;
        }
        buffer += value.replace(/\r\n?/g, "\n");
        const blocks = buffer.split("\n\n");
        buffer = blocks.pop();
        const events = [];
        for (const block of blocks) {
          let event = "message";
          const data = [];
          for (const line of block.split("\n")) {
            if (line === "" || line.startsWith(":")) {
              continue; // keep-alive comments
            }
            const colon = line.indexOf(":");
            const field = colon < 0 ? line : line.slice(0, colon);
            let text = colon < 0 ? "" : line.slice(colon + 1);
            if (text.startsWith(" ")) {
              text = text.slice(1);
            }
            if (field === "event") {
              event = text;
            } else if (field === "data") {
              data.push(text);
            }
          }
          if (data.length > 0) {
            events.push([event, data.join("\n")]);
          }
        }
        if (events.length > 0) {
          on_events(events);
        }
      }
      on_end(null);
    } catch (error) {
      on_end(controller.signal.aborted ? null : String((error && error.message) || error));
    }
  })();
  return () => controller.abort();
}

/// Keeps a scrolling box at its end while lines are added, unless the user scrolled up in it
export function follow_tail(element) {
  if (element.dataset.followTail) {
    return;
  }
  element.dataset.followTail = "1";
  let stick = true;
  element.addEventListener(
    "scroll",
    () => {
      stick = element.scrollTop + element.clientHeight >= element.scrollHeight - 8;
    },
    { passive: true },
  );
  new MutationObserver(() => {
    if (stick) {
      element.scrollTop = element.scrollHeight;
    }
  }).observe(element, { childList: true, subtree: true, characterData: true });
  element.scrollTop = element.scrollHeight;
}

/// The origin of this page (the helper must allow it)
export function page_origin() {
  return window.location.origin;
}

/// Whether this page is itself served from this computer (the dev server): the browser's local
/// network rules do not apply to it
export function page_is_local() {
  const host = window.location.hostname;
  return host === "127.0.0.1" || host === "localhost" || host === "[::1]" || window.location.protocol === "file:";
}

/// The browser's permission for this page to reach the local network, the helper on 127.0.0.1
/// included (Chrome's Local Network Access): "granted", "denied", "prompt", or "" when the browser
/// has no such permission
export async function local_network_permission() {
  try {
    return (await navigator.permissions.query({ name: "local-network-access" })).state;
  } catch (_) {
    return "";
  }
}

// ---- Serial console (Web Serial) and USB reset (WebUSB), see src/console.rs ----

// One port at a time. Commands go one by one: each waits for its "ok" (printhor answers every
// command with zero or more lines, then "ok"), like a host program does
// An urgent write (the STOP of Verify and adjust) goes out at once, past the queue: every
// command still waiting is dropped (`generation`), and serial_sync realigns the replies afterwards
const serial = { port: null, reader: null, pipe: null, buffer: "", onLine: null, onClose: null, waiting: null, chain: Promise.resolve(), generation: 0, lastLine: 0 };

export function serial_supported() {
  return "serial" in navigator;
}

export function usb_supported() {
  return "usb" in navigator;
}

const hex4 = (n) => (n ?? 0).toString(16).padStart(4, "0");

function describe_port(port) {
  const info = port.getInfo();
  return info.usbVendorId !== undefined ? `USB ${hex4(info.usbVendorId)}:${hex4(info.usbProductId)}` : "serial port";
}

// The port of the last connection (its USB vendor and product), to take it again without asking
const PORT_KEY = "printhor-studio.serial-port";

function port_identity(port) {
  const info = port.getInfo();
  return { vendor: info.usbVendorId ?? null, product: info.usbProductId ?? null };
}

/// Asks the user for a port (only the given USB device when vendor_id > 0), and remembers it.
/// Returns its description
export async function serial_pick(vendor_id, product_id) {
  const filters = vendor_id > 0 ? [{ usbVendorId: vendor_id, usbProductId: product_id }] : [];
  serial.port = await navigator.serial.requestPort(filters.length > 0 ? { filters } : {});
  try {
    localStorage.setItem(PORT_KEY, JSON.stringify(port_identity(serial.port)));
  } catch (_) {}
  return describe_port(serial.port);
}

/// The remembered port, when the browser still lets this page use it and it is plugged in (one
/// alike: with several, the user picks). null otherwise
async function remembered_port() {
  let remembered = null;
  try {
    remembered = JSON.parse(localStorage.getItem(PORT_KEY) || "null");
  } catch (_) {}
  if (!remembered || !navigator.serial?.getPorts) {
    return null;
  }
  let ports = [];
  try {
    ports = await navigator.serial.getPorts();
  } catch (_) {}
  const same = ports.filter((p) => {
    const id = port_identity(p);
    return id.vendor === remembered.vendor && id.product === remembered.product;
  });
  return same.length === 1 ? same[0] : null;
}

/// The description of the remembered port (see remembered_port), or null
export async function serial_remembered() {
  const port = await remembered_port();
  return port ? describe_port(port) : null;
}

/// Chooses the remembered port without asking. Its description, or null (ask then)
export async function serial_reuse() {
  const port = await remembered_port();
  if (!port) {
    return null;
  }
  serial.port = port;
  return describe_port(port);
}

function line_received(line) {
  serial.lastLine = Date.now();
  serial.onLine?.(line);
  const waiting = serial.waiting;
  if (!waiting) {
    return;
  }
  waiting.touch();
  if (/^ok\b/.test(line.trim())) {
    serial.waiting = null;
    // "ok T:25.0 /0.0 ..." (M105) carries the reply on the same line
    if (line.trim() !== "ok") {
      waiting.lines.push(line);
    }
    waiting.resolve(waiting.lines);
  } else {
    waiting.lines.push(line);
  }
}

function serial_finished(error) {
  const waiting = serial.waiting;
  serial.waiting = null;
  serial.reader = null;
  waiting?.reject(new Error("the connection closed"));
  const onClose = serial.onClose;
  serial.onClose = null;
  serial.onLine = null;
  onClose?.(error);
}

/// Opens the chosen port and reads it: on_line gets every line, on_close the end (null, or why)
export async function serial_open(baud, on_line, on_close) {
  const port = serial.port;
  if (!port) {
    throw new Error("no port chosen");
  }
  await port.open({ baudRate: baud, bufferSize: 1 << 16 });
  try {
    // A CDC device may wait for DTR before it talks
    await port.setSignals({ dataTerminalReady: true, requestToSend: true });
  } catch (_) {}
  serial.onLine = on_line;
  serial.onClose = on_close;
  serial.buffer = "";
  const decoder = new TextDecoderStream();
  serial.pipe = port.readable.pipeTo(decoder.writable).catch(() => {});
  serial.reader = decoder.readable.getReader();
  const reader = serial.reader;
  (async () => {
    let error = null;
    try {
      for (;;) {
        const { value, done } = await reader.read();
        if (done) {
          break;
        }
        serial.buffer += value;
        const lines = serial.buffer.split(/\r\n|\r|\n/);
        serial.buffer = lines.pop();
        for (const line of lines) {
          if (line.trim() !== "") {
            line_received(line.trimEnd());
          }
        }
      }
    } catch (e) {
      error = String((e && e.message) || e);
    }
    serial_finished(error);
  })();
}

async function serial_write(text) {
  // Another write may hold the stream for a moment (the urgent one does not wait in the queue)
  let writer = null;
  for (let attempt = 0; !writer; attempt++) {
    try {
      writer = serial.port.writable.getWriter();
    } catch (error) {
      if (attempt > 100) {
        throw error;
      }
      await new Promise((resolve) => setTimeout(resolve, 5));
    }
  }
  try {
    await writer.write(new TextEncoder().encode(text));
  } finally {
    writer.releaseLock();
  }
}

/// Sends a command and resolves with the lines of its reply (without the "ok"). Rejects when no
/// line arrives for timeout_ms, or the port closes. Commands queue up: one at a time
export function serial_command(text, timeout_ms) {
  const generation = serial.generation;
  const run = () =>
    new Promise((resolve, reject) => {
      if (!serial.reader || !serial.port?.writable) {
        reject(new Error("the port is not open"));
        return;
      }
      if (generation !== serial.generation) {
        reject(new Error("stopped"));
        return;
      }
      let timer = null;
      const waiting = {
        lines: [],
        resolve: (lines) => {
          clearTimeout(timer);
          resolve(lines);
        },
        reject: (error) => {
          clearTimeout(timer);
          reject(error);
        },
        // Every line restarts the wait: long commands (homing) report while they run
        touch: () => {
          clearTimeout(timer);
          timer = setTimeout(() => {
            if (serial.waiting === waiting) {
              serial.waiting = null;
            }
            waiting.reject(new Error(`no "ok" for ${Math.round(timeout_ms / 1000)} s`));
          }, timeout_ms);
        },
      };
      serial.waiting = waiting;
      waiting.touch();
      serial_write(text + "\n").catch((error) => {
        if (serial.waiting === waiting) {
          serial.waiting = null;
        }
        waiting.reject(error);
      });
    });
  const result = serial.chain.then(run, run);
  serial.chain = result.catch(() => {});
  return result;
}

/// Writes a line at once, past the queue (an emergency stop): the commands waiting for their "ok"
/// or still queued fail with "stopped". The replies are out of step until serial_sync
export async function serial_urgent(text) {
  if (!serial.port?.writable) {
    throw new Error("the port is not open");
  }
  serial.generation += 1;
  const waiting = serial.waiting;
  serial.waiting = null;
  waiting?.reject(new Error("stopped"));
  serial.chain = Promise.resolve();
  await serial_write(text + "\n");
}

/// Realigns the replies after an urgent write: waits until the board is quiet for quiet_ms (the
/// late replies of the dropped commands come right after the stop; they are shown, not taken as
/// replies), for timeout_ms at most. No echo needed (printhor's M118 echoes to its host channel)
export async function serial_sync(quiet_ms, timeout_ms) {
  const start = Date.now();
  serial.generation += 1;
  serial.waiting = null;
  serial.chain = Promise.resolve();
  while (Date.now() - Math.max(serial.lastLine, start) < quiet_ms) {
    if (Date.now() - start > timeout_ms) {
      throw new Error("the board keeps talking");
    }
    await new Promise((resolve) => setTimeout(resolve, 50));
  }
  serial.waiting = null;
}

export async function serial_close() {
  const port = serial.port;
  if (!port) {
    return;
  }
  try {
    await serial.reader?.cancel();
  } catch (_) {}
  try {
    await serial.pipe;
  } catch (_) {}
  try {
    await port.close();
  } catch (_) {}
}

/// Reboots a running printhor in the RP2040 BOOTSEL mode through its USB reset interface (the
/// Pico SDK one: class 0xff, subclass 0, protocol 1; request 1 = BOOTSEL, wValue 0 keeps the
/// mass storage and PICOBOOT interfaces). Returns the interface number
export async function usb_reboot_bootsel(vendor_id, product_id) {
  let device = (await navigator.usb.getDevices()).find((d) => d.vendorId === vendor_id && d.productId === product_id);
  if (!device) {
    device = await navigator.usb.requestDevice({ filters: [{ vendorId: vendor_id, productId: product_id }] });
  }
  await device.open();
  try {
    if (device.configuration === null) {
      await device.selectConfiguration(1);
    }
    const iface = device.configuration.interfaces.find((i) =>
      i.alternates.some((a) => a.interfaceClass === 0xff && a.interfaceSubclass === 0x00 && a.interfaceProtocol === 0x01),
    );
    if (!iface) {
      throw new Error("this firmware has no USB reset interface");
    }
    await device.claimInterface(iface.interfaceNumber);
    const result = await device.controlTransferOut({
      requestType: "class",
      recipient: "interface",
      request: 0x01,
      value: 0,
      index: iface.interfaceNumber,
    });
    if (result.status !== "ok") {
      throw new Error(`the board answered ${result.status}`);
    }
    return iface.interfaceNumber;
  } finally {
    // The board reboots 50 ms after accepting: closing may fail
    try {
      await device.close();
    } catch (_) {}
  }
}

// ---- Files ----

export function supports_folder_access() {
  return typeof window.showDirectoryPicker === "function";
}

/// Asks for a folder (SD card, USB drive) and writes the file into it. Returns the folder name,
/// whether a file of that name was there, and the other firmware images found at its root
export async function write_to_folder(file_name, bytes) {
  const folder = await window.showDirectoryPicker({ id: "printhor-flash", mode: "readwrite" });
  let replaced = false;
  const others = [];
  try {
    for await (const [name, entry] of folder.entries()) {
      if (entry.kind !== "file") {
        continue;
      }
      if (name.toLowerCase() === file_name.toLowerCase()) {
        replaced = true;
      } else if (/\.(bin|cur|uf2|elf|hex)$/i.test(name)) {
        others.push(name);
      }
    }
  } catch (_) {}
  const handle = await folder.getFileHandle(file_name, { create: true });
  const writable = await handle.createWritable();
  await writable.write(bytes);
  await writable.close();
  return { folder: folder.name, replaced, others };
}

export function download(file_name, bytes, mime) {
  const blob = new Blob([bytes], { type: mime || "application/octet-stream" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = file_name;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

/// Reads the first file of an <input type=file> as bytes
export async function read_input_file(input) {
  const file = input.files && input.files[0];
  if (!file) {
    return null;
  }
  return { name: file.name, bytes: new Uint8Array(await file.arrayBuffer()) };
}

/// Reads every file of an <input type=file multiple> as bytes: [{ name, bytes }]
export async function read_input_files(input) {
  const files = Array.from(input.files || []);
  return await Promise.all(files.map(async (file) => ({ name: file.name, bytes: new Uint8Array(await file.arrayBuffer()) })));
}

export async function copy_text(text) {
  await navigator.clipboard.writeText(text);
}

// ---- PWA ----

let waitingWorker = null;
let installEvent = null;

/// Registers the service worker. `on_update` is called when a new version waits to be activated
export function register_service_worker(on_update) {
  // The app started: a later failed start may try to recover again (see index.html)
  try {
    sessionStorage.removeItem("printhor-studio.recovered");
  } catch (e) {}
  if (!("serviceWorker" in navigator)) {
    return false;
  }
  navigator.serviceWorker
    .register("./sw.js")
    .then((registration) => {
      const track = (worker) => {
        worker.addEventListener("statechange", () => {
          if (worker.state === "installed" && navigator.serviceWorker.controller) {
            waitingWorker = worker;
            on_update();
          }
        });
      };
      if (registration.waiting && navigator.serviceWorker.controller) {
        waitingWorker = registration.waiting;
        on_update();
      }
      registration.addEventListener("updatefound", () => track(registration.installing));
      // Look for a new version now and then (installed apps stay open for long)
      setInterval(() => registration.update().catch(() => {}), 60 * 60 * 1000);
    })
    .catch((error) => console.warn("service worker registration failed", error));
  let reloading = false;
  navigator.serviceWorker.addEventListener("controllerchange", () => {
    if (!reloading) {
      reloading = true;
      window.location.reload();
    }
  });
  return true;
}

/// Activates the waiting version (the page reloads when it takes control)
export function apply_update() {
  if (waitingWorker) {
    waitingWorker.postMessage("SKIP_WAITING");
  }
}

/// `on_available(true)` when the browser offers installing the app, `false` once installed
export function watch_install(on_available) {
  // Kept for the "Install app" button. Not prevented: Chrome warns when the event is prevented and
  // prompt() is not called at once ("Banner not shown"); prompt() works on it later anyway
  window.addEventListener("beforeinstallprompt", (event) => {
    installEvent = event;
    on_available(true);
  });
  window.addEventListener("appinstalled", () => {
    installEvent = null;
    on_available(false);
  });
}

export async function prompt_install() {
  if (!installEvent) {
    return false;
  }
  installEvent.prompt();
  const choice = await installEvent.userChoice;
  installEvent = null;
  return choice.outcome === "accepted";
}

export function is_standalone() {
  return window.matchMedia("(display-mode: standalone)").matches || window.navigator.standalone === true;
}

/// Asks the browser not to evict this origin's storage (the saved workspace)
export async function persist_storage() {
  if (navigator.storage && navigator.storage.persist) {
    return await navigator.storage.persist();
  }
  return false;
}

export function watch_online(on_change) {
  window.addEventListener("online", () => on_change(true));
  window.addEventListener("offline", () => on_change(false));
  return navigator.onLine;
}

// ---- Routing and scrolling (hash routes, see src/route.rs) ----

export function current_hash() {
  return window.location.hash;
}

export function watch_hash(on_change) {
  window.addEventListener("hashchange", () => on_change(window.location.hash));
}

export function set_hash(hash) {
  if (window.location.hash !== hash) {
    window.location.hash = hash;
  }
}

/// Scrolls only the main scroller (scrollIntoView also scrolls the shell around it, which takes the
/// header out of view), honouring the scroll-margin-top of the element (under the sticky heads)
function scroll_within(scroller, el, smooth) {
  if (!scroller || !scroller.contains(el)) {
    el.scrollIntoView({ block: "start", behavior: smooth ? "smooth" : "instant" });
  } else {
    const margin = parseFloat(getComputedStyle(el).scrollMarginTop) || 0;
    const top = scroller.scrollTop + el.getBoundingClientRect().top - scroller.getBoundingClientRect().top - margin;
    scroller.scrollTo({ top: Math.max(0, top), behavior: smooth ? "smooth" : "instant" });
  }
  // The shell never scrolls: undo what an earlier scroll did to it
  for (let e = scroller ? scroller.parentElement : null; e; e = e.parentElement) {
    if (e.scrollTop !== 0) e.scrollTop = 0;
  }
  if (document.scrollingElement && document.scrollingElement.scrollTop !== 0) document.scrollingElement.scrollTop = 0;
}

/// Scrolls the main scroller to the first existing element of `ids` (space separated), or to the
/// top when `ids` is empty. The page may still be rendering (or the catalog loading): it retries
/// for a few seconds. With `focus`, focuses the first control of the element and flashes it.
export function scroll_to(ids, focus, smooth) {
  // A navigation: the element the user touched no longer has to stay in place
  interaction = null;
  const candidates = ids.split(" ").filter((s) => s.length > 0);
  const scroller = document.getElementById("scroller");
  let tries = 0;
  const attempt = () => {
    if (candidates.length === 0) {
      (scroller || window).scrollTo({ top: 0, behavior: "instant" });
      return;
    }
    const el = candidates.map((id) => document.getElementById(id)).find((e) => e);
    if (!el) {
      if (tries++ < 240) {
        requestAnimationFrame(attempt);
      }
      return;
    }
    scroll_within(scroller, el, smooth);
    if (focus) {
      const control = el.matches("input, button, select") ? el : el.querySelector("input, select, button");
      if (control) {
        control.focus({ preventScroll: true });
      }
      el.classList.remove("flash");
      void el.offsetWidth;
      el.classList.add("flash");
      setTimeout(() => el.classList.remove("flash"), 1800);
    }
  };
  requestAnimationFrame(attempt);
}

/// Calls back with the id of the section (`[data-spy]`) at the top of the main scroller as it
/// scrolls (the panel index highlights it)
export function watch_sections(on_change) {
  let current = null;
  let queued = false;
  const update = () => {
    queued = false;
    const scroller = document.getElementById("scroller");
    if (!scroller) {
      return;
    }
    const sections = scroller.querySelectorAll("[data-spy]");
    const top = scroller.getBoundingClientRect().top;
    const offset = parseFloat(getComputedStyle(scroller).getPropertyValue("--page-head-h")) || 56;
    let found = sections.length > 0 ? sections[0].id : "";
    for (const section of sections) {
      if (section.getBoundingClientRect().top - top <= offset + 24) {
        found = section.id;
      }
    }
    // At the very bottom the last section counts, even if short
    if (scroller.scrollTop + scroller.clientHeight >= scroller.scrollHeight - 4 && sections.length > 0) {
      found = sections[sections.length - 1].id;
    }
    if (found !== current) {
      current = found;
      on_change(found);
    }
  };
  document.addEventListener(
    "scroll",
    () => {
      if (!queued) {
        queued = true;
        requestAnimationFrame(update);
      }
    },
    { capture: true, passive: true },
  );
  return () => requestAnimationFrame(update);
}

/// Pointer capture for the drag of the 3D schematic (started once the pointer really moves)
export function capture_pointer(element, pointer_id) {
  try {
    element.setPointerCapture(pointer_id);
  } catch (_) {}
}

export function local_flag(key, fallback) {
  try {
    const value = localStorage.getItem(key);
    return value === null ? fallback : value === "1";
  } catch (_) {
    return fallback;
  }
}

export function set_local_flag(key, value) {
  try {
    localStorage.setItem(key, value ? "1" : "0");
  } catch (_) {}
}

/// A number kept in the browser (NaN when there is none)
export function local_number(key) {
  try {
    const value = localStorage.getItem(key);
    const n = value === null ? NaN : Number(value);
    return Number.isFinite(n) ? n : NaN;
  } catch (_) {
    return NaN;
  }
}

/// Keeps a number in the browser (NaN forgets it)
export function set_local_number(key, value) {
  try {
    if (Number.isFinite(value)) {
      localStorage.setItem(key, String(value));
    } else {
      localStorage.removeItem(key);
    }
  } catch (_) {}
}

/// The pixels of a CSS length variable of the page (`--schematic-h`): the default of a size
export function root_px(name) {
  const value = parseFloat(getComputedStyle(document.documentElement).getPropertyValue(name));
  return Number.isFinite(value) ? value : 0;
}

export function is_narrow() {
  return window.matchMedia("(max-width: 760px)").matches;
}

/// The page runs on a phone (not on a tablet or a computer, whatever the size of the window): the
/// app then uses its phone layout. The User-Agent Client Hints where the browser has them, else the
/// user agent string
export function is_phone() {
  const ua = navigator.userAgent || "";
  if (/iPad|Tablet/i.test(ua)) {
    return false;
  }
  if (navigator.userAgentData && navigator.userAgentData.mobile === true) {
    return true;
  }
  return /Mobi|iPhone|iPod|Android.+Mobile|Windows Phone/i.test(ua);
}

// ---- Swiping between the tabs of the phone layout ----
//
// A horizontal swipe on the app (`.app.phone`: its tab in `data-tab`, the number of tabs in
// `data-tabs`) moves to the next or the previous tab. The panes follow the finger (`--swipe` on the
// app: the fraction of its width moved, negative to the left), then the callback gets +1 (the next
// tab) or -1 (the previous one) when the swipe went a third of the width or ended in a flick, else
// the panes slide back. Vertical moves stay the browser's (the page scrolls), and a swipe that starts
// on something that drags or scrolls sideways by itself is left to it: the 3D drawing (it rotates), a
// slider, the field being edited, a row that scrolls sideways and is not at its end that way.

/// Pixels the finger moves before the direction of the gesture is decided
const SWIPE_SLOP = 10;
/// The fraction of the width that changes the tab
const SWIPE_DISTANCE = 0.3;
/// A flick (px/ms over the last 100 ms) changes the tab from a shorter swipe
const SWIPE_SPEED = 0.35;

/// What, from `target` up to `root`, takes a horizontal drag of `dx` for itself
function swipe_owner(target, root, dx) {
  for (let e = target instanceof Element ? target : null; e && e !== root; e = e.parentElement) {
    if (e.matches("svg.schematic-svg, input[type=range], [data-no-swipe]")) {
      return e;
    }
    if (e === document.activeElement && e.matches("input, textarea, select, [contenteditable]")) {
      return e;
    }
    const overflow = getComputedStyle(e).overflowX;
    if ((overflow === "auto" || overflow === "scroll") && e.scrollWidth > e.clientWidth + 1) {
      // A finger moving to the left scrolls it forward
      const more = dx < 0 ? e.scrollLeft + e.clientWidth < e.scrollWidth - 1 : e.scrollLeft > 0;
      if (more) {
        return e;
      }
    }
  }
  return null;
}

export function watch_swipe(on_swipe) {
  // A sideways swipe the app does not take (one started while the page still glides after a flick:
  // its moves are the browser's, they cannot be cancelled) never goes back in the history (the
  // overscroll navigation of Chrome on Android, Linux and Windows): sideways is the tabs' gesture.
  // Only on a phone: a computer keeps its swipe back
  for (const root of [document.documentElement, document.body]) {
    root?.style.setProperty("overscroll-behavior-x", "none");
  }
  // The gesture: the app, where it started, the last positions (the speed), whether it is a swipe
  // (null: not decided yet)
  let gesture = null;
  const tabs = (root) => [Number(root.dataset.tab) || 0, Math.max(1, Number(root.dataset.tabs) || 2) - 1];
  const release = () => {
    if (gesture && gesture.swiping) {
      gesture.root.classList.remove("swiping");
      gesture.root.style.removeProperty("--swipe");
    }
    gesture = null;
  };
  document.addEventListener(
    "touchstart",
    (event) => {
      release();
      const root = event.target instanceof Element ? event.target.closest(".app.phone") : null;
      if (!root || event.touches.length !== 1 || root.querySelector(".modal-backdrop") || has_text_selection()) {
        return;
      }
      const touch = event.touches[0];
      gesture = { root, target: event.target, x: touch.clientX, y: touch.clientY, dx: 0, samples: [[touch.clientX, event.timeStamp]], swiping: null };
    },
    { passive: true, capture: true },
  );
  document.addEventListener(
    "touchmove",
    (event) => {
      if (!gesture) {
        return;
      }
      if (event.touches.length !== 1) {
        release();
        return;
      }
      const touch = event.touches[0];
      const dx = touch.clientX - gesture.x;
      const dy = touch.clientY - gesture.y;
      if (gesture.swiping === null) {
        if (Math.hypot(dx, dy) < SWIPE_SLOP) {
          return;
        }
        // Once the browser scrolls, its moves cannot be cancelled: the gesture is its own
        gesture.swiping = event.cancelable && Math.abs(dx) > Math.abs(dy) * 1.2 && !swipe_owner(gesture.target, gesture.root, dx);
        if (!gesture.swiping) {
          gesture = null;
          return;
        }
        gesture.root.classList.add("swiping");
      }
      event.preventDefault();
      const [tab, last] = tabs(gesture.root);
      const width = gesture.root.clientWidth || window.innerWidth;
      // Past the first or the last tab: it resists
      const beyond = (tab === 0 && dx > 0) || (tab === last && dx < 0);
      gesture.dx = dx;
      gesture.samples.push([touch.clientX, event.timeStamp]);
      while (gesture.samples.length > 2 && event.timeStamp - gesture.samples[0][1] > 100) {
        gesture.samples.shift();
      }
      gesture.root.style.setProperty("--swipe", String((beyond ? dx / 4 : dx) / width));
    },
    { passive: false, capture: true },
  );
  document.addEventListener(
    "touchend",
    () => {
      if (!gesture || !gesture.swiping) {
        gesture = null;
        return;
      }
      const { root, dx, samples } = gesture;
      const [tab, last] = tabs(root);
      const width = root.clientWidth || window.innerWidth;
      const [x0, t0] = samples[0];
      const [x1, t1] = samples[samples.length - 1];
      const speed = t1 > t0 ? (x1 - x0) / (t1 - t0) : 0;
      const flick = Math.abs(speed) > SWIPE_SPEED && Math.sign(speed) === Math.sign(dx) && Math.abs(dx) > 24;
      const direction = dx < 0 ? 1 : -1;
      const next = tab + direction;
      // The new tab first: the panes slide from where the finger left them
      if ((Math.abs(dx) > width * SWIPE_DISTANCE || flick) && next >= 0 && next <= last) {
        on_swipe(direction);
      }
      release();
    },
    { passive: true, capture: true },
  );
  document.addEventListener("touchcancel", release, { passive: true, capture: true });
}

/// Wheel zoom on the schematic: a non-passive listener (Leptos may attach its handlers passively),
/// so the page does not scroll while zooming
/// Calls back with the size (CSS pixels) of `element` now and whenever it changes
export function watch_size(element, on_size) {
  const report = () => on_size(element.clientWidth, element.clientHeight);
  report();
  if ("ResizeObserver" in window) {
    new ResizeObserver(report).observe(element);
  } else {
    window.addEventListener("resize", report);
  }
}

export function watch_wheel(element, on_wheel) {
  element.addEventListener(
    "wheel",
    (event) => {
      if (!event.target.closest || !event.target.closest("svg.schematic-svg")) {
        return;
      }
      event.preventDefault();
      const scale = event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? 400 : 1;
      on_wheel(event.deltaY * scale, event.ctrlKey);
    },
    { passive: false },
  );
}

// ---- Keeping the touched element in place ----
//
// Toggling a feature or editing a value can add or remove content above it (a warning at the top of
// the page, a note in a panel, the size of a card). Browsers with CSS scroll anchoring compensate for
// part of it, Safari does not at all. This keeps the element the user touched where it was on screen
// while the page updates: it remembers its position on pointerdown/keydown/input/change (before the
// update), and after each DOM change scrolls the page by what it moved. It stops when the user scrolls
// (wheel, touch, scroll keys), follows a link, or after a couple of seconds.

let interaction = null;
// A page update is waiting for its frame (a scroll meanwhile may be the browser's own anchoring)
let queued = false;
// The scrollTop set by the last compensation (its scroll event is not the user's)
let expectedTop = null;

const SCROLL_KEYS = ["PageUp", "PageDown", "Home", "End", "ArrowUp", "ArrowDown"];

function editable(element) {
  return element instanceof Element && element.matches("input[type=text], textarea, select, [contenteditable]");
}

function remember(target) {
  const scroller = document.getElementById("scroller");
  if (!scroller || !(target instanceof Element) || !scroller.contains(target) || target.closest("a")) {
    return;
  }
  // The closest element with an id: rows, cells, cards and sections have one (found again if re-created)
  const element = target.closest("[id]:not(#scroller)");
  if (!element) {
    return;
  }
  interaction = { element, id: element.id, top: element.getBoundingClientRect().top, until: performance.now() + 2500 };
}

function keepInPlace() {
  if (!interaction) {
    return;
  }
  if (performance.now() > interaction.until) {
    interaction = null;
    return;
  }
  let element = interaction.element;
  if (!element.isConnected) {
    element = document.getElementById(interaction.id);
    if (!element) {
      return;
    }
    interaction.element = element;
  }
  const scroller = document.getElementById("scroller");
  const moved = element.getBoundingClientRect().top - interaction.top;
  if (scroller && Math.abs(moved) >= 1) {
    scroller.scrollTop += moved;
    expectedTop = scroller.scrollTop;
  }
  interaction.top = element.getBoundingClientRect().top;
}

export function keep_interactions_in_place() {
  document.addEventListener("pointerdown", (event) => remember(event.target), true);
  document.addEventListener("input", (event) => remember(event.target), true);
  document.addEventListener("change", (event) => remember(event.target), true);
  document.addEventListener(
    "keydown",
    (event) => {
      if (SCROLL_KEYS.includes(event.key) && !editable(event.target)) {
        interaction = null;
      } else if (event.key === "Enter" || event.key === " ") {
        remember(event.target);
      }
    },
    true,
  );
  for (const type of ["wheel", "touchmove"]) {
    document.addEventListener(type, () => (interaction = null), { capture: true, passive: true });
  }
  // Any other scroll (the scrollbar, a script, a link) ends it too, but not the compensation itself
  // nor the browser's own anchoring while an update is pending
  document.addEventListener(
    "scroll",
    (event) => {
      if (!interaction || event.target.id !== "scroller") {
        return;
      }
      const top = event.target.scrollTop;
      if (expectedTop !== null && Math.abs(top - expectedTop) < 1) {
        expectedTop = null;
        return;
      }
      if (!queued) {
        interaction = null;
      }
    },
    { capture: true, passive: true },
  );
  const observer = new MutationObserver((records) => {
    const scroller = document.getElementById("scroller");
    // Only the page counts: the header (the schematic redraws on hover) moves nothing below it
    if (!interaction || queued || !scroller || !records.some((r) => scroller.contains(r.target))) {
      return;
    }
    queued = true;
    requestAnimationFrame(() => {
      queued = false;
      keepInPlace();
    });
  });
  observer.observe(document.body, { childList: true, subtree: true, characterData: true, attributes: true, attributeFilter: ["class", "style"] });
}
