// Drives headless Chrome over the DevTools Protocol to exercise Printhor Studio end to end:
// - the wizard in order (SKR Mini E3 V3 → FDM → Core-XY → an extra feature → parameters → review →
//   flash with a real ELF), with the steps locked until their earlier decision is made;
// - the hash routes (deep links, links to where we already are, the back button);
// - the 3D schematic (it follows the overrides, its parts link to their inputs);
// - the fixed header and the sticky page/panel heads while scrolling;
// - the dark theme, the service worker, the manifest and installability, an offline reload and the
//   phone width, and the phone layout (a phone user agent: the page and the 3D schematic on two tabs,
//   swiped between);
// - with HELPER_URL and HELPER_TOKEN, the local helper: a wrong token, connecting, a real build with
//   its live log, the ELF on the Flash step, a stale build and a cancelled one, and reconnecting
//   after a reload. The helper must allow this page (`--allow-origin <origin of url>`);
// - with PRINTHOR_SIM (the native simulator built with `native,cartessian-fdm`), the board console
//   against a real printhor: a fake navigator.serial in the page is bridged to the simulator's
//   socket (/tmp/printhor.sock) through a DevTools binding. Identify (M115), apply and save the
//   settings (M500) and check them (M503), the free console, a setting changed on the board, the
//   calibration tests (the test profile against the board's firmware, a validation print cancelled
//   at its first retraction, a max flow above the M200 L the board takes). A fake navigator.usb records the BOOTSEL reset request of an RP2040
//   board.
// Prints what it finds (`FAIL` lines for broken expectations) and saves screenshots.
//
// Usage (Node >= 22, Chrome installed; CHROME overrides its path, CHROME_ARGS adds flags), on a release build (`trunk build
// --release`: the service worker cannot precache the wasm of a debug build):
//   (cd ../dist && python3 -m http.server 8090 --bind 127.0.0.1) &
//   node pwa-check.mjs http://127.0.0.1:8090/ /tmp/shots [path/to/printhor.elf]
// With the helper (in printhor-studio/; the first build of a board takes a minute or two):
//   cargo run --release -p studio-helper -- --port 7879 --allow-origin http://127.0.0.1:8090 &
//   HELPER_URL=http://127.0.0.1:7879 HELPER_TOKEN=$(cat ~/.printhor-studio/helper-token) node pwa-check.mjs ...
// PICOTOOL_FLASH=1 (with the helper) also builds skr_pico_v1_fdm and flashes the SKR Pico plugged in
// over USB with the helper's picotool (it replaces the firmware on the board).
// With the simulator (from the printhor/ directory of the checkout):
//   cargo build --bin printhor --no-default-features --features native,cartessian-fdm,motion-metrics,mcu-bench \
//     --target-dir ../target/studio/native-sim (the metrics and the micro-benchmarks: the MCU bench)
//   PRINTHOR_SIM=../target/studio/native-sim/debug/printhor node .../pwa-check.mjs ...
import { spawn } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, writeFileSync } from "node:fs";
import { createConnection } from "node:net";
import { tmpdir } from "node:os";
import { join } from "node:path";

const [url, outDir, elfPath] = process.argv.slice(2);
if (!url || !outDir) {
  console.log("usage: node pwa-check.mjs <url> <screenshot dir> [printhor.elf]");
  process.exit(2);
}
mkdirSync(outDir, { recursive: true });
// The beta (served in a beta/ directory) keeps its browser data under keys of its own (`beta.`)
const CURRENT_KEY = `${/\/beta\/$/.test(new URL(url).pathname) ? "beta." : ""}printhor-studio.current`;
const helperUrl = process.env.HELPER_URL;
const helperToken = process.env.HELPER_TOKEN;
const withHelper = !!(helperUrl && helperToken);
const simPath = process.env.PRINTHOR_SIM;
const SIM_SOCKET = "/tmp/printhor.sock";

// A fake Web Serial port bridged to the simulator (see `bridge`), and a fake WebUSB device with
// the Pico SDK reset interface that records what it is sent
const FAKE_DEVICES = `(() => {
  let controller = null;
  window.__serialPush = (text) => { try { controller?.enqueue(new TextEncoder().encode(text)); } catch (_) {} };
  const port = {
    readable: null, writable: null,
    getInfo: () => ({ usbVendorId: 0xc0de, usbProductId: 0xcafe }),
    async open(options) {
      window.__serialBridge(JSON.stringify({ op: "open", baud: options.baudRate }));
      this.readable = new ReadableStream({ start: (c) => { controller = c; }, cancel: () => { controller = null; } });
      this.writable = new WritableStream({ write: (chunk) => window.__serialBridge(JSON.stringify({ op: "write", text: new TextDecoder().decode(chunk) })) });
    },
    async setSignals() {},
    async close() { window.__serialBridge(JSON.stringify({ op: "close" })); this.readable = null; this.writable = null; },
  };
  const serial = { requested: [], async requestPort(options) { serial.requested.push(options || {}); return port; }, async getPorts() { return [port]; }, addEventListener() {}, removeEventListener() {} };
  Object.defineProperty(navigator, "serial", { value: serial, configurable: true });
  const usbLog = [];
  window.__usbLog = usbLog;
  const device = {
    vendorId: 0xc0de, productId: 0xcafe,
    configuration: { interfaces: [
      { interfaceNumber: 0, alternates: [{ interfaceClass: 2, interfaceSubclass: 2, interfaceProtocol: 0 }] },
      { interfaceNumber: 1, alternates: [{ interfaceClass: 10, interfaceSubclass: 0, interfaceProtocol: 0 }] },
      { interfaceNumber: 2, alternates: [{ interfaceClass: 0xff, interfaceSubclass: 0, interfaceProtocol: 1 }] },
    ] },
    async open() { usbLog.push("open"); }, async selectConfiguration() {},
    async claimInterface(n) { usbLog.push("claim " + n); },
    async controlTransferOut(setup) { usbLog.push(setup); return { status: "ok", bytesWritten: 0 }; },
    async close() { usbLog.push("close"); },
  };
  Object.defineProperty(navigator, "usb", { value: { async getDevices() { return []; }, async requestDevice(o) { usbLog.push({ filters: o.filters }); return device; } }, configurable: true });
})();`;
// A fake folder picker (an SD card with an unflashed firmware.bin, the last FIRMWARE.CUR and a stray
// image): records what is written
const FAKE_FOLDER = `(() => {
  const files = ["firmware.bin", "FIRMWARE.CUR", "Robin_nano_v3.bin", "config.txt"];
  window.__written = {};
  window.showDirectoryPicker = async () => ({
    name: "SDCARD",
    async *entries() { for (const name of files) yield [name, { kind: "file", name }]; },
    async getFileHandle(name) {
      return { async createWritable() { let size = 0; return { async write(b) { size += b.byteLength ?? b.length; }, async close() { window.__written[name] = size; } }; } };
    },
  });
})();`;
let sim = null;
let simSocket = null;
const simLines = [];
// What the page sent to the simulator
const simSent = [];
// The page's fake port: open connects to the simulator, writes go to it, its output comes back
function bridge(op) {
  if (op.op === "open") {
    simSocket = createConnection(SIM_SOCKET);
    simSocket.setEncoding("utf8");
    simSocket.on("data", (text) => {
      simLines.push(text);
      send("Runtime.evaluate", { expression: `window.__serialPush(${JSON.stringify(text)})` });
    });
    simSocket.on("error", (e) => console.log(`! simulator socket: ${e.message}`));
  } else if (op.op === "write") {
    simSent.push(op.text);
    simSocket?.write(op.text);
  } else if (op.op === "close") {
    simSocket?.end();
    simSocket = null;
  }
}
const chromeBin = process.env.CHROME || "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome";
const profile = mkdtempSync(join(tmpdir(), "pwa-check-"));
const chrome = spawn(chromeBin, [
  "--headless=new", "--remote-debugging-port=9333", `--user-data-dir=${profile}`,
  "--no-first-run", "--hide-scrollbars", "--disable-gpu", "--no-default-browser-check", "--window-size=1440,900",
  // The checks read the English texts: the browser's language decides the app's
  "--lang=en-US", "--accept-lang=en-US,en",
  // Extra flags (CI: `--no-sandbox` where the OS forbids Chrome's sandbox)
  ...(process.env.CHROME_ARGS || "").split(" ").filter(Boolean),
  "about:blank",
], { stdio: "ignore" });

// The helper's builds take minutes; the simulator's prints a few seconds each
setTimeout(() => { console.log("! global timeout"); chrome.kill(); process.exit(2); }, Number(process.env.CHECK_TIMEOUT || (withHelper ? 1200000 : simPath ? 300000 : 180000)));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let ws, nextId = 1, failures = 0;
const pending = new Map();
const consoleLines = [];

async function connect() {
  for (let i = 0; i < 50; i++) {
    try {
      const targets = await (await fetch("http://127.0.0.1:9333/json")).json();
      const page = targets.find((t) => t.type === "page");
      if (page) {
        ws = new WebSocket(page.webSocketDebuggerUrl);
        await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
        ws.onmessage = (ev) => {
          const msg = JSON.parse(ev.data);
          if (msg.id && pending.has(msg.id)) {
            pending.get(msg.id)(msg);
            pending.delete(msg.id);
          } else if (msg.method === "Runtime.consoleAPICalled") {
            consoleLines.push(`${msg.params.type}: ${msg.params.args.map((a) => a.value ?? a.description).join(" ")}`);
          } else if (msg.method === "Runtime.bindingCalled" && msg.params.name === "__serialBridge") {
            bridge(JSON.parse(msg.params.payload));
          } else if (msg.method === "Runtime.exceptionThrown") {
            consoleLines.push(`exception: ${msg.params.exceptionDetails.exception?.description ?? msg.params.exceptionDetails.text}`);
          }
        };
        return;
      }
    } catch {}
    await sleep(200);
  }
  throw new Error("chrome did not start");
}

function send(method, params = {}) {
  const id = nextId++;
  ws.send(JSON.stringify({ id, method, params }));
  return new Promise((res) => pending.set(id, (msg) => {
    if (msg.error) console.log(`! ${method}: ${msg.error.message}`);
    res(msg.result);
  }));
}

async function evaluate(expression) {
  const r = await send("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
  if (r?.exceptionDetails) return `EXCEPTION ${r.exceptionDetails.exception?.description}`;
  return r?.result?.value;
}

async function waitFor(expression, timeout = 15000) {
  const start = Date.now();
  while (Date.now() - start < timeout) {
    if (await evaluate(expression)) return true;
    await sleep(120);
  }
  console.log(`! timeout waiting for: ${expression}`);
  return false;
}

// Waits until a value stops changing (a scroll gliding to a stop)
async function settled(expression, timeout = 5000) {
  const start = Date.now();
  let last = await evaluate(expression);
  while (Date.now() - start < timeout) {
    await sleep(150);
    const now = await evaluate(expression);
    if (now === last) return true;
    last = now;
  }
  console.log(`! still changing: ${expression}`);
  return false;
}

function expect(label, value, ok) {
  if (!ok) failures++;
  console.log(`${ok ? "ok  " : "FAIL"} ${label}: ${typeof value === "string" ? value : JSON.stringify(value)}`);
}

async function shot(name) {
  const r = await Promise.race([send("Page.captureScreenshot", { format: "png" }), sleep(15000).then(() => null)]);
  if (!r) { console.log(`! screenshot ${name} timed out`); return; }
  writeFileSync(join(outDir, `${name}.png`), Buffer.from(r.data, "base64"));
  console.log(`     screenshot ${name}.png`);
}

const click = (selectorJs) => evaluate(`(() => { const el = ${selectorJs}; if (!el) return false; el.click(); return true; })()`);
const byText = (sel, text) => `[...document.querySelectorAll(${JSON.stringify(sel)})].find(e => e.textContent.includes(${JSON.stringify(text)}))`;
const hash = () => evaluate("location.hash");
// A real mouse click (press + release) at the center of an element: SVG elements have no click()
async function mouseClick(selectorJs) {
  const at = await evaluate(`(() => { const el = ${selectorJs}; if (!el) return null; const r = el.getBoundingClientRect();
    return { x: r.left + r.width / 2, y: r.top + r.height / 2 } })()`);
  if (!at) return false;
  const hit = await evaluate(`(() => { return document.elementsFromPoint(${at.x}, ${at.y}).slice(0, 4).map(e => e.tagName + '.' + (e.getAttribute('class') || '') + '<' + (e.closest('g')?.getAttribute('class') || '-') + '>').join(' | ') })()`);
  console.log(`     click at ${Math.round(at.x)},${Math.round(at.y)} hits ${hit}`);
  for (const type of ["mouseMoved", "mousePressed", "mouseReleased"]) {
    await send("Input.dispatchMouseEvent", { type, x: at.x, y: at.y, button: "left", buttons: type === "mouseReleased" ? 0 : 1, clickCount: 1 });
  }
  return true;
}
const goStep = (label) => click(byText(".stepper .step", label));
// Where an element sits relative to the top of the scroller
const topInScroller = (id) => evaluate(`(() => { const e = document.getElementById(${JSON.stringify(id)}); const s = document.getElementById('scroller');
  return e && s ? Math.round(e.getBoundingClientRect().top - s.getBoundingClientRect().top) : null })()`);

async function setValue(selectorJs, value) {
  return evaluate(`(() => { const el = ${selectorJs}; if (!el) return false;
    el.value = ${JSON.stringify(value)}; el.dispatchEvent(new Event('input', {bubbles:true}));
    el.dispatchEvent(new Event('change', {bubbles:true})); return true; })()`);
}

try {
  await connect();
  console.log("connected");
  await send("Runtime.enable");
  await send("Page.enable");
  await send("Network.enable");
  if (simPath) {
    sim = spawn(simPath, [], { stdio: ["pipe", "ignore", "ignore"], env: { ...process.env, RUST_LOG: "warn" } });
    await sleep(300);
    for (let i = 0; i < 50 && !existsSync(SIM_SOCKET); i++) await sleep(100);
    await send("Runtime.addBinding", { name: "__serialBridge" });
    await send("Page.addScriptToEvaluateOnNewDocument", { source: FAKE_DEVICES });
  }
  await send("Page.addScriptToEvaluateOnNewDocument", { source: FAKE_FOLDER });
  await send("Page.navigate", { url });
  await waitFor("document.querySelectorAll('.card.board').length > 0");

  // Dark theme and the reserved schematic space
  expect("dark background", await evaluate("getComputedStyle(document.body).backgroundColor"), (await evaluate("getComputedStyle(document.body).backgroundColor")) === "rgb(11, 15, 22)");
  expect("color-scheme", await evaluate("getComputedStyle(document.documentElement).colorScheme"), (await evaluate("getComputedStyle(document.documentElement).colorScheme")) === "dark");
  expect("schematic placeholder before a purpose", await evaluate("!!document.querySelector('.topbar .schematic-empty')"), await evaluate("!!document.querySelector('.topbar .schematic-empty')"));
  // Every step after the board
  const lockedSteps = "document.querySelectorAll('.stepper .step.disabled').length === document.querySelectorAll('.stepper .step').length - 1";
  expect("steps locked before a board", await evaluate("[...document.querySelectorAll('.stepper .step.disabled')].length"), await evaluate(lockedSteps));
  console.log("     boards:", await evaluate("[...document.querySelectorAll('.board-name')].map(e => e.textContent).join(' | ')"));
  await shot("01-board");

  // A deep link to a step that needs earlier decisions
  await evaluate("location.hash = '#/parameters'");
  await waitFor("document.querySelector('.blocked') !== null");
  expect("blocked step explains", await evaluate("document.querySelector('.blocked')?.textContent"), (await evaluate("document.querySelector('.blocked')?.textContent || ''")).includes("after choosing a board"));

  // 1. Board
  await click("document.querySelector('.blocked a')");
  await waitFor("location.hash === '#/board' && document.querySelectorAll('.card.board').length > 0");
  await click(`[...document.querySelectorAll('.card.board')].find(b => b.textContent.includes('SKR Mini E3'))`);
  await sleep(200);
  expect("board selected", await evaluate("document.querySelector('.card.board.selected .board-name')?.textContent"), (await evaluate("document.querySelector('.card.board.selected .board-name')?.textContent || ''")).includes("SKR Mini E3"));
  expect("kinematics still locked (no purpose)", await evaluate("document.querySelectorAll('.stepper .step')[2].classList.contains('disabled')"), await evaluate("document.querySelectorAll('.stepper .step')[2].classList.contains('disabled')"));

  // 2. Purpose
  await click("document.querySelector('.page-head .btn-primary')");
  await waitFor("location.hash === '#/purpose' && document.querySelectorAll('.choice-card').length === 5");
  console.log("     purposes:", await evaluate("[...document.querySelectorAll('.choice-card')].map(c => c.querySelector('.choice-title').textContent + (c.getAttribute('aria-disabled') === 'true' ? ' [disabled]' : '')).join(' | ')"));
  await click(byText(".choice-card", "FDM 3D printer"));
  await waitFor("document.querySelector('.topbar .schematic-svg') !== null");
  const items = await evaluate("document.querySelectorAll('.schematic-svg .sx-item').length");
  expect("schematic drawn after the purpose", items, items > 10);
  expect("summary chips", await evaluate("[...document.querySelectorAll('.summary .chip')].map(c => c.textContent).join(' | ')"), (await evaluate("document.querySelector('.summary')?.textContent || ''")).includes("FDM 3D printer"));
  expect("footprint chip", await evaluate("document.querySelector('.chip-footprint')?.textContent"), (await evaluate("document.querySelector('.chip-footprint')?.textContent || ''")).includes("Flash"));
  expect("purpose cards show their size", await evaluate("[...document.querySelectorAll('.choice-card')].filter(c => c.textContent.includes('Size')).length"), (await evaluate("[...document.querySelectorAll('.choice-card')].filter(c => c.textContent.includes('Size')).length")) >= 3);
  await shot("02-purpose");

  // Zoom on the tool: the wheel closes in on the nozzle, which ends up in the middle, and the
  // per-axis probe offsets show up
  const svgBox = await evaluate("(() => { const r = document.querySelector('.schematic-svg').getBoundingClientRect(); return { x: r.left + r.width / 2, y: r.top + r.height / 2, w: r.width, h: r.height } })()");
  const offsetLabels0 = await evaluate("document.querySelectorAll('.sx-offset text').length");
  for (let i = 0; i < 4; i++) {
    await send("Input.dispatchMouseEvent", { type: "mouseWheel", x: svgBox.x, y: svgBox.y, deltaX: 0, deltaY: -400 });
    await sleep(120);
  }
  await sleep(300);
  const zoomed = await evaluate(`(() => { const n = document.querySelector('.sx-nozzle').getBoundingClientRect(); const s = document.querySelector('.schematic-svg').getBoundingClientRect();
    return { dx: Math.round(n.left + n.width / 2 - (s.left + s.width / 2)), dy: Math.round(n.top + n.height / 2 - (s.top + s.height / 2)), size: Math.round(n.height),
      caption: document.querySelector('.schematic-caption').textContent, labels: document.querySelectorAll('.sx-offset text').length } })()`);
  expect("wheel zooms on the nozzle", zoomed, zoomed.caption.includes("\u00d7") && Math.abs(zoomed.dx) < svgBox.w * 0.12 && Math.abs(zoomed.dy) < svgBox.h * 0.2 && zoomed.size > 12);
  // The probe only when the profile has one (its preset decides: with-probe can be switched off)
  const hasProbe = await evaluate("!!document.querySelector('.schematic-svg .sx-probe')");
  if (hasProbe) {
    expect("probe offsets readable when zoomed", `${offsetLabels0} → ${zoomed.labels}`, offsetLabels0 === 0 && zoomed.labels > 0);
  } else {
    console.log("     (no probe in this preset: probe checks skipped)");
  }
  expect("page did not scroll on wheel", await evaluate("document.getElementById('scroller').scrollTop"), (await evaluate("document.getElementById('scroller').scrollTop")) === 0);
  await shot("02b-zoom");
  await evaluate("document.querySelector('.schematic-zoom .btn:last-child').dispatchEvent(new MouseEvent('dblclick', { bubbles: true }))");
  await sleep(200);

  // 3. Kinematics
  await goStep("Kinematics");
  await waitFor("location.hash === '#/kinematics' && document.querySelectorAll('.choice-card').length === 4");
  console.log("     kinematics:", await evaluate("[...document.querySelectorAll('.choice-card')].map(c => c.querySelector('.choice-title').textContent + (c.getAttribute('aria-disabled') === 'true' ? ' [disabled]' : '')).join(' | ')"));
  await click(byText(".choice-card", "Core-XY"));
  await sleep(250);
  expect("Core-XY chosen", await evaluate("document.querySelector('.choice-card.selected .choice-title')?.textContent"), (await evaluate("document.querySelector('.choice-card.selected .choice-title')?.textContent || ''")).includes("Core-XY"));
  await shot("03-kinematics");

  // 4. Tools & features
  await goStep("Tools");
  await waitFor("document.querySelectorAll('.feature').length > 0");
  console.log("     feature groups:", await evaluate("[...document.querySelectorAll('.sections .panel-head h2')].map(h => h.textContent).join(' | ')"));
  expect("purpose features locked", await evaluate("document.querySelector('#feature-with-hot-end input')?.disabled"), await evaluate("document.querySelector('#feature-with-hot-end input')?.disabled === true"));
  // The FDM defaults: on by the purpose where the board builds them
  for (const f of ["with-input-shaping", "with-pressure-advance", "with-arcs", "with-trinamic", "with-eeprom"]) {
    expect(`${f} on by default (FDM)`, await evaluate(`document.querySelector('#feature-${f} input')?.checked`), await evaluate(`document.querySelector('#feature-${f} input')?.checked === true`));
  }
  // Switched off and on again by hand
  await click("document.querySelector('#feature-with-input-shaping input')");
  await sleep(250);
  expect("input shaping off", await evaluate("document.querySelector('#feature-with-input-shaping input')?.checked"), await evaluate("document.querySelector('#feature-with-input-shaping input')?.checked === false"));
  await click("document.querySelector('#feature-with-input-shaping input')");
  await sleep(250);
  expect("input shaping on", await evaluate("document.querySelector('#feature-with-input-shaping input')?.checked"), await evaluate("document.querySelector('#feature-with-input-shaping input')?.checked === true"));
  expect("feature cost badges", await evaluate("document.querySelectorAll('.feature .cost').length"), (await evaluate("document.querySelectorAll('.feature .cost').length")) > 10);
  console.log("     costs:", await evaluate("['with-laser-or-spindle', 'with-pressure-advance', 'with-motion-core', 'with-mesh-leveling'].map(f => f + ' ' + (document.querySelector('#feature-' + f + ' .cost')?.textContent || '-')).join(' | ')"));
  // The precision of the profile (f32) can be raised
  await click(byText(".choice-card.precision", "64-bit float"));
  await sleep(250);
  expect("precision raised to f64", await evaluate("document.querySelector('.choice-card.precision.selected .choice-title')?.textContent"), (await evaluate("document.querySelector('.choice-card.precision.selected .choice-title')?.textContent || ''")).includes("64-bit"));
  await shot("04-features");

  // 5. Parameters
  await goStep("Parameters");
  await waitFor("document.querySelectorAll('.sections .panel').length > 3");
  console.log("     panels:", await evaluate("[...document.querySelectorAll('.sections .panel-head h2')].map(h => h.textContent).join(' | ')"));
  const columns = await evaluate("[...document.querySelectorAll('#section-geometry .mx-header .mx-col')].map(c => c.textContent).join(' ')");
  expect("geometry columns in order", columns, columns.startsWith("X Y Z"));
  // The operating area box of the schematic (its size in its tooltip) and the world box around it
  const areaTitle = () => evaluate("[...document.querySelectorAll('.sx-printable title')].map(t => t.textContent).join(' / ')");
  const worldX = async () => parseFloat((await evaluate("document.querySelector('.sx-world title')?.textContent || ''")).replace(/^[^0-9-]*/, ""));
  const dimBefore = await areaTitle();
  // The geometry editor: the world size (printable area), the offset to origin and the world center
  // are the parameters themselves; the margin after the area (soft bounds) is of the studio only
  expect("ENU convention explained", await evaluate("document.querySelector('#section-geometry .geometry-enu')?.textContent || ''"), (await evaluate("document.querySelector('#section-geometry .geometry-enu')?.textContent || ''")).includes("ENU"));
  expect("WU/FU convention explained", await evaluate("[...document.querySelectorAll('#section-geometry .geometry-enu')].map(e => e.textContent).join(' ')"), (await evaluate("[...document.querySelectorAll('#section-geometry .geometry-enu')].map(e => e.textContent).join(' ')")).includes("_FU"));
  expect("parameters editable", await evaluate("document.getElementById('param-DEFAULT_WORLD_SIZE_FU-x')?.tagName"), (await evaluate("document.getElementById('param-DEFAULT_WORLD_SIZE_FU-x')?.tagName")) === "INPUT" && (await evaluate("document.getElementById('param-DEFAULT_HOME_OFFSET_FU-x')?.tagName")) === "INPUT");
  await setValue("document.getElementById('param-DEFAULT_WORLD_SIZE_FU-x')", "280");
  await sleep(300);
  const worldBefore = await worldX();
  await setValue("document.getElementById('param-GEOMETRY_MARGIN_MAX-x')", "20");
  await sleep(300);
  const worldAfter = await worldX();
  expect("the world box takes the margin after the area", `X ${worldBefore} → ${worldAfter}`, Math.abs(worldAfter - worldBefore - 20) < 0.01);
  await setValue("document.getElementById('param-GEOMETRY_MARGIN_MAX-y')", "-5");
  await sleep(200);
  expect("negative margin rejected", await evaluate("document.querySelector('#section-geometry .p-error')?.textContent || ''"), (await evaluate("document.querySelector('#section-geometry .p-error')?.textContent || ''")).length > 0);
  await setValue("document.getElementById('param-DEFAULT_WORLD_SIZE_FU-x')", "300");
  await setValue("document.getElementById('param-GEOMETRY_MARGIN_MAX-x')", "0");
  await setValue("document.getElementById('param-GEOMETRY_MARGIN_MAX-y')", "0");
  // The world center: computed (read-only), the center of the world size box from the home offset
  expect("world center read-only", await evaluate("document.getElementById('param-DEFAULT_WORLD_CENTER_FU-x')?.tagName"), (await evaluate("document.getElementById('param-DEFAULT_WORLD_CENTER_FU-x')?.tagName")) === "DIV");
  await setValue("document.getElementById('param-DEFAULT_HOME_OFFSET_FU-x')", "50");
  await sleep(300);
  expect("world center follows the home offset", await evaluate("document.getElementById('param-DEFAULT_WORLD_CENTER_FU-x')?.textContent"), (await evaluate("document.getElementById('param-DEFAULT_WORLD_CENTER_FU-x')?.textContent")) === "100");
  await setValue("document.getElementById('param-DEFAULT_HOME_OFFSET_FU-x')", "0");
  await click("document.querySelector('#param-X_HOME_TO_MAX button:nth-child(2)')");
  await setValue("document.getElementById('param-STEP_PLANNER_CLOCK_FREQUENCY-input')", "30000");
  await setValue("document.getElementById('param-U_SEGMENT_QUEUE_SIZE-input')", "64");
  await sleep(400);
  expect("RAM per unit shown", await evaluate("document.querySelector('#param-U_SEGMENT_QUEUE_SIZE .cost')?.textContent"), (await evaluate("document.querySelector('#param-U_SEGMENT_QUEUE_SIZE .cost')?.textContent || ''")).includes("B RAM per unit"));
  expect("queue RAM note in its panel", await evaluate("[...document.querySelectorAll('#section-timing .issue')].map(i => i.textContent).join(' / ')"), (await evaluate("[...document.querySelectorAll('#section-timing .issue')].map(i => i.textContent).join(' / ')")).includes("U_SEGMENT_QUEUE_SIZE") || (await evaluate("[...document.querySelectorAll('#section-timing .issue')].map(i => i.textContent).join(' / ')")).includes("RAM"));
  const dimAfter = await areaTitle();
  expect("schematic follows the printable area", `${dimBefore} → ${dimAfter}`, dimAfter.includes("300 ×"));
  expect("schematic follows the end-stop", await evaluate("[...document.querySelectorAll('.sx-endstop text')].map(t => t.textContent).join(' / ')"), (await evaluate("[...document.querySelectorAll('.sx-endstop text')].map(t => t.textContent).join(' / ')")).includes("X max"));
  expect("changed rows", await evaluate("document.querySelectorAll('.mx-row.changed, .srow.changed').length"), (await evaluate("document.querySelectorAll('.mx-row.changed, .srow.changed').length")) >= 4);
  console.log("     issues:", await evaluate("[...document.querySelectorAll('.issue')].map(i => i.textContent).slice(0, 4).join('\\n       ')"));
  await shot("05-parameters");

  // Sticky: the header stays, the page head sticks to the top of the scroller, the panel head under it
  // Into the middle of a tall panel: its head sticks under the page head
  await evaluate(`(() => { const s = document.getElementById('scroller');
    const panel = [...document.querySelectorAll('.sections .panel')].find(p => p.getBoundingClientRect().height > 500);
    s.scrollTo({ top: s.scrollTop + panel.getBoundingClientRect().top - s.getBoundingClientRect().top + 200, behavior: 'instant' }); })()`);
  await sleep(300);
  const sticky = await evaluate(`(() => { const s = document.getElementById('scroller').getBoundingClientRect().top;
    const head = document.querySelector('.page-head').getBoundingClientRect();
    const stuck = [...document.querySelectorAll('.panel-head')].map(h => h.getBoundingClientRect()).find(r => Math.abs(r.top - head.bottom) < 2);
    return { topbar: document.querySelector('.topbar').getBoundingClientRect().top, pageHead: Math.round(head.top - s), panelHeadStuck: !!stuck } })()`);
  expect("fixed header and sticky heads", sticky, sticky.topbar === 0 && sticky.pageHead === 0 && sticky.panelHeadStuck);
  console.log("     section at the top:", await evaluate("document.querySelector('.section-index a.current')?.textContent"));
  await shot("06-sticky");

  // The schematic links. The probe: to the input of its build-time offset when the build compiles
  // one (every board has the default of the contract, overridable by the board), else to the
  // offsets panel. Then the X end-stop and the printable area, to their inputs
  if (hasProbe) {
    const probeParam = await evaluate("!!document.getElementById('param-DEFAULT_PROBE_OFFSET_FU')");
    const probeHash = probeParam ? "#/parameters/offsets/DEFAULT_PROBE_OFFSET_FU" : "#/parameters/offsets";
    const probeTarget = probeParam ? "param-DEFAULT_PROBE_OFFSET_FU" : "section-offsets";
    await mouseClick("document.querySelector('.schematic-svg .sx-probe polygon')");
    await waitFor(`location.hash === '${probeHash}'`);
    // The smooth scroll ends when the target stops moving (slower under load)
    await waitFor(`(() => { const e = document.getElementById('${probeTarget}'); if (!e) return false;
      const t = Math.round(e.getBoundingClientRect().top); const same = window.__lastTop === t; window.__lastTop = t; return same; })()`, 4000);
    expect(probeParam ? "probe → its offset input" : "probe → the offsets panel", await hash(), (await hash()) === probeHash);
    const probeTop = await topInScroller(probeTarget);
    const scrollState = await evaluate("(() => { const s = document.getElementById('scroller'); return s.scrollTop + '/' + (s.scrollHeight - s.clientHeight) })()");
    // A panel lands under the page head, a row under the page and panel heads
    const [lo, hi] = probeParam ? [90, 220] : [40, 90];
    expect(probeParam ? "probe offset row under the heads" : "offsets panel under the page head", `${probeTop} (scroll ${scrollState})`, probeTop !== null && probeTop > lo && probeTop < hi);
  }
  await mouseClick("[...document.querySelectorAll('.schematic-svg .sx-endstop text')].find(t => t.textContent.startsWith('X '))");
  await waitFor("location.hash.includes('X_HOME_TO_MAX')");
  await sleep(700);
  expect("X end-stop → its switch", await hash(), (await hash()) === "#/parameters/homing/X_HOME_TO_MAX/x");
  const stopTop = await topInScroller("param-X_HOME_TO_MAX");
  expect("end-stop row under the heads", stopTop, stopTop !== null && stopTop > 90 && stopTop < 220);
  expect("end-stop switch focused", await evaluate("document.activeElement?.closest('[id]')?.id"), (await evaluate("document.activeElement?.closest('[id]')?.id")) === "param-X_HOME_TO_MAX");
  await mouseClick("document.querySelector('.schematic-svg .sx-printable text')");
  await waitFor("location.hash.endsWith('DEFAULT_WORLD_SIZE_FU')");
  await sleep(700);
  // A link to the whole parameter: the first control of its row
  expect("printable area → the world size row", await evaluate("document.activeElement?.closest('[id]')?.id"), (await evaluate("document.activeElement?.closest('[id]')?.id")) === "param-DEFAULT_WORLD_SIZE_FU");
  await shot("07-schematic-link");

  // The back button returns to the end-stop route
  await evaluate("history.back()");
  await waitFor("location.hash.includes('X_HOME_TO_MAX')");
  expect("back button", await hash(), (await hash()).includes("X_HOME_TO_MAX"));

  // A deep link opened from scratch (reload): straight to the panel
  await evaluate("location.hash = '#/parameters/homing/X_HOME_TO_MAX'");
  await send("Page.reload", {});
  await waitFor("document.getElementById('param-X_HOME_TO_MAX') !== null");
  await sleep(900);
  const homingTop = await topInScroller("param-X_HOME_TO_MAX");
  expect("deep link after a reload lands on the input", homingTop, homingTop !== null && homingTop > 40 && homingTop < 200);
  expect("restored overrides", await evaluate(`Object.keys(JSON.parse(localStorage.getItem('${CURRENT_KEY}')||'{}').overrides||{}).join(',')`), (await evaluate(`Object.keys(JSON.parse(localStorage.getItem('${CURRENT_KEY}')||'{}').overrides||{}).length`)) === 5);
  // The geometry restored: the world size as its parameter (X 300), and no layout kept (no margin
  // after the area left: the parameters say everything)
  expect("restored geometry", await evaluate(`JSON.stringify(JSON.parse(localStorage.getItem('${CURRENT_KEY}')||'{}').overrides?.DEFAULT_WORLD_SIZE_FU)`),
    (await evaluate(`JSON.parse(localStorage.getItem('${CURRENT_KEY}')||'{}').overrides?.DEFAULT_WORLD_SIZE_FU?.x`)) === "300"
      && (await evaluate(`JSON.parse(localStorage.getItem('${CURRENT_KEY}')||'{}').geometry === undefined`)));

  // 6. Review
  await goStep("Review");
  await waitFor("document.querySelectorAll('.code-block').length > 0");
  // The build command (the review shows the toolchain setup of the host above it)
  const command = await evaluate("[...document.querySelectorAll('.code-block')].find(b => b.querySelector('.code-head span')?.textContent === 'Command line')?.querySelector('pre')?.textContent || ''");
  expect("command line", command, command.includes("DEFAULT_WORLD_SIZE_FU_X=300") && command.includes("X_HOME_TO_MAX=true") && command.includes("with-motion-core-xy-kinematics") && command.includes("float-point-f64-impl"));
  expect("footprint breakdown", await evaluate("[...document.querySelectorAll('#section-footprint tbody tr')].map(r => r.textContent).join(' / ')"), (await evaluate("document.querySelectorAll('#section-footprint tbody tr').length")) >= 2);
  await shot("08-review");

  // 6b. The local helper
  if (withHelper) {
    const text = (id) => evaluate(`document.getElementById(${JSON.stringify(id)})?.textContent ?? null`);
    await evaluate("location.hash = '#/review/build'");
    await waitFor("document.getElementById('helper-connect')");
    await sleep(900); // the smooth scroll to the section
    await setValue("document.getElementById('helper-address')", helperUrl);
    await setValue("document.getElementById('helper-token')", "0000000000000000wrong");
    await click("document.getElementById('helper-connect')");
    await waitFor("document.querySelector('.helper-message.field-error')");
    const refused = await evaluate("document.querySelector('.helper-message.field-error')?.textContent");
    expect("a wrong token is refused", refused, /token/i.test(refused || ""));
    await setValue("document.getElementById('helper-token')", helperToken);
    const cardTop = await topInScroller("helper-card");
    await click("document.getElementById('helper-connect')");
    const connected = await waitFor("document.getElementById('helper-build')", 20000);
    const facts = await evaluate("document.querySelector('#helper-card .facts')?.textContent");
    expect("connected to the helper", facts, connected && /rustc/.test(facts) && /installed/.test(facts));
    await waitFor("(document.querySelector('#helper-card .helper-message')?.textContent || '').includes('checkout')", 10000);
    await sleep(300);
    const cardTopAfter = await topInScroller("helper-card");
    expect("the card stays in place while connecting (catalog swapped)", { before: cardTop, after: cardTopAfter }, cardTop === cardTopAfter);
    expect("catalog of the helper's checkout", await evaluate("document.querySelector('#helper-card .helper-message')?.textContent"),
      await evaluate("(document.querySelector('#helper-card .helper-message')?.textContent || '').includes(\"helper's checkout\")"));
    await shot("08b-helper-connected");

    // The sandbox of the helper: its tools, its disk space part by part, emptying asks twice
    if (await evaluate("!!document.getElementById('sandbox-panel')")) {
      expect("the C compiler is found", facts, /C compiler/.test(facts) && !(await evaluate("!!document.getElementById('c-compiler-missing')")));
      await evaluate("document.querySelector('#sandbox-panel summary').click()");
      const measured = await waitFor("document.getElementById('sandbox-total')", 60000);
      const parts = await evaluate("[...document.querySelectorAll('.sandbox-part')].map(p => p.id + ' ' + p.querySelector('.sandbox-size').textContent).join(' | ')");
      expect("sandbox usage by part", `${await text("sandbox-total")}: ${parts}`,
        measured && ["toolchains", "builds", "sources"].every(id => parts.includes(`sandbox-${id}`)));
      const button = "document.getElementById('sandbox-clean-sources')";
      if (!(await evaluate(`${button}.disabled`))) {
        await click(button);
        expect("emptying asks for a second click", await evaluate(`${button}.textContent`), (await evaluate(`${button}.textContent`)).includes("again"));
        await click("document.getElementById('sandbox-measure')");
        await waitFor(`!${button}.textContent.includes('again')`, 60000);
      }
      await shot("08b2-sandbox");
    }

    // A real build: the live log, the header chip, the firmware fetched for flashing
    await click("document.getElementById('helper-build')");
    await waitFor("document.querySelectorAll('#build-log div').length > 2", 30000);
    expect("the log streams", await evaluate("document.querySelectorAll('#build-log div').length + ' lines'"), true);
    const building = await evaluate("[...document.querySelectorAll('.summary .chip')].some(c => c.textContent.includes('Building'))");
    const stateNow = await text("build-state");
    expect("header chip while building", stateNow, building || stateNow !== "Building");
    await shot("08c-building");
    const t0 = Date.now();
    await waitFor("document.getElementById('build-state')?.textContent !== 'Building'", 900000);
    const lastLine = await evaluate("[...document.querySelectorAll('#build-log div')].pop()?.textContent");
    expect(`helper build (${Math.round((Date.now() - t0) / 1000)} s)`, `${await text("build-state")}: ${lastLine}`, (await text("build-state")) === "Built");
    await waitFor("(document.querySelector('.build-result')?.textContent || '').includes('loaded for flashing')", 60000);
    expect("firmware fetched", await evaluate("document.querySelector('.build-result p')?.textContent"),
      await evaluate("(document.querySelector('.build-result')?.textContent || '').includes('loaded for flashing')"));
    expect("header chip: firmware ready", await evaluate("[...document.querySelectorAll('.summary .chip')].map(c => c.textContent).join(' | ')"),
      await evaluate("[...document.querySelectorAll('.summary .chip')].some(c => c.textContent.includes('Firmware ready'))"));
    const followed = await evaluate("(() => { const l = document.getElementById('build-log'); return l.scrollHeight - l.scrollTop - l.clientHeight })()");
    expect("the log follows its end", followed, followed < 10);
    await shot("08d-built");

    await click("document.getElementById('build-to-flash')");
    await waitFor("document.querySelectorAll('.facts').length > 0", 10000);
    const flashFacts = await evaluate("[...document.querySelectorAll('.panel-head h2')].map(h => h.textContent).join(' | ')");
    expect("the built ELF on the flash step", flashFacts, flashFacts.includes(".elf") && !!(await evaluate("document.querySelector('.ok.small')")));
    await shot("08e-flash-built");

    // A stale build (the configuration changed), then a build cancelled half-way
    await evaluate("location.hash = '#/review/build'");
    await waitFor("document.getElementById('build-run')");
    const select = "document.querySelector('.build-options select')";
    await evaluate(`(() => { const s = ${select}; s.value = 'release-speed'; s.dispatchEvent(new Event('change', {bubbles:true})); })()`);
    await waitFor("document.querySelector('.build-stale')", 5000);
    expect("stale build noted", await evaluate("document.querySelector('.build-stale')?.textContent"), !!(await evaluate("document.querySelector('.build-stale')")));
    await click("document.getElementById('helper-build')");
    await waitFor("document.getElementById('build-state')?.textContent === 'Building' && document.querySelectorAll('#build-log div').length > 3", 30000);
    await click("document.getElementById('build-cancel')");
    const t1 = Date.now();
    await waitFor("document.getElementById('build-state')?.textContent === 'Cancelled'", 20000);
    expect(`cancel (${((Date.now() - t1) / 1000).toFixed(1)} s)`, await text("build-state"), (await text("build-state")) === "Cancelled");
    await evaluate(`(() => { const s = ${select}; s.value = 'release-opt'; s.dispatchEvent(new Event('change', {bubbles:true})); })()`);

    // A reload reconnects by itself (the token is remembered)
    await send("Page.reload", {});
    const again = await waitFor("document.getElementById('helper-build')", 20000);
    expect("reconnects after a reload", again, again);
  }

  // 7a. What is left for the changes to reach the board: "modified" under Review & build and Flash
  // until a build and a flash (or their "Mark done", for what is done by hand). The header keeps
  // its height (U11)
  {
    const sub = async () => `${await evaluate("document.querySelector('#step-review .step-sub')?.textContent ?? ''")}|${await evaluate("document.querySelector('#step-flash .step-sub')?.textContent ?? ''")}`;
    const headH = "Math.round(document.querySelector('.topbar').getBoundingClientRect().height)";
    await evaluate("location.hash = '#/flash'");
    await waitFor("document.getElementById('sync-flash')");
    if (await evaluate("!!document.getElementById('mark-flashed')")) {
      expect("changes not on the board: Flash modified", await sub(), (await sub()).endsWith("|modified"));
      const before = await evaluate(headH);
      await click("document.getElementById('mark-flashed')");
      await sleep(200);
      expect("flashed by hand (Mark done): built too, nothing left, the header as tall", `${await sub()} ${before} -> ${await evaluate(headH)}`,
        (await sub()) === "|" && before === (await evaluate(headH)) && /Up to date/.test(await evaluate("document.getElementById('sync-flash').textContent")));
    }
    await evaluate("location.hash = '#/review/build'");
    await waitFor("document.getElementById('sync-review')");
    await sleep(900);
    const select = "document.querySelector('.build-options select')";
    const profile = await evaluate(`${select}.value`);
    const other = await evaluate(`[...${select}.options].map(o => o.value).find(v => v !== ${select}.value)`);
    const pick = async (v) => {
      await evaluate(`(() => { const s = ${select}; s.value = ${JSON.stringify(v)}; s.dispatchEvent(new Event('change', {bubbles:true})); })()`);
      await sleep(200);
    };
    const before = await evaluate(headH);
    await pick(other);
    expect("a change: Review & build and Flash modified, the header as tall", `${await sub()} ${before} -> ${await evaluate(headH)}`,
      (await sub()) === "modified|modified" && before === (await evaluate(headH)));
    await click("document.getElementById('mark-built')");
    await sleep(200);
    expect("built by hand (Mark done): only the flash left", await sub(), (await sub()) === "|modified" && !(await evaluate("!!document.getElementById('mark-built')")));
    await pick(profile);
    expect("back to what the board runs: only the build left", await sub(), (await sub()) === "modified|");
    await click("document.getElementById('mark-built')");
    await sleep(200);
    expect("nothing left", await sub(), (await sub()) === "|");
  }

  // 7. Flash: loading a firmware by hand is in the advanced view (the header switch, every page)
  await goStep("Flash");
  if (!(await evaluate("document.getElementById('advanced-toggle')?.checked")) && (await evaluate("!!document.getElementById('no-firmware')"))) {
    expect("no firmware yet: a way to the build step", await evaluate("document.querySelector('#no-firmware a')?.getAttribute('href')"),
      (await evaluate("document.querySelector('#no-firmware a')?.getAttribute('href')")) === "#/review/build");
  }
  expect("no hand loading outside the advanced view", await evaluate("!!document.querySelector('input[type=file]')"),
    !(await evaluate("document.getElementById('advanced-toggle')?.checked")) ? !(await evaluate("!!document.querySelector('input[type=file]')")) : true);
  if (!(await evaluate("document.getElementById('advanced-toggle').checked"))) {
    await click("document.getElementById('advanced-toggle')");
  }
  await waitFor("document.querySelector('input[type=file]')");
  if (elfPath) {
    const { root } = await send("DOM.getDocument", {});
    const { nodeId } = await send("DOM.querySelector", { nodeId: root.nodeId, selector: "input[type=file]" });
    await send("DOM.setFileInputFiles", { nodeId, files: [elfPath] });
    await waitFor("document.querySelectorAll('.panel').length > 2");
    await sleep(300);
    console.log("     flash facts:", await evaluate("[...document.querySelectorAll('.facts')].map(f => f.textContent).join(' / ')"));
    console.log("     flash methods:", await evaluate("[...document.querySelectorAll('.panel-head h2')].map(h => h.textContent).join(' | ')"));
    expect("size check", await evaluate("document.querySelector('.ok.small, .field-error')?.textContent"), !!(await evaluate("document.querySelector('.ok.small')")));
    // The debug probe first, then writing to the SD card: the image, and what the card holds
    expect("the debug probe first", await evaluate("document.querySelector('#section-method-0 .panel-head h2')?.textContent"),
      await evaluate("/probe-rs/.test(document.querySelector('#section-method-0 .panel-head h2')?.textContent)"));
    const sd = "[...document.querySelectorAll('section.method')].find(s => /SD/.test(s.querySelector('.panel-head h2')?.textContent))";
    const binSize = await evaluate(`Number((${sd}.textContent.match(/\\((\\d+) bytes\\)/) || [])[1])`);
    await click(`${sd}.querySelector('.btn-primary')`);
    await waitFor(`${sd}.querySelector('.write-notes')`, 5000);
    const written = await evaluate("JSON.stringify(window.__written)");
    const notes = await evaluate(`[...${sd}.querySelectorAll('.write-notes li')].map(l => l.textContent).join(' / ')`);
    expect("written to the card", written, await evaluate(`window.__written['firmware.bin'] === ${binSize}`) && binSize > 100000);
    expect("notes about the card", notes, /had not flashed it/.test(notes) && /FIRMWARE.CUR/.test(notes) && /Robin_nano_v3.bin/.test(notes) && !/config.txt/.test(notes));
  }
  await shot("09-flash");

  // 7b. The board console against the native simulator
  if (simPath) {
    const consoleText = () => evaluate("[...document.querySelectorAll('#console-log div')].map(d => d.textContent).join('\\n')");
    await evaluate("location.hash = '#/flash/console'");
    await waitFor("document.getElementById('console-connect')");
    await sleep(900);
    const ports = await evaluate("document.querySelector('#section-console .panel-body')?.textContent");
    expect("console ports of the build", ports, /USB/.test(ports) && /Serial port 2/.test(ports));
    await click("document.getElementById('console-connect')");
    const identified = await waitFor("document.getElementById('console-firmware')", 15000);
    const firmware = await evaluate("document.getElementById('console-firmware')?.textContent");
    expect("identified (M115)", firmware, identified && firmware.includes("PrinThor 0.1.0") && firmware.includes("PC"));
    expect("the picker asked for printhor's USB device", await evaluate("JSON.stringify(navigator.serial.requested)"),
      await evaluate("navigator.serial.requested[0]?.filters?.[0]?.usbVendorId === 0xc0de"));
    const fitText = await evaluate("document.querySelector('.console-fit')?.textContent");
    expect("another board than configured", fitText, /PC/.test(fitText || "") && /SKR_MINI_E3_V3/.test(fitText || ""));
    expect("no update banner during a session", await evaluate("!!document.querySelector('.banner')"), !(await evaluate("!!document.querySelector('.banner')")));
    await shot("09b-console-connected");

    await click("document.getElementById('console-apply')");
    await waitFor("document.getElementById('console-checks') && !document.getElementById('console-task')", 60000);
    const summary = await evaluate("document.querySelector('#console-checks p')?.textContent");
    const same = await evaluate("document.querySelectorAll('#console-checks tr.check-same').length");
    const different = await evaluate("document.querySelectorAll('#console-checks tr.check-different').length");
    expect(`settings applied and checked (${same} as configured)`, summary, same >= 8 && different === 0);
    const log = await consoleText();
    // Saved when the build has an EEPROM (the script ends with M500), else it says so
    if (/(^|\n)> ?M500/.test(log) || /M500/.test(log.split("\n").filter((l) => l.startsWith(">")).join("\n"))) {
      expect("saved (M500)", (log.match(/Settings Stored[^\n]*/) || ["(none)"])[0], /Settings Stored/.test(log));
    } else {
      console.log("     no EEPROM in this build: the settings are not saved (no M500)");
    }
    expect("no failed setting", await evaluate("document.querySelector('.console-failures')?.textContent ?? '(none)'"), !(await evaluate("!!document.querySelector('.console-failures')")));
    await shot("09c-console-applied");

    // The free console: a command, an error, a setting changed on the board and the check
    await setValue("document.getElementById('console-command')", "M114");
    await click("document.getElementById('console-send')");
    await waitFor("[...document.querySelectorAll('#console-log div')].some(d => d.textContent.includes('Count:'))", 10000);
    expect("free console (M114)", "position reported", await evaluate("[...document.querySelectorAll('#console-log div')].some(d => d.textContent.includes('Count:'))"));
    await setValue("document.getElementById('console-command')", "M42 P1");
    await click("document.getElementById('console-send')");
    await waitFor("document.querySelector('#console-log .log-error')", 10000);
    expect("an error is marked", await evaluate("document.querySelector('#console-log .log-error')?.textContent"), !!(await evaluate("document.querySelector('#console-log .log-error')")));
    await setValue("document.getElementById('console-command')", "M203 X123");
    await click("document.getElementById('console-send')");
    await sleep(500);
    await click("document.getElementById('console-verify')");
    await waitFor("document.querySelectorAll('#console-checks tr.check-different').length > 0 && !document.getElementById('console-task')", 15000);
    expect("a setting changed on the board", await evaluate("[...document.querySelectorAll('#console-checks tr.check-different')].map(r => r.textContent).join(' | ')"),
      await evaluate("[...document.querySelectorAll('#console-checks tr.check-different')].some(r => r.textContent.includes('M203 X') && r.textContent.includes('123'))"));
    await click("document.getElementById('console-disconnect')");
    const closed = await waitFor("document.getElementById('console-connect')", 5000);
    expect("disconnect", closed, closed);
    // The port is remembered: Connect takes it again without the picker, another one from its button
    await waitFor("!!document.getElementById('console-pick')", 5000);
    expect("the last port remembered: Connect, and Choose another port", await evaluate("document.getElementById('console-connect').textContent + ' / ' + document.getElementById('console-pick')?.textContent"),
      (await evaluate("document.getElementById('console-connect').textContent")) === "Connect" && !!(await evaluate("document.getElementById('console-pick')")));
    expect("no BOOTSEL button for the SKR Mini (no reset interface)", await evaluate("!!document.getElementById('usb-bootsel')"), !(await evaluate("!!document.getElementById('usb-bootsel')")));

    // 7c. Verify and adjust against the simulator: end-stops, the direction test from the middle,
    // homing, the thermistors (M802), then STOP in the middle of the speed test and resume
    await evaluate("location.hash = '#/verify'");
    await waitFor("document.getElementById('verify-connect')");
    expect("the wizard ends with: Finally 7 Flash 8 Verify", await evaluate("document.querySelector('.stepper-finally')?.textContent"),
      /Finally:.*7.*Flash.*8.*Verify and adjust/.test(await evaluate("document.querySelector('.stepper-finally')?.textContent || ''")));
    expect("STOP disabled without a connection", await evaluate("document.getElementById('verify-stop').disabled"), await evaluate("document.getElementById('verify-stop').disabled"));
    expect("Verify offers another port too", await evaluate("!!document.getElementById('verify-pick')"), await evaluate("!!document.getElementById('verify-pick')"));
    await click("document.getElementById('verify-connect')");
    await waitFor("!document.getElementById('verify-stop').disabled", 15000);
    expect("reconnected to the last port without the picker", await evaluate("navigator.serial.requested.length"), (await evaluate("navigator.serial.requested.length")) === 1);
    const idle = "!document.querySelector('.verify-running') && document.querySelector('.verify-status')?.textContent.includes('Ready')";
    await waitFor(idle, 15000);
    // End-stops: watched live, then at rest
    await click("document.getElementById('verify-watch')");
    await waitFor("document.querySelectorAll('.chip.endstop').length >= 3 && [...document.querySelectorAll('.chip.endstop')].every(c => !c.textContent.includes('?'))", 10000);
    expect("end-stops watched (M119)", await evaluate("[...document.querySelectorAll('.chip.endstop')].map(c => c.textContent).join(' | ')"),
      await evaluate("[...document.querySelectorAll('.chip.endstop')].every(c => /open|TRIGGERED/.test(c.textContent))"));
    // Marked done: the watching stops (the background poll), the index shows it
    await click("document.getElementById('verify-done-endstops')");
    await waitFor("document.getElementById('verify-watch')?.textContent.includes('Watch the end-stops')", 3000);
    expect("end-stops done: no more watching, \u2713 in the index", await evaluate("document.getElementById('verify-watch')?.textContent"),
      await evaluate("document.getElementById('verify-watch')?.textContent.includes('Watch the end-stops') && [...document.querySelectorAll('.section-index .count')].some(c => c.textContent.includes('\u2713'))"));
    await click("document.getElementById('verify-done-endstops')");
    await sleep(600);
    await click("document.getElementById('verify-rest')");
    await waitFor("document.querySelector('#section-endstops .ok, #section-endstops .verify-finding')", 10000);
    expect("end-stops open at rest", await evaluate("[...document.querySelectorAll('#section-endstops .ok')].map(e => e.textContent).join(' | ')"),
      (await evaluate("document.querySelectorAll('#section-endstops .ok').length")) >= 3);
    // Directions: no move before the position is known; then the middle and X +10
    expect("no move before the position is known", await evaluate("document.getElementById('verify-move-X').disabled"), await evaluate("document.getElementById('verify-move-X').disabled"));
    await click("document.getElementById('verify-middle-ready')");
    await click("document.getElementById('verify-set-middle')");
    await waitFor("document.querySelector('.verify-status')?.textContent.includes('set by hand')", 10000);
    await click("document.getElementById('verify-move-X')");
    await waitFor(idle, 20000);
    const afterMiddle = (await consoleText()).split("G92").pop();
    expect("X moved +10 mm from the middle (powered on first)", afterMiddle.split("\n").slice(-8).join(" / "), /G1 X10 F600/.test(afterMiddle) && !/error|Error|ERR/.test(afterMiddle));
    // Homing, then the thermistors
    await click("document.getElementById('verify-home')");
    const homed = await waitFor("document.querySelector('.verify-status')?.textContent.includes('Homed')", 60000);
    expect("homed (G28)", homed ? "homed" : `${await evaluate("document.querySelector('#section-positioning .verify-note')?.textContent")} / ${(await consoleText()).split("\n").slice(-8).join(" / ")}`, homed);
    await waitFor(idle, 10000);
    // The jog buttons: X, Y and Z by ±10, ±1 and ±0.1 (the paper tests Z only, with ±0.02 too); X +10
    // then X −10 back
    const jogSteps = (axis, fine) => ["−10", "−1", "−0.1", ...fine.map(s => `−${s}`), ...fine.map(s => `+${s}`), "+0.1", "+1", "+10"].map(s => `${axis} ${s}`).join(" ");
    const jogRows = section => evaluate(`[...document.querySelectorAll('${section} .jog-row')].map(r => [...r.querySelectorAll('button')].map(b => b.textContent).join(' ')).join(' | ')`);
    const posJogs = await jogRows("#section-positioning");
    const paperJogs = await jogRows("#section-leveling");
    expect("jog X, Y, Z by ±10, ±1, ±0.1 (the paper tests: Z, ±0.02 too)", `${posJogs} // ${paperJogs}`,
      posJogs === ["X", "Y", "Z"].map(a => jogSteps(a, [])).join(" | ") && paperJogs === [jogSteps("Z", ["0.02"]), jogSteps("Z", ["0.02"])].join(" | "));
    const jogX = async label => {
      await click(`[...document.querySelectorAll('#section-positioning .jog-row button')].find(b => b.textContent === '${label}')`);
      await waitFor(idle, 20000);
      return Number((/X(-?[\d.]+)/.exec(await evaluate("document.querySelector('#section-positioning .mono')?.textContent || ''")) || [])[1]);
    };
    const x0 = Number((/X(-?[\d.]+)/.exec(await evaluate("document.querySelector('#section-positioning .mono')?.textContent || ''")) || [])[1]);
    const [x10, xBack] = [await jogX("X +10"), await jogX("X −10")];
    expect("X +10 and X −10 jog 10 mm each way", `X${x0} -> X${x10} -> X${xBack}`, Math.abs(x10 - x0 - 10) < 0.01 && Math.abs(xBack - x0) < 0.01);
    await click("document.getElementById('verify-thermistors')");
    await waitFor("document.querySelector('.verify-table tbody tr')", 10000);
    expect("thermistors read (M802)", await evaluate("document.querySelector('.verify-table tbody')?.textContent"),
      /\d+ \u03a9/.test(await evaluate("document.querySelector('.verify-table tbody')?.textContent || ''")));
    // The voltage at the ADC pin and the reference of the ADC (the simulator measures its 3.3 V)
    const adcCell = await evaluate("document.querySelector('.verify-table tbody tr td:nth-child(4)')?.textContent || ''");
    expect("the ADC pin voltage and the measured reference (M802 vadc, vref)", adcCell, /^\d\.\d{3} V \/ 3\.300 V \(measured\)$/.test(adcCell));
    // The calibration assistant (the i of the heaters): the resistance unplugged 10 % below the
    // reading gives a pull-up 10 % lower, set for both heaters (the same resistor)
    await click("document.getElementById('verify-thermistor-help')");
    await waitFor("document.getElementById('thermistor-dialog')", 3000);
    const thermReading = await evaluate("document.getElementById('thermistor-reading')?.textContent || ''");
    const [, readOhms, readPullUp] = thermReading.match(/reads (\d+) \u03a9 \(.*?\) with a (\d+) \u03a9 pull-up/) || [];
    expect("the assistant shows the reading of the hot-end", thermReading, !!readOhms && /^Hot-end: /.test(thermReading));
    await setValue("document.getElementById('thermistor-value')", `${Math.round(readOhms * 0.9)}`);
    await waitFor("document.getElementById('thermistor-advice')", 3000);
    const advice = await evaluate("document.getElementById('thermistor-advice')?.textContent || ''");
    const [, newPullUp] = advice.match(/Use a (\d+) \u03a9 pull-up/) || [];
    expect("a resistance 10 % below: a pull-up 10 % lower", `${readPullUp} -> ${advice}`, !!newPullUp && Math.abs(newPullUp - readPullUp * 0.9) <= 2);
    await click("document.getElementById('thermistor-set-all')");
    await sleep(200);
    const setNote = await evaluate("document.querySelector('#thermistor-dialog .verify-note')?.textContent || ''");
    const pullUps = await evaluate(`(() => { const o = JSON.parse(localStorage.getItem('${CURRENT_KEY}') || '{}').overrides || {};
      return [o.HOT_END_THERM_PULL_UP_RESISTANCE, o.HOT_BED_THERM_PULL_UP_RESISTANCE].join(' '); })()`);
    expect("set in the configuration for both heaters", `${setNote} [${pullUps}]`,
      /HOT_BED_THERM_PULL_UP_RESISTANCE, HOT_END_THERM_PULL_UP_RESISTANCE = \d+ set in the configuration/.test(setNote) && pullUps === `${newPullUp} ${newPullUp}`);
    // The voltage at the thermistor: nothing at or above the supply. The supply: the reference the
    // board measured (3.3 V) agrees, nothing to change. Choosing never moves the choices (U11)
    const choiceTop = "Math.round(document.getElementById('thermistor-by-supply').getBoundingClientRect().top)";
    const topBefore = await evaluate(choiceTop);
    await click("document.getElementById('thermistor-by-voltage')");
    await setValue("document.getElementById('thermistor-value')", "3,4");
    await sleep(200);
    const refused = await evaluate("document.getElementById('thermistor-result')?.textContent || ''");
    expect("a voltage above the supply is refused, the supply asked", refused,
      /cannot be right/.test(refused) && (await evaluate("!!document.getElementById('thermistor-supply')")));
    await click("document.getElementById('thermistor-by-supply')");
    await setValue("document.getElementById('thermistor-value')", "3.300");
    await sleep(200);
    const supplyAdvice = await evaluate("document.getElementById('thermistor-advice')?.textContent || ''");
    expect("the supply agrees with the measured reference: keep the pull-up", supplyAdvice, /^Keep the pull-up/.test(supplyAdvice));
    const topAfter = await evaluate(choiceTop);
    expect("the choices stay where they were (U11)", `${topBefore} -> ${topAfter}`, topBefore === topAfter);
    await shot("09d1-thermistor-assistant");
    await click("document.querySelector('#thermistor-dialog .modal-head button')");
    await sleep(200);
    expect("the assistant closes", await evaluate("!!document.getElementById('thermistor-dialog')"), !(await evaluate("!!document.getElementById('thermistor-dialog')")));
    await shot("09d-verify");
    // The speed test: a target speed (its speeds never above the maxima of the board, read with
    // M503), any acceleration and jerk, E computed; the limits of the board back after the test,
    // then kept on the board (M500) when asked
    await waitFor(idle, 10000);
    await setValue("document.getElementById('verify-speed-profile')", "high");
    await sleep(200);
    // The maxima of X and Y (the board may differ from the configuration: M203 X123 above)
    const caps = await evaluate("[...document.querySelectorAll('#section-speed .verify-dyn-cap')].map(c => c.textContent.replace(/[^\\d.]/g, '')).join(' ')");
    const [cap, capY] = caps.split(" ");
    const speedsNow = () => evaluate("['x', 'y'].map(a => document.getElementById(`verify-dyn-${a}-speed`).value).join(' ')");
    const high = await speedsNow();
    expect("a target speed: the speeds within the maxima of the board, X and Y linked", `${high} (≤ ${caps})`,
      !!cap && high.split(" ").every((v, i) => Number(v) <= Number(caps.split(" ")[i])) && (await evaluate("document.getElementById('verify-dyn-linked').checked")));
    await setValue("document.getElementById('verify-dyn-x-speed')", "100000");
    await sleep(200);
    const speeds = await speedsNow();
    expect("a speed above the maximum is capped, each axis by its own, X and Y together, the profile custom", `${speeds} (≤ ${caps})`,
      speeds === `${cap} ${capY}` && (await evaluate("document.getElementById('verify-speed-profile').value")) === "custom");
    await setValue("document.getElementById('verify-dyn-x-accel')", "1234");
    const e = await evaluate("[...document.querySelectorAll('.verify-dyn-auto .verify-dyn-value')].map(v => v.textContent).join(' / ')");
    expect("E computed from X and Y (read-only)", e, /^[\d.]+ \/ [\d.]+ \/ [\d.]+$/.test(e) && !(await evaluate("!!document.querySelector('.verify-dyn-auto input')")));
    await evaluate("document.getElementById('section-speed').scrollIntoView({ block: 'start' })");
    await sleep(300);
    await shot("09d2-verify-speed");
    await click("document.getElementById('verify-speed-50')");
    await waitFor("!!document.querySelector('.verify-running')", 5000);
    await waitFor(idle, 120000);
    const tried = (await consoleText()).split("M503").pop();
    // The feed rate of the X sides at 50%, as the studio writes it (gcode_number)
    const half = (Number(cap) * 30).toFixed(4).replace(/0+$/, "").replace(/\.$/, "");
    expect("speed test with the values tried (X, Y, Z), then the board limits back", tried.split("\n").filter(l => /M203|M201|M800/.test(l)).join(" / "),
      /M201 X1234 Y1234 Z[\d.]+/.test(tried) && /M800 X[\d.]+ Y[\d.]+ Z[\d.]+/.test(tried) && !/^> ?M203/m.test(tried)
        && tried.includes(` F${half}\n`) && (tried.match(/G1 Z[\d.]+ F\d+/g) || []).length >= 7
        && /M201 X(?!1234 )[\d.]+ Y[\d.]+ Z[\d.]+/.test(tried.split("M400").pop()));
    await click(`${byText("#section-speed button", "Smooth")}`);
    await waitFor("!!document.getElementById('verify-speed-keep')", 3000);
    await click("document.getElementById('verify-speed-keep')");
    await waitFor(idle, 15000);
    const kept = (await consoleText()).split("M400").pop();
    expect("the limits kept with E computed (M201, M800, M203 E, M500)", kept.split("\n").filter(l => /M20[13]|M800|M500/.test(l)).join(" / "),
      /M201 X1234 Y1234 Z[\d.]+ E[\d.]+/.test(kept) && /M800 X[\d.]+ Y[\d.]+ Z[\d.]+ E[\d.]+/.test(kept) && /^> ?M203 E[\d.]+$/m.test(kept) && /M500/.test(kept));
    // Cancel while the speed test runs: a quick stop (M410) past the queue, the machine kept on (no
    // Resume), the limits of the board sent back once the replies are in step again
    await waitFor(idle, 10000);
    await click("document.getElementById('verify-speed-50')");
    await waitFor("!!document.getElementById('verify-cancel')", 5000);
    await sleep(700);
    await click("document.getElementById('verify-cancel')");
    await waitFor(idle, 20000);
    const speedNote = await evaluate("document.querySelector('#section-speed .verify-note')?.textContent || ''");
    const afterCancel = (await consoleText()).split("M410").pop();
    expect("Cancel stops what runs (M410), the machine on, the limits back", `${speedNote} / ${afterCancel.split("\n").slice(0, 10).join(" / ")}`,
      (await consoleText()).includes("M410") && /Cancelled/.test(speedNote) && !(await evaluate("!!document.getElementById('verify-resume')"))
        && /M201 X[\d.]+ Y[\d.]+/.test(afterCancel) && !/Printer halted/.test(afterCancel));
    await shot("09d3-verify-cancelled");
    // STOP while the speed test runs: everything halts at once, then resume and the queue is in step
    await waitFor(idle, 10000);
    await click("document.getElementById('verify-speed-50')");
    await waitFor("!!document.querySelector('.verify-running')", 5000);
    await sleep(700);
    await click("document.getElementById('verify-stop')");
    await waitFor("document.getElementById('verify-resume')", 5000);
    await sleep(1500);
    const halted = await consoleText();
    expect("STOP halts the machine (M112)", halted.split("\n").slice(-12).join(" / "), /M112/.test(halted) && /kill\(\) called|Printer halted/.test(halted));
    expect("no move allowed after STOP", await evaluate("document.getElementById('verify-move-X').disabled && document.getElementById('verify-speed-50').disabled"),
      await evaluate("document.getElementById('verify-move-X').disabled && document.getElementById('verify-speed-50').disabled"));
    await shot("09e-verify-stopped");
    await click("document.getElementById('verify-resume')");
    await waitFor(idle, 10000);
    // In step again: the thermistors read anew get their own reply
    const m802 = async () => ((await consoleText()).match(/echo:M802 T/g) || []).length;
    const before = await m802();
    await click("document.getElementById('verify-thermistors')");
    await waitFor(idle, 10000);
    await sleep(300);
    expect("after resume the replies are in step", `${before} -> ${await m802()}`, (await m802()) > before && !(await evaluate("!!document.querySelector('#section-heaters .field-error.verify-note')")));
    // The leveling (no bed mesh in this build: "Leveling"), with a homing of its own: G28 parks the
    // head at the start of the X/Y travel (the firmware). With a probe, the corners probed (G30)
    // before the tramming; the tramming last, without the mesh check
    const leveling = await evaluate("document.querySelector('#section-leveling h2')?.textContent");
    const levelSteps = await evaluate("[...document.querySelectorAll('#section-leveling .verify-step-n')].map(n => n.textContent).join('')");
    const lastLevelStep = await evaluate("[...document.querySelectorAll('#section-leveling .verify-step-body > p:first-child')].pop()?.textContent || ''");
    expect("the leveling section (no mesh: Leveling), the corners probed with a probe, the tramming its last step",
      `${leveling} · steps ${levelSteps} · last: ${lastLevelStep.slice(0, 40)}`,
      leveling === "5. Leveling" && levelSteps === (hasProbe ? "1234" : "123")
        && (await evaluate("!!document.getElementById('verify-corners-probe')")) === hasProbe
        && /tramming/.test(lastLevelStep) && !(await evaluate("!!document.getElementById('verify-tram-mesh')")));
    await click("document.getElementById('verify-level-home')");
    await waitFor(idle, 60000);
    const parked = await evaluate("document.querySelector('#section-leveling .mono')?.textContent || ''");
    expect("G28 parks X and Y at the start of their travel", `${parked} / ${(await consoleText()).split("\n").slice(-6).join(" / ")}`, /^X0 Y0 Z/.test(parked));
    // The tramming with the paper: the nozzle at each corner, the Z where the paper drags recorded.
    // The first corner 0.1 high (the paper drags at Z +0.1): its knob turns counter-clockwise 0.2
    // turn (an M3 screw whose knob raises the bed clockwise), the bed down 0.1 mm, the next corner
    // the reference
    const tramStep = "[...document.querySelectorAll('#section-leveling .verify-step')].pop()";
    for (const n of [1, 2, 3, 4]) {
      await click(`[...${tramStep}.querySelectorAll('button')].find(b => b.textContent === '${n}')`);
      await waitFor(idle, 60000);
      if (n === 1) {
        await click(`[...${tramStep}.querySelectorAll('button')].find(b => b.textContent === 'Z +0.1')`);
        await waitFor(idle, 20000);
      }
      await click("document.getElementById('verify-tram-drags')");
      await waitFor(idle, 10000);
    }
    const tram = await evaluate("[...document.querySelectorAll('#verify-tram-corners tbody tr')].map(r => r.textContent).join(' | ')");
    const knobs = await evaluate("[...document.querySelectorAll('#verify-paper-screws tbody tr')].map(r => r.textContent).join(' | ')");
    expect("the tramming with the paper: the Z at each corner, which knob and how much", `${tram} // ${knobs}`,
      /^1 front left \(X\S+ Y\S+\)\+0\.10/.test(tram) && /counter-clockwise 0\.20 turn \(70°\): the bed down 0\.1 mm/.test(knobs)
        && (knobs.match(/reference/g) || []).length === 1 && (knobs.match(/✓/g) || []).length === 2);
    // With a probe: the corners probed too (G30), the bed the probe measures at each one beside the
    // paper (a flat bed in the simulator: about 0), each probe without a raise first after the
    // first one (the nozzle is left the deploy clearance above the bed)
    if (hasProbe) {
      await click("document.getElementById('verify-tram-probe')");
      await waitFor(idle, 120000);
      const head = await evaluate("[...document.querySelectorAll('#verify-tram-corners thead th')].map(h => h.textContent).join('|')");
      const probed = await evaluate("[...document.querySelectorAll('#verify-tram-corners tbody tr')].map(r => r.children[2]?.textContent || '').join('|')");
      const summary = await evaluate("document.getElementById('verify-tram-probe-summary')?.textContent || ''");
      const g30s = ((await consoleText()).match(/G30 X/g) || []).length;
      expect("the tramming corners probed (G30): the bed at each one beside the paper", `${head} // ${probed} // ${summary} // ${g30s} G30`,
        /Bed \(G30\)/.test(head) && probed.split("|").length === 4 && probed.split("|").every(v => /^[+-]0\.0[0-9]{2}/.test(v))
          && /The probe: the bed/.test(summary) && g30s >= 4);
    }
    // The MCU bench: only in the advanced view with motion-metrics or mcu-bench
    expect("no MCU bench without its features", await evaluate("!!document.getElementById('section-mcu')"), !(await evaluate("!!document.getElementById('section-mcu')")));
    if (!(await evaluate("document.getElementById('advanced-toggle').checked"))) await click("document.getElementById('advanced-toggle')");
    const benchFeatures = ["motion-metrics", "mcu-bench"];
    const setBenchFeatures = async (on) => {
      await evaluate("location.hash = '#/features'");
      await waitFor("document.getElementById('feature-motion-metrics') && document.getElementById('feature-mcu-bench')", 10000);
      for (const f of benchFeatures) {
        if ((await evaluate(`document.querySelector('#feature-${f} input').checked`)) !== on) await click(`document.querySelector('#feature-${f} input')`);
      }
      await sleep(300);
      await evaluate("location.hash = '#/verify'");
      await waitFor("document.getElementById('verify-stop')", 10000);
      await waitFor(idle, 15000);
    };
    await setBenchFeatures(true);
    await waitFor("document.getElementById('section-mcu')", 10000);
    const mcuTitle = await evaluate("document.querySelector('#section-mcu h2')?.textContent");
    expect("the MCU bench with its features, in the advanced view", mcuTitle, mcuTitle === "9. MCU performance");
    await click("document.getElementById('verify-mcu-home')");
    await waitFor(idle, 60000);
    await click("document.getElementById('verify-mcu-run')");
    await waitFor("!!document.querySelector('.verify-running')", 5000);
    const benched = await waitFor("!!document.getElementById('verify-mcu-verdict') || !!document.querySelector('#section-mcu .field-error.verify-note')", 240000);
    const verdict = await evaluate("document.getElementById('verify-mcu-verdict')?.textContent || document.querySelector('#section-mcu .verify-note')?.textContent || ''");
    const rows = await evaluate("[...document.querySelectorAll('#verify-mcu-report tr')].map(r => r.textContent).join(' | ')");
    const benchLog = (await consoleText()).split("M800 S0").pop();
    expect("the MCU bench: the moves without extruding, then its verdict and figures", `${verdict} / ${rows}`,
      benched && /The MCU/.test(verdict) && /X step rate/.test(rows) && /Step interrupt/.test(rows) && /Planner/.test(rows)
        && /> ?M801/.test(benchLog) && !/^> ?G1 [^\n]*E/m.test(benchLog));
    await evaluate("document.getElementById('section-mcu').scrollIntoView({ block: 'start' })");
    await sleep(300);
    await shot("09f-verify-mcu");
    await setBenchFeatures(false);
    expect("no MCU bench once its features are off", await evaluate("!!document.getElementById('section-mcu')"), !(await evaluate("!!document.getElementById('section-mcu')")));
    // Disconnect, beside the STOP
    expect("the head button disconnects while connected", await evaluate("document.getElementById('verify-disconnect').textContent"), await evaluate("document.getElementById('verify-disconnect').textContent.trim() === 'Disconnect'"));
    await click("document.getElementById('verify-disconnect')");
    await waitFor("document.getElementById('verify-stop').disabled && !document.getElementById('verify-disconnect').disabled", 5000);
    expect("disconnected from the head, the button connects", await evaluate("document.getElementById('verify-disconnect').textContent"),
      await evaluate("document.getElementById('verify-stop').disabled && document.getElementById('verify-disconnect').textContent.trim() === 'Connect'"));
    // And connects again from the head
    await click("document.getElementById('verify-disconnect')");
    await waitFor("!document.getElementById('verify-stop').disabled", 15000);
    await waitFor(idle, 15000);
    expect("connected again from the head", await evaluate("document.getElementById('verify-disconnect').textContent"), await evaluate("document.getElementById('verify-disconnect').textContent.trim() === 'Disconnect'"));
    await click("document.getElementById('verify-disconnect')");
    await waitFor("document.getElementById('verify-stop').disabled", 5000);
  }

  // 7d. The calibration tests against the simulator: the test profile (the configuration has
  // pressure advance and input shaping, the simulator's firmware does not), the board check before a
  // print, a validation of the retraction without the firmware's, with volumetric E words,
  // cancelled at its first retraction, and a max flow above the M200 L the board takes
  if (simPath) {
    await evaluate("location.hash = '#/tests'");
    await waitFor("document.getElementById('section-profile') && document.getElementById('tests-disconnect')", 10000);
    const first = await evaluate("document.querySelector('.sections > section')?.id");
    expect("the test profile first", first, first === "section-profile");
    await click("document.getElementById('tests-disconnect')");
    await waitFor("!document.getElementById('tests-stop').disabled", 15000);
    const ready = "document.querySelector('.verify-status')?.textContent.includes('Ready') && !document.getElementById('tests-read-board').disabled";
    await waitFor(ready, 15000);
    await click("document.getElementById('tests-read-board')");
    await waitFor("![...document.querySelectorAll('#section-profile tbody tr')].some(r => r.cells[2].textContent.includes('Not read'))", 15000);
    const boardColumn = await evaluate("[...document.querySelectorAll('#section-profile tbody tr')].map(r => r.cells[2].textContent).join(' | ')");
    // (the layer fan, last, is not in M503)
    expect("the board's settings: no pressure advance nor input shaping in its firmware", boardColumn,
      /^Its firmware lacks it \| M200 S1 D1\.75 L0 \| M207 S[\d.]+ F[\d.]+ Z[\d.]+ \| Its firmware lacks it \| Not reported \(M503\)$/.test(boardColumn)
        && (await evaluate("document.querySelectorAll('#section-profile tbody .field-error').length")) === 2);
    await evaluate("document.getElementById('section-profile').scrollIntoView({ block: 'start' })");
    await sleep(300);
    await shot("09g-tests-profile");
    const boardErrors = "[...document.querySelectorAll('#section-flow .field-error:not(.verify-note)')].map(e => e.textContent).join(' | ')";
    const flowCheck = await evaluate(boardErrors);
    expect("the board check: what the profile takes and the board lacks", flowCheck, /M900/.test(flowCheck) && /M593/.test(flowCheck));
    await click("document.getElementById('tests-flow-print')");
    await waitFor("[...document.querySelectorAll('#section-flow .verify-note')].some(n => n.textContent.includes('M900'))", 15000);
    expect("not printed: the firmware lacks it", await evaluate("document.querySelector('#section-flow .verify-note')?.textContent"),
      !(await evaluate("!!document.getElementById('tests-cancel')")) && !simSent.join("").includes("M140 S60"));
    // Left out of the profile: no error, the pressure advance test not available
    for (const f of ["pressure-advance", "input-shaping", "firmware-retraction"]) await click(`document.getElementById('tests-profile-${f}')`);
    await sleep(300);
    expect("left out: no board error, the failure of the print cleared", (await evaluate(boardErrors)) || "(none)",
      !(await evaluate("!!document.querySelector('#section-flow .field-error')")));
    expect("the pressure advance test needs it in the profile", await evaluate("document.querySelector('#section-pressure-advance .field-error')?.textContent"),
      /test profile leaves Pressure advance out/.test(await evaluate("document.querySelector('#section-pressure-advance .field-error')?.textContent || ''")));
    expect("the retraction of the test settings without the firmware's", await evaluate("!!document.getElementById('tests-retract')"), await evaluate("!!document.getElementById('tests-retract')"));
    const validation = await evaluate("document.querySelector('#tests-retraction-validation')?.textContent || ''");
    expect("the retraction validation: the test settings", validation, /A single result at 1 mm at 35 mm\/s, from the test settings\./.test(validation));
    await evaluate("document.getElementById('tests-retraction-validation').scrollIntoView({ block: 'center' })");
    await sleep(300);
    await shot("09h-tests-validation");
    const sentBefore = simSent.length;
    await click("document.getElementById('tests-retraction-validate')");
    await waitFor("document.querySelector('.verify-running')?.textContent.includes('Retraction: validation')", 15000);
    // Volumetric E words: 1 mm of 1.75 mm filament is 2.4053 mm³, given back before the purge
    let retracted = null;
    for (let i = 0; i < 900 && !retracted; i++) {
      const sent = simSent.slice(sentBefore).join("");
      if (/^G1 E2\.4053 F2100$/m.test(sent)) retracted = sent;
      else await sleep(100);
    }
    const sent = retracted || simSent.slice(sentBefore).join("");
    expect("the validation streams: volumetric E, E-move retractions, nothing the board lacks", sent.split("\n").filter((l) => /^M(200|900|593)|^G1[0-1]\b|^G1 E/.test(l)).join(" · "),
      !!retracted && /^M200 S1 D1\.75$/m.test(sent) && /^G1 E-2\.4053 F2100$/m.test(sent) && !/^M900|^M593|^G10/m.test(sent));
    // While it prints: a spinner in its title and at its entry of the index (none elsewhere)
    const spinners = "[...document.querySelectorAll('#section-retraction .panel-head .spinner, .section-index a[href$=\"/retraction\"] .spinner')].length + '/' + document.querySelectorAll('.spinner').length";
    expect("printing: a spinner in the title and in the index", await evaluate(spinners), (await evaluate(spinners)) === "2/2");
    await click("document.getElementById('tests-cancel')");
    await waitFor("[...document.querySelectorAll('#tests-retraction-validation .verify-note')].some(n => n.textContent.includes('Cancelled'))", 30000);
    const cancelled = simSent.slice(sentBefore).join("").split("M410").pop();
    expect("cancelled: stopped, off, the board's settings back", cancelled.trim().split("\n").join(" · "),
      /M104 S0/.test(cancelled) && /M140 S0/.test(cancelled) && /M221 S100/.test(cancelled) && /M200 S1 D1\.75/.test(cancelled));
    // Before that: the probe stowed (with one), Z raised 10 mm, the bed presented (X min, Y max)
    const park = /(M402\n)?G91\nG0 Z10 F600\nG90\nG0 X[\d.]+ Y[\d.]+ F\d+\n/.exec(cancelled);
    expect("cancelled: Z raised and the bed presented before turning off", park?.[0].trim().split("\n").join(" · ") ?? "(none)",
      !!park && park.index < cancelled.indexOf("M104 S0"));
    expect("stopped: no spinner", await evaluate(spinners), (await evaluate(spinners)) === "0/0");
    // Marked done: a check in the index, kept for the machine; then not done again
    await click("document.getElementById('tests-done-retraction')");
    await sleep(200);
    const doneMark = await evaluate("document.querySelector('.section-index a[href$=\"/retraction\"] .count')?.textContent ?? ''");
    const kept = await evaluate(`Object.values(JSON.parse(localStorage.getItem('${CURRENT_KEY.replace(/current$/, "print-tests")}') || '{}')).some(t => (t.done || []).includes('retraction'))`);
    expect("a test marked done: a check in the index, kept", `${doneMark} ${kept}`,
      doneMark === "\u2713" && kept && (await evaluate("document.getElementById('section-retraction').classList.contains('verify-section-done')")));
    await click("document.getElementById('tests-done-retraction')");
    await sleep(200);
    await evaluate("document.getElementById('tests-retraction-validation').scrollIntoView({ block: 'center' })");
    await sleep(300);
    await shot("09i-tests-cancelled");
    // The max flow above what M200 L takes (20 mm³/s by default): no M200 L, the maximum raised in the
    // configuration instead. The board, still on its build, refuses the L (`echo:?…`, then `ok`):
    // reported as a failure, and not stored
    const flowOutcome = "[...document.querySelectorAll('#section-max-flow .tests-outcome button')]";
    const flowButtons = `${flowOutcome}.map(b => b.textContent.trim()).join(' | ')`;
    await evaluate("(() => { const s = document.getElementById('tests-max-flow-best'); s.value = '8'; s.dispatchEvent(new Event('change', { bubbles: true })); })()");
    await sleep(300);
    const above = await evaluate(flowButtons);
    expect("max flow 22 mm³/s: no M200 L, the maximum raised in the configuration", above,
      !/M200 L/.test(above) && /VOLUMETRIC_EXTRUDER_LIMIT_MAX = 22/.test(above));
    await click(`${flowOutcome}.find(b => b.textContent.includes('VOLUMETRIC_EXTRUDER_LIMIT_MAX'))`);
    await waitFor(`/M200 L22/.test(${flowButtons})`, 5000);
    const sentApply = simSent.length;
    await click(`${flowOutcome}.find(b => b.textContent.includes('M200 L22'))`);
    await waitFor("!!document.querySelector('#section-max-flow .tests-outcome .verify-note')", 10000);
    const refused = await evaluate("document.querySelector('#section-max-flow .tests-outcome .verify-note').textContent");
    expect("the board's build refuses L22: a failure, not stored", `${refused} [sent: ${simSent.slice(sentApply).join("").trim().split("\n").join(" · ")}]`,
      /M200 L22: L value out of range \(0-20\)/.test(refused)
        && !!(await evaluate("document.querySelector('#section-max-flow .tests-outcome .field-error')"))
        && simSent.slice(sentApply).join("").includes("M200 L22") && !simSent.slice(sentApply).join("").includes("M500"));
    await evaluate("document.getElementById('section-max-flow').querySelector('.tests-outcome').scrollIntoView({ block: 'center' })");
    await sleep(300);
    await shot("09j-tests-max-flow-refused");
    // The layer fan in the test profile: taken, the fan of the test settings; left out, the bridges
    // at different fan speeds are refused (all alike without the fan)
    const fanConfig = await evaluate("document.getElementById('tests-profile-layer-fan')?.closest('tr')?.cells[1].textContent || ''");
    expect("the layer fan in the test profile: the fan of the test settings", fanConfig, /^\d+% from the second layer/.test(fanConfig));
    await evaluate("(() => { const s = document.getElementById('tests-bridging-variable'); s.value = 'bridge-fan'; s.dispatchEvent(new Event('change', { bubbles: true })); })()");
    await sleep(300);
    const bridgeError = "document.querySelector('#section-bridging .field-error')?.textContent || ''";
    const fanTaken = await evaluate(bridgeError);
    expect("the bridge fan with the layer fan taken: printable", fanTaken || "(no error)", !fanTaken && !(await evaluate("document.getElementById('tests-bridging-print').disabled")));
    await click("document.getElementById('tests-profile-layer-fan')");
    await sleep(300);
    const fanLeftOut = await evaluate(bridgeError);
    expect("the layer fan left out: the bridge fan refused", fanLeftOut,
      /leaves the layer fan out/.test(fanLeftOut) && (await evaluate("document.getElementById('tests-bridging-print').disabled")));
    await evaluate("document.getElementById('section-bridging').scrollIntoView({ block: 'start' })");
    await sleep(300);
    await shot("09k-tests-fan-left-out");
    await click("document.getElementById('tests-profile-layer-fan')");
    for (const f of ["pressure-advance", "input-shaping", "firmware-retraction"]) await click(`document.getElementById('tests-profile-${f}')`);
    await click("document.getElementById('tests-disconnect')");
    await waitFor("document.getElementById('tests-stop').disabled", 5000);
  }

  // Nothing moves under the pointer: toggles and edits that add content above the touched element (a
  // warning at the top, a note in its panel) keep it in place on screen, and the header keeps its
  // height. Checked without the browser's scroll anchoring (as Safari), the stricter case
  // An FDM configuration as the purpose step leaves it (the board feature alone has no motion)
  const fdm = { board: "skr_mini_e3_v3", profile: "skr_mini_e3_v3", purpose: "fdm",
    extra_features: ["with-motion", "with-motion-stepper", "with-x-axis", "with-y-axis", "with-z-axis", "with-e-axis",
      "with-hot-end", "with-hot-bed", "with-fan-layer", "with-motion-cartessian-kinematics"] };
  const place = (sel) => evaluate(`(() => { const el = ${sel}; return el ? { top: Math.round(el.getBoundingClientRect().top),
    head: Math.round(document.querySelector('.topbar').getBoundingClientRect().height) } : null })()`);
  const stays = async (label, hash, sel, targetSel, act) => {
    await evaluate(`localStorage.setItem('${CURRENT_KEY}', ${JSON.stringify(JSON.stringify(fdm))}); location.hash = '${hash}'`);
    await send("Page.reload", {});
    await waitFor(`${targetSel} !== null`);
    await sleep(600);
    await evaluate(`(() => { const s = document.getElementById('scroller'); s.style.overflowAnchor = 'none';
      s.scrollTop += ${targetSel}.getBoundingClientRect().top - s.getBoundingClientRect().top - 300; })()`);
    await sleep(300);
    const before = await place(targetSel);
    await act(sel);
    await sleep(800);
    const after = await place(targetSel);
    expect(`stays in place: ${label}`, { before, after }, before && after && Math.abs(after.top - before.top) <= 2 && after.head === before.head);
  };
  const typeInto = async (sel, text) => {
    await mouseClick(sel);
    await evaluate(`${sel}.select()`);
    await send("Input.insertText", { text });
    await send("Input.dispatchKeyEvent", { type: "keyDown", key: "Enter", code: "Enter", windowsVirtualKeyCode: 13 });
    await evaluate(`${sel}.dispatchEvent(new Event('change', { bubbles: true }))`);
  };
  await stays("a tool feature", "#/features", "document.querySelector('#feature-with-coolant input')", "document.getElementById('feature-with-coolant')", mouseClick);
  await stays("the precision", "#/features/precision", "document.querySelector('#precision-float-point-f64-impl .choice-title')", "document.getElementById('precision-float-point-f64-impl')", mouseClick);
  await stays("a queue size that adds a RAM note above", "#/parameters", "document.getElementById('param-U_SEGMENT_QUEUE_SIZE-input')", "document.getElementById('param-U_SEGMENT_QUEUE_SIZE')", (sel) => typeInto(sel, "200"));
  await stays("a value that adds a warning in its panel", "#/parameters", "document.getElementById('param-DEFAULT_MAX_SPEED_PS-x')", "document.getElementById('param-DEFAULT_MAX_SPEED_PS')", (sel) => typeInto(sel, "900"));

  // PWA: service worker control, manifest, then offline reload. A debug build (tens of MB of wasm)
  // cannot be precached by the headless browser: the worker never installs, and the offline checks
  // and the ones after them fail. Say why
  const wasmBytes = await evaluate("(async () => { const src = await (await fetch('./sw.js')).text(); const m = src.match(/\\.\\/[^\"]+_bg\\.wasm/); if (!m) return 0; const r = await fetch(m[0], { method: 'HEAD' }); return Number(r.headers.get('content-length') || 0); })()");
  if (wasmBytes > 20e6) {
    console.log(`! the wasm is ${(wasmBytes / 1e6).toFixed(1)} MB: a debug build. Build with \`trunk build --release\` for the service worker checks`);
  }
  await waitFor("navigator.serviceWorker && navigator.serviceWorker.controller !== null", 10000);
  expect("service worker in control", await evaluate("!!navigator.serviceWorker.controller"), await evaluate("!!navigator.serviceWorker.controller"));
  console.log("     caches:", await evaluate("(async () => { const k = await caches.keys(); const c = await caches.open(k[0]); return k.join(',') + ' entries=' + (await c.keys()).length })()"));
  const manifest = await send("Page.getAppManifest", {});
  expect("manifest errors", manifest?.errors ?? [], (manifest?.errors ?? []).length === 0);
  const installability = await send("Page.getInstallabilityErrors", {});
  expect("installability errors", installability?.installabilityErrors ?? [], (installability?.installabilityErrors ?? []).length === 0);

  await send("Network.emulateNetworkConditions", { offline: true, latency: 0, downloadThroughput: -1, uploadThroughput: -1 });
  await evaluate("location.hash = '#/kinematics'");
  await send("Page.reload", {});
  const offlineOk = await waitFor("document.querySelectorAll('.choice-card').length === 4", 10000);
  expect("offline reload renders the route", offlineOk, offlineOk);
  expect("offline badge", await evaluate("document.body.textContent.includes('Offline')"), await evaluate("document.body.textContent.includes('Offline')"));
  await send("Network.emulateNetworkConditions", { offline: false, latency: 0, downloadThroughput: -1, uploadThroughput: -1 });

  // Phone width
  await send("Emulation.setDeviceMetricsOverride", { width: 390, height: 844, deviceScaleFactor: 2, mobile: true });
  await evaluate("location.hash = '#/parameters/geometry'");
  await sleep(900);
  expect("no horizontal overflow at 390px", await evaluate("document.documentElement.scrollWidth"), (await evaluate("document.documentElement.scrollWidth")) <= 390);
  await shot("10-phone-parameters");
  await shot("11-phone-3d");
  await evaluate("location.hash = '#/review/build'");
  await sleep(900);
  expect("review & build: no horizontal overflow at 390px", await evaluate("document.documentElement.scrollWidth"), (await evaluate("document.documentElement.scrollWidth")) <= 390);
  if (withHelper) {
    const back = await waitFor("document.getElementById('helper-build')", 10000);
    expect("the helper reconnects once back online", back, back);
  }
  await shot("12-phone-build");

  // The phone layout: only on a phone (its user agent), whatever the width. The page and the 3D
  // schematic on two tabs, swiped between
  expect("a narrow window of a computer keeps the schematic in the header",
    await evaluate("!!document.querySelector('.topbar-schematic .schematic') && !document.querySelector('.app.phone')"),
    await evaluate("!!document.querySelector('.topbar-schematic .schematic') && !document.querySelector('.app.phone')"));
  const desktopUa = await evaluate("navigator.userAgent");
  const PHONE_UA = "Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/131.0.0.0 Mobile Safari/537.36";
  await send("Emulation.setUserAgentOverride", { userAgent: PHONE_UA });
  await send("Emulation.setTouchEmulationEnabled", { enabled: true, maxTouchPoints: 5 });
  await evaluate("location.hash = '#/board'");
  await send("Page.reload", {});
  const phoneOk = await waitFor("!!document.querySelector('.app.phone #scroller .card.board') && !!document.querySelector('#pane-3d .schematic-svg')", 10000);
  const phoneLayout = await evaluate(`JSON.stringify({ tabs: [...document.querySelectorAll('.phone-tab')].map(t => t.textContent.trim()),
    headerSchematic: !!document.querySelector('.topbar-schematic'), sizeSlider: getComputedStyle(document.querySelector('.schematic-size')).display })`);
  expect("phone: two tabs, the schematic in the second one", phoneLayout,
    phoneOk && /"tabs":\["Configuration","3D view"\]/.test(phoneLayout) && /"headerSchematic":false/.test(phoneLayout) && /"sizeSlider":"none"/.test(phoneLayout));
  const phoneTab = () => evaluate("document.querySelector('.app.phone')?.dataset.tab");
  const paneLeft = (id) => evaluate(`Math.round(document.getElementById(${JSON.stringify(id)}).getBoundingClientRect().left)`);
  expect("phone: starts on the page", `${await phoneTab()} @${await paneLeft("pane-config")}`, (await phoneTab()) === "0" && (await paneLeft("pane-config")) === 0);
  expect("phone: no horizontal overflow", await evaluate("document.documentElement.scrollWidth"), (await evaluate("document.documentElement.scrollWidth")) <= 390);
  // The browser pans the app and its page only up and down: sideways is the tabs' gesture, never
  // the browser's (a swipe back in the history)
  const panning = "[document.querySelector('.app'), document.getElementById('scroller')].map(e => e && getComputedStyle(e).touchAction).join('/')";
  expect("phone: the browser pans only up and down (sideways is the tabs' gesture)", await evaluate(panning), (await evaluate(panning)) === "pan-y pinch-zoom/pan-y pinch-zoom");
  await shot("13-phone-tab-page");
  // A swipe made of touch events, then the slide of the panes
  const swipe = async (x0, y0, x1, y1, steps = 8) => {
    await send("Input.dispatchTouchEvent", { type: "touchStart", touchPoints: [{ x: x0, y: y0 }] });
    for (let i = 1; i <= steps; i++) {
      await send("Input.dispatchTouchEvent", { type: "touchMove", touchPoints: [{ x: x0 + ((x1 - x0) * i) / steps, y: y0 + ((y1 - y0) * i) / steps }] });
      await sleep(16);
    }
    await send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
    await sleep(500);
  };
  const appUrl = await evaluate("location.href");
  await swipe(200, 640, 210, 300);
  expect("phone: a vertical swipe scrolls the page (the tab stays)", await phoneTab(), (await phoneTab()) === "0");
  // Right after a flick the page still glides: a touch then is the browser's (its moves cannot be
  // cancelled) and the app does not take it. Sideways, it never goes back in the history (Chrome's
  // overscroll navigation, on Linux, Windows and Android, takes a scroll nothing takes: it left the
  // app for the blank page). Only the touch-action stops it, not the overscroll-behavior
  await swipe(60, 560, 330, 565);
  expect("phone: a sideways swipe while the page glides stays in the app", `${await phoneTab()} ${await evaluate("location.href")}`,
    (await phoneTab()) === "0" && (await evaluate("location.href")) === appUrl);
  // The app's own swipes from here on: once the page stops
  await settled("document.getElementById('scroller')?.scrollTop");
  await swipe(60, 560, 330, 565);
  expect("phone: a swipe to the right on the first tab resists (the tab stays)", `${await phoneTab()} @${await paneLeft("pane-config")}`,
    (await phoneTab()) === "0" && (await paneLeft("pane-config")) === 0);
  await swipe(330, 560, 70, 570);
  expect("phone: a swipe to the left on the page shows the 3D tab", `${await phoneTab()} @${await paneLeft("pane-3d")}`,
    (await phoneTab()) === "1" && (await paneLeft("pane-3d")) === 0);
  expect("phone: the page is inert behind the 3D tab", await evaluate("document.getElementById('pane-config').inert"), await evaluate("document.getElementById('pane-config').inert"));
  await shot("14-phone-tab-3d");
  const drawing = () => evaluate("document.querySelector('#pane-3d .schematic-svg').innerHTML.slice(0, 3000)");
  const drawn = await drawing();
  await swipe(120, 420, 330, 430);
  expect("phone: a drag on the 3D drawing rotates it (the tab stays)", await phoneTab(), (await phoneTab()) === "1" && (await drawing()) !== drawn);
  await swipe(60, 22, 330, 26);
  expect("phone: a swipe to the right on the tabs goes back to the page", `${await phoneTab()} @${await paneLeft("pane-config")}`,
    (await phoneTab()) === "0" && (await paneLeft("pane-config")) === 0);
  await click("document.getElementById('tab-3d')");
  await sleep(500);
  expect("phone: the 3D tab", `${await phoneTab()} @${await paneLeft("pane-3d")}`, (await phoneTab()) === "1" && (await paneLeft("pane-3d")) === 0);
  await mouseClick("document.querySelector('#pane-3d .schematic-svg .sx-printable text')");
  await waitFor("location.hash.endsWith('DEFAULT_WORLD_SIZE_FU')");
  await sleep(800);
  expect("phone: a part of the schematic → its input, on the page", `${await phoneTab()} ${await evaluate("document.activeElement?.closest('[id]')?.id")}`,
    (await phoneTab()) === "0" && (await paneLeft("pane-config")) === 0 && (await evaluate("document.activeElement?.closest('[id]')?.id")) === "param-DEFAULT_WORLD_SIZE_FU");
  expect("phone: the tabs never scroll", await evaluate("document.querySelector('.pager').scrollLeft"), (await evaluate("document.querySelector('.pager').scrollLeft")) === 0);
  await shot("15-phone-schematic-link");
  // Back to the browser of a computer (still 390 px wide)
  await send("Emulation.setTouchEmulationEnabled", { enabled: false });
  await send("Emulation.setUserAgentOverride", { userAgent: desktopUa });
  await send("Page.reload", {});
  await waitFor("!!document.querySelector('.app') && !document.querySelector('.app.phone') && !!document.querySelector('.topbar-schematic')", 10000);
  expect("a computer pans every way (and keeps its swipe back in the history)", await evaluate(panning), (await evaluate(panning)) === "auto/auto");

  // Fine-grained features: the build names the board alone and the explicit kinematics
  await evaluate("location.hash = '#/review/build'");
  await waitFor("[...document.querySelectorAll('.code-block')].some(b => b.textContent.includes('--features'))", 10000);
  const buildCommand = await evaluate("[...document.querySelectorAll('.code-block pre')].map(p => p.textContent).find(t => t.includes('--features')) || ''");
  expect("fine-grained features in the build command", buildCommand.split('\n').pop(),
    buildCommand.includes("--features skr_mini_e3_v3,") && /with-motion-[a-z-]+-kinematics/.test(buildCommand) && !/skr_mini_e3_v3_(fdm|base)|cartessian-fdm/.test(buildCommand));
  // SD card: SPI and the SD over SPI come with it, read-only
  await evaluate("location.hash = '#/features'");
  await waitFor("document.getElementById('feature-with-sd-card')", 10000);
  if (!(await evaluate("document.querySelector('#feature-with-sd-card input').checked"))) await click("document.querySelector('#feature-with-sd-card input')");
  await sleep(300);
  expect("SD card: SPI required, read-only",
    await evaluate("[...['with-spi','sd-card-uses-spi']].map(f => f + ':' + document.querySelector('#feature-' + f + ' input')?.checked + '/' + document.querySelector('#feature-' + f + ' input')?.disabled).join(' ')"),
    await evaluate("['with-spi','sd-card-uses-spi'].every(f => { const i = document.querySelector('#feature-' + f + ' input'); return i && i.checked && i.disabled; })"));
  // The text of a card can be selected without picking the card
  await evaluate("location.hash = '#/board'");
  await waitFor("document.querySelectorAll('.card.board').length > 1");
  const picked = await evaluate(`(() => {
    const card = [...document.querySelectorAll('.card.board')].find(c => !c.classList.contains('selected'));
    const name = card.querySelector('.board-name');
    const range = document.createRange(); range.selectNodeContents(name);
    const sel = window.getSelection(); sel.removeAllRanges(); sel.addRange(range);
    card.click();
    const selectedText = sel.toString();
    const pickedIt = card.classList.contains('selected');
    sel.removeAllRanges();
    return JSON.stringify({ selectedText, pickedIt, userSelect: getComputedStyle(card).userSelect });
  })()`);
  expect("card text is selectable (a selection does not pick the card)", picked, /"pickedIt":false/.test(picked) && !/"userSelect":"none"/.test(picked));

  // The advanced view, the language, the precision warning, the links of the checks
  await send("Emulation.clearDeviceMetricsOverride");
  const setAdvanced = async (on) => {
    if ((await evaluate("document.getElementById('advanced-toggle').checked")) !== on) await click("document.getElementById('advanced-toggle')");
    await sleep(250);
  };
  await setAdvanced(false);
  await evaluate("location.hash = '#/features'");
  await waitFor("document.getElementById('feature-with-arcs')");
  const hiddenNow = await evaluate("['with-coolant','with-a-axis','with-motion-core','with-motion-broadcast','with-defmt','bypass-hotend'].filter(f => document.getElementById('feature-' + f))");
  expect("FDM on the SKR Mini: low-level features left for the advanced view", JSON.stringify(hiddenNow), hiddenNow.length === 0);
  // The step interrupt in RAM: never offered on its own on the SKR Mini (a single core), shown
  // read-only when the motion in RAM (a default of its profile) brings it in, in either view
  const isrInRam = `(() => {
    const row = document.getElementById('feature-step-isr-in-ram');
    const isr = row ? (row.querySelector('input.switch')?.disabled ? 'read-only' : 'free') : 'absent';
    return JSON.stringify({ isr, motion: document.getElementById('feature-motion-in-ram')?.classList.contains('on') ? 'on' : 'off' });
  })()`;
  const isrOk = (v) => v === '{"isr":"read-only","motion":"on"}' || v === '{"isr":"absent","motion":"off"}';
  const isrBasic = await evaluate(isrInRam);
  expect("SKR Mini: the step interrupt in RAM only with the motion in RAM, read-only", isrBasic, isrOk(isrBasic));
  expect("the E axis stays (an FDM axis)", await evaluate("!!document.getElementById('feature-with-e-axis')"), await evaluate("!!document.getElementById('feature-with-e-axis')"));
  expect("SKR Mini: one extruder, the choice locked", await evaluate("document.getElementById('extruders-picker')?.textContent"),
    await evaluate("document.getElementById('features-extruders')?.disabled === true && document.getElementById('features-extruders').value === '1'"));
  await setAdvanced(true);
  expect("the advanced view shows them", await evaluate("!!document.getElementById('feature-with-coolant')"), await evaluate("!!document.getElementById('feature-with-coolant') && !!document.getElementById('feature-with-motion-broadcast')"));
  const nativeOrMulticore = await evaluate("['with-motion-core','with-log','std','native','integration-test','s-plot-bin','wip-tests'].filter(f => document.getElementById('feature-' + f))");
  expect("never on the SKR Mini, not even advanced: multicore-only and native-only features", JSON.stringify(nativeOrMulticore), nativeOrMulticore.length === 0);
  const isrAdvanced = await evaluate(isrInRam);
  expect("SKR Mini, advanced: the step interrupt in RAM still not on its own", isrAdvanced, isrOk(isrAdvanced));
  await evaluate("location.hash = '#/features/glossary'");
  await waitFor("document.getElementById('glossary-use-with-probe')");
  expect("glossary: with-probe takes PA1 and TIM2", await evaluate("document.getElementById('glossary-use-with-probe')?.textContent"),
    await evaluate("(t => t.includes('PA1') && t.includes('TIM2'))(document.getElementById('glossary-use-with-probe')?.textContent || '')"));
  await evaluate("location.hash = '#/features'");
  await waitFor("document.querySelector('#feature-with-probe .glossary-link')");
  await click("document.querySelector('#feature-with-probe .glossary-link')");
  await sleep(500);
  expect("a feature links to its pins in the glossary", await evaluate("location.hash"), (await evaluate("location.hash")).includes("glossary"));
  // A feature the board does not build says so once (not again with its measured size), and one it
  // builds has no failure: the MKS Robin Nano V3.1, its I2C (not implemented) and its probe
  const mks = { board: "mks_robin_nano_v3_1", profile: "mks_robin_nano", purpose: "fdm" };
  await evaluate(`localStorage.setItem('${CURRENT_KEY}', ${JSON.stringify(JSON.stringify(mks))}); location.hash = '#/features'`);
  await send("Page.reload", {});
  await waitFor("document.getElementById('feature-with-i2c') && document.getElementById('feature-with-probe')");
  const i2cNotices = await evaluate("document.querySelectorAll('#feature-with-i2c .badge-error, #feature-with-i2c .cost-fail').length");
  expect("MKS V3.1: with-i2c does not build, said once", i2cNotices, i2cNotices === 1);
  const probeFails = await evaluate("document.querySelectorAll('#feature-with-probe .badge-error, #feature-with-probe .cost-fail').length");
  expect("MKS V3.1: with-probe builds", probeFails, probeFails === 0);
  // Two extruders (the MKS V3.1 drives two): the heaters of T1 in Parameters, its PID that of T0.
  // The FDM profile of the board (its base profile has no E axis nor hot end)
  const mksFdm = { board: "mks_robin_nano_v3_1", profile: "mks_robin_nano_fdm", purpose: "fdm" };
  await evaluate(`localStorage.setItem('${CURRENT_KEY}', ${JSON.stringify(JSON.stringify(mksFdm))}); location.hash = '#/features'`);
  await send("Page.reload", {});
  await waitFor("document.getElementById('features-extruders')", 10000);
  expect("MKS V3.1: up to two extruders", await evaluate("[...document.querySelectorAll('#features-extruders option')].map(o => o.value).join(',')"),
    (await evaluate("[...document.querySelectorAll('#features-extruders option')].map(o => o.value).join(',')")) === "1,2");
  await evaluate("location.hash = '#/parameters/heaters'");
  await waitFor("document.getElementById('param-HOT_END_PID_KP')", 10000);
  expect("the PIDs in Parameters, no T1 with one extruder", await evaluate("['HOT_END_PID_KP','HOT_BED_PID_KD','HOT_END_1_PID_KP'].map(n => n + ':' + !!document.getElementById('param-' + n)).join(' ')"),
    await evaluate("!!document.getElementById('param-HOT_BED_PID_KD') && !document.getElementById('param-HOT_END_1_PID_KP')"));
  await evaluate("location.hash = '#/features'");
  await waitFor("document.getElementById('features-extruders')", 10000);
  await evaluate("(s => { s.value = '2'; s.dispatchEvent(new Event('change', { bubbles: true })); })(document.getElementById('features-extruders'))");
  await sleep(300);
  await evaluate("location.hash = '#/parameters/heaters'");
  await waitFor("document.getElementById('param-HOT_END_1_PID_KP')", 10000);
  expect("two extruders: T1's heater, its PID that of T0", await evaluate("['HOT_END_PID_KP','HOT_END_1_PID_KP','HOT_END_1_THERM_BETA'].map(n => document.getElementById('param-' + n)?.value).join(' / ')"),
    await evaluate("document.getElementById('param-HOT_END_1_PID_KP').value === document.getElementById('param-HOT_END_PID_KP').value && /Hot end T1/.test(document.querySelector('#section-heaters')?.textContent || '')"));
  await evaluate(`localStorage.setItem('${CURRENT_KEY}', ${JSON.stringify(JSON.stringify(fdm))}); location.hash = '#/features'`);
  await send("Page.reload", {});
  await waitFor("document.getElementById('feature-with-arcs')");
  await setAdvanced(false);
  // The warning only with a demanding precision chosen; the badges of the cards always
  await evaluate("location.hash = '#/features/precision'");
  await waitFor("document.getElementById('precision-float-point-f32-impl')");
  await click("document.getElementById('precision-float-point-f32-impl')");
  await sleep(300);
  expect("precision: no warning with 32-bit float", await evaluate("document.getElementById('precision-warning')?.textContent ?? null"),
    !(await evaluate("!!document.getElementById('precision-warning')")) && (await evaluate("document.querySelectorAll('.choice-card.demanding .badge-warn').length")) === 2);
  await click("document.getElementById('precision-float-point-f64-impl')");
  await sleep(300);
  expect("precision: high-performance boards only", await evaluate("document.getElementById('precision-warning')?.textContent"),
    await evaluate("!!document.getElementById('precision-warning')"));
  await evaluate("location.hash = '#/review/checks'");
  await waitFor("document.querySelector('#section-checks .issue')", 10000);
  const fixes = await evaluate("[...document.querySelectorAll('#section-checks .issue-warn, #section-checks .issue-error')].map(i => !!i.querySelector('.issue-fix, .issue-discard'))");
  expect("every check error and warning links to its fix", JSON.stringify(fixes), fixes.length > 0 && fixes.every(Boolean));
  // An override of a parameter that no longer exists (renamed): the error discards it
  await evaluate(`(() => { const s = JSON.parse(localStorage.getItem('${CURRENT_KEY}')); s.overrides = { ...(s.overrides ?? {}), DEFAULT_PROBE_OFFSET_WU: { x: "1" } }; localStorage.setItem('${CURRENT_KEY}', JSON.stringify(s)); })()`);
  await send("Page.reload", {});
  await waitFor("document.querySelector('#section-checks .issue-discard')", 10000);
  expect("unknown parameter: discard instead of fix", await evaluate("document.querySelector('.issue-error[data-code=\"unknown-param\"] .issue-discard')?.dataset.param"),
    await evaluate("document.querySelector('.issue-error[data-code=\"unknown-param\"] .issue-discard')?.dataset.param === 'DEFAULT_PROBE_OFFSET_WU'"));
  await click("document.querySelector('.issue-discard')");
  await sleep(500);
  const staleLeft = await evaluate(`!!document.querySelector('[data-code="unknown-param"]') || 'DEFAULT_PROBE_OFFSET_WU' in (JSON.parse(localStorage.getItem('${CURRENT_KEY}')).overrides ?? {})`);
  expect("unknown parameter: discarded and saved", staleLeft, staleLeft === false);
  await click("document.querySelector('#section-checks .issue-warn .issue-fix, #section-checks .issue-error .issue-fix')");
  await sleep(500);
  expect("the fix link leads to the setting", await evaluate("location.hash"), (await evaluate("location.hash")) !== "#/review/checks");
  // Spanish, then back to English (the browser's language is the default)
  await setValue("document.getElementById('lang-picker')", "es");
  await sleep(500);
  const spanish = await evaluate("[...document.querySelectorAll('.step-label')].map(s => s.textContent).join(' | ')");
  expect("the app in Spanish", spanish, spanish.includes("Placa") && spanish.includes("Revisar y compilar") && (await evaluate("document.documentElement.lang")) === "es");
  await shot("12b-spanish");
  await setValue("document.getElementById('lang-picker')", "en");
  await sleep(500);
  expect("back in English", await evaluate("document.querySelector('.step-label').textContent"), (await evaluate("document.querySelector('.step-label').textContent")) === "Board");

  // RP2040 (last: it changes the configuration): the running printhor reboots into BOOTSEL over
  // WebUSB, through its reset interface (the fake device records the request)
  if (simPath) {
    await send("Emulation.clearDeviceMetricsOverride");
    await evaluate("location.hash = '#/board'");
    await waitFor("document.querySelectorAll('.card.board').length > 0");
    await click(`[...document.querySelectorAll('.card.board')].find(b => b.textContent.includes('SKR Pico'))`);
    await sleep(300);
    await evaluate("location.hash = '#/purpose'");
    await waitFor("document.querySelectorAll('.choice-card').length === 5");
    await click(byText(".choice-card", "FDM 3D printer"));
    await sleep(300);
    await evaluate("location.hash = '#/flash/console'");
    const button = await waitFor("document.getElementById('usb-bootsel')", 10000);
    await click("document.getElementById('usb-bootsel')");
    await waitFor("window.__usbLog.some((e) => e && e.request === 1)", 5000);
    const request = await evaluate("(() => { const s = window.__usbLog.find((e) => e && e.request === 1); return !!s && s.requestType === 'class' && s.recipient === 'interface' && s.index === 2 && s.value === 0 && window.__usbLog.includes('claim 2') })()");
    expect("RP2040: reboot into BOOTSEL over WebUSB", await evaluate("JSON.stringify(window.__usbLog)"), button && request);
    await shot("13-rp2040-bootsel");
  }

  // A real RP2040 flashed by the helper's picotool (opt-in: it replaces the firmware of the SKR
  // Pico plugged in): build skr_pico_v1_fdm, then "Flash over USB with the helper"
  if (withHelper && process.env.PICOTOOL_FLASH) {
    await send("Emulation.clearDeviceMetricsOverride");
    await evaluate("location.hash = '#/board'");
    await waitFor("document.querySelectorAll('.card.board').length > 0");
    await click(`[...document.querySelectorAll('.card.board')].find(b => b.textContent.includes('SKR Pico'))`);
    await sleep(300);
    await evaluate("location.hash = '#/purpose'");
    await waitFor("document.querySelectorAll('.choice-card').length === 5");
    await click(byText(".choice-card", "FDM 3D printer"));
    await sleep(300);
    await evaluate("location.hash = '#/review/build'");
    await waitFor("document.getElementById('helper-build') && !document.getElementById('helper-build').disabled", 20000);
    await click("document.getElementById('helper-build')");
    await waitFor("document.getElementById('build-state')?.textContent === 'Building'", 30000);
    await waitFor("document.getElementById('build-state')?.textContent !== 'Building'", 900000);
    await waitFor("(document.querySelector('.build-result')?.textContent || '').includes('loaded for flashing')", 60000);
    await evaluate("location.hash = '#/flash'");
    const flashButton = await waitFor("document.getElementById('picotool-load')", 10000);
    await click("document.getElementById('picotool-load')");
    await waitFor("document.querySelector('.picotool-result')", 180000);
    const result = await evaluate("document.querySelector('.picotool-result')?.textContent");
    expect("RP2040 flashed by the helper's picotool", result, flashButton && !!(await evaluate("document.querySelector('.picotool-result.ok')")));
    await evaluate("document.getElementById('picotool-flash').scrollIntoView()");
    await evaluate("document.querySelector('.picotool-log')?.setAttribute('open', '')");
    await sleep(300);
    await shot("14-rp2040-picotool");
  }

  // Import a Klipper configuration (header button): the board named in its comments and its
  // kinematics proposed, its pins against the board's (wired otherwise here: a BLTouch pulled down,
  // against the pull-up of the Robin Nano V1.2, the X driver UART on another pin), the dialog within
  // the window, then the configuration replaced
  await send("Emulation.clearDeviceMetricsOverride");
  const cfgPath = join(profile, "printer.cfg");
  writeFileSync(cfgPath, [
    "# Two Trees Sapphire Pro (Robin Nano 1.2)",
    "[printer]", "kinematics: corexy", "max_velocity: 130", "max_accel: 2500",
    "[stepper_x]", "step_pin: PE3", "dir_pin: !PE2", "enable_pin: !PE4", "microsteps: 16", "rotation_distance: 40",
    "endstop_pin: !PA15", "position_endstop: 0", "position_max: 235",
    "[stepper_y]", "step_pin: PE0", "dir_pin: !PB9", "enable_pin: !PE1", "microsteps: 16", "rotation_distance: 40",
    "endstop_pin: !PA12", "position_endstop: 0", "position_max: 235",
    "[stepper_z]", "step_pin: PB5", "dir_pin: !PB4", "enable_pin: !PB8", "microsteps: 16", "rotation_distance: 4",
    "endstop_pin: probe:z_virtual_endstop", "position_max: 235",
    "[extruder]", "step_pin: PD6", "dir_pin: PD3", "enable_pin: !PB3", "microsteps: 16", "rotation_distance: 23.52",
    "heater_pin: PC3", "sensor_type: Generic 3950", "sensor_pin: PC1", "control: pid", "pid_kp: 13.284", "pid_ki: 0.447", "pid_kd: 98.636",
    "[tmc2209 stepper_x]", "uart_pin: PA6", "run_current: 0.7",
    "[bltouch]", "sensor_pin: ~PA11", "control_pin: PA8", "x_offset: -30", "y_offset: -10",
    "[heater_bed]", "heater_pin: PA0", "sensor_type: EPCOS 100K B57560G104F", "sensor_pin: PC0",
    "[fan]", "pin: PB1", "",
  ].join("\n"));
  await waitFor("document.getElementById('import-open')", 10000);
  await click("document.getElementById('import-open')");
  await waitFor("document.getElementById('import-files')", 10000);
  const { root: importRoot } = await send("DOM.getDocument", {});
  const { nodeId: importInput } = await send("DOM.querySelector", { nodeId: importRoot.nodeId, selector: "#import-files" });
  await send("DOM.setFileInputFiles", { nodeId: importInput, files: [cfgPath] });
  await waitFor("document.querySelector('#import-pins tbody tr')", 10000);
  const proposed = `${await evaluate("document.getElementById('import-board')?.value")} ${await evaluate("document.getElementById('import-kinematics')?.value")}`;
  expect("import: the board of the comments and the kinematics proposed", proposed, proposed === "mks_robin_nano_v1_2 core-xy");
  const badPins = await evaluate("[...document.querySelectorAll('#import-pins tr.pin-bad')].map(r => r.textContent)") || [];
  expect("import: the BLTouch pull-down and the driver UART flagged", badPins.join(" | "),
    badPins.some((t) => t.includes("~PA11") && t.includes("pull-up")) && badPins.some((t) => t.includes("PA6") && t.includes("PA10")));
  // The PID is a build parameter (no M301 at runtime); the run current is the board's default
  // (700 mA): no M907
  expect("import: the PID as a parameter, no M301 nor M907", await evaluate("document.querySelector('#import-dialog td[title=\"HOT_END_PID_KP\"]')?.parentElement?.textContent ?? '(no row)'"),
    await evaluate("(() => { const t = document.getElementById('import-dialog')?.textContent ?? ''; const row = document.querySelector('#import-dialog td[title=\"HOT_END_PID_KP\"]')?.parentElement?.textContent ?? ''; return row.includes('13.284') && !t.includes('M301') && !t.includes('M907'); })()"));
  // Within the window: the head (its close button) and the foot (Import, Cancel) in view, the
  // content between them scrolls; also scrolled to its end
  await send("Emulation.setDeviceMetricsOverride", { width: 1000, height: 600, deviceScaleFactor: 1, mobile: false });
  await sleep(300);
  // In view: within the window and on top (nothing over it, as the footer bar of the page)
  const importFit = `(() => {
    const box = (sel) => document.querySelector(sel)?.getBoundingClientRect();
    const inView = (r) => !!r && r.height > 0 && r.top >= 0 && r.bottom <= innerHeight;
    const onTop = (sel) => {
      const el = document.querySelector(sel), r = el?.getBoundingClientRect();
      return inView(r) && el.contains(document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2));
    };
    const body = document.querySelector('#import-dialog .import-body');
    return { dialog: inView(box('#import-dialog')), close: onTop('#import-dialog .modal-head button'),
      apply: onTop('#import-apply'), scrolls: !!body && body.scrollHeight > body.clientHeight };
  })()`;
  const fitTop = await evaluate(importFit);
  await evaluate("document.querySelector('#import-dialog .import-body').scrollTop = 1e6");
  await sleep(200);
  const fitEnd = await evaluate(importFit);
  expect("import: the dialog within the window, its head and foot in view, the content scrolling", JSON.stringify([fitTop, fitEnd]),
    [fitTop, fitEnd].every((f) => f?.dialog && f?.close && f?.apply) && fitTop?.scrolls);
  await shot("15-import");
  await send("Emulation.clearDeviceMetricsOverride");
  await click("document.getElementById('import-apply')");
  await sleep(500);
  const imported = await evaluate(`(() => { const s = JSON.parse(localStorage.getItem(${JSON.stringify(CURRENT_KEY)}) || 'null');
    return s && { board: s.board, steps: s.overrides?.DEFAULT_UNITS_PER_WU?.z, home: s.overrides?.Y_HOME_TO_MAX } })()`);
  expect("import: applied, to the checks of the review", `${await hash()} ${JSON.stringify(imported)}`,
    (await hash()) === "#/review/checks" && !(await evaluate("!!document.getElementById('import-dialog')"))
      && imported?.board === "mks_robin_nano_v1_2" && imported?.steps === "50" && imported?.home === "false");

  // Start over: a second click forgets the configuration, back to the board step
  await waitFor("document.getElementById('start-over')", 10000);
  await click("document.getElementById('start-over')");
  const asks = await evaluate("document.getElementById('start-over').textContent");
  await click("document.getElementById('start-over')");
  await sleep(500);
  expect("start over (asks, then forgets the configuration)", `${asks} -> ${await evaluate("location.hash")}`,
    /again/.test(asks) && (await evaluate("location.hash")) === "#/board" && !(await evaluate("!!document.querySelector('.card.board.selected')"))
      && (await evaluate(lockedSteps)));

  const errors = consoleLines.filter((l) => !l.startsWith("debug") && !l.startsWith("log"));
  expect("console", errors.slice(0, 10).join("\n  ") || "(nothing)", errors.length === 0);
  console.log(failures === 0 ? "ALL CHECKS PASSED" : `${failures} CHECK(S) FAILED`);
} catch (error) {
  // An exception stops the checks: never a pass (the run did not get to the end)
  failures++;
  console.log(`FAIL the checks stopped: ${error?.stack ?? error}`);
} finally {
  simSocket?.destroy();
  sim?.kill();
  ws?.close();
  chrome.kill();
  process.exit(failures === 0 ? 0 : 1);
}
