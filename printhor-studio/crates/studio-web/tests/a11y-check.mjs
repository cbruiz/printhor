// Audit of every step of Printhor Studio in headless Chrome (a SKR Mini E3 V3 as an FDM printer, the
// advanced view, every <details> open):
// - WCAG 2.x A, AA and AAA and the best practices, with axe-core;
// - the text contrast of WCAG AAA (7:1, 4.5:1 for large text) with `a11y-contrast.js`, which also
//   measures the texts of the 3D schematic (SVG) and over gradients, which axe leaves out;
// - the issues of Chrome's DevTools (Audits domain), such as a form field without id or name;
// - HTML5 validity: the W3C Nu checker (vnu) on the DOM of each step;
// - the rule of the studio (CLAUDE.md): a control the user cannot use (disabled) says why in its
//   tooltip, its own title or the one of an element around it.
// Prints what it finds and exits with 1 when there is something (vnu: its errors; DevTools:
// NavigationEntryMarkedSkippable left out, which this script's own hash changes cause).
//
// Usage (Node >= 22, Chrome and Java installed; CHROME overrides the path of Chrome), on a release
// build (the debug wasm runs out of stack on the Verify step):
//   npm install --prefix /tmp/a11y-tools axe-core vnu-jar
//   (cd ../dist && python3 -m http.server 8090 --bind 127.0.0.1) &
//   AXE=/tmp/a11y-tools/node_modules/axe-core/axe.min.js \
//   VNU=/tmp/a11y-tools/node_modules/vnu-jar/build/dist/vnu.jar \
//     node a11y-check.mjs http://127.0.0.1:8090/ /tmp/a11y [en|es]
// WIDTH (px, 1440 by default) checks a narrow window too, STEPS (board,purpose,...) some steps only,
// LASER=1 adds the laser (with-laser-or-spindle: the laser calibration tests) and presses the eyes
// of the calibration tests (what they make, drawn in the 3D schematic), and INJECT=1 adds a field
// without id or name and a disabled button without a tooltip to each step: the checks must report
// them.
import { spawn, execFileSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

const [url, outDir, lang = "en"] = process.argv.slice(2);
if (!url || !outDir || !process.env.AXE || !process.env.VNU) {
  console.error("usage: AXE=axe.min.js VNU=vnu.jar node a11y-check.mjs <url> <out dir> [lang] (see the header)");
  process.exit(2);
}
mkdirSync(outDir, { recursive: true });
const axeSource = readFileSync(process.env.AXE, "utf8");
const contrastSource = readFileSync(new URL("./a11y-contrast.js", import.meta.url), "utf8");
const contrast = {};
const unexplained = {};
const chromeBin = process.env.CHROME || "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome";
// Beside pwa-check.mjs (9333), one port per language: both can run at once
const port = 9334 + (lang === "es" ? 1 : 0);
const profile = mkdtempSync(join(tmpdir(), "a11y-check-"));
const width = Number(process.env.WIDTH || 1440);
const chrome = spawn(chromeBin, [
  "--headless=new", `--remote-debugging-port=${port}`, `--user-data-dir=${profile}`, "--no-first-run",
  "--disable-gpu", "--no-default-browser-check", `--window-size=${width},900`,
  `--lang=${lang}`, `--accept-lang=${lang}`, "about:blank",
], { stdio: "ignore" });
setTimeout(() => { console.log("! global timeout"); chrome.kill(); process.exit(2); }, 240000);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let ws, nextId = 1;
const pending = new Map();
const issues = new Map();
const exceptions = [];
let findings = 0;

async function connect() {
  for (let i = 0; i < 50; i++) {
    try {
      const page = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find((t) => t.type === "page");
      if (page) {
        ws = new WebSocket(page.webSocketDebuggerUrl);
        await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
        ws.onmessage = (ev) => {
          const msg = JSON.parse(ev.data);
          if (msg.id && pending.has(msg.id)) {
            pending.get(msg.id)(msg);
            pending.delete(msg.id);
          } else if (msg.method === "Audits.issueAdded") {
            const issue = msg.params.issue;
            const details = issue.details.genericIssueDetails || issue.details.lowTextContrastIssueDetails || issue.details;
            const key = `${issue.code} ${details.errorType ?? ""}`;
            const entry = issues.get(key) ?? { count: 0, samples: [] };
            entry.count++;
            if (entry.samples.length < 6) entry.samples.push({ step: currentStep, details });
            issues.set(key, entry);
          } else if (msg.method === "Runtime.exceptionThrown") {
            exceptions.push(msg.params.exceptionDetails.exception?.description ?? msg.params.exceptionDetails.text);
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
  return new Promise((res) => pending.set(id, (msg) => res(msg.result ?? { error: msg.error })));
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
let currentStep = "start";

const STEPS = (process.env.STEPS || "board,purpose,kinematics,features,parameters,review,flash,verify,tests").split(",");
const TAGS = ["wcag2a", "wcag2aa", "wcag2aaa", "wcag21a", "wcag21aa", "wcag22aa", "best-practice"];

try {
  await connect();
  await send("Runtime.enable");
  await send("Page.enable");
  await send("Audits.enable");
  await send("Page.navigate", { url });
  await waitFor("document.querySelectorAll('.card.board').length > 0");
  // The page is rebuilt once with the language of the browser
  await sleep(1500);
  // A configuration: the SKR Mini E3 as an FDM printer, the advanced view (every field)
  await evaluate(`(() => { const c = [...document.querySelectorAll('.card.board')].find(c => c.textContent.includes('SKR Mini E3')); c?.click(); })()`);
  await sleep(500);
  if (process.env.ADVANCED !== "0") await evaluate(`(() => { const a = document.getElementById('advanced-toggle'); if (a && !a.checked) a.click(); })()`);
  await evaluate(`location.hash = '#/purpose'`);
  await sleep(500);
  await evaluate(`(() => { const c = [...document.querySelectorAll('.choice-card')].find(c => /FDM|3D printer|Impresora/.test(c.textContent)); c?.click(); })()`);
  await sleep(800);
  if (process.env.LASER) {
    await evaluate(`location.hash = '#/features'`);
    await sleep(800);
    await evaluate(`(() => { const c = document.querySelector('#feature-with-laser-or-spindle input[type=checkbox]'); if (c && !c.checked) c.click(); })()`);
    await sleep(500);
  }
  const report = {};
  for (const step of STEPS) {
    currentStep = step;
    await evaluate(`location.hash = '#/${step}'`);
    await sleep(1500);
    // A field without id or name on purpose: the check must see it
    if (process.env.INJECT) await evaluate(`document.body.appendChild(document.createElement('input')); document.body.appendChild(Object.assign(document.createElement('button'), { disabled: true, textContent: 'injected' })); 0`);
    // What the calibration tests make, drawn in the schematic: every eye that can be pressed
    if (process.env.LASER && step === "tests") {
      await evaluate(`document.querySelectorAll('.tests-eye:not(:disabled)').forEach(b => b.click()); 0`);
      await sleep(500);
    }
    // Open every <details> (their content is part of the page too)
    await evaluate(`document.querySelectorAll('details').forEach(d => d.open = true)`);
    await sleep(300);
    const html = await evaluate(`'<!DOCTYPE html>\\n' + document.documentElement.outerHTML`);
    writeFileSync(join(outDir, `${step}.html`), html);
    await evaluate(axeSource + ";0");
    const result = await evaluate(`axe.run(document, { runOnly: { type: 'tag', values: ${JSON.stringify(TAGS)} }, resultTypes: ['violations'] })
      .then(r => r.violations.map(v => ({ id: v.id, impact: v.impact, tags: v.tags.filter(t => t.startsWith('wcag')).join(' '), help: v.help,
        nodes: v.nodes.length, samples: v.nodes.slice(0, 4).map(n => n.target.join(' ') + ' :: ' + (n.any[0]?.message || n.all[0]?.message || n.none[0]?.message || '')) })))`);
    report[step] = result;
    contrast[step] = await evaluate(contrastSource);
    // The controls that cannot be used and do not say why
    unexplained[step] = await evaluate(`[...document.querySelectorAll('button:disabled, input:disabled, select:disabled, textarea:disabled, [aria-disabled="true"]')]
      .filter(e => !(e.closest('[title]')?.title || '').trim())
      .map(e => (e.id ? '#' + e.id : e.tagName.toLowerCase() + '.' + [...e.classList].join('.')) + ' :: ' + (e.textContent || e.getAttribute('aria-label') || '').trim().slice(0, 60))`);
    console.log(`== ${step}: ${Array.isArray(result) ? result.length + " axe rules violated" : result}`);
  }
  writeFileSync(join(outDir, "axe.json"), JSON.stringify(report, null, 2));
  writeFileSync(join(outDir, "issues.json"), JSON.stringify(Object.fromEntries(issues), null, 2));
  // axe: one line per rule, the steps where it fails
  const byRule = new Map();
  for (const [step, violations] of Object.entries(report)) {
    for (const v of Array.isArray(violations) ? violations : []) {
      const e = byRule.get(v.id) ?? { help: v.help, tags: v.tags, impact: v.impact, steps: [], nodes: 0, samples: [] };
      e.steps.push(step);
      e.nodes += v.nodes;
      if (e.samples.length < 6) e.samples.push(...v.samples.slice(0, 2).map((s) => `[${step}] ${s}`));
      byRule.set(v.id, e);
    }
  }
  console.log("\n# axe-core");
  for (const [id, e] of byRule) {
    findings++;
    console.log(`- ${id} (${e.impact}; ${e.tags}): ${e.help} — ${e.nodes} nodes in ${e.steps.join(", ")}`);
    for (const s of e.samples) console.log(`    ${s.slice(0, 260)}`);
  }
  console.log("\n# Contrast below WCAG AAA (7:1, large text 4.5:1)");
  const lines = new Map();
  for (const [step, list] of Object.entries(contrast)) for (const l of Array.isArray(list) ? list : [String(list)]) lines.set(l.replace(/ ×\d+/, ""), (lines.get(l.replace(/ ×\d+/, "")) ?? []).concat(step));
  for (const [l, steps] of lines) {
    findings++;
    console.log(`- ${l} [${[...new Set(steps)].join(",")}]`);
  }
  console.log("\n# Disabled without saying why (no tooltip)");
  for (const [step, list] of Object.entries(unexplained)) {
    for (const l of list) {
      findings++;
      console.log(`- [${step}] ${l}`);
    }
  }
  console.log("\n# Chrome DevTools issues");
  for (const [key, e] of issues) {
    if (!key.includes("NavigationEntryMarkedSkippable")) findings++;
    console.log(`- ${key}: ${e.count}`);
    for (const s of e.samples) console.log(`    [${s.step}] ${JSON.stringify(s.details).slice(0, 260)}`);
  }
  if (exceptions.length) {
    findings++;
    console.log("\n# Exceptions\n" + exceptions.join("\n"));
  }
} finally {
  ws?.close();
  chrome.kill();
}

// vnu on the dumped pages
console.log("\n# vnu (W3C Nu HTML checker)");
const files = STEPS.map((s) => join(outDir, `${s}.html`));
let out = "";
try {
  out = execFileSync("java", ["-jar", process.env.VNU, "--format", "json", "--stdout", ...files], { encoding: "utf8", maxBuffer: 1 << 26 });
} catch (e) {
  out = e.stdout?.toString() || "";
}
writeFileSync(join(outDir, "vnu.json"), out);
const messages = JSON.parse(out || '{"messages":[]}').messages;
const grouped = new Map();
for (const m of messages) {
  const key = `${m.type}${m.subType ? "/" + m.subType : ""}: ${m.message}`;
  const e = grouped.get(key) ?? { count: 0, samples: [] };
  e.count++;
  if (e.samples.length < 3) e.samples.push(`${m.url.split("/").pop()}:${m.lastLine} ${(m.extract || "").replace(/\s+/g, " ").slice(0, 200)}`);
  grouped.set(key, e);
}
for (const [key, e] of grouped) {
  if (key.startsWith("error")) findings++;
  console.log(`- ${key} (${e.count})`);
  for (const s of e.samples) console.log(`    ${s}`);
}
console.log(findings ? `\n${findings} finding(s)` : "\nNOTHING FOUND");
process.exit(findings ? 1 : 0);
