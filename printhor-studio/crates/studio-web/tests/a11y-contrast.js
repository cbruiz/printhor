// The text contrast of WCAG AAA over a page (evaluated in it by a11y-check.mjs): 7:1, 4.5:1 for
// large text (24 px, or 18.66 px bold). The color of each text over the layers under it, its
// opacity included; a gradient counts as its lightest stop (the worst case for light text). SVG
// texts too, at the size they are drawn. Returns one line per kind of text below the minimum.
(() => {
  const cv = document.createElement('canvas').getContext('2d');
  const parse = (str) => {
    cv.fillStyle = '#000'; cv.fillStyle = str; const s = cv.fillStyle;
    if (s.startsWith('#')) return [parseInt(s.slice(1, 3), 16), parseInt(s.slice(3, 5), 16), parseInt(s.slice(5, 7), 16), 1];
    const m = s.match(/[\d.]+/g).map(Number); return [m[0], m[1], m[2], m[3] ?? 1];
  };
  const over = (top, bottom) => { const a = top[3]; return [0, 1, 2].map(i => top[i] * a + bottom[i] * (1 - a)).concat(1); };
  const lum = (c) => { const f = (v) => { v /= 255; return v <= 0.03928 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4; }; return 0.2126 * f(c[0]) + 0.7152 * f(c[1]) + 0.0722 * f(c[2]); };
  const ratio = (a, b) => { const [x, y] = [lum(a), lum(b)].sort((p, q) => q - p); return (x + 0.05) / (y + 0.05); };
  // The background under an element: the layers of its ancestors, from the page down (a gradient:
  // its lightest stop, the worst case for light text)
  const background = (el) => {
    const chain = [];
    for (let e = el; e && e.nodeType === 1; e = e.parentElement) chain.unshift(e);
    let bg = [255, 255, 255, 1];
    for (const e of chain) {
      const cs = getComputedStyle(e);
      const img = cs.backgroundImage;
      if (img && img !== 'none' && /gradient/.test(img)) {
        const stops = (img.match(/(rgba?\([^)]*\)|#[0-9a-fA-F]{3,8})/g) || []).map(parse).filter(c => c[3] > 0);
        if (stops.length) { const layered = stops.map(c => over(c, bg)); bg = layered.sort((a, b) => lum(b) - lum(a))[0]; }
      }
      const c = parse(cs.backgroundColor);
      if (c[3] > 0 && !(e instanceof SVGElement)) bg = over(c, bg);
    }
    return bg;
  };
  const opacity = (el) => { let o = 1; for (let e = el; e && e.nodeType === 1; e = e.parentElement) o *= Number(getComputedStyle(e).opacity); return o; };
  const visible = (el) => { const r = el.getBoundingClientRect(); const cs = getComputedStyle(el); return r.width > 0 && r.height > 0 && cs.visibility !== 'hidden' && !el.closest('.visually-hidden,[hidden]'); };
  const inactive = (el) => !!el.closest(':disabled, [aria-disabled="true"], .disabled, option');
  const found = new Map();
  for (const el of document.querySelectorAll('body *')) {
    const svgText = el instanceof SVGTextElement;
    const hasText = svgText || [...el.childNodes].some(n => n.nodeType === 3 && n.textContent.trim());
    if (!hasText || !visible(el) || inactive(el) || el.closest('svg') && !svgText && el.tagName !== 'text') continue;
    const cs = getComputedStyle(el);
    let fg = parse(svgText ? cs.fill : cs.color);
    const bg = background(el);
    fg = [...fg.slice(0, 3), fg[3] * opacity(el)];
    const shown = over(fg, bg);
    const size = parseFloat(cs.fontSize) * (svgText ? (el.getScreenCTM()?.a || 1) : 1);
    const bold = Number(cs.fontWeight) >= 700;
    const large = size >= 24 || (bold && size >= 18.66);
    const need = large ? 4.5 : 7;
    const r = ratio(shown, bg);
    if (r < need) {
      const cls = (el.getAttribute('class') || '').split(' ').filter(Boolean).slice(0, 2).join('.');
      const parentCls = (el.parentElement?.getAttribute('class') || '').split(' ').filter(Boolean).slice(0, 2).join('.');
      const key = `${el.tagName.toLowerCase()}${cls ? '.' + cls : ''} < ${parentCls}`;
      const e = found.get(key) ?? { ratio: r, need, fg: shown.slice(0, 3).map(Math.round).join(','), bg: bg.slice(0, 3).map(Math.round).join(','), text: el.textContent.trim().slice(0, 40), n: 0 };
      e.n++; e.ratio = Math.min(e.ratio, r);
      found.set(key, e);
    }
  }
  return [...found].map(([k, e]) => `${e.ratio.toFixed(2)}/${e.need} ×${e.n} ${k} fg(${e.fg}) bg(${e.bg}) "${e.text}"`).sort();
})()
