// Headless-Chrome check of the demo: loads docs/index.html from file://, fails on console
// errors, exercises every map and view in both themes and at phone width, saves screenshots.
//   node scripts/screenshots.js [outdir]
const puppeteer = require('puppeteer-core');
const path = require('path');
const fs = require('fs');

const out = process.argv[2] || path.join(__dirname, '..', 'build', 'screenshots');
fs.mkdirSync(out, { recursive: true });
const url = 'file://' + path.resolve(__dirname, '..', 'docs', 'index.html');
const chrome = process.env.CHROME || '/usr/bin/google-chrome';

(async () => {
  const browser = await puppeteer.launch({ executablePath: chrome, headless: 'new', args: ['--no-sandbox', '--disable-gpu', '--allow-file-access-from-files'] });
  const page = await browser.newPage();
  const errors = [];
  page.on('console', (msg) => { if (msg.type() === 'error' || msg.type() === 'warning') errors.push(msg.type() + ': ' + msg.text()); });
  page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
  page.on('requestfailed', (r) => errors.push('requestfailed: ' + r.url()));

  const maps = ['cross', 'grid', 'maze', 'triangles', 'fig3', 'random'];
  const views = ['animate', 'assignment', 'paths', 'freespace'];
  const sizes = [[1200, 900, 'desktop'], [390, 844, 'phone']];
  for (const [w, h, label] of sizes) {
    await page.setViewport({ width: w, height: h, deviceScaleFactor: 1 });
    await page.goto(url, { waitUntil: 'load' });
    await page.waitForFunction('window.demo && window.demo.state.sol');
    for (const theme of ['light', 'dark']) {
      await page.evaluate((t) => window.demo.setTheme(t), theme);
      for (const m of maps) {
        const stats = await page.evaluate((name) => {
          window.demo.load(name);
          const s = window.demo.state;
          return { feasible: s.sol.feasible, moves: s.sol.moves.length, cost: s.sol.cost, lb: s.sol.lower_bound, problems: s.problems, ms: s.planMs, violations: s.violations.length };
        }, m);
        if (!stats.feasible || stats.problems.length) errors.push(`map ${m}: feasible=${stats.feasible} problems=${JSON.stringify(stats.problems)}`);
        console.log(`${label} ${theme} ${m}: ${stats.moves} moves, cost ${stats.cost.toFixed(3)}, lb ${stats.lb.toFixed(3)}, ${stats.ms.toFixed(0)} ms, violations ${stats.violations}`);
        for (const v of views) {
          await page.evaluate((vv) => { window.demo.setView(vv); window.demo.seek(0.45); }, v);
          await new Promise((r) => setTimeout(r, 60));
          if (label === 'desktop' || v === 'animate') await page.screenshot({ path: path.join(out, `${label}-${theme}-${m}-${v}.png`) });
        }
        // let the animation actually play for a bit
        for (const pb of ['sequential', 'parallel']) {
          await page.evaluate((mode) => { window.demo.setView('animate'); window.demo.setPlayback(mode); window.demo.seek(0); window.demo.play(); }, pb);
          await new Promise((r) => setTimeout(r, 400));
          const moved = await page.evaluate(() => window.demo.state.t > 0);
          if (!moved) errors.push(`map ${m} ${pb}: animation did not advance`);
          if (pb === 'parallel' && theme === 'light' && label === 'desktop') { await page.evaluate(() => window.demo.seek(0.4)); await new Promise((r) => setTimeout(r, 60)); await page.screenshot({ path: path.join(out, `${label}-${theme}-${m}-parallel.png`) }); }
        }
      }
    }
    // check horizontal overflow at this width
    const overflow = await page.evaluate(() => document.documentElement.scrollWidth > document.documentElement.clientWidth);
    if (overflow) {
      const wide = await page.evaluate(() => Array.from(document.querySelectorAll('body *')).filter((e) => e.getBoundingClientRect().right > document.documentElement.clientWidth + 1).slice(0, 8).map((e) => e.tagName + '#' + e.id + '.' + e.className + ' right=' + Math.round(e.getBoundingClientRect().right)));
      errors.push(`${label}: horizontal overflow: ` + wide.join(' | '));
    }
  }
  // drag interaction: move a start of the cross map and expect a replan
  await page.setViewport({ width: 1000, height: 900 });
  await page.goto(url + '?scenario=cross', { waitUntil: 'load' });
  await page.waitForFunction('window.demo && window.demo.state.sol');
  const before = await page.evaluate(() => window.demo.state.sol.cost);
  const box = await page.$eval('#canvas', (c) => { const r = c.getBoundingClientRect(); return { x: r.x, y: r.y, w: r.width, h: r.height }; });
  const toPx = await page.evaluate(() => { const s = window.demo.state.inst.starts[0]; return s; });
  // scene is [-1,1]^2 with 4% padding; map start 0 to pixels
  const sx = box.x + box.w * (0.5 + toPx[0] / (2 * 1.08)), sy = box.y + box.h * (0.5 - toPx[1] / (2 * 1.08));
  await page.mouse.move(sx, sy); await page.mouse.down(); await page.mouse.move(sx + 40, sy + 25, { steps: 5 }); await page.mouse.up();
  await new Promise((r) => setTimeout(r, 200));
  const after = await page.evaluate(() => ({ cost: window.demo.state.sol.cost, s0: window.demo.state.inst.starts[0] }));
  console.log('drag: cost before', before.toFixed(3), 'after', after.cost.toFixed(3), 'start0 now', after.s0.map((v) => v.toFixed(3)));
  if (after.s0[0] === toPx[0]) errors.push('drag did not move the start');
  await page.screenshot({ path: path.join(out, 'after-drag.png') });
  await browser.close();
  if (errors.length) { console.error('PROBLEMS:\n' + errors.join('\n')); process.exit(1); }
  console.log('no console errors; screenshots in', out);
})();
