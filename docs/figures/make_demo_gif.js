// Regenerate demo.gif from real snapshots of the demo page (docs/index.html) in headless Chrome.
//   node docs/figures/make_demo_gif.js [scenario] [frames] [playback: parallel|sequential]
// Needs puppeteer-core (npm install) and ffmpeg on PATH.
const puppeteer = require('puppeteer-core');
const path = require('path');
const fs = require('fs');
const os = require('os');
const { execFileSync } = require('child_process');

const scenario = process.argv[2] || 'cross';
const nFrames = parseInt(process.argv[3] || '96', 10);
const playback = process.argv[4] || 'parallel';
const out = path.join(__dirname, 'demo.gif');
const url = 'file://' + path.resolve(__dirname, '..', 'index.html') + '?scenario=' + scenario;
const chrome = process.env.CHROME || '/usr/bin/google-chrome';

(async () => {
  const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'ud-gif-'));
  const browser = await puppeteer.launch({ executablePath: chrome, headless: 'new', args: ['--no-sandbox', '--disable-gpu'] });
  const page = await browser.newPage();
  await page.setViewport({ width: 900, height: 900, deviceScaleFactor: 1 });
  await page.goto(url, { waitUntil: 'load' });
  await page.waitForFunction('window.demo && window.demo.state.sol');
  await page.evaluate((pb) => { window.demo.setTheme('light'); window.demo.setPlayback(pb); window.demo.pause(); }, playback);
  const canvas = await page.$('#canvas');
  for (let i = 0; i < nFrames; i++) {
    // ease in/out so the clip lingers at the start and the end
    const f = i / (nFrames - 1);
    await page.evaluate((frac) => window.demo.seek(frac), f);
    await new Promise((r) => setTimeout(r, 30));
    await canvas.screenshot({ path: path.join(tmp, 'f' + String(i).padStart(3, '0') + '.png') });
  }
  await browser.close();
  // two-pass palette for a small, clean GIF; hold the last frame a little longer by duplicating it
  for (let k = 0; k < 10; k++) fs.copyFileSync(path.join(tmp, 'f' + String(nFrames - 1).padStart(3, '0') + '.png'), path.join(tmp, 'f' + String(nFrames + k).padStart(3, '0') + '.png'));
  const palette = path.join(tmp, 'palette.png');
  execFileSync('ffmpeg', ['-y', '-loglevel', 'error', '-framerate', '12', '-i', path.join(tmp, 'f%03d.png'), '-vf', 'scale=480:-1:flags=lanczos,palettegen=max_colors=96', palette]);
  execFileSync('ffmpeg', ['-y', '-loglevel', 'error', '-framerate', '12', '-i', path.join(tmp, 'f%03d.png'), '-i', palette, '-lavfi', 'scale=480:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=5', '-loop', '0', out]);
  fs.rmSync(tmp, { recursive: true });
  console.log('wrote', out, Math.round(fs.statSync(out).size / 1024), 'KB');
})();
