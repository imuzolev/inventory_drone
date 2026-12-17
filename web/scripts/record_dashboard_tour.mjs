/**
 * Continuous 1920x1080 @ 30fps Playwright tour of the 3D Warehouse Dashboard.
 *
 * Usage:
 *   node web/scripts/record_dashboard_tour.mjs \
 *     --url http://127.0.0.1:4173 \
 *     --out sim/out/investor_demo_video/web_tour.mp4 \
 *     --scale 1.0
 */

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';

const require = createRequire(import.meta.url);

function loadPlaywright() {
  const candidates = [
    'playwright',
    'C:/Users/Иван/AppData/Roaming/npm/node_modules/@playwright/cli/node_modules/playwright/index.js',
    'C:/Users/Иван/AppData/Roaming/npm/node_modules/@playwright/mcp/node_modules/playwright/index.js',
  ];
  for (const id of candidates) {
    try {
      return require(id);
    } catch {
      // try next
    }
  }
  throw new Error('Could not resolve playwright module');
}

function parseArgs(argv) {
  const args = {
    url: 'http://127.0.0.1:4173',
    out: 'sim/out/investor_demo_video/web_tour.mp4',
    scale: 1.0,
    shotsDir: null,
    timingFile: null,
  };
  for (let i = 0; i < argv.length; i += 1) {
    const a = argv[i];
    if (a === '--url') args.url = argv[++i];
    else if (a === '--out') args.out = argv[++i];
    else if (a === '--scale') args.scale = Number(argv[++i]);
    else if (a === '--shots-dir') args.shotsDir = argv[++i];
    else if (a === '--timing-file') args.timingFile = argv[++i];
  }
  return args;
}

// Default dwell timings (ms) tuned for ~72s continuous tour (part 2 of voiceover).
const DEFAULT_TIMINGS = {
  introHold: 1800,
  orbitDuration: 2400,
  postOverviewHold: 1200,
  sku001Hold: 2800,
  chipFocusHold: 3600,
  sku019Hold: 2200,
  afterResetSkuHold: 800,
  rackS1Hold: 2300,
  rackS2Aisle1Hold: 2000,
  rackS2Aisle2Hold: 2800,
  rackS3Hold: 2300,
  afterRacksOverviewHold: 800,
  reviewTabPause: 600,
  reviewNoSkuHold: 3000,
  reviewOccludedHold: 3000,
  searchEmptyHold: 3200,
  baselineLoadWait: 1200,
  baselineFoundHold: 3400,
  finalOverviewHold: 2800,
};

async function smoothMove(page, state, toX, toY, durationMs = 420) {
  const steps = Math.max(10, Math.min(28, Math.round(durationMs / 20)));
  const fromX = state.x;
  const fromY = state.y;
  const stepDelay = Math.max(8, Math.round(durationMs / steps));
  for (let i = 1; i <= steps; i += 1) {
    const u = i / steps;
    const e = u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2;
    const x = fromX + (toX - fromX) * e;
    const y = fromY + (toY - fromY) * e;
    await page.mouse.move(x, y);
    await page.waitForTimeout(stepDelay);
  }
  state.x = toX;
  state.y = toY;
}

async function smoothClick(page, state, locator, durationMs = 420) {
  await locator.waitFor({ state: 'visible', timeout: 15000 });
  await locator.scrollIntoViewIfNeeded();
  await page.waitForTimeout(80);
  const box = await locator.boundingBox();
  if (!box) throw new Error('Target element has no bounding box');
  const cx = box.x + box.width * 0.5;
  const cy = box.y + box.height * 0.5;
  await smoothMove(page, state, cx, cy, durationMs);
  await page.evaluate(
    ({ x, y }) => {
      window.__demoRipple?.(x, y);
    },
    { x: cx, y: cy },
  );
  await page.mouse.click(cx, cy);
  await page.waitForTimeout(140);
}

async function smoothOrbit(page, state, dx, dy, durationMs = 2400) {
  const canvas = page.locator('canvas.babylon-canvas');
  const box = await canvas.boundingBox();
  if (!box) return;
  const sx = box.x + box.width * 0.52;
  const sy = box.y + box.height * 0.50;
  await smoothMove(page, state, sx, sy, 380);
  await page.mouse.down();
  const steps = 42;
  const stepDelay = Math.max(12, Math.round(durationMs / steps));
  for (let i = 1; i <= steps; i += 1) {
    const u = i / steps;
    const e = u < 0.5 ? 2 * u * u : 1 - Math.pow(-2 * u + 2, 2) / 2;
    const x = sx + dx * e;
    const y = sy + dy * e;
    await page.mouse.move(x, y);
    state.x = x;
    state.y = y;
    await page.waitForTimeout(stepDelay);
  }
  await page.mouse.up();
}

async function waitForSceneReady(page) {
  await page.waitForSelector('canvas.babylon-canvas', { timeout: 25000 });
  await page.waitForFunction(
    () => !document.querySelector('.scene-loading'),
    null,
    { timeout: 30000 },
  );
  await page.waitForTimeout(600);
}

async function main() {
  const args = parseArgs(process.argv.slice(2));
  const outMp4 = path.resolve(args.out);
  const shotsDir = args.shotsDir ? path.resolve(args.shotsDir) : null;
  const rawVideoDir = path.join(path.dirname(outMp4), '_pw_raw');

  fs.mkdirSync(path.dirname(outMp4), { recursive: true });
  if (shotsDir) fs.mkdirSync(shotsDir, { recursive: true });
  fs.rmSync(rawVideoDir, { recursive: true, force: true });
  fs.mkdirSync(rawVideoDir, { recursive: true });
  const snap = async (page, filename) => {
    if (shotsDir) await page.screenshot({ path: path.join(shotsDir, filename) });
  };

  const customTimings = args.timingFile
    ? JSON.parse(fs.readFileSync(args.timingFile, 'utf-8'))
    : {};
  const T = {};
  for (const [k, v] of Object.entries(DEFAULT_TIMINGS)) {
    T[k] = Math.round((customTimings[k] ?? v) * args.scale);
  }

function findChromiumExecutable() {
  const base = path.join(process.env.LOCALAPPDATA || '', 'ms-playwright');
  if (!fs.existsSync(base)) return undefined;
  const dirs = fs
    .readdirSync(base)
    .filter((d) => /^chromium-\d+$/.test(d))
    .sort((a, b) => Number(b.split('-')[1]) - Number(a.split('-')[1]));
  for (const d of dirs) {
    const exe = path.join(base, d, 'chrome-win64', 'chrome.exe');
    if (fs.existsSync(exe)) return exe;
  }
  return undefined;
}

  const { chromium } = loadPlaywright();
  const executablePath = findChromiumExecutable();
  const browser = await chromium.launch({
    headless: true,
    executablePath,
    args: [
      '--use-gl=angle',
      '--use-angle=d3d11',
      '--enable-webgl',
      '--ignore-gpu-blocklist',
      '--window-size=1920,1080',
    ],
  });

  const contextStartMs = Date.now();
  const context = await browser.newContext({
    viewport: { width: 1920, height: 1080 },
    deviceScaleFactor: 1,
    recordVideo: {
      dir: rawVideoDir,
      size: { width: 1920, height: 1080 },
    },
  });

  // Inject tasteful custom presentation cursor & click ripple (recording only)
  await context.addInitScript(() => {
    window.addEventListener('DOMContentLoaded', () => {
      const style = document.createElement('style');
      style.textContent = `
        #__demo_cursor {
          position: fixed;
          left: -100px;
          top: -100px;
          width: 24px;
          height: 24px;
          pointer-events: none;
          z-index: 999999;
          transform: translate(-3px, -2px);
          filter: drop-shadow(0 2px 6px rgba(0, 0, 0, 0.75));
        }
        .__demo_ripple {
          position: fixed;
          width: 14px;
          height: 14px;
          border-radius: 50%;
          border: 2px solid #38bdf8;
          background: rgba(56, 189, 248, 0.25);
          pointer-events: none;
          z-index: 999998;
          transform: translate(-50%, -50%) scale(0.6);
          opacity: 0.95;
          transition: transform 0.42s ease-out, opacity 0.42s ease-out;
        }
      `;
      document.head.appendChild(style);
      const cur = document.createElement('div');
      cur.id = '__demo_cursor';
      cur.innerHTML = `<svg width="24" height="24" viewBox="0 0 24 24" fill="none">
        <path d="M4 2L19 11.5L11.5 13L8.5 20.5L4 2Z" fill="#f8fafc" stroke="#0f172a" stroke-width="1.6" stroke-linejoin="round"/>
      </svg>`;
      document.body.appendChild(cur);
      window.addEventListener('mousemove', (e) => {
        cur.style.left = e.clientX + 'px';
        cur.style.top = e.clientY + 'px';
      });
      window.__demoRipple = (x, y) => {
        const r = document.createElement('div');
        r.className = '__demo_ripple';
        r.style.left = x + 'px';
        r.style.top = y + 'px';
        document.body.appendChild(r);
        requestAnimationFrame(() => {
          r.style.transform = 'translate(-50%, -50%) scale(3.0)';
          r.style.opacity = '0';
        });
        setTimeout(() => r.remove(), 460);
      };
    });
  });

  const page = await context.newPage();
  const cursor = { x: 960, y: 540 };
  const markers = {};

  console.log(`[web-tour] opening ${args.url} ...`);
  await page.goto(args.url, { waitUntil: 'networkidle' });
  await waitForSceneReady(page);
  await page.mouse.move(cursor.x, cursor.y);

  // Record clean start timestamp right after 3D models finish loading
  const trimStartSec = Math.max(0, (Date.now() - contextStartMs) / 1000);
  const mark = (name) => {
    markers[name] = Number(((Date.now() - contextStartMs) / 1000 - trimStartSec).toFixed(2));
    console.log(`[web-tour] t=${markers[name]}s :: ${name}`);
  };

  mark('01_overview_start');
  await snap(page, '01_overview.png');
  await page.waitForTimeout(T.introHold);

  // Gentle smooth orbit of the 3D warehouse & smooth return to Общий вид
  await smoothOrbit(page, cursor, 260, -28, T.orbitDuration);
  await page.waitForTimeout(420);
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 420);
  await page.waitForTimeout(T.postOverviewHold);

  // 2. Click SKU-001 («Защитные очки», 8 boxes)
  mark('02_sku001_select');
  await smoothClick(page, cursor, page.locator('tr.sku-row', { hasText: 'SKU-001' }), 460);
  await page.waitForTimeout(T.sku001Hold);
  await snap(page, '02_sku001.png');

  // Click chip С1–Я2–04 -> smooth camera fly-in + green focus + 3D callout + LocationCard with drone frame
  mark('03_chip_S1_Y2_04');
  await smoothClick(page, cursor, page.locator('button.loc-chip', { hasText: 'С1–Я2–04' }), 420);
  await page.waitForTimeout(T.chipFocusHold);
  await snap(page, '03_location_card.png');

  // Close LocationCard -> scroll to SKU-019 (0) -> "По итогам полёта не найдено"
  await smoothClick(page, cursor, page.locator('button[aria-label="Закрыть карточку места"]'), 420);
  mark('04_sku019_zero');
  await smoothClick(page, cursor, page.locator('tr.sku-row', { hasText: 'SKU-019' }), 480);
  await page.waitForTimeout(T.sku019Hold);

  // Clear SKU selection & return to Общий вид
  await smoothClick(page, cursor, page.locator('button[title="Сбросить выделение"]'), 360);
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 400);
  await page.waitForTimeout(T.afterResetSkuHold);

  // 3. Rack isolation: С1 -> С2 (Пр. 1) -> Пр. 2 -> С3 -> Общий вид
  mark('05_rack_isolation_S1');
  const toolbar = page.locator('.scene-toolbar');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^С1$/ }), 400);
  await page.waitForTimeout(T.rackS1Hold);

  mark('06_rack_S2_aisle1');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^С2$/ }), 360);
  await page.waitForTimeout(T.rackS2Aisle1Hold);

  mark('07_rack_S2_aisle2');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: 'Пр. 2 (07–12)' }), 380);
  await page.waitForTimeout(T.rackS2Aisle2Hold);
  await snap(page, '04_rack_s2_back.png');

  mark('08_rack_S3');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^С3$/ }), 380);
  await page.waitForTimeout(T.rackS3Hold);

  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 400);
  await page.waitForTimeout(T.afterRacksOverviewHold);

  // 4. Tab «Проверки (2)»: С2–Я2–08 & С3–Я3–05
  mark('09_review_tab');
  await smoothClick(page, cursor, page.locator('button[role="tab"]', { hasText: 'Проверки' }), 420);
  await page.waitForTimeout(T.reviewTabPause);

  mark('10_review_S2_Y2_08');
  await smoothClick(page, cursor, page.locator('button.loc-list-item', { hasText: 'С2–Я2–08' }), 380);
  await page.waitForTimeout(T.reviewNoSkuHold);

  mark('11_review_S3_Y3_05');
  await smoothClick(page, cursor, page.locator('button.loc-list-item', { hasText: 'С3–Я3–05' }), 380);
  await page.waitForTimeout(T.reviewOccludedHold);
  await snap(page, '05_review_occluded.png');

  // Close card -> switch to Товары tab -> search С2–Я1–04 -> empty confirmed card
  await smoothClick(page, cursor, page.locator('button[aria-label="Закрыть карточку места"]'), 380);
  await smoothClick(page, cursor, page.locator('button[role="tab"]', { hasText: 'Товары' }), 380);

  mark('12_search_S2_Y1_04_empty');
  const searchInput = page.locator('input.sidebar-search');
  await smoothClick(page, cursor, searchInput, 380);
  await page.keyboard.type('С2–Я1–04', { delay: 45 });
  await page.waitForTimeout(280);
  await smoothClick(page, cursor, page.locator('button.quick-loc-btn', { hasText: 'С2–Я1–04' }), 380);
  await page.waitForTimeout(T.searchEmptyHold);
  await snap(page, '06_empty_confirmed.png');

  // Switch top flight selector to baseline_run («Штатный облёт (84 коробки, 12 пустых)»)
  mark('13_switch_baseline');
  const flightSel = page.locator('select.flight-select');
  const selBox = await flightSel.boundingBox();
  if (selBox) {
    await smoothMove(page, cursor, selBox.x + selBox.width * 0.5, selBox.y + selBox.height * 0.5, 440);
    await page.evaluate(
      ({ x, y }) => window.__demoRipple?.(x, y),
      { x: selBox.x + selBox.width * 0.5, y: selBox.y + selBox.height * 0.5 },
    );
  }
  await flightSel.selectOption('baseline_run');
  await waitForSceneReady(page);
  await page.waitForTimeout(T.baselineLoadWait);

  // Re-open С2–Я1–04 in baseline_run (SKU-015 Крепёжные уголки, qty 4!)
  mark('14_baseline_S2_Y1_04_SKU015');
  await smoothClick(page, cursor, page.locator('button.quick-loc-btn', { hasText: 'С2–Я1–04' }), 400);
  await page.waitForTimeout(T.baselineFoundHold);
  await snap(page, '07_baseline_sku015.png');

  // Cleanly close card, clear search, return to Общий вид for calm finale
  await smoothClick(page, cursor, page.locator('button[aria-label="Закрыть карточку места"]'), 380);
  await smoothClick(page, cursor, page.locator('button.search-clear'), 340);
  mark('15_final_overview');
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 420);
  // Move cursor gently off to a calm neutral spot
  await smoothMove(page, cursor, 1680, 780, 480);
  await page.waitForTimeout(T.finalOverviewHold);
  mark('16_end');

  const videoObj = page.video();
  await page.close();
  await context.close();
  await browser.close();

  const rawWebm = await videoObj.path();
  console.log(`[web-tour] raw webm -> ${rawWebm}, trimming start by ${trimStartSec.toFixed(2)}s`);

  execFileSync(
    'ffmpeg',
    [
      '-v', 'error',
      '-y',
      '-ss', trimStartSec.toFixed(3),
      '-i', rawWebm,
      '-vf', 'fps=30,scale=1920:1080:flags=lanczos',
      '-c:v', 'libx264',
      '-preset', 'medium',
      '-crf', '18',
      '-pix_fmt', 'yuv420p',
      '-movflags', '+faststart',
      '-an',
      outMp4,
    ],
    { stdio: 'inherit' },
  );

  const meta = { outMp4, trimStartSec: Number(trimStartSec.toFixed(3)), markers };
  fs.writeFileSync(
    path.join(path.dirname(outMp4), 'web_tour_meta.json'),
    JSON.stringify(meta, null, 2),
    'utf-8',
  );
  console.log(JSON.stringify(meta, null, 2));
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
