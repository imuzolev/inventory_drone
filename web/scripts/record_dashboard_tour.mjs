/**
 * Continuous 1920x1080 @ 30fps Playwright tour of the 3D Warehouse Dashboard (v2).
 *
 * Showcases all capabilities of the compact warehouse digital twin:
 *  - Overview of the 3 racks (С1/С2/С3) + smooth 3D orbit
 *  - SKU selection with automatic dimming of non-matching boxes + aisle fly-in
 *  - Evidence photo & 7-day movement drawer (real drone side-camera frame + sensors)
 *  - Zero-stock SKU handling (SKU-019 -> "По итогам полёта не найдено")
 *  - Rack isolation (С1, С2 Пр. 1 & Пр. 2, С3) + tier filtering (Я3) + Общий вид
 *  - Collapsing both left panels (nav + compact table) for full-screen 3D & 2D plan view
 *  - Review workflow ("Проверки": С2–Я2–08 missing SKU, С3–Я3–05 occluded) + search empty slot (С2–Я1–04)
 *  - 7-day history timeline & day-to-day comparison (15 дек real flight -> 17 дек vs 16 дек ghosts & KPIs)
 *  - Reports & Settings views -> calm finale overview
 *
 * Usage:
 *   node web/scripts/record_dashboard_tour.mjs \
 *     --url http://127.0.0.1:4173 \
 *     --out sim/out/investor_demo_video/web_tour_v2.mp4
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
    out: 'sim/out/investor_demo_video/web_tour_v2.mp4',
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

const DEFAULT_TIMINGS = {
  introHold: 1800,
  orbitDuration: 2200,
  postOverviewHold: 900,
  sku001Hold: 2200,
  chipFocusHold: 2000,
  drawerHold: 3200,
  sku019Hold: 1800,
  afterResetSkuHold: 900,
  rackS1Hold: 2000,
  rackS2Aisle1Hold: 1800,
  rackS2Aisle2Hold: 2200,
  tier3Hold: 1900,
  rackS3Hold: 2000,
  afterRacksOverviewHold: 800,
  collapsed3dHold: 1800,
  plan2dHold: 2000,
  reviewTabPause: 500,
  reviewNoSkuHold: 2600,
  reviewOccludedHold: 2600,
  searchEmptyHold: 2600,
  timelineDay15Hold: 2400,
  timelineDay16Hold: 1600,
  timelineDay17Hold: 2000,
  reportsHold: 2600,
  settingsHold: 1800,
  finalOverviewHold: 2600,
};

async function smoothMove(page, state, toX, toY, durationMs = 380) {
  const steps = Math.max(10, Math.min(26, Math.round(durationMs / 20)));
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

async function smoothClick(page, state, locator, durationMs = 380) {
  await locator.waitFor({ state: 'visible', timeout: 15000 });
  await locator.scrollIntoViewIfNeeded();
  await page.waitForTimeout(70);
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
  await page.waitForTimeout(130);
}

async function smoothOrbit(page, state, dx, dy, durationMs = 2200) {
  const canvas = page.locator('canvas.babylon-canvas');
  const box = await canvas.boundingBox();
  if (!box) return;
  const sx = box.x + box.width * 0.54;
  const sy = box.y + box.height * 0.52;
  await smoothMove(page, state, sx, sy, 340);
  await page.mouse.down();
  const steps = 40;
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

async function main() {
  const args = parseArgs(process.argv.slice(2));
  const outMp4 = path.resolve(args.out);
  const shotsDir = args.shotsDir ? path.resolve(args.shotsDir) : null;
  const rawVideoDir = path.join(path.dirname(outMp4), '_pw_raw_v2');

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

  // Tasteful presentation cursor & click ripple (recording only)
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
          transition: transform 0.40s ease-out, opacity 0.40s ease-out;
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
        setTimeout(() => r.remove(), 440);
      };
    });
  });

  const page = await context.newPage();
  const cursor = { x: 1120, y: 520 };
  const markers = {};

  console.log(`[web-tour-v2] opening ${args.url} ...`);
  await page.goto(args.url, { waitUntil: 'networkidle' });
  await waitForSceneReady(page);
  await page.mouse.move(cursor.x, cursor.y);

  // Start cleanly with unselected full-color overview first
  const initClear = page.locator('button[aria-label="Сбросить выделение"]');
  if (await initClear.isVisible()) {
    await initClear.click();
    await page.waitForTimeout(350);
  }

  const trimStartSec = Math.max(0, (Date.now() - contextStartMs) / 1000);
  const mark = (name) => {
    markers[name] = Number(((Date.now() - contextStartMs) / 1000 - trimStartSec).toFixed(2));
    console.log(`[web-tour-v2] t=${markers[name]}s :: ${name}`);
  };

  // 1. Clean 3-rack overview + smooth 3D orbit
  mark('01_overview_start');
  await snap(page, '01_overview.png');
  await page.waitForTimeout(T.introHold);

  await smoothOrbit(page, cursor, 260, -24, T.orbitDuration);
  await page.waitForTimeout(320);
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 380);
  await page.waitForTimeout(T.postOverviewHold);

  // 2. Select SKU-001 -> all 8 boxes glow green while all other boxes dim cleanly
  mark('02_sku001_dim_highlight');
  await smoothClick(page, cursor, page.locator('tr.cs-sku-row', { hasText: 'SKU-001' }), 420);
  await page.waitForTimeout(T.sku001Hold);
  await snap(page, '02_sku001_dimmed.png');

  // Fly into aisle to inspect chip С1–Я2–04 + open evidence photo & 7-day movement drawer
  mark('03_chip_S1_Y2_04_focus');
  await smoothClick(page, cursor, page.locator('button.cs-loc-chip', { hasText: 'С1–Я2–04' }), 380);
  await page.waitForTimeout(T.chipFocusHold);

  mark('04_history_photo_drawer');
  await smoothClick(
    page,
    cursor,
    page.locator('button[aria-label="История перемещений и кадр дрона"]'),
    360,
  );
  await page.waitForTimeout(T.drawerHold);
  await snap(page, '03_evidence_drawer.png');

  // Close drawer -> select zero-stock SKU-019 ("По итогам полёта не найдено") -> clear
  await smoothClick(page, cursor, page.locator('button[aria-label="Закрыть панель истории"]'), 360);
  mark('05_sku019_zero');
  await smoothClick(page, cursor, page.locator('tr.cs-sku-row', { hasText: 'SKU-019' }), 420);
  await page.waitForTimeout(T.sku019Hold);

  await smoothClick(page, cursor, page.locator('button[aria-label="Сбросить выделение"]'), 340);
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 380);
  await page.waitForTimeout(T.afterResetSkuHold);

  // 3. Individual rack isolation (С1 -> С2 Пр. 1 -> С2 Пр. 2 -> Я3 -> С3 -> Общий вид)
  const toolbar = page.locator('.scene-toolbar');
  mark('06_rack_S1');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^С1$/ }), 360);
  await page.waitForTimeout(T.rackS1Hold);

  mark('07_rack_S2_aisle1');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^С2$/ }), 340);
  await page.waitForTimeout(T.rackS2Aisle1Hold);

  mark('08_rack_S2_aisle2');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: 'Пр. 2 (07–12)' }), 360);
  await page.waitForTimeout(T.rackS2Aisle2Hold);
  await snap(page, '04_rack_s2_aisle2.png');

  mark('09_tier_3_filter');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^Я3$/ }), 340);
  await page.waitForTimeout(T.tier3Hold);

  mark('10_rack_S3');
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^Все$/ }).nth(1), 320);
  await smoothClick(page, cursor, toolbar.locator('button.seg-btn', { hasText: /^С3$/ }), 340);
  await page.waitForTimeout(T.rackS3Hold);

  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 380);
  await page.waitForTimeout(T.afterRacksOverviewHold);

  // 4. Collapsible panels (full-screen 3D) + 2D top-down plan + restore
  mark('11_collapse_panels_fullscreen');
  await smoothClick(page, cursor, page.locator('button[aria-label="Свернуть боковую панель"]'), 380);
  await smoothClick(page, cursor, page.locator('button[aria-label="Свернуть таблицу"]'), 340);
  await page.waitForTimeout(T.collapsed3dHold);
  await snap(page, '05_fullscreen_collapsed.png');

  mark('12_view_2d_plan');
  await smoothClick(page, cursor, page.locator('.viewport-rail button.rail-btn', { hasText: /^2D$/ }), 400);
  await page.waitForTimeout(T.plan2dHold);
  await snap(page, '06_plan_2d.png');

  await smoothClick(page, cursor, page.locator('.viewport-rail button.rail-btn', { hasText: /^3D$/ }), 360);
  await smoothClick(page, cursor, page.locator('button[aria-label="Развернуть боковую панель"]'), 380);
  await smoothClick(page, cursor, page.locator('button[aria-label="Развернуть таблицу"]'), 340);
  await page.waitForTimeout(500);

  // 5. Review workflow: Проверки (2) -> С2–Я2–08 (Нет SKU) & С3–Я3–05 (Не осмотрено)
  mark('13_review_tab');
  await smoothClick(page, cursor, page.locator('button.cs-tab-btn', { hasText: 'Проверки' }), 360);
  await page.waitForTimeout(T.reviewTabPause);

  mark('14_review_S2_Y2_08');
  await smoothClick(page, cursor, page.locator('button.cs-review-item', { hasText: 'С2–Я2–08' }), 360);
  await page.waitForTimeout(T.reviewNoSkuHold);
  await snap(page, '07_review_no_sku.png');

  mark('15_review_S3_Y3_05');
  await smoothClick(page, cursor, page.locator('button.cs-review-item', { hasText: 'С3–Я3–05' }), 360);
  await page.waitForTimeout(T.reviewOccludedHold);
  await snap(page, '08_review_occluded.png');

  // Switch back to Товары -> search С2–Я1–04 (Пусто, подтверждено) -> jump + evidence photo
  await smoothClick(page, cursor, page.locator('button.cs-tab-btn', { hasText: 'Товары' }), 340);
  mark('16_search_empty_slot');
  const searchInput = page.locator('input.cs-search-input');
  await smoothClick(page, cursor, searchInput, 340);
  await page.keyboard.type('С2–Я1–04', { delay: 42 });
  await page.waitForTimeout(260);
  await smoothClick(page, cursor, page.locator('button.cs-quick-loc-btn', { hasText: 'С2–Я1–04' }), 340);
  await page.waitForTimeout(T.searchEmptyHold);
  await smoothClick(page, cursor, page.locator('button.cs-search-clear'), 300);
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 380);
  await page.waitForTimeout(600);

  // 6. 7-day warehouse history timeline & day comparison (15 дек -> 16 дек -> 17 дек)
  mark('17_timeline_15_dec');
  await smoothClick(page, cursor, page.locator('button.timeline-node', { hasText: '15 дек' }), 420);
  await page.waitForTimeout(T.timelineDay15Hold);
  await snap(page, '09_history_15dec.png');

  mark('18_timeline_16_dec');
  await smoothClick(page, cursor, page.locator('button.timeline-node', { hasText: '16 дек' }), 340);
  await page.waitForTimeout(T.timelineDay16Hold);

  mark('19_timeline_17_dec');
  await smoothClick(page, cursor, page.locator('button.timeline-node', { hasText: '17 дек' }), 340);
  await page.waitForTimeout(T.timelineDay17Hold);

  // 7. Reports & Settings sections -> return to Warehouse Overview finale
  mark('20_reports_view');
  await smoothClick(page, cursor, page.locator('nav.left-nav button.nav-item', { hasText: 'Отчёты' }), 400);
  await page.waitForTimeout(T.reportsHold);
  await snap(page, '10_reports.png');

  mark('21_settings_view');
  await smoothClick(page, cursor, page.locator('nav.left-nav button.nav-item', { hasText: 'Настройки' }), 360);
  await page.waitForTimeout(T.settingsHold);

  mark('22_final_overview');
  await smoothClick(page, cursor, page.locator('nav.left-nav button.nav-item', { hasText: 'Склад' }), 360);
  await page.waitForTimeout(500);
  // Clear default highlight for rich full-color warehouse finale
  if (await initClear.isVisible()) {
    await smoothClick(page, cursor, initClear, 320);
  }
  await smoothClick(page, cursor, page.locator('button.reset-view-btn'), 380);
  await smoothMove(page, cursor, 1680, 780, 450);
  await page.waitForTimeout(T.finalOverviewHold);
  mark('23_end');

  const videoObj = page.video();
  await page.close();
  await context.close();
  await browser.close();

  const rawWebm = await videoObj.path();
  console.log(`[web-tour-v2] raw webm -> ${rawWebm}, trimming start by ${trimStartSec.toFixed(2)}s`);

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
    path.join(path.dirname(outMp4), 'web_tour_v2_meta.json'),
    JSON.stringify(meta, null, 2),
    'utf-8',
  );
  console.log(JSON.stringify(meta, null, 2));
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
