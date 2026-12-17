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

function findChromiumExecutable() {
  const localAppData = process.env.LOCALAPPDATA;
  if (!localAppData) return undefined;
  const base = path.join(localAppData, 'ms-playwright');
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
  const url = process.argv[2] || 'http://127.0.0.1:5173';
  const outDir = path.resolve(process.argv[3] || 'sim/out/investor_demo_video/ui_review');
  fs.mkdirSync(outDir, { recursive: true });

  const { chromium } = loadPlaywright();
  const executablePath = findChromiumExecutable();
  console.log('Using Chromium:', executablePath);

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

  const context = await browser.newContext({
    viewport: { width: 1920, height: 1080 },
    deviceScaleFactor: 1,
  });
  const page = await context.newPage();

  const consoleErrors = [];
  page.on('console', (msg) => {
    if (msg.type() === 'error') consoleErrors.push(msg.text());
  });
  page.on('pageerror', (err) => {
    consoleErrors.push(String(err));
  });

  await page.goto(url, { waitUntil: 'networkidle', timeout: 30000 });
  await page.locator('.scene-loading').waitFor({ state: 'detached', timeout: 30000 });
  await page.waitForTimeout(1400);

  // 1. Day 7 (17 дек) vs Day 6 (16 дек)
  const shot1 = path.join(outDir, '01_day7_compare_day6.png');
  await page.screenshot({ path: shot1 });
  console.log('Saved:', shot1);

  // 2. Day 4 (14 дек) vs Day 3 (13 дек) — click 14 дек on the bottom timeline
  await page.locator('.timeline-node', { hasText: '14 дек' }).click();
  await page.waitForTimeout(900);
  const shot2 = path.join(outDir, '02_day4_compare_day3.png');
  await page.screenshot({ path: shot2 });
  console.log('Saved:', shot2);

  // 3. Return to Day 7 (17 дек) and switch to Table view
  await page.locator('.timeline-node', { hasText: '17 дек' }).click();
  await page.waitForTimeout(600);
  await page.locator('.view-switch-btn', { hasText: 'Таблица' }).click();
  await page.waitForTimeout(700);
  const shot3 = path.join(outDir, '03_table_view.png');
  await page.screenshot({ path: shot3 });
  console.log('Saved:', shot3);

  // 4. Return to Map view and open "История перемещений" with real drone photo
  await page.locator('.view-switch-btn', { hasText: 'Карта склада' }).click();
  await page.waitForTimeout(900);
  await page.locator('.history-action-btn').click();
  await page.waitForTimeout(900);
  const shot4 = path.join(outDir, '04_movements_and_photo.png');
  await page.screenshot({ path: shot4 });
  console.log('Saved:', shot4);

  if (consoleErrors.length > 0) {
    console.error('Console/page errors:', consoleErrors);
  } else {
    console.log('Zero console/page errors.');
  }

  await browser.close();
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
