// Renders flowchart.html (the system flowchart for the review deck, slide 21) to
// ../assets/System_Flowchart_corrected.png at 2160 x 1508 px (1080 x 754 at 2x).
// Run:  node render_flowchart.js     (needs Playwright with Chromium)
const path = require('path');
const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch();
  const p = await b.newPage({ viewport: { width: 1080, height: 754 }, deviceScaleFactor: 2 });
  await p.goto('file://' + path.join(__dirname, 'flowchart.html'));
  await p.waitForTimeout(500);
  // report any text that overflows its box
  const over = await p.evaluate(() => [...document.querySelectorAll('.box, .timing')]
    .filter(e => e.scrollHeight > e.clientHeight + 1 || e.scrollWidth > e.clientWidth + 1)
    .map(e => e.textContent.trim().slice(0, 40)));
  console.log('overflow:', JSON.stringify(over));
  await p.locator('#c').screenshot({ path: path.join(__dirname, '..', 'assets', 'System_Flowchart_corrected.png') });
  await b.close();
})();
