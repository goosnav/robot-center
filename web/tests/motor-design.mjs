// Run against a disposable Robot Center service. Starts one short search on two workers.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { chromium } from "playwright-core";

const url = process.argv[2];
assert(url && new URL(url).hostname === "127.0.0.1", "Pass the disposable local test server URL");
const browser = await chromium.launch({
  channel: process.env.CHROMIUM_CHANNEL || "chrome",
  args: ["--enable-unsafe-swiftshader"],
});
try {
  const errors = [];
  const p = await browser.newPage({
    viewport: { width: 1240, height: 800 },
    reducedMotion: "reduce",
  });
  p.on("pageerror", (e) => errors.push(e.message));
  p.setDefaultTimeout(12000);
  const tab = (t) => p.click(`button[data-tab="${t}"]`);
  const text = (id) => p.innerText("#" + id);
  const wait = (id) => p.waitForSelector("#" + id);
  const ready = () => wait("d-summary strong");
  const brief = async (value) => {
    await p.fill("#d-request", value);
    await p.press("#d-request", "Enter");
    await ready();
  };
  await p.goto(url);
  await p.click("#designer-home");
  await ready();
  assert.equal(new URL(p.url()).pathname, "/designer");
  for (const [request, type, count, dof] of [
    ["serial 5 motor arm", "serial-arm", 5, 5],
    ["6 legged spider robot with 3 motors per leg", "spider", 18, 3],
    ["parallel 6 motos arms", "parallel-arm", 6, 6],
  ]) {
    await brief(request);
    assert.match(await text("d-allocation"), new RegExp("= " + count + " motors"));
    assert.equal(await p.getAttribute(`[data-type="${type}"]`, "aria-pressed"), "true");
    await p.click("#d-test");
    await wait("d-replay");
    assert.match(await text("d-readout"), /Completed/);
    await tab("Analysis");
    await wait("k-value-0");
    assert.equal(await p.locator(".k-control").count(), dof);
    await tab("BOM");
    await wait("d-parts");
    for (const action of ["d-parts", "d-stock"]) {
      const [file] = await Promise.all([p.waitForEvent("download"), p.click("#" + action)]);
      const csv = await readFile(await file.path(), "utf8");
      assert.match(csv, action === "d-stock" ? /X \(in\)/ : /LX-16A/);
      if (action === "d-parts") {
        assert.match(csv, /"Total"/);
        const qty = csv
          .split(/\r?\n/)
          .filter((l) => l.includes("LX-16A"))
          .reduce((n, l) => n + Number(l.split('",')[2].split(",")[0]), 0);
        assert.equal(qty, count);
      }
    }
    await tab("Requirements");
    await ready();
  }
  await p.click("#d-explore");
  await wait("d-layouts details");
  await p.click("#d-vary-arm");
  await wait("d-layouts details");
  assert.match(await text("d-layouts"), /2 compatible/);
  await p.selectOption("#d-budget", "custom");
  await p.fill("#d-seconds", "5");
  await p.fill("#d-workers", "2");
  await p.click("#d-start");
  await p.waitForSelector('[data-study-action="extend"]', { timeout: 25000 });
  await p.click("#d-compare");
  await wait("d-pair [data-use]");
  assert.match(await text("d-pair"), /5\/5/);
  await p.locator("#d-pair [data-use]").first().click();
  await ready();
  assert.match(await text("stage-title"), /6 motors/);
  await tab("BOM");
  await wait("d-parts");
  assert.match(await text("d-bom"), /6 motors/);
  await tab("Requirements");
  await p.fill("#d-request", "parallel 5 motor arm");
  await p.press("#d-request", "Enter");
  await wait("message");
  assert.match(await text("message"), /parallel takes 3 or 6/i);
  await p.click("#dismiss");
  for (const width of [390, 320]) {
    await p.setViewportSize({ width, height: 810 });
    await p.selectOption("#d-tabs", "Requirements");
    await brief("six-legged spider with three motors per leg");
    await p.selectOption("#d-tabs", "BOM");
    await wait("d-parts");
    assert(
      await p.evaluate(() =>
        ["#app", "#panel", "#work", "#d-nav", "#design-head", "#d-bom"].every((id) => {
          const el = document.querySelector(id);
          return el.scrollWidth <= el.clientWidth + 1;
        }),
      ),
    );
  }
  assert.deepEqual(errors, []);
  console.log(
    "Motor briefs, MuJoCo, analysis, both CSVs, evolution, finalist BOM and mobile views passed",
  );
} finally {
  await browser.close();
}
