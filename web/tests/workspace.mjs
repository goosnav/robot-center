// Pass a disposable local Robot Center URL. All edits live in the browser draft.
import assert from "node:assert/strict";
import { chromium } from "playwright-core";

const url = process.argv[2];
assert(url && new URL(url).hostname === "127.0.0.1", "Pass the disposable local test server URL");
const browser = await chromium.launch({
  channel: process.env.CHROMIUM_CHANNEL || "chrome",
  args: ["--enable-unsafe-swiftshader"],
});
try {
  const errors = [];
  for (const width of [1240, 320]) {
    const mobile = width === 320;
    const p = await browser.newPage({
      viewport: { width, height: mobile ? 730 : 800 },
      isMobile: mobile,
      hasTouch: mobile,
      reducedMotion: "reduce",
    });
    p.setDefaultTimeout(12000);
    p.on("pageerror", (e) => errors.push(e.message));
    const solved = () => p.waitForSelector('#k-panel[aria-busy="false"] #w-samples');
    await p.goto(new URL("/designer", url).href);
    await p.waitForSelector("#d-summary strong");
    await p.selectOption("#d-preset", "Serial arm");
    await p.waitForSelector("#d-summary strong");
    await p.selectOption("#d-armType", "morph");
    await p.waitForFunction(() =>
      document.querySelector("#stage-title").textContent.includes("Generated"),
    );
    await p.waitForSelector("#d-workspace");
    const launch = await p.locator("#d-workspace").boundingBox();
    assert(launch && launch.x >= 0 && launch.x + launch.width <= width, "Workspace action must fit");
    await p.click("#d-workspace");
    await solved();
    assert.equal(await p.locator(".k-control").count(), 5);
    assert.match(await p.innerText("#w-key"), /samples.*Unknown.*Out of reach/s);
    for (const projection of ["YZ", "XY", "XZ"]) {
      await p.selectOption("#w-plane", projection);
      await p.locator("#k-plot svg").scrollIntoViewIfNeeded();
      // Use a rendered sample to check the projection and inverse mapping together.
      const dot = await p.locator("#w-samples").evaluate((path) => {
        const q = path
          .getPointAtLength(path.getTotalLength() / 3)
          .matrixTransform(path.getScreenCTM());
        return [q.x, q.y];
      });
      const [res] = await Promise.all([
        p.waitForResponse((r) => r.url().endsWith("/api/designs/analysis")),
        mobile ? p.touchscreen.tap(...dot) : p.mouse.click(...dot),
      ]);
      assert.equal((await res.json()).reached, true);
      await solved();
      assert.match(await p.innerText("#w-result"), /Target reached/);
    }
    for (const visible of [false, true]) {
      await p.click("#w-cloud");
      await p.waitForFunction(
        (on) => document.querySelector("#d-caption").textContent.includes("Green samples") === on,
        visible,
      );
    }
    await p.click("#w-ranges summary");
    assert.equal(await p.locator("#w-ranges tbody tr").count(), 3);
    assert(
      await p.evaluate(() =>
        ["#app", "#panel", "#k-workspace"].every((id) => {
          const el = document.querySelector(id);
          return el.scrollWidth <= el.clientWidth + 1;
        }),
      ),
    );
    await p.fill("#k-target-2", "1000");
    await p.click("#k-solve");
    await solved();
    assert.match(await p.innerText("#w-result"), /Outside reach/);
    await p.close();
  }
  assert.deepEqual(errors, []);
  console.log("Generated arm workspace, projected targets, 3D points and 320px touch layout passed");
} finally {
  await browser.close();
}
