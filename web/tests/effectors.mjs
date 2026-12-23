// Run against a disposable station. Saves one local tool and downloads a package.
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
  const desktop = { width: 1240, height: 800 };
  const p = await browser.newPage({ viewport: desktop, reducedMotion: "reduce" });
  p.on("pageerror", (e) => errors.push(e.message));
  p.setDefaultTimeout(12000);
  const tab = (t) => p.click(`button[data-tab="${t}"]`);
  const shows = (selector, hasText) => p.locator(selector).filter({ hasText }).first().waitFor();
  const edit = async (field, value) => {
    await p.fill(field, value);
    await p.press(field, "Tab");
  };
  const trial = async (pads) => {
    const success = pads > 0;
    const [response] = await Promise.all([
      p.waitForResponse("**/api/effectors/test"),
      p.click("#e-test"),
    ]);
    const result = await response.json();
    assert.equal(result.success, success, result.reason);
    await shows("#e-stage", "Transfer trial");
    await shows("#e-meta", success ? /Passed/i : /Failed/i);
    const at = (name) => result.phases.find((phase) => phase.name === name).time;
    await p.fill("#e-travel", ((at("Transfer") + at("Lower")) / 2).toFixed(3));
    await shows("#d-readout", "Transfer");
    await shows("#d-readout", pads + " pads");
  };

  await p.goto(url);
  await p.click("#effector-home");
  await p.waitForSelector("#e-width");
  assert.equal(new URL(p.url()).pathname, "/effectors");
  assert.equal(await p.inputValue("#e-units"), "in");

  await edit("#e-mass", "3000");
  await shows("#panel", /below the factored lifting load/i);
  await trial(0);
  await p.click("#e-undo");
  await tab("Part");
  assert.equal(await p.inputValue("#e-mass"), "50");

  await edit("#e-width", "1.25");
  await p.click("#e-size");
  await shows('[data-option="0"]', "3/3 transfers");
  await p.click('[data-option="0"]');
  await tab("Tool");
  const opening = await p.inputValue("#e-opening");
  assert(+opening > 1.25 && +opening < 2);
  await trial(2);
  await tab("Analysis");
  await shows("#panel", "Minimum loaded pads");
  await p.click('#e-results [data-seek]:has-text("Release")');
  await shows("#d-readout", "Release");

  const name = "Fixture jaws";
  await p.click("#e-save");
  await p.fill("#name", name);
  await p.click("#submit-name");
  await p.waitForSelector("#dialog", { state: "hidden" });
  await p.click('[data-kind="radial"]');
  await shows("#panel", /require a round workpiece/i);
  await p.selectOption('[data-param="object"]', "cylinder");
  await trial(3);
  await p.click('[data-kind="vacuum"]');
  await p.click("#e-test");
  await shows("#panel", "Minimum cup");
  await tab("BOM");
  await shows("#panel", "Bellows cup");
  await p.click("#e-open");
  await p.click('#dialog [data-saved="0"]');
  await shows("#d-name", name);
  await tab("Tool");
  assert.equal(await p.inputValue("#e-opening"), opening);
  await tab("BOM");
  await shows("#panel", "Geared jaw drive");

  const [file] = await Promise.all([p.waitForEvent("download"), p.click("#e-export")]);
  const zip = await readFile(await file.path());
  assert.equal(zip.readUInt32LE(0), 0x04034b50);
  for (const path of [
    "effector.json",
    "tool.urdf",
    "tool.step",
    "parts.csv",
    "scene.xml",
    "trial.json",
  ]) {
    assert(zip.includes(path), `Missing ${path} in tool package`);
  }

  for (const width of [390, 320]) {
    await p.setViewportSize({ width, height: 810 });
    await tab("Part");
    assert.equal(await p.inputValue("#e-width"), "1.25");
    await tab("BOM");
    await p.waitForSelector("#e-csv");
    const overflow = await p.evaluate(() =>
      ["app", "design-head", "work", "d-nav", "e-tabs", "panel"].filter((id) => {
        const el = document.getElementById(id);
        return el.scrollWidth > el.clientWidth + 1;
      }),
    );
    assert.deepEqual(overflow, [], `Overflow at ${width}px: ${overflow}`);
  }
  await p.setViewportSize(desktop);
  await p.click("#e-mount");
  await p.selectOption("#e-target", "serial");
  await shows("#e-budget", "6 motors total");
  await p.click("#e-attach");
  await shows("#d-allocation", /1 arm × 5 \+ 1 tool = 6 motors/);
  assert.equal(new URL(p.url()).pathname, "/designer");
  assert.equal(await p.innerText(".d-mounted strong"), name);
  await tab("BOM");
  await shows("#d-bom", "6 motors");
  await shows("#d-bom", "Geared jaw drive");
  await tab("Requirements");
  await p.click("#d-remove-tool");
  await shows("#d-allocation", /1 arm × 5 = 5 motors/);
  await p.click("#d-undo");
  await shows("#d-allocation", "1 tool = 6 motors");
  assert.equal(await p.innerText(".d-mounted strong"), name);
  assert.deepEqual(errors, []);
  console.log(
    "Grip failure, sizing, transfer, saved tool, export, phone widths, wrist BOM and undo passed",
  );
} finally {
  await browser.close();
}
