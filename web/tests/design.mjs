// Exercise the built shell and the station with its own temporary data folder.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

export async function designJourney(desktop, mobile) {
  const p = desktop;
  const click = (selector) => p.click(selector);
  const tab = (name) => click(`#d-nav [data-tab=${name}]`);
  const ready = () => p.waitForSelector("#d-summary strong");
  const edit = async (id, value) => {
    await p.fill(id, value);
    await p.press(id, "Tab");
    await ready();
  };
  await click("button[data-page=design]:visible");
  await ready();
  assert.equal(await p.inputValue("#d-units"), "in");
  assert.equal(await p.inputValue("#d-maxLength"), "14");
  await edit("#d-maxLength", "12.25");
  await p.selectOption("#d-units", "mm");
  await ready();
  assert.equal(await p.inputValue("#d-maxLength"), "311.15");
  await p.selectOption("#d-units", "in");
  await ready();
  await click("[data-component=material]");
  await p.fill("[data-override=price]", "27");
  await click("#d-catalog .primary");
  await ready();
  await p.selectOption("#d-layer", "Exploded");
  await p.waitForFunction(() =>
    document.getElementById("d-overlay").textContent.includes("Computer"),
  );
  await tab("Design");
  const before = Number(await p.inputValue("#d-length"));
  const box = await p.locator("[data-handle='0'] rect").boundingBox();
  await p.mouse.move(box.x + 8, box.y + 10);
  await p.mouse.down();
  await p.mouse.move(box.x + 38, box.y + 10, { steps: 4 });
  await p.mouse.up();
  await ready();
  assert(Number(await p.inputValue("#d-length")) > before);
  await click("#d-undo");
  assert.equal(Number(await p.inputValue("#d-length")), before);
  await p.selectOption("[data-mode=length]", "fixed");
  await p.selectOption("[data-mode=crank]", "range");
  await edit("#d-crank-0", "0.5");
  await edit("#d-crank-1", "1.05");
  await click("#d-save");
  await p.fill("#name", "Inch walker");
  await click("#submit-name");
  await p.waitForSelector("#dialog", { state: "hidden" });
  await tab("Requirements");
  await p.selectOption("#d-preset", "Two-arm carry");
  await ready();
  await click("#d-test");
  await p.waitForSelector("#d-replay");
  assert.match(await p.innerText("#d-readout"), /Completed/);
  assert.match(await p.innerText("#d-summary"), /Shared grasp/);
  await click("#d-play");
  await p.press("#d-time", "End");
  await p.selectOption("#d-layer", "Balance");
  await p.waitForSelector("#d-overlay polygon", { state: "attached" });
  await click("#d-open");
  await click("#sheet [data-open='0']");
  await ready();
  assert.equal(await p.inputValue("#d-maxLength"), "12.25");
  await tab("Export");
  const [json] = await Promise.all([p.waitForEvent("download"), click("#d-json")]);
  const spec = JSON.parse(await readFile(await json.path(), "utf8"));
  assert.deepEqual(spec.locks, ["length"]);
  assert.equal(spec.ranges.crank[0], 0.0127);
  assert.equal(spec.overrides.material.price, 27);
  assert.equal(spec.maxLength, 0.31115);
  assert.equal(spec.units, "in");
  const [zip] = await Promise.all([
    p.waitForEvent("download", { timeout: 30000 }),
    click("#d-bundle"),
  ]);
  const bytes = await readFile(await zip.path());
  assert.equal(bytes.subarray(0, 2).toString(), "PK");
  for (const name of [
    "assembly.step",
    "controller.json",
    "constraints.json",
    "scene.xml",
    "parts.csv",
    "robot.urdf",
    "pivots.csv",
    "replay.json",
  ])
    assert(bytes.includes(name), name);
  await click("#d-open");
  await p.setInputFiles("#d-file", await json.path());
  await ready();
  assert.equal(await p.innerText("#d-name"), "Inch walker");
  await tab("Explore");
  await p.selectOption("#d-budget", "custom");
  await p.fill("#d-seconds", "4");
  await p.fill("#d-workers", "2");
  await p.check("#d-watch");
  await click("#d-start");
  await p.waitForSelector("[data-study-action=extend]", { timeout: 30000 });
  await click("#d-compare");
  await p.waitForSelector("#d-replay");
  assert.match(await p.innerText("#d-pair"), /Wh \/ task/);
  const held = await p.locator("#d-condition option").nth(1).getAttribute("value");
  const [record] = await Promise.all([
    p.waitForResponse((r) => r.url().includes("simulate?seed=" + held)),
    p.selectOption("#d-condition", held),
  ]);
  assert(record.ok());
  await p.waitForSelector("#d-replay");
  await p.locator("#d-pair summary").first().click();
  assert.match(await p.innerText("#d-pair"), /Heading/);
  await click("[data-use]:first-of-type");
  await ready();
  await click("#brand");
  await p.waitForSelector("#panel [data-page=design]");
  assert(await p.locator("#heading").isVisible());
  assert(await p.locator("#edition").isVisible());
  await mobile.selectOption("#workspaces", "design");
  await mobile.waitForSelector("#d-summary strong");
  await mobile.selectOption("#d-preset", "Two-arm carry");
  await mobile.tap("#d-test");
  await mobile.waitForSelector("#d-replay");
  await mobile.selectOption("#d-tabs", "Export");
  assert(await mobile.locator("#d-bundle").isVisible());
  for (const width of [390, 320]) {
    await mobile.setViewportSize({ width, height: 730 });
    assert(
      await mobile.evaluate(() =>
        ["#app", "#panel", "#work", "#d-nav", ".mainmenu"].every((selector) => {
          const el = document.querySelector(selector);
          return el.scrollWidth <= el.clientWidth + 1;
        }),
      ),
    );
  }
  await mobile.selectOption("#workspaces", "home");
  assert(await mobile.locator("#edition").isVisible());
  console.log(
    "Design · imperial round trip, direct edits, carry, STEP bundle, search and comparison passed",
  );
}
