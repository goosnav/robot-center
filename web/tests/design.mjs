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
  assert.equal(await p.locator("[data-page=design]").count(), 0);
  await click("#designer-link");
  await ready();
  assert.equal(new URL(p.url()).pathname, "/designer");
  assert.equal(await p.locator("#edition,#robots,#workspaces").count(), 0);
  assert.equal(
    await p.evaluate(() =>
      performance.getEntriesByType("resource").some((x) => x.name.includes("/robots/")),
    ),
    false,
  );
  assert.equal(await p.inputValue("#d-linkage"), "rrr");
  assert.match(await p.innerText("#stage-title"), /12 motors/);
  await click('[data-choice=legs][data-value="2"]');
  await ready();
  assert.match(await p.innerText("#stage-title"), /6 motors/);
  await click("[data-value=run]");
  await ready();
  await click("#d-test");
  await p.waitForSelector("#d-contact-chart");
  assert.match(await p.innerText("#d-readout"), /Completed/);
  assert.match(await p.innerText("#d-contacts"), /[1-9]\d* flights/);
  await p.selectOption("#d-rate", "0.25");
  await click("#d-flight");
  await p.waitForFunction(() => document.querySelector("#d-support").textContent === "Flight");
  assert.equal(await p.innerText("#d-play"), "Play");
  assert.equal(await p.inputValue("#d-layer"), "Foot contact");
  await p.selectOption("#d-rate", "1");
  await click("#d-contact-chart");
  assert.equal(await p.innerText("#d-play"), "Play");
  assert(Math.abs(Number(await p.inputValue("#d-time")) - 2) < 0.1);
  await tab("Analysis");
  await p.waitForSelector('#k-panel[aria-busy="false"] #k-plot svg');
  assert.equal(await p.locator(".k-control").count(), 3);
  await p.fill("#k-value-0", "12");
  await p.press("#k-value-0", "Enter");
  await p.waitForSelector('#k-panel[aria-busy="false"] #k-plot svg');
  await click("#k-solve");
  await p.waitForSelector('#k-panel[aria-busy="false"] #k-plot svg');
  assert.match(await p.innerText("#k-error"), /reached/);
  await tab("Requirements");
  await click("[data-type=fivebar]");
  await ready();
  assert.match(await p.innerText("#stage-title"), /8 motors/);
  await tab("Gait");
  await p.waitForSelector("#d-plan svg");
  await click("#d-test");
  await p.waitForSelector("#d-contact-chart");
  assert.match(await p.innerText("#d-readout"), /Completed/);
  await tab("Analysis");
  await p.waitForSelector('#k-panel[aria-busy="false"] #k-plot svg');
  assert.equal(await p.locator(".k-control").count(), 2);
  await tab("Requirements");
  await click("[data-type=jansen]");
  await ready();
  assert.match(await p.innerText("#stage-title"), /Wind walker/);
  await p.selectOption("#d-preset", "Two-motor walker");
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
  await tab("Analysis");
  const solved = () => p.waitForSelector('#k-panel[aria-busy="false"] #k-plot svg');
  await solved();
  assert.equal(await p.inputValue("#k-part"), "arm1");
  assert.match(await p.innerText("#k-rows"), /Forward kinematics/);
  const startPoint = await p.innerText("#k-point");
  await p.fill("#k-value-0", "25");
  await p.press("#k-value-0", "Enter");
  await solved();
  const moved = await p.innerText("#k-point");
  assert.notEqual(moved, startPoint);
  assert.match(await p.innerText("#k-rows"), /25.00°/);
  await click("#k-solve");
  await solved();
  assert.match(await p.innerText("#k-error"), /reached/);
  assert(Math.abs(25 - Number(await p.inputValue("#k-value-0"))) < 0.001);
  await p.fill("#k-target-2", "15");
  await click("#k-solve");
  await solved();
  assert.match(await p.innerText("#k-error"), /Outside reach/);
  await p.selectOption("#d-units", "mm");
  await solved();
  assert.equal(await p.inputValue("#k-target-2"), "381");
  await p.selectOption("#k-part", "arm2");
  await solved();
  assert(Number(await p.inputValue("#k-target-0")) > 0);
  await click("#k-isolate");
  await click("#k-plot svg");
  await solved();
  assert.match(await p.innerText("#k-error"), /reached/);
  const [work] = await Promise.all([p.waitForEvent("download"), click("#k-download")]);
  const worksheet = await readFile(await work.path(), "utf8");
  assert.match(worksheet, /Arm 2/);
  assert.match(worksheet, /Inverse kinematics/);
  assert.match(worksheet, / mm/);
  await p.selectOption("#k-part", "drive");
  await solved();
  await p.fill("#k-target-0", "9000");
  await click("#k-solve");
  await solved();
  assert.match(await p.innerText("#k-error"), /Rate limited/);
  await click("#d-test");
  await p.waitForSelector("#d-replay");
  assert.equal(await p.locator("#k-sheet").count(), 0);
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
  await tab("Design");
  await p.selectOption("#d-isolate", "leg2_");
  await tab("Analysis");
  await solved();
  assert.equal(await p.inputValue("#k-part"), "leg2");
  const initial = await p.innerText("#k-point");
  await click("#k-play");
  await p.waitForFunction(() => Number(document.querySelector("#k-time")?.value) > 0.1);
  await click("#k-play");
  await solved();
  assert.notEqual(await p.innerText("#k-point"), initial);
  assert.match(await p.innerText("#k-rows"), /Synchronized drive/);
  await p.press("#k-slider-0", "Home");
  await solved();
  assert.equal(Number(await p.inputValue("#k-value-0")), -180);
  await click("#k-solve");
  await solved();
  assert.match(await p.innerText("#k-error"), /reached/);
  await tab("Export");
  await ready();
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
    "kinematics.txt",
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
  await click("#center-link");
  await p.waitForSelector("#panel [data-page=simulate]");
  assert(await p.locator("#heading").isVisible());
  assert(await p.locator("#edition").isVisible());
  await mobile.selectOption("#workspaces", "home");
  await mobile.tap("#designer-link");
  await mobile.waitForSelector("#d-summary strong");
  await mobile.selectOption("#d-preset", "Two-arm carry");
  await mobile.tap("#d-test");
  await mobile.waitForSelector("#d-replay");
  await mobile.selectOption("#d-tabs", "Analysis");
  await mobile.waitForSelector("#k-go");
  await mobile.tap("#k-go");
  await mobile.selectOption("#k-jump", { label: "Inverse kinematics" });
  assert.match(await mobile.innerText("#k-rows"), /Inverse kinematics/);
  for (const width of [390, 320]) {
    await mobile.setViewportSize({ width, height: 730 });
    assert(
      await mobile.evaluate(() =>
        ["#app", "#panel", "#work", "#d-nav", "#design-head"].every((selector) => {
          const el = document.querySelector(selector);
          return el.scrollWidth <= el.clientWidth + 1;
        }),
      ),
    );
  }
  await mobile.selectOption("#d-tabs", "Export");
  await mobile.waitForSelector("#d-bundle");
  assert(await mobile.locator("#d-bundle").isVisible());
  await mobile.tap("#center-link");
  await mobile.waitForSelector("#edition");
  console.log(
    "Design · imperial round trip, direct edits, FK/IK, gait, carry, STEP bundle, search and comparison passed",
  );
}
