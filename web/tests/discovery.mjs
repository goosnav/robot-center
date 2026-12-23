// Start against a disposable local station. Creates a short generated-only study.
import assert from "node:assert/strict";
import { chromium } from "playwright-core";
const url = process.argv[2];
assert(url && new URL(url).hostname === "127.0.0.1", "Pass a local test server URL");
const b = await chromium.launch({
  channel: process.env.CHROMIUM_CHANNEL || "chrome",
  args: ["--enable-unsafe-swiftshader"],
});
try {
  const errors = [];
  const p = await b.newPage({ viewport: { width: 1170, height: 780 }, reducedMotion: "reduce" });
  p.setDefaultTimeout(12000);
  p.on("pageerror", (e) => errors.push(e.message));
  const ready = () => p.waitForSelector("#d-summary strong");
  const tab = (key) => p.click(`button[data-tab="${key}"]`);
  const preview = () => p.waitForResponse((r) => r.url().endsWith("/api/designs/preview"));
  await p.goto(new URL("/designer", url).href);
  await ready();
  await p.click("#d-open");
  const examples = p.locator("#d-examples .d-reference");
  assert.equal(await examples.count(), 6);
  const fromScratch = examples.filter({ hasText: /arm.*from scratch/ });
  const [opened] = await Promise.all([preview(), fromScratch.locator("button").first().click()]);
  assert.equal((await opened.json()).spec.armType, "morph");
  await ready();
  await p.selectOption("#d-preset", "Direct quadruped");
  await ready();
  await tab("Explore");
  assert.equal(await p.inputValue("#d-discovery"), "discover");
  assert.equal(await p.locator("[data-trial]:checked").count(), 4);
  assert.equal(await p.inputValue("#d-jump"), "0.25");
  await p.selectOption("#d-discovery", "scratch");
  await p.waitForSelector("#d-layouts details");
  assert.match(await p.innerText("#d-method"), /Randomize/);
  await p.selectOption("#d-discovery", "invent");
  await p.selectOption("#d-motors", "8");
  await p.waitForSelector("#d-layouts details");
  assert.match(await p.innerText("#d-layouts"), /Generated legs/);
  await p.selectOption("#d-budget", "custom");
  await p.fill("#d-seconds", "6");
  await p.fill("#d-workers", "2");
  const [response] = await Promise.all([
    p.waitForResponse((r) => r.url().endsWith("/api/studies")),
    p.click("#d-start"),
  ]);
  const study = await response.json();
  assert.deepEqual(study.tasks, ["walk", "turn", "run", "jump"]);
  assert.equal(study.discovery, "invent");
  await p.waitForSelector("[data-study-action=extend]", { timeout: 45000 });
  const run = await (await p.request.get(new URL("/api/studies/" + study.id, url).href)).json();
  assert(run.retainedGraphs > 1 && run.tested >= 8);
  const best = run.candidates[0];
  assert.equal(best.spec.motors, 8);
  assert.equal(best.trials, 20);
  assert.equal(best.nominalPasses, best.profiles.filter((p) => p.nominal).length);
  assert(best.outcomes.every((o) => o.seed >= 2 ** 31));
  await p.click("#d-compare");
  await p.waitForSelector("#d-replay");
  await p.selectOption("#d-task-replay", "jump");
  await p.waitForSelector("#d-replay");
  const seed = best.outcomes[0].seed;
  const [replayed] = await Promise.all([
    p.waitForResponse(
      (r) =>
        r.url().includes("simulate?seed=" + seed) &&
        r.request().postDataJSON().task === "jump" &&
        r
          .request()
          .postDataJSON()
          .name.startsWith(best.id + " · "),
    ),
    p.selectOption("#d-condition", String(seed)),
  ]);
  const m = await replayed.json();
  assert.equal(m.spec.distance, 0.00635);
  assert.deepEqual(m.spec.legGenome, best.spec.legGenome);
  assert.equal(m.result.wh, best.outcomes.find((o) => o.task === "jump" && o.seed === seed).wh);
  await p.waitForSelector("#d-replay");
  await p.locator("#d-pair [data-use]").first().click();
  await ready();
  await tab("Design");
  await p.waitForSelector("#d-joint-edit");
  const [leg] = await Promise.all([
    preview(),
    p.selectOption(
      '[data-joint-gene="leg.route"]',
      best.spec.legGenome.route === "direct" ? "cable" : "direct",
    ),
  ]);
  const edited = await leg.json();
  assert.notEqual(edited.spec.legGenome.route, best.spec.legGenome.route);
  await ready();
  await tab("Requirements");
  await p.selectOption("#d-preset", "Serial arm");
  await ready();
  await p.selectOption("#d-armType", "morph");
  await ready();
  await tab("Design");
  await p.click("#d-arm-joint-0 summary");
  const mode = p.locator('[data-joint-gene="arm.0.remote"]');
  const next = (await mode.inputValue()) === "1" ? "0" : "1";
  const [arm] = await Promise.all([preview(), mode.selectOption(next)]);
  assert.equal((await arm.json()).spec.armGenome[0].remote, next === "1");
  await ready();
  assert(await mode.isVisible());
  await p.setViewportSize({ width: 320, height: 810 });
  await p.selectOption("#d-tabs", "Explore");
  assert.equal(await p.locator("[data-trial]:checked").count(), 3);
  assert(await p.locator("#panel").evaluate((el) => el.scrollWidth <= el.clientWidth + 1));
  assert.deepEqual(errors, []);
  console.log(
    "Generated study, four tasks, held-out jump replay, leg and arm editors and narrow screen passed",
  );
} finally {
  await b.close();
}
