import { $, num } from "./model";
import { type Design, pct } from "./design-model";

function band(i: number, count: number, start: number, end: number, color: string) {
  return `<rect x="${(start / count) * 100}%" width="${((end - start) / count) * 100}%" y="${3 + 16 * i}" height="10" rx="1" fill="${color}"/>`;
}
function strip(legs: number, marks: string, planned: boolean) {
  const labels = Array.from(
    { length: legs },
    (_, i) => `<span>${i % 2 ? "R" : "L"}${1 + Math.floor(i / 2)}</span>`,
  ).join("");
  return `<div class="strips"><div>${labels}</div><svg ${planned ? 'aria-label="Planned stance per leg"' : 'id="d-contact-chart" aria-label="Measured foot contact over time"'} role="img" width="100%" height="${legs * 16}">${marks}${planned ? "" : '<line id="d-cursor" y1="0" y2="100%" stroke="#101820" stroke-width="2"/>'}</svg></div>`;
}
export function schedule(m: Design) {
  const s = m.spec;
  if (!m.phases) return "";
  let marks = "";
  m.phases.forEach((start, i) => {
    marks += band(i, 1, 0, 1, "#edf0f5");
    for (const x of [-start, 1 - start]) {
      const a = Math.max(0, x),
        b = Math.min(1, x + s.duty);
      if (b > a) marks += band(i, 1, a, b, "#184bc4");
    }
  });
  return `<div class="legend"><strong>Planned stance</strong><span>1 cycle · ${num(1 / s.frequency, 3)} s</span></div>${strip(s.legs, marks, true)}`;
}
export function contacts(m: Design, seek: (t: number) => void) {
  const r = m.result,
    data = r?.footfalls;
  const root = $("d-contacts");
  root.hidden = !data;
  root.replaceChildren();
  if (!data || !r) return;
  const { masks, landings, blocked, flights, dt } = data,
    n = masks.length;
  let marks = "";
  for (let i = 0; i < m.spec.legs; i++) {
    marks += band(i, n, 0, n, "#edf0f5");
    let start = -1;
    for (let j = 0; j <= n; j++) {
      if ((masks[j] & (1 << i)) !== 0) {
        if (start < 0) start = j;
      } else if (start >= 0) {
        marks += band(i, n, start, j, "#184bc4");
        start = -1;
      }
    }
    for (const j of landings[i])
      marks += `<circle cx="${((j + 0.5) * 100) / n}%" cy="${8 + 16 * i}" r="3.1" fill="#101820" stroke="white"/>`;
  }
  for (const [a, b] of flights)
    marks += `<rect x="${(100 * a) / n}%" width="${(100 * (b - a)) / n}%" height="100%" fill="#ffb846" opacity=".72"/>`;
  blocked.forEach((b, j) => {
    if (b) marks += `<rect x="${(100 * j) / n}%" width="${100 / n}%" height="100%" fill="#b62c19"/>`;
  });
  const legend = `<div class="legend"><strong>Foot contact</strong><span>${r.steps} steps</span><span>${r.flights} flights</span>
 <span id="d-support"></span><span class="spacer"></span><span class="dot">Plant</span><span class="flight">Flight</span>${blocked.some(Boolean) ? '<span class="blocked">Body / side</span>' : ""}</div>`;
  root.innerHTML = legend + strip(m.spec.legs, marks, false);
  if (flights.length) {
    const next = document.createElement("button");
    next.id = "d-flight";
    next.textContent = "Next flight →";
    next.onclick = () => {
      const now = Number(($("d-time") as HTMLInputElement).value);
      const [a, b] = flights.find(([start]) => (start + 1) * dt > now + 0.0001) ?? flights[0];
      // Prefer an even 10 ms sample, present in both 50 and 100 Hz recordings.
      seek(Math.min(b, 2 * Math.ceil((a + 1) / 2)) * dt);
    };
    root.querySelector(".legend")!.append(next);
  }
  root.title = "Select a time to pause · Left and right pairs from front to rear";
  const chart = $("d-contact-chart");
  chart.onclick = (e) => {
    const box = chart.getBoundingClientRect();
    seek(n * dt * Math.max(0, Math.min(1, (e.clientX - box.left) / box.width)));
  };
  if ($("d-measured")) {
    $("d-measured").innerHTML = `<h3 class="fw-heading">Measured stance</h3><div class="section">
   <div class="fact"><span>Forward landings after flight</span><strong>${r.flightLandings}</strong></div>
   <div class="fact"><span>Longest flight</span><strong>${num(r.airborne * 1000, 0)} ms</strong></div>
   ${r.dutyByLeg?.map((v, i) => `<div class="fact"><span>${i % 2 ? "Right" : "Left"} ${1 + Math.floor(i / 2)}</span><strong>${pct(v)} · ${r.stepsByLeg?.[i]} steps</strong></div>`).join("")}
   <p class="muted">Blue shows load on the foot. Dots mark forward steps after a lifted swing. Amber marks flight with a landing. Samples every ${Math.round(dt * 1000)} ms.</p></div>`;
  }
}
