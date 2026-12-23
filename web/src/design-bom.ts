import { html, icon, num } from "./model";
import { dim, money, type Design } from "./design-model";

export function partsPanel(m: Design) {
  const r = m.report,
    s = m.spec;
  return `<div class="section"><button id="d-parts" class="primary">${icon("download")} Download BOM (.csv)</button>
 <button id="d-stock">${icon("download")} Download geometry list (.csv)</button>
 <div class="fact"><span>Estimated parts</span><strong>${money(r.cost)} · ${num(r.mass, 3)} kg</strong></div>
 <p>${r.motors} motors · ${r.ranges.cost.map(money).join(" – ")} estimated. Verify allowances and component fit before ordering.</p>
 ${r.violations.map((v) => `<p class="warning">${html(v)}</p>`).join("")}
 </div>
 <h3 class="fw-heading">Bill of materials · line totals</h3>
 <table class="d-bom"><thead><tr><th>Part</th><th>Qty</th><th>kg</th><th>USD</th></tr></thead>
 <tbody>${r.bom.map((row, i) => `${r.bom[i - 1]?.assembly === row.assembly ? "" : `<tr><th colspan="4">${html(row.assembly)}</th></tr>`}<tr><td>${html(row.name)}${row.note ? `<small>${html(row.note)}</small>` : ""}</td><td>${row.qty}</td><td>${num(row.kg, 3)}</td><td>${num(row.cost, 2)}</td></tr>`).join("")}</tbody></table>
 <h3 class="fw-heading">Geometry · ${s.units}</h3>
 <div class="section"><p>Local bounding sizes of modeled parts. These are references for the estimates above.</p>
 ${r.fabrication.map((f) => `<div class="stock"><span>${f.qty} × ${html(f.name)} · ${html(f.shape)}</span><span>${f.dimensions.map((d) => dim(d, s)).join(" × ")}</span></div>`).join("")}</div>`;
}

export function downloadParts(m: Design, name: string, stock: boolean) {
  const r = m.report,
    unit = m.spec.units;
  const rows = stock
    ? [
        [
          "Reference",
          "Quantity",
          "Shape",
          ...["X", "Y", "Z"].map((axis) => axis + " (" + unit + ")"),
        ],
        ...r.fabrication.map((f) => [
          f.name,
          f.qty,
          f.shape,
          ...f.dimensions.map((d) => Number((d / (unit === "in" ? 0.0254 : 0.001)).toFixed(5))),
        ]),
      ]
    : [
        [
          "Assembly",
          "Part",
          "Quantity",
          "Unit kg",
          "Line kg",
          "Unit USD",
          "Line USD",
          "Estimate notes",
        ],
        ...r.bom.map((p) => [
          p.assembly,
          p.name,
          p.qty,
          p.kg / p.qty,
          p.kg,
          p.cost / p.qty,
          p.cost,
          p.note,
        ]),
        ["Total", "", "", "", r.mass, "", r.cost, "Engineering estimate"],
      ];
  csvDownload(rows, name + (stock ? "-geometry" : "-bom") + ".csv");
}
export function csvDownload(rows: (string | number | undefined)[][], name: string) {
  const csv = rows
    .map((row) =>
      row
        .map((value) =>
          typeof value === "number"
            ? Number(value.toFixed(8))
            : `"${String(value ?? "").replaceAll('"', '""')}"`,
        )
        .join(","),
    )
    .join("\r\n");
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob(["\ufeff", csv], { type: "text/csv;charset=utf-8" }));
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 10000);
}
