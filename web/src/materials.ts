import { $, html, input, request, set } from "./model";
import { dialog } from "./shell";

type Row = Record<string, string>;
const dollars = new Intl.NumberFormat("en-US", { style: "currency", currency: "USD" });

export async function inventoryButton(
  node: HTMLElement,
  key: string,
  revision: string,
  original: boolean,
) {
  const path = "/api/materials/" + key;
  try {
    const { rows } = await request<{ rows: Row[] }>(path);
    if (!node.isConnected || !rows.length) return;
    node.hidden = false;
    const title = original ? "Historical parts" : "Bill of materials";
    node.innerHTML = `<div class="actions"><button id="browse-parts">${title}…</button><a href="${path}/csv" download>CSV</a></div>`;
    $("browse-parts").onclick = () => {
      const category = original ? "Basis" : "Action";
      const kinds = [...new Set(rows.map((row) => row[category]))];
      const total = (field: string) =>
        dollars.format(rows.reduce((sum, r) => sum + Number(r[field] || 0), 0));
      const notes = original
        ? "CAD, prints and proposed replacements have separate counts. Open hardware records show unresolved items."
        : `All new <b>${total("New USD")}</b> · With assumed reuse <b>${total("Reuse USD")}</b>. Estimates include a charger. Verify pack contents and prices before ordering.`;
      dialog(
        revision.toUpperCase() + " · " + title,
        `
      <p>${notes}</p>
      <div class="actions" id="bom-search"><input type="search" id="part-search" aria-label="Find a part" placeholder="Find a part or assembly"><select id="part-kind" aria-label="Filter parts"><option value="">All records</option>${kinds.map((k) => `<option>${html(k)}</option>`).join("")}</select></div>
      <div id="bom-items"></div><div class="actions"><span id="matches" role="status"></span><a href="${path}/csv" download>Download full CSV</a></div>`,
      );
      const redraw = () => {
        const query = input("part-search").value.trim().toLowerCase(),
          kind = input("part-kind").value;
        const subset = rows.filter(
          (r) =>
            (!kind || r[category] === kind) &&
            Object.values(r).join(" ").toLowerCase().includes(query),
        );
        set("matches", subset.length + " of " + rows.length + " records");
        $("bom-items").innerHTML = subset.length
          ? subset
              .map((r) => {
                const quantity = [r.Need || r.Quantity, r.Unit].join(" ");
                const notes = original
                  ? [r["Configuration or application"], r.Evidence, r.Disposition, r.Reference]
                  : [
                      r["Specification or placement"],
                      r.Verification,
                      r["Included in"] && "Included in " + r["Included in"],
                      r["Packs to buy"] &&
                        r["Packs to buy"] +
                          " pack(s) × " +
                          r["Size per pack"] +
                          " · " +
                          r["Price basis"],
                    ];
                const cost = r["New USD"] ? dollars.format(Number(r["New USD"])) : "";
                return `<details><summary><span>${html(r.Item || r.Part)}<small>${html([r.Line, r[category], r.Assembly].filter(Boolean).join(" · "))}</small></span><span>${html(quantity)}<small>${cost}</small></span></summary>
          <p>${html(notes.filter(Boolean).join(" · "))}</p></details>`;
              })
              .join("")
          : "<p>No matching parts</p>";
        $("bom-items").scrollTop = 0;
      };
      input("part-search").oninput = redraw;
      input("part-kind").onchange = redraw;
      redraw();
    };
  } catch {
    if (node.isConnected) {
      node.hidden = false;
      node.textContent = "Could not load the Engineering parts list.";
    }
  }
}
