// Draws the paper's figures from the library's own output, as TikZ, into figures/drawn/.
import {mkdirSync, readFileSync, writeFileSync} from "node:fs";
import {portPosition, routePortLinks, orthogonalRouter} from "../../src/index.js";
import {makeGraph, place, simulationOf, rest, routerOf, measure} from "./graphs.mjs";
import {Libavoid, routeEast} from "./libavoid.mjs";

const dir = new URL("../figures/drawn/", import.meta.url);
mkdirSync(dir, {recursive: true});
const n = x => String(+x.toFixed(1));
const P = p => `(${n(p[0])},${n(p[1])})`;
// scale: points on paper for each pixel
const save = (name, scale, lines) => writeFileSync(new URL(name + ".tex", dir),
  [`% Made by scripts/figures.mjs`, `\\begin{tikzpicture}[x=${scale}pt, y=-${scale}pt]`, ...lines, "\\end{tikzpicture}", ""].join("\n"));

const WIRES = ["wirea", "wireb", "wirec", "wired", "wiree", "wiref"];
const nodeColor = d => !d.inputs ? "source" : !d.outputs ? "sink" : "inner";
function nodes(g, radius = 0.8) {
  return g.nodes.flatMap(d => {
    const x0 = d.x - d.width / 2, y0 = d.y - d.height / 2, out = [];
    for (const [kind, count, y] of [["input", d.inputs, y0], ["output", d.outputs, y0 + d.height]]) for (let k = 0; k < count; ++k) {
      const p = portPosition(d, kind, k);
      out.push(`\\draw[black!60, line width=0.5pt] ${P([p[0], y])} -- ${P(p)};`);
    }
    return [...out, `\\filldraw[${nodeColor(d)}, draw=black!55, line width=0.3pt, rounded corners=${radius}pt] ${P([x0, y0])} rectangle ${P([x0 + d.width, y0 + d.height])};`];
  });
}
const color = l => WIRES[(l.source.id * 5 + l.sourcePort) % WIRES.length];
// Links as lines between the centers of their nodes; the nodes are drawn over the ends.
const straight = g => g.links.map(l => `\\draw[${color(l)}, line width=0.35pt] ${P([l.source.x, l.source.y])} -- ${P([l.target.x, l.target.y])};`);
const wires = (g, w = 0.45) => g.links.map(l => `\\draw[${color(l)}, line width=${w}pt] ${l.path.map(P).join(" -- ")};`);
const frame = g => `\\draw[black!30, line width=0.3pt] (0,0) rectangle (${g.box});`;

// The teaser: one graph at the start, at rest, and routed.
{
  const g = place(makeGraph(12), "random"), s = simulationOf(g), scale = 0.137;
  const id = new Map(g.nodes.map(d => [d.id, d]));
  save("teaser-start", scale, [frame(g), ...straight(g), ...nodes(g)]);
  rest(s);
  save("teaser-rest", scale, [frame(g), ...straight(g), ...nodes(g)]);
  routePortLinks(routerOf(g), g.nodes, g.links);
  save("teaser-routed", scale, [frame(g), ...wires(g), ...nodes(g)]);
  console.log("teaser", measure(g));
}

// One channel of a graph after each stage, and by libavoid. The same three wires pass through it in all four drawings and
// share no ports; they are drawn in color and the others in gray. Prints the gaps between the three at x = t.
{
  const [x, y, W, H, t] = [270, 40, 300, 150, 420], shown = [3, 13, 23], g = place(makeGraph(21), "random");
  rest(simulationOf(g));
  const variants = {
    search: () => routePortLinks(routerOf(g).separateLanes(false), g.nodes, g.links),
    lanes: () => routePortLinks(routerOf(g).laneCapture(0), g.nodes, g.links),
    springs: () => routePortLinks(routerOf(g), g.nodes, g.links),
    libavoid: () => new Libavoid(g).route()
  };
  const line = (l, style) => `\\draw[${style}] ${l.path.map(P).join(" -- ")};`;
  const heightAt = l => {
    for (let i = 0; i + 1 < l.path.length; ++i) {
      const [a, b] = [l.path[i], l.path[i + 1]];
      if (Math.abs(a[1] - b[1]) < 1e-3 && Math.min(a[0], b[0]) <= t && t <= Math.max(a[0], b[0]) && a[1] > y && a[1] < y + H) return a[1];
    }
    throw new Error("a wire is not in the channel");
  };
  for (const [name, run] of Object.entries(variants)) {
    g.links.forEach(l => { l.path = null; });
    run();
    const at = shown.map(i => heightAt(g.links[i])).sort((a, b) => a - b);
    console.log(name, "gaps between the three wires", at.slice(1).map((v, i) => (v - at[i]).toFixed(1)).join(" "));
    save("spot-" + name, 0.75, [`\\clip (${x},${y}) rectangle (${x + W},${y + H});`,
      ...g.links.filter((l, i) => !shown.includes(i)).map(l => line(l, "black!22, line width=0.6pt")), ...nodes(g, 3),
      ...shown.map((i, k) => line(g.links[i], `${WIRES[k]}, line width=1.4pt`)),
      `\\draw[black!30, line width=0.6pt] (${x},${y}) rectangle (${x + W},${y + H});`]);
  }
}

// The runs one search tries, drawn from the search itself (its module, with a log of the runs added).
{
  const text = readFileSync(new URL("../../src/routing.js", import.meta.url), "utf8") + `
export const runs = [];
const update = SearchRun.prototype.updateDistToDestination;
SearchRun.prototype.updateDistToDestination = function(t) { runs.push(this); return update.call(this, t); };`;
  const m = await import("data:text/javascript," + encodeURIComponent(text));
  const boxes = [{x: 60, y: 70, width: 150, height: 40}, {x: 170, y: 150, width: 130, height: 40}], from = [120, 20], to = [215, 245];
  const router = m.default().borderSpacing(10).obstacles(boxes), path = router.evaluate(from, to, "south");
  const lines = boxes.map(b => `\\fill[black!6] (${b.x - 10},${b.y - 10}) rectangle (${b.x + b.width + 10},${b.y + b.height + 10});`).concat(boxes.map(b => `\\filldraw[inner, draw=black!55, line width=0.4pt, rounded corners=3pt] (${b.x},${b.y}) rectangle (${b.x + b.width},${b.y + b.height});`));
  let k = 0;
  for (const r of m.runs) {
    if (Math.hypot(r.end[0] - r.start[0], r.end[1] - r.start[1]) < 1) continue;
    ++k;
    lines.push(`\\draw[black!65, line width=0.6pt, -{Stealth[length=3.5pt]}] ${P(r.start)} -- ${P(r.end)};`);
  }
  lines.push(`\\draw[ours, line width=1.3pt] ${path.map(P).join(" -- ")};`, `\\fill[black] ${P(from)} circle[radius=1.6pt] node[left=1pt, font=\\footnotesize] {from};`, `\\fill[black] ${P(to)} circle[radius=1.6pt] node[right=1pt, font=\\footnotesize] {to};`);
  save("search", 0.45, lines);
  console.log("search:", m.runs.length, "runs made,", k, "with length; path", JSON.stringify(path));
}

// Lanes in a wide and in a narrow channel between two nodes, placed, then spread, and by libavoid (the setup of the library's
// test of narrow channels: bounds leave no way round the nodes). Prints the gaps, the nodes' edges included.
for (const [name, count, height] of [["wide", 4, 100], ["narrow", 7, 50]]) {
  const top = 80, bottom = top + height, X = 300;
  const boxes = [{x: 0, y: -40, width: X, height: 120}, {x: 0, y: bottom, width: X, height: 120}];
  for (const [stage, set] of [["placed", r => r.laneCapture(0)], ["spread", r => r], ["libavoid", null]]) {
    const links = Array.from({length: count}, (_, i) => ({from: [-50 - i * 10, top - 20], to: [X + 50 + i * 10, bottom + 20], direction: "east", path: []}));
    const bounds = [[-250, -40], [X + 250, bottom + 120]];
    if (set) set(orthogonalRouter().borderSpacing(10)).obstacles(boxes).bounds(bounds).route(links);
    else routeEast(links, boxes, bounds);
    const lanes = links.map(l => l.path.find((p, i) => i + 1 < l.path.length && Math.abs(p[1] - l.path[i + 1][1]) < 1e-3 && Math.min(p[0], l.path[i + 1][0]) < 1 && Math.max(p[0], l.path[i + 1][0]) > X - 1)[1]).sort((a, b) => a - b);
    const at = [top, ...lanes, bottom];
    console.log(name, stage, "gaps", at.slice(1).map((v, i) => (v - at[i]).toFixed(1)).join(" "));
    const lines = [`\\clip (10,${top - 14}) rectangle (${X - 10},${top + 114});`];
    for (const b of boxes) lines.push(`\\filldraw[inner, draw=black!55, line width=0.4pt, rounded corners=3pt] (${b.x},${b.y}) rectangle (${b.x + b.width},${b.y + b.height});`);
    for (const l of links) lines.push(`\\draw[${set ? "ours" : "theirs"}, line width=0.9pt] ${l.path.map(P).join(" -- ")};`);
    save(`channel-${name}-${stage}`, 0.62, lines);
  }
}
process.exit();
