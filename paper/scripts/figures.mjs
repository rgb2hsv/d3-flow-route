// Draws the paper's figures from the library's own output, as TikZ, into figures/drawn/.
import {mkdirSync, readFileSync, writeFileSync} from "node:fs";
import {portBox, portPosition, routePortLinks, orthogonalRouter} from "../../src/index.js";
import {makeGraph, place, simulationOf, rest, routerOf, measure} from "./graphs.mjs";
import {Libavoid} from "./libavoid.mjs";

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
const straight = g => g.links.map(l => `\\draw[${color(l)}, line width=0.35pt] ${P(portPosition(l.source, "output", l.sourcePort))} -- ${P(portPosition(l.target, "input", l.targetPort))};`);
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

// The same crowded spot after each stage, and by libavoid. The spot is where the search leaves the most length on top.
{
  const seed = 12, W = 330, H = 250, g = place(makeGraph(seed), "random");
  rest(simulationOf(g));
  const variants = {
    search: () => routePortLinks(routerOf(g).separateLanes(false), g.nodes, g.links),
    lanes: () => routePortLinks(routerOf(g).laneCapture(0), g.nodes, g.links),
    springs: () => routePortLinks(routerOf(g), g.nodes, g.links),
    libavoid: () => new Libavoid(g).route()
  };
  const inside = (x, y) => ({nodes: g.nodes, links: g.links.map(l => l), box: [W, H], at: [x, y]});
  // Length of parallel runs of different wires closer than a lane within the window.
  const crowd = (x, y) => {
    let sum = 0; const runs = [];
    for (const l of g.links) for (let i = 0; i + 1 < l.path.length; ++i) {
      const [a, b] = [l.path[i], l.path[i + 1]], k = Math.abs(a[1] - b[1]) < 1e-3 ? 0 : 1, lo = k ? y : x, hi = lo + (k ? H : W), c = a[1 - k], clo = k ? x : y;
      if (c < clo || c > clo + (k ? W : H)) continue;
      const a0 = Math.max(lo, Math.min(a[k], b[k])), a1 = Math.min(hi, Math.max(a[k], b[k]));
      if (a1 > a0) runs.push({l, k, c, a0, a1});
    }
    runs.forEach((r, i) => runs.slice(i + 1).forEach(q => { if (q.k === r.k && q.l !== r.l && Math.abs(q.c - r.c) < 9.9 && !(q.l.source === r.l.source && q.l.sourcePort === r.l.sourcePort) && !(q.l.target === r.l.target && q.l.targetPort === r.l.targetPort)) sum += Math.max(0, Math.min(q.a1, r.a1) - Math.max(q.a0, r.a0)); }));
    return sum;
  };
  variants.search();
  let best = [-1];
  for (let x = 0; x <= g.box[0] - W; x += 20) for (let y = 0; y <= g.box[1] - H; y += 20) { const c = crowd(x, y); if (c > best[0]) best = [c, x, y]; }
  const [, x, y] = best;
  // Arrows to places where the stages differ: two wires (by index), the axis they run along, where along it, and where
  // the label goes, all in pixels from the corner of the window. The distance is measured from the paths.
  const spots = {one: [3, 16, 1, 110, 82, 110], two: [5, 10, 0, 190, 262, 62], three: [4, 27, 0, 299, 216, 196]};
  const notes = {
    search: [[1, ...spots.one], [2, ...spots.two], [3, ...spots.three]],
    lanes: [[1, ...spots.one], [2, ...spots.two], [3, ...spots.three]],
    springs: [[1, ...spots.one], [2, ...spots.two], [3, ...spots.three]],
    libavoid: [[1, 11, 16, 1, 110, 82, 110], [3, ...spots.three], [4, 0, 30, 1, 20, 240, 62]]
  };
  const arrow = ([number, i, j, axis, along, lx, ly]) => {
    const at = l => {
      for (let q = 0; q + 1 < l.path.length; ++q) {
        const [a, b] = [l.path[q], l.path[q + 1]], t = along + (axis ? y : x);
        if (Math.abs(a[1 - axis] - b[1 - axis]) < 1e-3 && Math.min(a[axis], b[axis]) <= t && t <= Math.max(a[axis], b[axis])) return a[1 - axis];
      }
      throw new Error(`note ${number}: a wire is not there`);
    };
    const [p, q] = [at(g.links[i]), at(g.links[j])], gap = Math.abs(p - q), mid = (p + q) / 2, tip = axis ? [mid, y + along] : [x + along, mid];
    console.log("  note", number, "gap", gap.toFixed(1));
    return [`\\node[fill=white, inner sep=1.5pt, font=\\scriptsize] (note) at ${P([x + lx, y + ly])} {\\textbf{${number}}\\enspace ${gap < 0.5 ? "on top" : `${gap.toFixed(0)} px`}};`,
      `\\draw[black, line width=0.9pt, -{Stealth[length=5pt]}] (note) -- ${P(tip)};`];
  };
  for (const [name, run] of Object.entries(variants)) {
    g.links.forEach(l => { l.path = null; });
    run();
    console.log(name, "px closer than a lane in the window:", crowd(x, y).toFixed(0));
    save("spot-" + name, 0.66, [`\\clip (${x},${y}) rectangle (${x + W},${y + H});`, ...wires(g, 0.8), ...nodes(g, 3), ...notes[name].flatMap(arrow), `\\draw[black!30, line width=0.6pt] (${x},${y}) rectangle (${x + W},${y + H});`]);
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
  lines.push(`\\draw[ours, line width=1.3pt] ${path.map(P).join(" -- ")};`, `\\fill[black] ${P(from)} circle[radius=1.6pt] node[above=1pt] {from};`, `\\fill[black] ${P(to)} circle[radius=1.6pt] node[below=1pt] {to};`);
  save("search", 0.72, lines);
  console.log("search:", m.runs.length, "runs made,", k, "with length; path", JSON.stringify(path));
}

// Lanes in a wide and in a narrow channel between two nodes, placed and then spread (the setup of the library's test of
// narrow channels: bounds leave no way round the nodes). Prints the gaps, the nodes' edges included.
for (const [name, count, height] of [["wide", 4, 100], ["narrow", 7, 50]]) {
  const top = 80, bottom = top + height, X = 300;
  const boxes = [{x: 0, y: -40, width: X, height: 120}, {x: 0, y: bottom, width: X, height: 120}];
  for (const [stage, set] of [["placed", r => r.laneCapture(0)], ["spread", r => r]]) {
    const links = Array.from({length: count}, (_, i) => ({from: [-50 - i * 10, top - 20], to: [X + 50 + i * 10, bottom + 20], direction: "east", path: []}));
    const router = set(orthogonalRouter().borderSpacing(10)).obstacles(boxes).bounds([[-250, -40], [X + 250, bottom + 120]]);
    router.route(links);
    const lanes = links.map(l => l.path.find((p, i) => i + 1 < l.path.length && Math.abs(p[1] - l.path[i + 1][1]) < 1e-3 && Math.min(p[0], l.path[i + 1][0]) < 1 && Math.max(p[0], l.path[i + 1][0]) > X - 1)[1]).sort((a, b) => a - b);
    const at = [top, ...lanes, bottom];
    console.log(name, stage, "gaps", at.slice(1).map((v, i) => (v - at[i]).toFixed(1)).join(" "));
    const lines = [`\\clip (70,${top - 14}) rectangle (${X - 70},${top + 114});`];
    for (const b of boxes) lines.push(`\\filldraw[inner, draw=black!55, line width=0.4pt, rounded corners=3pt] (${b.x},${b.y}) rectangle (${b.x + b.width},${b.y + b.height});`);
    for (const l of links) lines.push(`\\draw[ours, line width=0.9pt] ${l.path.map(P).join(" -- ")};`);
    save(`channel-${name}-${stage}`, 0.62, lines);
  }
}
process.exit();
