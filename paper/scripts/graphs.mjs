// The graphs, layouts and measures the paper's experiments share. The graph generator, the forces and
// their settings are those of examples/port-graph.html, with the layer sizes and the seed as parameters.
import {forceBox, forceBuoyancy, forceCollide, forceLink, forceManyBody, forcePortLink, forceSimulation,
  nodeBox, orthogonalRouter} from "../../src/index.js";

export const SPACING = 10; // the border spacing and the lane spacing, in pixels

export function randomSource(seed) {
  return () => (seed = (1664525 * seed + 1013904223) % 4294967296) / 4294967296;
}

// A layered dataflow graph in a box; sizes gives the nodes in each layer.
export function makeGraph(seed, sizes = [5, 6, 6, 5], box = [1100, 900]) {
  const random = randomSource(seed), pick = a => a[Math.floor(random() * a.length)], nodes = [], links = [];
  for (let i = 0; i < 10; ++i) random(); // small seeds start alike
  sizes.forEach((count, layer) => {
    for (let i = 0; i < count; ++i) {
      const inputs = layer === 0 ? 0 : 1 + Math.floor(random() * 3);
      const outputs = layer === sizes.length - 1 ? 0 : 1 + Math.floor(random() * 3);
      nodes.push({id: nodes.length, layer, inputs, outputs, width: 28 * Math.max(inputs, outputs, 2) + 20, height: 34, portLength: 13});
    }
  });
  const fed = new Map(), load = (n, q) => fed.get(n.id + ":" + q) || 0;
  for (const target of nodes) {
    for (let p = 0; p < target.inputs; ++p) {
      const fanIn = random() < 0.3 ? 2 + Math.floor(random() * 2) : 1;
      for (let k = 0; k < fanIn; ++k) {
        const ports = nodes.filter(n => n.layer < target.layer).flatMap(n => Array.from({length: n.outputs}, (_, q) => [n, q]));
        const open = ports.filter(([n, q]) => load(n, q) < 4), reuse = open.filter(([n, q]) => load(n, q) > 0);
        const [source, port] = pick(reuse.length && random() < 0.35 ? reuse : open.length ? open : ports);
        if (links.some(l => l.source === source.id && l.sourcePort === port && l.target === target.id && l.targetPort === p)) continue;
        links.push({source: source.id, sourcePort: port, target: target.id, targetPort: p});
        fed.set(source.id + ":" + port, load(source, port) + 1);
      }
    }
  }
  return {nodes, links, box, layers: sizes.length, random};
}

// Start places: "layers" (as the demo: each layer in its own band) or "random" (anywhere in the box).
export function place(g, start = "layers") {
  for (const n of g.nodes) {
    n.x = g.box[0] * (0.05 + 0.9 * g.random());
    const v = g.random();
    n.y = g.box[1] * (0.05 + 0.9 * (start === "layers" ? (n.layer + 0.2 + 0.6 * v) / g.layers : v));
  }
  return g;
}

export function simulationOf(g, {ports = true, turning = true, buoyancy = true} = {}) {
  const s = forceSimulation(g.nodes)
      .force("charge", forceManyBody().strength(-1200))
      .force("collide", forceCollide(d => Math.hypot(d.width, d.height) / 2 + 24));
  // Between centers, the rest length also covers half of each node and both port stubs.
  if (ports) s.force("link", forcePortLink(g.links).id(d => d.id).distance(80).angleStrength(turning ? 0.15 : 0));
  else s.force("link", forceLink(g.links).id(d => d.id).distance(80 + 34 + 26));
  if (buoyancy) s.force("buoyancy", forceBuoyancy().strength(4));
  s.force("box", forceBox(0, 0, ...g.box).margin(2 * SPACING));
  return s.stop();
}

export function rest(s) {
  let ticks = 0;
  while (s.alpha() >= s.alphaMin()) s.tick(), ++ticks;
  return ticks;
}

export function routerOf(g, seconds = {now: 0}) {
  return orthogonalRouter().borderSpacing(SPACING).bounds([[0, 0], g.box]).clock(() => seconds.now);
}

const EPS = 1e-3;
function segments(links) {
  const out = [[], []];
  links.forEach((l, c) => {
    const p = l.path;
    for (let i = 0; i + 1 < p.length; ++i) {
      const a = p[i], b = p[i + 1], axis = Math.abs(a[1] - b[1]) < EPS ? 0 : 1;
      out[axis].push({c, l, leg: i === 0 || i + 2 === p.length, pos: a[1 - axis], a0: Math.min(a[axis], b[axis]), a1: Math.max(a[axis], b[axis])});
    }
  });
  return out;
}
export function sharePort(a, b) {
  return (a.source === b.source && a.sourcePort === b.sourcePort) || (a.target === b.target && a.targetPort === b.targetPort);
}

// What a routed drawing looks like, measured from its paths alone.
export function measure(g) {
  const [h, v] = segments(g.links), m = {wires: g.links.length, length: 0, bends: 0, crossings: 0, covered: 0, legs: 0, close: 0, cuts: 0, down: 0, off: 0, slant: 0};
  for (const l of g.links) {
    const p = l.path;
    m.bends += p.length - 2;
    if (l.to[1] > l.from[1]) ++m.down;
    const far = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) > 0.5;
    if (far(p[0], l.from) || far(p[p.length - 1], l.to)) ++m.off;
    for (let i = 0; i + 1 < p.length; ++i) {
      if (Math.abs(p[i][0] - p[i + 1][0]) > 0.01 && Math.abs(p[i][1] - p[i + 1][1]) > 0.01) ++m.slant;
      m.length += Math.abs(p[i][0] - p[i + 1][0]) + Math.abs(p[i][1] - p[i + 1][1]);
      for (const n of g.nodes) { // a run through a node's rectangle, by more than a pixel
        const b = nodeBox(n);
        if (Math.max(p[i][0], p[i + 1][0]) > b.x + 1 && Math.min(p[i][0], p[i + 1][0]) < b.x + b.width - 1 &&
            Math.max(p[i][1], p[i + 1][1]) > b.y + 1 && Math.min(p[i][1], p[i + 1][1]) < b.y + b.height - 1) ++m.cuts;
      }
    }
  }
  for (const a of h) for (const b of v) {
    if (a.c !== b.c && !sharePort(a.l, b.l) && b.pos > a.a0 + EPS && b.pos < a.a1 - EPS && a.pos > b.a0 + EPS && a.pos < b.a1 - EPS) ++m.crossings;
  }
  for (const list of [h, v]) for (let i = 0; i < list.length; ++i) for (let j = i + 1; j < list.length; ++j) {
    const a = list[i], b = list[j], along = Math.min(a.a1, b.a1) - Math.max(a.a0, b.a0), gap = Math.abs(a.pos - b.pos);
    if (a.c === b.c || along <= 0 || gap >= SPACING - 0.02 || sharePort(a.l, b.l)) continue;
    m.close += along; // closer than a lane
    if (gap < 1) m.covered += along, m.legs += a.leg || b.leg ? along : 0; // one on top of the other (one a port's leg)
  }
  return m;
}

// The same as percentages, none above 100: of the wires' length, how much has another wire on top of it or close to it
// (measure() adds up pairs, and so counts a place once for every pair there), and of the wires, how many go through a node.
export function shares(g) {
  let length = 0; const over = {top: 0, near: 0};
  const union = list => { let sum = 0, end = -Infinity; for (const [a, b] of list.sort((p, q) => p[0] - q[0])) if (b > end) sum += b - Math.max(a, end), end = b; return sum; };
  for (const list of segments(g.links)) {
    list.sort((a, b) => a.pos - b.pos);
    list.forEach((a, i) => {
      const near = [], top = [];
      length += a.a1 - a.a0;
      for (const step of [-1, 1]) for (let j = i + step; j >= 0 && j < list.length; j += step) {
        const b = list[j], gap = Math.abs(a.pos - b.pos), from = Math.max(a.a0, b.a0), to = Math.min(a.a1, b.a1);
        if (gap >= SPACING - 0.02) break;
        if (a.c === b.c || to <= from || sharePort(a.l, b.l)) continue;
        near.push([from, to]);
        if (gap < 1) top.push([from, to]);
      }
      over.near += union(near), over.top += union(top);
    });
  }
  const through = g.links.filter(l => measure({nodes: g.nodes, links: [l]}).cuts).length;
  return {top: 100 * over.top / length, near: 100 * over.near / length, through: 100 * through / g.links.length};
}

export const mean = a => a.reduce((s, x) => s + x, 0) / a.length;
export const quantile = (a, q) => { const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(q * s.length))]; };
export const median = a => quantile(a, 0.5);
