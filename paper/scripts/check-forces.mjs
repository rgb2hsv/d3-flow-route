// Checks the formulas of the paper's appendix against the library, one force at a time. Prints one line
// each and exits with an error if any is off.
import assert from "node:assert/strict";
import {forceBox, forceBuoyancy, forceCollide, forceManyBody, forcePortLink, forceSimulation, portPosition} from "../../src/index.js";
import {randomSource, makeGraph, place, simulationOf} from "./graphs.mjs";

const random = randomSource(3), R = (a, b) => a + (b - a) * random();
const near = (a, b, e = 1e-9) => assert.ok(Math.abs(a - b) <= e * Math.max(1, Math.abs(a), Math.abs(b)), `${a} != ${b}`);
const ok = name => console.log("ok  " + name);
const run = (force, nodes, alpha) => {
  nodes.forEach((n, i) => { n.index = i; n.vx ??= 0; n.vy ??= 0; });
  force.initialize(nodes, random);
  const v = nodes.map(n => [n.vx, n.vy]);
  force(alpha);
  return nodes.map((n, i) => [n.vx - v[i][0], n.vy - v[i][1]]);
};

// Charge: q d / |d|^2, and constant size q / d_min inside d_min.
for (let k = 0; k < 200; ++k) {
  const r = k % 2 ? R(1.5, 300) : R(0.05, 0.9), t = R(0, 6.28), a = R(0, 1), Q = -R(10, 2000);
  const d = [r * Math.cos(t), r * Math.sin(t)], dv = run(forceManyBody().strength(Q), [{x: 0, y: 0}, {x: d[0], y: d[1]}], a);
  const den = r >= 1 ? r * r : r;
  near(dv[0][0], a * Q * d[0] / den); near(dv[0][1], a * Q * d[1] / den); near(dv[1][0], -dv[0][0]);
}
ok("charge");

// Port link: spring and turning, shared by degree, from the predicted ports.
for (let k = 0; k < 200; ++k) {
  const nodes = [0, 1, 2, 3].map(() => ({x: R(0, 500), y: R(0, 500), vx: R(-5, 5), vy: R(-5, 5), width: R(40, 120), height: 34, portLength: 13, inputs: 3, outputs: 3}));
  const only = {source: 0, sourcePort: 1, target: 1, targetPort: 2}, a = R(0, 1), D = 80, kt = 0.15;
  // Two more links at the source give it degree 3, but no strength of their own.
  const links = [only, {source: 0, target: 2}, {source: 0, target: 3}], ks = R(0.1, 1);
  const f = forcePortLink(links).distance(D).strength((l, i) => i ? 0 : ks).angleStrength((l, i) => i ? 0 : kt);
  const s = portPosition(nodes[0], "output", 1), t = portPosition(nodes[1], "input", 2);
  const r = [t[0] + nodes[1].vx - s[0] - nodes[0].vx, t[1] + nodes[1].vy - s[1] - nodes[0].vy], l = Math.hypot(...r), e = [r[0] / l, r[1] / l];
  const c = e[1], g = [0, 1].map(i => -ks * (l - D) * e[i] + kt * l * ((i ? 1 : 0) - c * e[i])), b = 3 / 4;
  const dv = run(f, nodes, a);
  for (const i of [0, 1]) near(dv[1][i], a * b * g[i]), near(dv[0][i], -a * (1 - b) * g[i]);
  near(3 * dv[0][0] + 1 * dv[1][0], 0, 1e-9); // momentum, with the degrees as masses
  // The turning part alone turns the link at a kt sin(phi), whatever its length.
  const across = [-e[1], e[0]], sin = Math.abs(0 * across[0] + 1 * across[1]);
  near(Math.abs(g[0] * across[0] + g[1] * across[1]) / l, kt * sin);
}
ok("port link: spring, turning, shares, momentum");

// The turning term has curl 2 k sin(phi) in size: no potential.
{
  const kt = 0.15, F = (x, y) => { const l = Math.hypot(x, y), c = y / l; return [kt * l * (0 - c * x / l), kt * l * (1 - c * y / l)]; };
  for (let k = 0; k < 50; ++k) {
    const x = R(-100, 100), y = R(-100, 100), h = 1e-3;
    const curl = (F(x + h, y)[1] - F(x - h, y)[1] - F(x, y + h)[0] + F(x, y - h)[0]) / (2 * h);
    near(Math.abs(curl), 2 * kt * Math.abs(x) / Math.hypot(x, y), 1e-5);
  }
  ok("turning: curl");
}

// Collision: overlap removed in one step, shared by the squared radii.
for (let k = 0; k < 200; ++k) {
  const ri = R(10, 60), rj = R(10, 60), d = R(0.1, 0.95) * (ri + rj), t = R(0, 6.28);
  const nodes = [{x: 0, y: 0, r: ri}, {x: d * Math.cos(t), y: d * Math.sin(t), r: rj}], dv = run(forceCollide(n => n.r), nodes, 0.5);
  const o = ri + rj - d, w = rj * rj / (ri * ri + rj * rj);
  near(Math.hypot(...dv[0]), o * w); near(Math.hypot(...dv[1]), o * (1 - w));
  near(Math.hypot(nodes[1].x + dv[1][0] - dv[0][0], nodes[1].y + dv[1][1] - dv[0][1]), ri + rj);
}
ok("collision");

// Buoyancy: balanced weights sum to zero, and |weights| to F + S.
for (const [F, S] of [[1, 5], [4, 2], [3, 3], [2, 7]]) {
  const nodes = [...Array(F).fill({inputs: 0, outputs: 1}), ...Array(S).fill({inputs: 2, outputs: 0}), {inputs: 1, outputs: 1}].map(n => ({...n, x: 0, y: 0}));
  const dv = run(forceBuoyancy().strength(4), nodes, 0.5);
  near(dv[0][1], -0.5 * 4 * (F + S) / (2 * F)); near(dv[F][1], 0.5 * 4 * (F + S) / (2 * S));
  near(dv.reduce((s, d) => s + d[1], 0), 0); near(dv[F + S][1], 0);
}
ok("buoyancy");

// Box: s / max(d, d_min)^3 from each wall.
for (let k = 0; k < 200; ++k) {
  const n = {x: R(-50, 1100), y: 450, width: 80, height: 34}, a = R(0, 1), x = n.x;
  const [dv] = run(forceBox(0, 0, 1000, 900).clamp(false).margin(20), [n], a);
  const p = d => 1000 / Math.max(d, 10) ** 3;
  near(dv[0], a * (p(x - 60) - p(1000 - x - 60)));
}
ok("box: push");

// Box: with it last, no free node's extent is ever outside, at any tick.
{
  let worst = -Infinity, ticks = 0;
  for (let seed = 1; seed <= 100; ++seed) {
    const g = place(makeGraph(seed), "random"), s = simulationOf(g);
    for (let t = 0; t < 300; ++t) {
      s.tick(); ++ticks;
      for (const n of g.nodes) {
        const left = n.width / 2 + 20, top = n.height / 2 + 20 + (n.inputs ? 13 : 0), bottom = n.height / 2 + 20 + (n.outputs ? 13 : 0);
        worst = Math.max(worst, left - n.x, n.x + left - g.box[0], top - n.y, n.y + bottom - g.box[1]);
      }
    }
  }
  assert.ok(worst < 1e-9, "left the box by " + worst);
  ok(`box: clamp holds over ${ticks} ticks (worst ${worst.toExponential(1)} px)`);
}

// Cooling: ticks to rest, sum of alpha, and how far a constant pull carries a free node.
{
  const s = forceSimulation([{x: 0, y: 0, inputs: 1, outputs: 0}]).force("b", forceBuoyancy().strength(4)).stop();
  let ticks = 0, sum = 0;
  while (s.alpha() >= s.alphaMin()) s.tick(), ++ticks, sum += s.alpha();
  console.log(`ok  cooling: ${ticks} ticks, sum of alpha ${sum.toFixed(2)}, travel at strength 4: ${s.nodes()[0].y.toFixed(1)} px (1.5 * 4 * sum = ${(6 * sum).toFixed(1)})`);
}

// The link spring on its own: settles for alpha k below (2 + 2g) / (3g) = 16/9, not above.
for (const [kappa, stable] of [[0.5, true], [1, true], [1.75, true], [1.80, false]]) {
  const nodes = [{x: 0, y: 0}, {x: 0, y: 90}];
  const s = forceSimulation(nodes).alphaDecay(0).force("l", forcePortLink([{source: 0, target: 1}]).distance(80).strength(kappa).angleStrength(0)).stop();
  s.tick(20); const early = Math.abs(nodes[1].y - nodes[0].y - 80); s.tick(200); const late = Math.abs(nodes[1].y - nodes[0].y - 80);
  assert.equal(late < early || late < 1e-9, stable, `kappa ${kappa}: ${early} -> ${late}`);
}
ok("spring: stability bound 16/9");

// Two linked nodes at a fixed alpha: the link sees the push the charge has just added, so the wire settles where
// (l - 80)(l + 60) = 2400 (1 - alpha); towards alpha = 0 that is 10 + sqrt(7300) = 95.44 px.
{
  const make = () => {
    const nodes = [{x: 0, y: 0, outputs: 1, inputs: 0}, {x: 30, y: 60, inputs: 1, outputs: 0}].map(n => ({...n, width: 76, height: 34, portLength: 13}));
    const s = forceSimulation(nodes).force("q", forceManyBody().strength(-1200)).force("l", forcePortLink([{source: 0, target: 1}]).distance(80).angleStrength(0.15)).stop();
    const wire = () => { const a = portPosition(nodes[0], "output", 0), b = portPosition(nodes[1], "input", 0); assert.ok(b[1] > a[1]); return Math.hypot(a[0] - b[0], a[1] - b[1]); };
    return {s, wire};
  };
  for (const alpha of [0.5, 0.1, 0.01]) {
    const {s, wire} = make();
    s.alpha(alpha).alphaDecay(0).tick(8000);
    near(wire(), 10 + Math.sqrt(100 + 4800 + 2400 * (1 - alpha)), 1e-6);
  }
  const {s, wire} = make();
  s.tick(300);
  console.log(`ok  link and charge: balance at three temperatures; after a whole cooling the wire is ${wire().toFixed(2)} px`);
}

// The turning term on its own: ln tan(phi / 2) falls by 1.5 k sum(alpha) = 9.65 over a full cooling.
{
  const nodes = [{x: 0, y: 0}, {x: 80 * Math.sin(3), y: 80 * Math.cos(3)}], phi = () => Math.atan2(Math.abs(nodes[1].x - nodes[0].x), nodes[1].y - nodes[0].y);
  const s = forceSimulation(nodes).force("l", forcePortLink([{source: 0, target: 1}]).distance(80).angleStrength(0.15)).stop(), before = phi();
  s.tick(300);
  console.log(`ok  turning alone: from ${before.toFixed(2)} rad, ln tan(phi / 2) fell by ${(Math.log(Math.tan(before / 2)) - Math.log(Math.tan(phi() / 2))).toFixed(2)}`);
}
