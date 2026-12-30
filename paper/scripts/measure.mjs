// Runs the paper's experiments and prints their numbers. Everything but the times is deterministic.
//   node scripts/measure.mjs [layout] [router] [sweep] [change] [motion] [scale] [large] [shares] [limit] [stages] [unify]
// The experiments do not depend on each other: run them as separate processes to save time. motion=K and scale=K
// run only row K of theirs (from 0).
import {execFile} from "node:child_process";
import {readFileSync} from "node:fs";
import {fileURLToPath} from "node:url";
import {portBox, routePortLinks} from "../../src/index.js";
import {makeGraph, place, simulationOf, rest, routerOf, measure, shares, mean, median, quantile, SPACING} from "./graphs.mjs";
import {Libavoid} from "./libavoid.mjs";

const which = process.argv.slice(2), want = name => !which.length || which.some(w => w.split("=")[0] === name);
const rows = (name, list) => { const w = which.find(w => w.startsWith(name + "=")); return w ? [list[+w.split("=")[1]]] : list; };
const GRAPHS = 100, seeds = Array.from({length: GRAPHS}, (_, i) => i + 1);
const f = (x, d = 1) => x.toFixed(d).padStart(9);
const row = (name, cells) => console.log(name.padEnd(36) + cells.join(""));
const head = cells => row("", cells.map(s => s.padStart(9)));
const per = (list, key, by) => mean(list.map(m => m[key] / m[by]));
const clock = () => performance.now();
const settled = (s, sizes, box) => { const g = place(makeGraph(s, sizes, box)); rest(simulationOf(g)); return g; };

// Routers under one interface: route() draws every wire where the nodes are now.
const ours = (set = r => r) => (g, seconds) => { const r = set(routerOf(g, seconds)); return {r, route: () => routePortLinks(r, g.nodes, g.links), delete() {}}; };
const avoid = o => g => new Libavoid(g, o);
const clear = g => g.links.forEach(l => { l.path = null; });

// Warm up both routers.
if (which[0] !== "one") for (const s of seeds.slice(0, 30)) { const g = settled(s); ours()(g).route(); const a = avoid()(g); a.route(); a.delete(); }

function gaps(g) { // how far each node's obstacle box is from the nearest other
  const b = g.nodes.map(portBox);
  return b.map((p, i) => Math.min(...b.filter((_, j) => j !== i).map(q => {
    const dx = Math.max(p.x - q.x - q.width, q.x - p.x - p.width), dy = Math.max(p.y - q.y - q.height, q.y - p.y - p.height);
    return dx > 0 && dy > 0 ? Math.hypot(dx, dy) : Math.max(dx, dy);
  })));
}
function flowOrder(g) { // source-sink pairs with the source above, in percent
  const a = g.nodes.filter(n => !n.inputs), b = g.nodes.filter(n => !n.outputs);
  return 100 * mean(a.flatMap(p => b.map(q => p.y < q.y ? 1 : 0)));
}

if (want("layout")) {
  for (const start of ["random", "layers"]) {
    console.log(`\n== layout: which forces make a routable layout (${GRAPHS} graphs, start: ${start})`);
    head(["down %", "order %", "length", "bends", "cross", "cuts", "close px"]);
    for (const [name, o] of [
      ["center springs", {ports: false, turning: false, buoyancy: false}],
      ["port springs", {turning: false, buoyancy: false}],
      ["port springs, buoyancy", {turning: false}],
      ["port springs, turning", {buoyancy: false}],
      ["port springs, turning, buoyancy", {}]
    ]) {
      const order = [], all = seeds.map(s => { const g = place(makeGraph(s), start); rest(simulationOf(g, o)); ours()(g).route(); order.push(flowOrder(g)); return measure(g); });
      row(name, [f(100 * per(all, "down", "wires")), f(mean(order)), f(per(all, "length", "wires"), 0), f(per(all, "bends", "wires"), 2), f(per(all, "crossings", "wires"), 2), f(mean(all.map(m => m.cuts)), 2), f(per(all, "close", "wires"))]);
    }
  }
  const all = seeds.map(s => settled(s)), gap = all.flatMap(gaps), wires = all.map(g => g.links.length);
  console.log(`22 nodes, ${Math.min(...wires)} to ${Math.max(...wires)} wires, mean ${mean(wires).toFixed(1)}; from a node's box to the nearest other: min ${Math.min(...gap).toFixed(1)}, 5% ${quantile(gap, 0.05).toFixed(1)}, median ${median(gap).toFixed(1)}`);
}

function compare(title, routers) {
  console.log(`\n== ${title} (${GRAPHS} graphs, the same layouts; per wire but for cuts, off, ms)`);
  head(["on top", "close px", "bends", "length", "cross", "cuts", "off", "ms", "p95"]);
  const layouts = seeds.map(s => settled(s));
  for (const [name, make] of routers) {
    const all = [], ms = [];
    for (const g of layouts) {
      const times = [];
      for (let k = 0; k < 3; ++k) { clear(g); const t = clock(), r = make(g); r.route(); times.push(clock() - t); r.delete(); }
      ms.push(median(times)); all.push(measure(g));
    }
    row(name, [f(per(all, "covered", "wires"), 2), f(per(all, "close", "wires"), 2), f(per(all, "bends", "wires"), 2), f(per(all, "length", "wires"), 0), f(per(all, "crossings", "wires"), 2),
      f(mean(all.map(m => m.cuts)), 2), f(mean(all.map(m => m.off + m.slant)), 2), f(median(ms), 2), f(quantile(ms, 0.95), 2)]);
    console.log("".padEnd(36) + `  graphs with runs closer than a lane: ${all.filter(m => m.close > 0).length}, on top: ${all.filter(m => m.covered > 0).length}; of that length, on a port's leg: ${(100 * per(all, "legs", "wires") / per(all, "covered", "wires")).toFixed(0)}%`);
  }
}
if (want("router")) compare("router: what each stage adds, and libavoid", [
  ["search only", ours(r => r.separateLanes(false))],
  ["search, lanes", ours(r => r.laneCapture(0))],
  ["search, lanes, springs", ours()],
  ["libavoid", avoid()]
]);
if (want("sweep")) compare("sweep: libavoid's settings", [
  ...[10, 20, 50, 100].map(bend => [`libavoid, bend ${bend}`, avoid({bend})]),
  ...[4, 20].map(nudge => [`libavoid, nudge ${nudge}`, avoid({nudge})]),
  ...[20, 100].map(crossing => [`libavoid, crossing ${crossing}`, avoid({crossing})]),
  ["libavoid, shared trunks", avoid({trunks: true})],
  ["libavoid, nudges port legs", avoid({legs: true})]
]);

const copy = g => g.links.map(l => l.path.map(p => [p[0], p[1]]));
const far = (p, q) => Math.max(Math.abs(p[0] - q[0]), Math.abs(p[1] - q[1]));
// How a wire changed from path a to path b: its turns, or the farthest any of its points moved.
const shift = (a, b) => a.length !== b.length ? Infinity : Math.max(...a.map((p, i) => far(p, b[i])));

if (want("change")) {
  const STEPS = 5;
  console.log(`\n== change: ${STEPS} nodes in turn moved by 40 px, wires routed after each (${GRAPHS} graphs); other = wires not at the node`);
  head(["ms", "p95", "moved %", "lane %", "turns %"]);
  for (const [name, make, fresh] of [["ours, from scratch", ours(), true], ["ours, with memory", ours(), false], ["libavoid, from scratch", avoid(), true], ["libavoid, incremental", avoid(), false]]) {
    const ms = [], any = [], lane = [], turns = [];
    for (const s of seeds) {
      const g = settled(s), seconds = {now: 0};
      let r = make(g, seconds); r.route();
      for (let k = 0; k < STEPS; ++k) {
        const before = copy(g), n = g.nodes[Math.floor(g.random() * g.nodes.length)], t = 2 * Math.PI * g.random(), mx = n.width / 2 + 20, my = n.height / 2 + 33;
        n.x = Math.min(Math.max(n.x + 40 * Math.cos(t), mx), g.box[0] - mx);
        n.y = Math.min(Math.max(n.y + 40 * Math.sin(t), my), g.box[1] - my);
        seconds.now += 2; // long enough that shortcuts are looked for, too
        if (fresh) r.delete(), clear(g);
        const at = clock();
        if (fresh) r = make(g, seconds);
        r.route();
        ms.push(clock() - at);
        const d = g.links.flatMap((l, i) => l.source === n || l.target === n ? [] : [shift(before[i], l.path)]);
        any.push(mean(d.map(x => +(x > 0.5)))); lane.push(mean(d.map(x => +(x > SPACING)))); turns.push(mean(d.map(x => +(x === Infinity))));
      }
      r.delete();
    }
    row(name, [f(median(ms), 2), f(quantile(ms, 0.95), 2), f(100 * mean(any)), f(100 * mean(lane)), f(100 * mean(turns), 2)]);
  }
}

if (want("motion")) {
  console.log("\n== motion: a node dragged 200 px in 1 s, then 2 s to settle, 60 ticks a second, routed on every tick (30 graphs)");
  head(["force ms", "route ms", "p95", "turns", "jumps"]);
  for (const [name, make, fresh] of rows("motion", [["ours, from scratch", ours(), true], ["ours, with memory", ours(), false], ["libavoid, from scratch", avoid(), true], ["libavoid, incremental", avoid(), false]])) {
    const forces = [], routes = []; let turns = 0, jumps = 0, count = 0;
    for (const seed of seeds.slice(0, 30)) {
      const g = place(makeGraph(seed)), s = simulationOf(g), seconds = {now: 0}; rest(s);
      let r = make(g, seconds); r.route();
      const n = g.nodes[8], x0 = n.x, dir = x0 < g.box[0] / 2 ? 1 : -1;
      n.fx = n.x; n.fy = n.y; s.alphaTarget(0.3);
      for (let tick = 1; tick <= 180; ++tick) {
        if (tick <= 60) n.fx = x0 + dir * 200 * tick / 60;
        if (tick === 61) s.alphaTarget(0);
        seconds.now += 1 / 60;
        const before = copy(g);
        let t = clock(); s.tick(); forces.push(clock() - t);
        if (fresh) r.delete(), clear(g);
        t = clock(); if (fresh) r = make(g, seconds); r.route(); routes.push(clock() - t);
        g.links.forEach((l, i) => {
          ++count;
          const a = before[i], b = l.path, d = shift(a, b);
          if (d === Infinity) ++turns; // or a point moved a lane further than the wire's own ports did
          else if (d > SPACING + Math.max(far(a[0], b[0]), far(a[a.length - 1], b[b.length - 1]))) ++jumps;
        });
      }
      r.delete();
    }
    row(name, [f(median(forces), 3), f(median(routes), 2), f(quantile(routes, 0.95), 2), f(1000 * turns / count), f(1000 * jumps / count)]);
  }
  console.log("turns, jumps: per 1000 wires and ticks");
}

const SIZES = [[3, 4], [4, 6], [6, 8], [8, 12], [11, 16]];
const sized = (s, [layers, width]) => { const k = Math.sqrt(layers * width / 22); return settled(s, Array(layers).fill(width), [1100 * k, 900 * k]); };
if (want("scale")) {
  console.log("\n== scale: median ms by size (20 graphs each, 6 of the largest; change: one node moved 30 px)");
  head(["wires", "layout", "search", "ours", "change", "libavoid", "change", "in pass %"]);
  for (const size of rows("scale", SIZES)) {
    const t = {wires: [], layout: [], search: [], ours: [], oursChange: [], avoid: [], avoidChange: [], pass: []};
    for (const s of seeds.slice(0, size[0] > 10 ? 6 : 20)) { // the largest take seconds each
      let at = clock();
      const g = sized(s, size), n = g.nodes[Math.floor(g.nodes.length / 2)], x = n.x, to = x + (x < g.box[0] / 2 ? 30 : -30), seconds = {now: 0};
      const timed = (key, fn) => { at = clock(); fn(); t[key].push(clock() - at); };
      { const h = place(makeGraph(s, Array(size[0]).fill(size[1]), g.box)); timed("layout", () => rest(simulationOf(h))); }
      t.wires.push(g.links.length);
      timed("search", () => ours(r => r.separateLanes(false))(g).route());
      clear(g);
      let r; timed("ours", () => { r = ours()(g, seconds); r.route(); });
      const separate = r.r.separate; let passed = g.links.length;
      r.r.separate = function(list) { passed = this.incrementalPass ? this.passMovable.size : list.length; return separate.call(this, list); };
      n.x = to; seconds.now += 2; timed("oursChange", () => r.route()); t.pass.push(100 * passed / g.links.length);
      n.x = x; clear(g);
      timed("avoid", () => { r = avoid()(g); r.route(); });
      n.x = to; timed("avoidChange", () => r.route()); r.delete();
    }
    row(`${size[0] * size[1]} nodes`, [f(mean(t.wires), 0), f(median(t.layout)), ...["search", "ours", "oursChange", "avoid", "avoidChange"].map(k => f(median(t[k]), 2)), f(mean(t.pass), 0)]);
  }
}

const steps = {evaluate: "search", separateAxis: "lanes", spreadLanes: "springs", splitLegs: "legs", buildNeighbors: "neighbors"};
function timeSteps(r, self, stack = []) { // adds the self time of each of the router's steps to self
  for (const k of Object.keys(steps)) {
    const fn = r[k];
    r[k] = function(...a) { const at = clock(); stack.push(0); if (k === "separateAxis") ++self.trials; try { return fn.apply(this, a); } finally { const d = clock() - at; self[k] += d - stack.pop(); if (stack.length) stack[stack.length - 1] += d; } };
  }
}
const noTime = () => ({...Object.fromEntries(Object.keys(steps).map(k => [k, 0])), trials: 0});
if (want("stages")) {
  console.log("\n== stages: share of our routing time (self time of each step, %)");
  head(Object.values(steps).concat("rest", "ms"));
  for (const size of SIZES) {
    const self = noTime(); let total = 0;
    for (const s of seeds.slice(0, 10)) {
      const g = sized(s, size), {r, route} = ours()(g);
      timeSteps(r, self);
      const at = clock(); route(); total += clock() - at;
    }
    const parts = Object.keys(steps).map(k => self[k]), sum = parts.reduce((a, b) => a + b, 0);
    row(`${size[0] * size[1]} nodes`, [...parts.map(x => f(100 * x / total)), f(100 * (total - sum) / total), f(total / 10)]);
    console.log("".padEnd(36) + `  lane passes per route: ${(self.trials / 10).toFixed(1)}`);
  }
}

// Larger graphs take up to minutes each: one process for each graph and router, and two at a time, so
// that both routers work on the same graph side by side: more at once slow each other down. The first size is the
// last of `scale`, to check that the two experiments agree. Takes about ten minutes, and is not run by default.
if (which[0] === "large-one") {
  const [, layers, width, seed, kind] = process.argv.slice(2), g = sized(+seed, [+layers, +width]), out = {kind, seed: +seed, size: layers * width, wires: g.links.length};
  let r, at;
  if (kind === "forces") { const h = place(makeGraph(+seed, Array(+layers).fill(+width), g.box)); at = clock(); rest(simulationOf(h)); }
  else if (kind === "steps") { r = ours()(g); out.self = noTime(); timeSteps(r.r, out.self); at = clock(); r.route(); }
  else { at = clock(); r = {search: ours(r => r.separateLanes(false)), ours: ours(), libavoid: avoid()}[kind](g); r.route(); }
  out.ms = clock() - at;
  if (r) out.m = measure(g), out.shares = shares(g);
  console.log(JSON.stringify(out));
}
if (which.includes("large")) {
  const sizes = [[11, 16], [13, 20], [15, 24]], kinds = ["ours", "libavoid", "steps", "search", "forces"], done = [];
  const one = (...job) => new Promise((ok, no) => execFile(process.execPath, [fileURLToPath(import.meta.url), "large-one", ...job], (e, text) => e ? no(e) : ok(done.push(JSON.parse(text)))));
  for (const z of sizes) for (const s of seeds.slice(0, 6)) {
    await Promise.all([one(...z, s, "ours"), one(...z, s, "libavoid")]);
    await Promise.all([one(...z, s, "search"), one(...z, s, "forces")]);
  }
  for (const z of sizes) await Promise.all([one(...z, 1, "steps"), one(...z, 2, "steps")]);
  console.log("\n== large: ms by size (6 graphs each; one routing of all wires)");
  for (const [layers, width] of sizes) {
    const middle = a => { const s = [...a].sort((p, q) => p - q), h = s.length >> 1; return s.length % 2 ? s[h] : (s[h - 1] + s[h]) / 2; };
    const of = k => done.filter(d => d.kind === k && d.size === layers * width);
    console.log(`${layers * width} nodes, ${mean(of("ours").map(d => d.wires)).toFixed(0)} wires (${Math.min(...of("ours").map(d => d.wires))} to ${Math.max(...of("ours").map(d => d.wires))})`);
    for (const k of kinds) if (k !== "steps") console.log(`  ${k.padEnd(9)} median ${middle(of(k).map(d => d.ms)).toFixed(0)}, by graph: ${seeds.slice(0, 6).map(s => of(k).find(d => d.seed === s).ms.toFixed(0)).join(" ")}`);
    for (const k of ["ours", "libavoid"]) console.log(`  ${k.padEnd(9)} per wire: ${["covered", "close", "bends", "crossings", "length"].map(q => `${q} ${per(of(k).map(d => d.m), q, "wires").toFixed(2)}`).join(", ")}; per graph: runs through a node ${mean(of(k).map(d => d.m.cuts)).toFixed(1)}`);
    const t = of("steps"), total = t.reduce((a, d) => a + d.ms, 0);
    console.log(`  steps     ${Object.entries(steps).map(([k, name]) => `${name} ${(100 * t.reduce((a, d) => a + d.self[k], 0) / total).toFixed(0)}%`).join(", ")}; lane passes ${mean(t.map(d => d.self.trials)).toFixed(1)}`);
  }
}

// What is left in larger graphs, in percent, on the graphs of `large`. Nothing here is a time, so eight graphs run at once.
// Takes about four minutes, and is not run by default.
if (which.includes("shares")) {
  const sizes = [[11, 16], [13, 20], [15, 24]], jobs = [], done = [];
  for (const kind of ["libavoid", "ours"]) for (const z of [...sizes].reverse()) for (const s of seeds.slice(0, 6)) jobs.push([...z, s, kind]);
  const work = async () => { for (let job; (job = jobs.shift());) done.push(await new Promise((ok, no) => execFile(process.execPath, [fileURLToPath(import.meta.url), "large-one", ...job], (e, text) => e ? no(e) : ok(JSON.parse(text))))); };
  await Promise.all(Array.from({length: 8}, work));
  console.log("\n== shares: % of the wires' length on top of or close to another wire, % of wires through a node; crossings and length per wire");
  head(["wires", "top %", "close %", "through %", "crossings", "length", "covered"]);
  const line = (name, list) => row(name, [f(mean(list.map(d => d.m.wires)), 0), ...["top", "near", "through"].map(k => f(mean(list.map(d => d.shares[k])))), ...["crossings", "length", "covered"].map(k => f(per(list.map(d => d.m), k, "wires"), 2))]);
  for (const [kind, router] of [["ours", ours()], ["libavoid", avoid()]]) line(`22 nodes, ${kind}`, seeds.map(s => { const g = settled(s), r = router(g); r.route(); const d = {m: measure(g), shares: shares(g)}; r.delete(); return d; }));
  for (const [layers, width] of sizes) for (const kind of ["ours", "libavoid"]) line(`${layers * width} nodes, ${kind}`, done.filter(d => d.kind === kind && d.size === layers * width));
}

// The search gives up after MAX_PATHS runs. How many wires then go through a node, and what a higher limit costs.
if (want("limit")) {
  const text = readFileSync(new URL("../../src/routing.js", import.meta.url), "utf8"), line = "var MAX_PATHS = 192;";
  if (!text.includes(line)) throw new Error("the search limit is not where it was");
  console.log("\n== limit: the search alone, by its limit on runs (6 graphs each)");
  head(["limit", "wires", "through", "ms"]);
  for (const size of [[4, 6], [8, 12], [11, 16], [13, 20], [15, 24]]) for (const limit of [192, 20000]) {
    const m = await import("data:text/javascript," + encodeURIComponent(text.replace(line, `var MAX_PATHS = ${limit};`)));
    let through = 0, wires = 0; const ms = [];
    for (const s of seeds.slice(0, 6)) {
      const g = sized(s, size), r = m.default().borderSpacing(SPACING).bounds([[0, 0], g.box]).separateLanes(false), at = clock();
      routePortLinks(r, g.nodes, g.links); ms.push(clock() - at);
      wires += g.links.length;
      for (const l of g.links) if (measure({nodes: g.nodes, links: [l]}).cuts) ++through;
    }
    row(`${size[0] * size[1]} nodes`, [f(limit, 0), f(wires, 0), f(through, 0), f(mean(ms), 0)]);
  }
}

// libavoid with its unifying step, one graph per process and at most CAP seconds each.
if (which[0] === "one") {
  const g = settled(+which[1]), t = clock(), r = avoid({unify: true})(g);
  r.route();
  console.log(JSON.stringify({ms: clock() - t, m: measure(g), without: (() => { avoid()(g).route(); return measure(g); })()}));
  process.exit();
}
if (want("unify")) {
  const CAP = 10, queue = [...seeds], done = [];
  await Promise.all(Array.from({length: 10}, async () => {
    while (queue.length) {
      const s = queue.shift();
      const out = await new Promise(ok => execFile(process.execPath, [fileURLToPath(import.meta.url), "one", s], {timeout: CAP * 1000 + 700}, (e, text) => ok(e ? null : JSON.parse(text))));
      done.push(out);
    }
  }));
  const ok = done.filter(d => d && d.ms < CAP * 1000), ms = done.map(d => d ? d.ms : Infinity);
  console.log(`\n== unify: libavoid with its unifying step: ${ok.length} of ${GRAPHS} graphs done within ${CAP} s; ms median ${median(ms).toFixed(0)}, quarter over ${quantile(ms, 0.75).toFixed(0)}`);
  head(["on top", "close px", "bends", "length", "cross"]);
  for (const [name, key] of [["with, on those graphs", "m"], ["without, on the same", "without"]]) {
    const all = ok.map(d => d[key]);
    row(name, [f(per(all, "covered", "wires"), 2), f(per(all, "close", "wires"), 2), f(per(all, "bends", "wires"), 2), f(per(all, "length", "wires"), 0), f(per(all, "crossings", "wires"), 2)]);
  }
}
