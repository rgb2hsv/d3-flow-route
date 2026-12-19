import assert from "node:assert";
import {it} from "vitest";
import {moveSegment, orthogonalRouter, segmentIntersectsBox, tidyPath} from "d3-flow-route";

function assertOrthogonal(path) {
  for (let i = 0; i + 1 < path.length; ++i) {
    const [a, b] = [path[i], path[i + 1]];
    assert(Math.abs(a[0] - b[0]) < 1e-3 || Math.abs(a[1] - b[1]) < 1e-3, `segment ${i} of ${JSON.stringify(path)} is slanted`);
  }
}

function assertClear(path, boxes) {
  for (let i = 0; i + 1 < path.length; ++i) {
    for (const box of boxes) {
      const inner = {x: box.x + 1, y: box.y + 1, width: box.width - 2, height: box.height - 2};
      assert(!segmentIntersectsBox(path[i], path[i + 1], inner), `segment ${i} of ${JSON.stringify(path)} cuts ${JSON.stringify(box)}`);
    }
  }
}

function connection(from, to, direction = "south") {
  return {from, to, direction, path: []};
}

it("orthogonalRouter.evaluate goes straight between ports in line", () => {
  const router = orthogonalRouter();
  assert.deepStrictEqual(router.evaluate([0, 0], [0, 100], "south"), [[0, 0], [0, 100]]);
});

it("orthogonalRouter.evaluate makes one elbow between ports out of line", () => {
  const path = orthogonalRouter().evaluate([0, 0], [60, 100], "south");
  assertOrthogonal(path);
  assert.deepStrictEqual(path[0], [0, 0]);
  assert.deepStrictEqual(path[path.length - 1], [60, 100]);
  assert.strictEqual(path.length, 4);
});

it("orthogonalRouter.route centers an elbow in its channel", () => {
  const c = connection([0, 0], [60, 100]);
  orthogonalRouter().route([c]);
  assert.deepStrictEqual(c.path, [[0, 0], [0, 50], [60, 50], [60, 100]]);
});

it("orthogonalRouter.evaluate goes around an obstacle in the way", () => {
  const boxes = [{x: -40, y: 40, width: 80, height: 20}];
  const router = orthogonalRouter().obstacles(boxes);
  const path = router.evaluate([0, 0], [0, 100], "south");
  assertOrthogonal(path);
  assertClear(path, boxes);
  assert.deepStrictEqual(path[0], [0, 0]);
  assert.deepStrictEqual(path[path.length - 1], [0, 100]);
  assert(path.length > 2);
});

it("orthogonalRouter.evaluate routes back up around a target above its source", () => {
  const boxes = [{x: -20, y: -20, width: 40, height: 20}, {x: 60, y: -120, width: 40, height: 20}];
  const path = orthogonalRouter().obstacles(boxes).evaluate([0, 0], [80, -120], "south");
  assertOrthogonal(path);
  assertClear(path, boxes);
  assert(path[1][1] > 0, "leaves downward");
  assert(path[path.length - 2][1] < -120, "enters from above");
});

it("orthogonalRouter.route skips connections whose layout did not change", () => {
  const router = orthogonalRouter().obstacles([{x: -40, y: 40, width: 80, height: 20}]);
  const connections = [connection([0, 0], [0, 100])];
  assert.strictEqual(router.route(connections), true);
  const searches = router.searchCount();
  assert.strictEqual(router.route(connections), false);
  assert.strictEqual(router.searchCount(), searches);
});

it("orthogonalRouter.route separates overlapping runs into lanes", () => {
  const router = orthogonalRouter().borderSpacing(10);
  const a = connection([0, 0], [100, 100]), b = connection([10, 0], [110, 100]);
  router.route([a, b]);
  for (const c of [a, b]) assertOrthogonal(c.path);
  const ya = a.path[1][1], yb = b.path[1][1];
  assert(Math.abs(ya - yb) >= router.laneSpacing() - 1e-6, `lanes at ${ya} and ${yb}`);
});

it("orthogonalRouter.route lets connections from one port share a trunk", () => {
  const router = orthogonalRouter();
  const a = connection([0, 0], [-60, 100]), b = connection([0, 0], [60, 100]);
  router.route([a, b]);
  assert.strictEqual(a.path[1][1], b.path[1][1]);
});

it("orthogonalRouter.route keeps a route's turns while the ports move a little (route memory)", () => {
  const boxes = [{x: -40, y: 40, width: 80, height: 20}];
  const router = orthogonalRouter().obstacles(boxes);
  const c = connection([0, 0], [0, 100]);
  router.route([c]);
  const turns = c.path.length, searches = router.searchCount();
  c.from = [2, 0];
  router.route([c]);
  assert.strictEqual(router.searchCount(), searches);
  assert.strictEqual(c.path.length, turns);
  assert.deepStrictEqual(c.path[0], [2, 0]);
  assertOrthogonal(c.path);
  assertClear(c.path, boxes);
});

it("orthogonalRouter.route drops a detour once the plain elbow is clear", () => {
  const router = orthogonalRouter().obstacles([{x: -40, y: 40, width: 80, height: 20}]);
  const c = connection([0, 0], [0, 100]);
  router.route([c]);
  assert(c.path.length > 2);
  router.obstacles([{x: 300, y: 40, width: 80, height: 20}]);
  router.route([c]);
  assert.deepStrictEqual(c.path, [[0, 0], [0, 100]]);
});

it("orthogonalRouter.route keeps a user route", () => {
  const router = orthogonalRouter();
  const c = connection([0, 0], [60, 100]);
  router.route([c]);
  const path = c.path.map(p => p.slice());
  moveSegment(path, 1, 20, router.borderSpacing());
  router.setUserRoute(c, path);
  router.route([c]);
  assert.deepStrictEqual(c.path, path);
  assert(router.hasUserRoute(c));
  router.clearUserRoute(c);
  assert(!router.hasUserRoute(c));
  router.route([c]);
  assert.deepStrictEqual(c.path, path, "kept by route memory until something changes");
});

it("orthogonalRouter.optimizePeriod holds the layout until the period is up", () => {
  let now = 0;
  const router = orthogonalRouter().clock(() => now).optimizePeriod(1);
  const c = connection([0, 0], [60, 100]);
  router.route([c]);
  c.to = [60, 140];
  router.route([c]);
  assert.strictEqual(router.isOptimizePending(), true);
  assert.strictEqual(c.path[1][1], 50, "held at its last place");
  now = 0.5;
  assert.strictEqual(router.route([c]), false, "nothing changed and not due yet");
  now = 2;
  assert.strictEqual(router.route([c]), true, "the held optimization is due");
  assert.strictEqual(router.isOptimizePending(), false);
});

it("orthogonalRouter.stableLanes keeps a run where it was; off, it re-centers", () => {
  for (const stable of [true, false]) {
    const router = orthogonalRouter().stableLanes(stable);
    const c = connection([0, 0], [60, 100]);
    router.route([c]);
    c.to = [60, 140];
    router.route([c]);
    assert.strictEqual(c.path[1][1], stable ? 50 : 70);
  }
});

it("orthogonalRouter.stepLanes glides runs to their places", () => {
  const router = orthogonalRouter().laneMotion(true).stableLanes(false);
  const c = connection([0, 0], [60, 100]);
  router.route([c]);
  c.to = [60, 140];
  router.route([c]);
  const y0 = c.path[1][1];
  assert.strictEqual(y0, 50, "shown where it was");
  router.stepLanes(0.05, [c]);
  assert(c.path[1][1] > 50 && c.path[1][1] < 70, `moving: ${c.path[1][1]}`);
  for (let i = 0; i < 200 && router.stepLanes(0.02, [c]); ++i);
  assert(Math.abs(c.path[1][1] - 70) < 0.05, `settled at ${c.path[1][1]}`);
  assertOrthogonal(c.path);
});

it("orthogonalRouter.debugSprings reports node springs near runs", () => {
  const router = orthogonalRouter().debugSprings(true).laneMotion(true);
  router.obstacles([{x: 20, y: 52, width: 20, height: 40}]);
  const c = connection([0, 0], [60, 100]);
  router.route([c]);
  assert(Array.isArray(router.springList()));
});

it("moveSegment keeps the stubs on their ports", () => {
  const path = [[0, 0], [0, 50], [60, 50], [60, 100]];
  const inserted = moveSegment(path, 0, 10, 10);
  assert.strictEqual(inserted, 2);
  assert.deepStrictEqual(path[0], [0, 0]);
  assert.deepStrictEqual(path[1], [0, 10]);
  assertOrthogonal(path);
});

it("tidyPath drops repeated and collinear points", () => {
  assert.deepStrictEqual(tidyPath([[0, 0], [0, 0], [0, 10], [0, 20], [10, 20]]), [[0, 0], [0, 20], [10, 20]]);
});

it("segmentIntersectsBox", () => {
  const box = {x: 0, y: 0, width: 10, height: 10};
  assert(segmentIntersectsBox([-5, 5], [15, 5], box));
  assert(segmentIntersectsBox([5, 5], [6, 6], box));
  assert(!segmentIntersectsBox([-5, -1], [15, -1], box));
  assert(segmentIntersectsBox([-5, 0], [15, 0], box), "touching an edge counts");
});

it("orthogonalRouter.laneDamping below 1 lets a run swing past its place before it settles", () => {
  const travel = damping => {
    const router = orthogonalRouter().laneMotion(true).stableLanes(false).laneDamping(damping);
    const c = connection([0, 0], [60, 100]);
    router.route([c]);
    c.to = [60, 140];
    router.route([c]);
    let most = 0;
    for (let i = 0; i < 400 && router.stepLanes(0.02, [c]); ++i) most = Math.max(most, c.path[1][1]);
    return {most, end: c.path[1][1]};
  };
  const critical = travel(1), springy = travel(0.3);
  assert(critical.most <= 70 + 1e-6, `critically damped overshot to ${critical.most}`);
  assert(springy.most > 71, `underdamped peaked at ${springy.most}`);
  assert(Math.abs(springy.end - 70) < 0.1, `underdamped settled at ${springy.end}`);
});

it("orthogonalRouter spring settings default as before and can be set", () => {
  const router = orthogonalRouter().borderSpacing(12);
  assert.strictEqual(router.nodeSpringLength(), 12);
  assert.strictEqual(router.nodeSpringLength(20).nodeSpringLength(), 20);
  assert.strictEqual(router.nodeSpringLength(0).nodeSpringLength(), 12);
  assert.strictEqual(router.laneAcceleration(), 300);
  assert.strictEqual(router.laneAcceleration(50).laneAcceleration(), 50);
  assert.strictEqual(router.laneDamping(), 1);
});

it("orthogonalRouter.laneAcceleration caps how fast a run gets going", () => {
  const after = accel => {
    const router = orthogonalRouter().laneMotion(true).stableLanes(false).laneAcceleration(accel);
    const c = connection([0, 0], [60, 100]);
    router.route([c]);
    c.to = [60, 140];
    router.route([c]);
    router.stepLanes(0.02, [c]);
    return c.path[1][1] - 50;
  };
  assert(after(10) < after(300), `${after(10)} vs ${after(300)}`);
});

it("orthogonalRouter.bounds keeps routes inside the region", () => {
  // The obstacle leaves room on its right only: the left side is against the region's wall.
  const boxes = [{x: -40, y: 40, width: 80, height: 20}];
  const router = orthogonalRouter().obstacles(boxes).bounds([[-45, -20], [200, 120]]);
  const c = connection([0, 0], [0, 100]);
  router.route([c]);
  assertOrthogonal(c.path);
  assertClear(c.path, boxes);
  for (const [x, y] of c.path) assert(x >= -45 && x <= 200 && y >= -20 && y <= 120, `${x},${y} is outside: ${JSON.stringify(c.path)}`);
  assert(c.path.some(([x]) => x > 40), "goes round the right");
  assert.deepStrictEqual(router.obstacles(), boxes, "obstacles() gives the nodes' boxes alone");
  assert.deepStrictEqual(router.bounds(), [[-45, -20], [200, 120]]);
});

it("orthogonalRouter.bounds keeps separated lanes inside the region", () => {
  const router = orthogonalRouter().bounds([[-20, -10], [140, 110]]);
  const connections = [0, 10, 20, 30, 40].map(x => connection([x, 0], [x + 100, 100]));
  router.route(connections);
  for (const c of connections) {
    for (const [x, y] of c.path) assert(x >= -20 && x <= 140 && y >= -10 && y <= 110, `${x},${y} is outside`);
  }
});

it("orthogonalRouter.shortcutPeriod lets a remembered detour give way to a shorter route", () => {
  for (const period of [Infinity, 1]) {
    let now = 0;
    const source = {x: -40, y: 0, width: 80, height: 30};
    const router = orthogonalRouter().clock(() => now).shortcutPeriod(period)
        .obstacles([source, {x: 60, y: -60, width: 80, height: 30}]);
    // The target is above its source: the wire goes up beside it and over its top (a ∩).
    const c = connection([0, 40], [100, -70]);
    router.route([c]);
    assert.strictEqual(c.path[3][1], -80, "over the top, a clearance above the port");
    // The target moves down: the remembered route still fits, but loops high above its port.
    router.obstacles([source, {x: 60, y: -20, width: 80, height: 30}]);
    c.to = [100, -30];
    now = 0.5;
    router.route([c]);
    assert.strictEqual(c.path[3][1], -80, "kept until the period is up");
    router.invalidate(); // route the same layout again (invalidating also makes the check due)
    now = 2;
    router.route([c]);
    assertOrthogonal(c.path);
    assert.strictEqual(c.path[3][1], period === Infinity ? -80 : -40, `with period ${period}: ${JSON.stringify(c.path)}`);
  }
});

it("orthogonalRouter.stableLanes does not hold a U-shaped run further out than the router put it", () => {
  const source = {x: -40, y: 0, width: 80, height: 30};
  const router = orthogonalRouter().routeMemory(false).obstacles([source, {x: 60, y: -60, width: 80, height: 30}]);
  const c = connection([0, 40], [100, -70]);
  router.route([c]);
  assert.strictEqual(c.path[3][1], -80);
  // The target moves down: searched again, the run over its top comes down with it.
  router.obstacles([source, {x: 60, y: -20, width: 80, height: 30}]);
  c.to = [100, -30];
  router.route([c]);
  assert.strictEqual(c.path[3][1], -40, JSON.stringify(c.path));
});

it("orthogonalRouter.debugSprings join runs to runs or nodes, never empty space", () => {
  const boxes = [{x: -60, y: 40, width: 50, height: 20}, {x: 30, y: 40, width: 60, height: 20}, {x: 120, y: 90, width: 40, height: 30}];
  // Without the spread, which keeps runs off nodes: some come near enough for node springs.
  const router = orthogonalRouter().debugSprings(true).laneCapture(0).obstacles(boxes);
  // A trunk from one port to three, and wires crossing near them.
  const connections = [
    connection([0, 0], [-80, 160]), connection([0, 0], [100, 160]), connection([0, 0], [200, 160]),
    connection([10, 0], [-40, 140]), connection([-20, 0], [140, 180]), connection([60, 0], [20, 170])
  ];
  router.route(connections);
  const on = ([x, y], a, b) => (Math.abs(a[0] - b[0]) < 1e-6 ? Math.abs(x - a[0]) < 1e-6 : Math.abs(y - a[1]) < 1e-6) &&
      x >= Math.min(a[0], b[0]) - 1e-6 && x <= Math.max(a[0], b[0]) + 1e-6 && y >= Math.min(a[1], b[1]) - 1e-6 && y <= Math.max(a[1], b[1]) + 1e-6;
  const onWire = p => connections.some(c => c.path.some((q, i) => i > 0 && on(p, c.path[i - 1], q)));
  const onEdge = ([x, y], b) => x >= b.x - 1e-6 && x <= b.x + b.width + 1e-6 && y >= b.y - 1e-6 && y <= b.y + b.height + 1e-6 &&
      [x - b.x, b.x + b.width - x, y - b.y, b.y + b.height - y].some(d => Math.abs(d) < 1e-6);
  const springs = router.springList();
  assert(springs.some(s => s.kind === "lane") && springs.some(s => s.kind === "node"), JSON.stringify(springs));
  for (const s of springs) {
    assert(onWire(s.from), `${s.kind} spring starts off a wire: ${JSON.stringify(s)}`);
    if (s.kind === "lane") assert(onWire(s.to), `lane spring ends off a wire: ${JSON.stringify(s)}`);
    else assert(onEdge(s.to, router.obstacles()[s.obstacle]), `node spring ends off its node: ${JSON.stringify(s)}`);
  }
});

it("orthogonalRouter.route spreads crowded port legs into lanes", () => {
  // Two ports 4 apart, each with a long leg down to a target far off to the side: on their ports'
  // lines the legs would run 4 apart all the way down.
  const router = orthogonalRouter().laneSpacing(10).debugSprings(true);
  const connections = [connection([0, 0], [200, 300]), connection([4, 0], [-200, 300])];
  router.route(connections);
  const vertical = [];
  for (const c of connections) {
    assertOrthogonal(c.path);
    assert.deepStrictEqual(c.path[0], c.from);
    assert.deepStrictEqual(c.path[c.path.length - 1], c.to);
    assert.strictEqual(c.path[0][0], c.path[1][0], "leaves its port straight down");
    for (let i = 1; i + 1 < c.path.length; ++i) assert(!(c.path[i][0] === c.path[i - 1][0] && c.path[i][1] === c.path[i - 1][1]), "no empty runs");
    // Past the ports' stubs, which stay on the ports' lines.
    vertical.push(c.path.slice(1, -2).map((a, i) => [a, c.path[i + 2]]).filter(([a, b]) => a[0] === b[0]));
  }
  // Wherever their vertical runs lie side by side (past the ports' stubs), they are a lane apart.
  let alongside = 0;
  for (const [a0, a1] of vertical[0]) for (const [b0, b1] of vertical[1]) {
    const overlap = Math.min(Math.max(a0[1], a1[1]), Math.max(b0[1], b1[1])) - Math.max(Math.min(a0[1], a1[1]), Math.min(b0[1], b1[1]));
    if (overlap <= 1) continue;
    alongside += overlap;
    assert(Math.abs(a0[0] - b0[0]) >= 10 - 1e-6, `runs ${Math.abs(a0[0] - b0[0])} apart: ${JSON.stringify(connections.map(c => c.path))}`);
  }
  assert(alongside > 100, JSON.stringify(connections.map(c => c.path)));
  // A spring holds them apart.
  assert(router.springList().some(s => s.kind === "lane" && s.from[1] === s.to[1]), JSON.stringify(router.springList()));
});

it("orthogonalRouter.route leaves a port leg on its port's line when nothing crowds it", () => {
  const c = connection([0, 0], [200, 300]);
  orthogonalRouter().route([c]);
  assert.strictEqual(c.path.length, 4, JSON.stringify(c.path));
});

it("orthogonalRouter.route does not chain connections that share no port into one trunk", () => {
  // a shares its source with b and its destination with c; b and c share nothing, and their middle runs
  // run side by side over [50, 100].
  const a = connection([0, 0], [50, 200]), b = connection([0, 0], [150, 200]), c = connection([100, 0], [50, 200]);
  const router = orthogonalRouter().laneSpacing(10);
  router.route([a, b, c]);
  const middle = p => p.slice(1, -1).find((q, i, r) => i + 1 < r.length && q[1] === r[i + 1][1]);
  const yb = middle(b.path)[1], yc = middle(c.path)[1];
  assert(Math.abs(yb - yc) >= 10 - 1e-6, `b at ${yb}, c at ${yc}: ${JSON.stringify([a.path, b.path, c.path])}`);
});

it("orthogonalRouter.evaluate takes another channel round a costly one", () => {
  const router = orthogonalRouter().borderSpacing(10).obstacles([{x: -50, y: 40, width: 110, height: 20}]);
  const plain = router.evaluate([0, 0], [0, 100], "south");
  assert(plain.some(p => p[0] < -50), JSON.stringify(plain)); // round the nearer, left end
  const costly = [{axis: 1, a0: 0, a1: 100, lo: -70, hi: -50, weight: 5}];
  const path = router.evaluate([0, 0], [0, 100], "south", costly);
  assertOrthogonal(path);
  assert(path.some(p => p[0] > 60) && !path.some(p => p[0] < -50), JSON.stringify(path));
});

it("orthogonalRouter.route spreads runs sharing a wide channel evenly, about laneSpread lanes apart", () => {
  // Four elbows from different ports, whose middle runs all want the middle of the channel.
  const cs = [0, 1, 2, 3].map(i => connection([i * 10, 0], [200 + i * 10, 200]));
  orthogonalRouter().laneSpacing(10).laneSpread(2).route(cs);
  const ys = cs.map(c => c.path.find((p, i, r) => i + 1 < r.length && p[1] === r[i + 1][1] && i > 0)[1]).sort((a, b) => a - b);
  const gaps = ys.slice(1).map((y, i) => y - ys[i]);
  for (const g of gaps) assert(g >= 18.5 && g <= 20 + 1e-6, `gaps ${gaps} at ${ys}`);
  assert(Math.max(...gaps) - Math.min(...gaps) < 0.5, `uneven gaps ${gaps}`);
  assert(Math.abs(ys.reduce((a, b) => a + b) / 4 - 100) < 1, `not centered: ${ys}`);
});

it("orthogonalRouter.route lays the lanes out again when a lane setting changes, though nothing moved", () => {
  const cs = [0, 1, 2, 3].map(i => connection([i * 10, 0], [200 + i * 10, 200]));
  const router = orthogonalRouter().laneSpacing(10).laneSpread(2);
  const gaps = () => {
    const ys = cs.map(c => c.path.find((p, i, r) => i + 1 < r.length && p[1] === r[i + 1][1] && i > 0)[1]).sort((a, b) => a - b);
    return ys.slice(1).map((y, i) => y - ys[i]);
  };
  router.route(cs);
  for (const g of gaps()) assert(g >= 18.5 && g <= 20 + 1e-6, `gaps ${gaps()}`);
  assert.strictEqual(router.laneSpread(3).route(cs), true);
  for (const g of gaps()) assert(g >= 28 && g <= 30 + 1e-6, `after laneSpread(3): gaps ${gaps()}`);
  assert.strictEqual(router.laneSpacing(5).route(cs), true);
  for (const g of gaps()) assert(g >= 14 && g <= 15 + 1e-6, `after laneSpacing(5): gaps ${gaps()}`);
});

it("orthogonalRouter.route skips what is not at a finite place, and routes the rest", () => {
  for (const bad of [Infinity, -Infinity, NaN]) {
    const router = orthogonalRouter().borderSpacing(10).bounds([[0, 0], [500, 500]])
        .obstacles([{x: 160, y: 140, width: 80, height: 34}, {x: bad, y: bad, width: 80, height: 34}]);
    const good = connection([100, 50], [300, 300]), broken = connection([bad, bad], [300, 300]);
    assert.strictEqual(router.route([good, broken]), true);
    assert.deepStrictEqual(broken.path, [], `with ${bad}: no route for the broken connection`);
    assert(good.path.length >= 2 && good.path.every(p => Number.isFinite(p[0]) && Number.isFinite(p[1])), `with ${bad}: ${JSON.stringify(good.path)}`);
    assertOrthogonal(good.path);
    assertClear(good.path, [{x: 160, y: 140, width: 80, height: 34}]);
    // Nothing changed: the next route() skips, though the broken values never equal themselves.
    assert.strictEqual(router.route([good, broken]), false, `with ${bad}: routed again though nothing changed`);
  }
});

it("orthogonalRouter.route keeps runs in a narrow channel a lane apart, and with nodeGap evenly off its walls", () => {
  // The channel between two nodes is 40 high: four runs fit a lane apart, not two lanes apart.
  const boxes = [{x: -100, y: -40, width: 600, height: 120}, {x: -100, y: 120, width: 600, height: 120}];
  const channel = gap => {
    const cs = [0, 1, 2, 3].map(() => connection([0, 0], [0, 0]));
    cs.forEach((c, i) => { c.from = [-150 - i * 10, 60]; c.to = [550 + i * 10, 140]; c.direction = "east"; });
    const router = orthogonalRouter().laneSpacing(10).laneSpread(2).borderSpacing(5).obstacles(boxes);
    if (gap != null) router.nodeGap(gap);
    router.route(cs);
    const runs = cs.map(c => c.path.filter((p, i, r) => i + 1 < r.length && p[1] === r[i + 1][1] && Math.min(p[0], r[i + 1][0]) < 0 && Math.max(p[0], r[i + 1][0]) > 400));
    return runs.map(r => (assert(r.length === 1, JSON.stringify(cs.map(c => c.path))), r[0][1])).sort((a, b) => a - b);
  };
  let ys = channel(null);
  ys.slice(1).forEach((y, i) => assert(y - ys[i] >= 10 - 1e-6, `${ys}`));
  ys.forEach(y => assert(y > 80 && y < 120, `outside the channel: ${ys}`));
  // Pushed off the nodes as hard as off each other, the runs share the channel with its walls. Each
  // run's bends limit how far it may go, so the gaps are near even, not exactly.
  ys = channel(20);
  const gaps = [ys[0] - 80].concat(ys.slice(1).map((y, i) => y - ys[i]), [120 - ys[ys.length - 1]]);
  gaps.forEach(g => assert(g >= 6 && g <= 12, `uneven gaps ${gaps}`));
});

it("orthogonalRouter.route shares a channel too narrow for its runs with smaller, even gaps", () => {
  // The channel between two nodes is 40 high: six runs need 50 a lane apart, so they get less, evenly.
  const boxes = [{x: -100, y: -40, width: 600, height: 120}, {x: -100, y: 120, width: 600, height: 120}];
  const cs = [0, 1, 2, 3, 4, 5].map(() => connection([0, 0], [0, 0]));
  cs.forEach((c, i) => { c.from = [-150 - i * 10, 60]; c.to = [550 + i * 10, 140]; c.direction = "east"; });
  // Bounds that leave no way round the nodes: every run takes the channel.
  const router = orthogonalRouter().laneSpacing(10).borderSpacing(5).obstacles(boxes).bounds([[-300, -40], [700, 240]]);
  router.route(cs);
  const ys = cs.map(c => c.path.filter((p, i, r) => i + 1 < r.length && p[1] === r[i + 1][1] && Math.min(p[0], r[i + 1][0]) < 0 && Math.max(p[0], r[i + 1][0]) > 400))
    .filter(r => r.length === 1).map(r => r[0][1]).sort((a, b) => a - b);
  assert(ys.length === 6, `runs through the channel: ${ys}`);
  const gaps = ys.slice(1).map((y, i) => y - ys[i]);
  gaps.forEach(g => assert(g >= 5 - 1e-6, `gaps ${gaps}`));
  assert(Math.max(...gaps) - Math.min(...gaps) < 0.5, `uneven gaps ${gaps}`);
  ys.forEach(y => assert(y >= 80 - 1e-6 && y <= 120 + 1e-6, `outside the channel: ${ys}`));
});
