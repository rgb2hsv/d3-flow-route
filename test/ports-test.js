import assert from "node:assert";
import {it} from "vitest";
import {flowDirection, forceBox, forceBuoyancy, forcePortLink, forceSimulation, nodeBox, orthogonalRouter, portBox, portPosition, routePortLinks} from "d3-flow-route";

function node(x, y, inputs, outputs) {
  return {x, y, width: 40, height: 20, inputs, outputs};
}

it("portPosition spaces ports evenly above and below the node", () => {
  const n = node(0, 0, 2, 1);
  assert.deepStrictEqual(portPosition(n, "input", 0), [-10, -10]);
  assert.deepStrictEqual(portPosition(n, "input", 1), [10, -10]);
  assert.deepStrictEqual(portPosition(n, "output", 0), [0, 10]);
  assert.deepStrictEqual(portPosition({...n, portLength: 5}, "output", 0), [0, 15]);
  assert.deepStrictEqual(nodeBox(n), {x: -20, y: -10, width: 40, height: 20});
  assert.deepStrictEqual(portBox({...n, portLength: 5}), {x: -20, y: -15, width: 40, height: 30});
  assert.deepStrictEqual(portBox({...n, outputs: 0, portLength: 5}), {x: -20, y: -15, width: 40, height: 25});
});

it("routePortLinks keeps wires clear of other nodes' ports", () => {
  // b sits between a and c, offset so a's wire to c runs alongside b's ports.
  const a = {...node(0, 0, 0, 1), portLength: 13}, b = {...node(10, 70, 2, 2), portLength: 13}, c = {...node(0, 140, 1, 0), portLength: 13};
  const links = [{source: a, target: c}];
  routePortLinks(orthogonalRouter(), [a, b, c], links);
  const box = portBox(b), inner = {x: box.x + 1, y: box.y + 1, width: box.width - 2, height: box.height - 2};
  const p = links[0].path;
  for (let i = 0; i + 1 < p.length; ++i) {
    const [u, v] = [p[i], p[i + 1]];
    const inside = Math.max(u[0], v[0]) > inner.x && Math.min(u[0], v[0]) < inner.x + inner.width &&
        Math.max(u[1], v[1]) > inner.y && Math.min(u[1], v[1]) < inner.y + inner.height;
    assert(!inside, `cuts b's ports: ${JSON.stringify(p)}`);
  }
});

it("forceBuoyancy floats sources, sinks sinks and leaves the rest", () => {
  const source = node(0, 0, 0, 1), sink = node(0, 0, 1, 0), middle = node(0, 0, 1, 1), set = {...node(0, 0, 1, 1), buoyancy: 1};
  forceSimulation([source, sink, middle, set]).force("buoyancy", forceBuoyancy()).stop().tick();
  assert(source.vy < 0);
  assert(sink.vy > 0);
  assert(Math.abs(middle.vy) < 1e-9);
  assert(set.vy > 0);
  assert(Math.abs(source.vx) < 1e-9);
});

it("forceBuoyancy balances the sources' lift against the sinks' pull by default", () => {
  const sources = [node(0, 0, 0, 1), node(0, 0, 0, 2), node(0, 0, 0, 1)], sink = node(0, 0, 1, 0), set = {...node(0, 0, 0, 1), buoyancy: -1};
  forceSimulation([...sources, sink, set]).force("buoyancy", forceBuoyancy()).stop().tick();
  const lift = sources.reduce((sum, n) => sum + n.vy, 0);
  assert(Math.abs(lift + sink.vy) < 1e-9, `lift ${lift}, pull ${sink.vy}`);
  for (const n of sources) assert(Math.abs(n.vy - sources[0].vy) < 1e-9 && n.vy < 0);
  // Four counted nodes keep an average pull of 1 each: the sink pulls 2, each source lifts 2/3.
  assert(Math.abs(sink.vy - 2 * Math.abs(set.vy)) < 1e-9, `${sink.vy} vs ${set.vy}`);
  // Rightward nodes are balanced among themselves, apart from those flowing down.
  const right = rightward(0, 0, 1, 0), down = [node(0, 0, 0, 1), node(0, 0, 1, 0)];
  forceSimulation([right, ...down]).force("buoyancy", forceBuoyancy()).stop().tick();
  assert(right.vx > 0 && Math.abs(down[0].vy + down[1].vy) < 1e-9 && Math.abs(Math.abs(right.vx) - Math.abs(down[1].vy)) < 1e-9);
  // Unbalanced, every source and sink pulls the same.
  const a = [node(0, 0, 0, 1), node(0, 0, 0, 1), node(0, 0, 1, 0)];
  forceSimulation(a).force("buoyancy", forceBuoyancy().balanced(false)).stop().tick();
  assert(Math.abs(a[0].vy + a[2].vy) < 1e-9);
});

it("forceBox keeps the nodes' rectangles inside the box", () => {
  const nodes = [node(-500, 0, 0, 1), node(500, 900, 1, 0), node(50, 50, 1, 1)];
  forceSimulation(nodes)
      .force("buoyancy", forceBuoyancy().strength(20))
      .force("box", forceBox(0, 0, 200, 100))
      .stop()
      .tick(100);
  for (const n of nodes) {
    assert(n.x - 20 >= -1e-9 && n.x + 20 <= 200 + 1e-9, `x ${n.x}`);
    assert(n.y - 10 >= -1e-9 && n.y + 10 <= 100 + 1e-9, `y ${n.y}`);
  }
});

it("forceBox keeps the nodes' ports and margin inside the box", () => {
  const nodes = [{...node(-500, -500, 1, 0), portLength: 8}, {...node(500, 500, 0, 1), portLength: 8}];
  forceSimulation(nodes)
      .force("box", forceBox(0, 0, 200, 100).margin(5).strength(0)) // the clamp alone
      .stop()
      .tick(10);
  for (const n of nodes) {
    const b = portBox(n);
    assert(b.x - 5 >= -1e-9 && b.x + b.width + 5 <= 200 + 1e-9, `x ${b.x}`);
    assert(b.y - 5 >= -1e-9 && b.y + b.height + 5 <= 100 + 1e-9, `y ${b.y} to ${b.y + b.height}`);
  }
  assert.strictEqual(nodes[0].y, 5 + 8 + 10, "an input port above the node keeps its stub inside");
  assert.strictEqual(nodes[1].y, 100 - 5 - 8 - 10, "an output port below the node keeps its stub inside");
});

it("forcePortLink pulls an output port to an input port, heading down", () => {
  const a = node(0, 0, 0, 1), b = node(100, 0, 1, 0);
  forceSimulation([a, b])
      .force("link", forcePortLink([{source: 0, target: 1}]).distance(40).angleStrength(0.2))
      .stop()
      .tick(300);
  const from = portPosition(a, "output", 0), to = portPosition(b, "input", 0);
  const dx = to[0] - from[0], dy = to[1] - from[1];
  assert(Math.abs(Math.hypot(dx, dy) - 40) < 1, `length ${Math.hypot(dx, dy)}`);
  assert(dy > 39 && Math.abs(dx) < 3, `heading ${dx}, ${dy}`);
});

it("forcePortLink with null distance and direction keeps the link as it was", () => {
  const a = node(0, 0, 0, 1), b = node(60, 80, 1, 0);
  const before = [portPosition(b, "input", 0)[0] - portPosition(a, "output", 0)[0], portPosition(b, "input", 0)[1] - portPosition(a, "output", 0)[1]];
  forceSimulation([a, b])
      .force("link", forcePortLink([{source: 0, target: 1}]).distance(null).direction(null))
      .stop()
      .tick(50);
  const after = [portPosition(b, "input", 0)[0] - portPosition(a, "output", 0)[0], portPosition(b, "input", 0)[1] - portPosition(a, "output", 0)[1]];
  assert(Math.abs(after[0] - before[0]) < 1e-6 && Math.abs(after[1] - before[1]) < 1e-6);
});

it("routePortLinks routes links between ports around the nodes", () => {
  const nodes = [node(0, 0, 0, 2), node(0, 60, 1, 1), node(0, 120, 2, 0)];
  const links = [
    {source: nodes[0], sourcePort: 0, target: nodes[1], targetPort: 0},
    {source: nodes[1], sourcePort: 0, target: nodes[2], targetPort: 0},
    {source: nodes[0], sourcePort: 1, target: nodes[2], targetPort: 1}
  ];
  const router = orthogonalRouter();
  assert.strictEqual(routePortLinks(router, nodes, links), true);
  for (const link of links) {
    assert.deepStrictEqual(link.path[0], link.from);
    assert.deepStrictEqual(link.path[link.path.length - 1], link.to);
    for (let i = 0; i + 1 < link.path.length; ++i) {
      for (const n of nodes) {
        const b = nodeBox(n);
        const [p, q] = [link.path[i], link.path[i + 1]];
        const inside = Math.max(p[0], q[0]) > b.x + 1 && Math.min(p[0], q[0]) < b.x + b.width - 1 &&
            Math.max(p[1], q[1]) > b.y + 1 && Math.min(p[1], q[1]) < b.y + b.height - 1;
        assert(!inside, `link ${links.indexOf(link)} cuts node ${nodes.indexOf(n)}: ${JSON.stringify(link.path)}`);
      }
    }
  }
  assert.strictEqual(routePortLinks(router, nodes, links), false);
});

// A node whose data flows right: inputs on its left edge, outputs on its right.
function rightward(x, y, inputs, outputs) {
  return {x, y, width: 20, height: 40, inputs, outputs, flow: "right"};
}

it("portPosition spaces ports evenly left and right of a node flowing right", () => {
  const n = rightward(0, 0, 2, 1);
  assert.deepStrictEqual(portPosition(n, "input", 0), [-10, -10]);
  assert.deepStrictEqual(portPosition(n, "input", 1), [-10, 10]);
  assert.deepStrictEqual(portPosition(n, "output", 0), [10, 0]);
  assert.deepStrictEqual(portPosition({...n, portLength: 5}, "output", 0), [15, 0]);
  assert.deepStrictEqual(portBox({...n, portLength: 5}), {x: -15, y: -20, width: 30, height: 40});
  assert.deepStrictEqual(portBox({...n, outputs: 0, portLength: 5}), {x: -15, y: -20, width: 25, height: 40});
  assert.strictEqual(flowDirection(n), "east");
  assert.strictEqual(flowDirection(node(0, 0, 1, 1)), "south");
});

it("routePortLinks routes links flowing right east, between the ports' sides", () => {
  const a = {...rightward(0, 0, 0, 1), portLength: 10}, b = {...rightward(80, 60, 1, 0), portLength: 10};
  const links = [{source: a, target: b}];
  routePortLinks(orthogonalRouter(), [a, b], links);
  const p = links[0].path;
  assert.strictEqual(links[0].direction, "east");
  assert.deepStrictEqual(p[0], portPosition(a, "output", 0));
  assert.deepStrictEqual(p[p.length - 1], portPosition(b, "input", 0));
  assert(p[1][1] === p[0][1] && p[1][0] > p[0][0], `leaves to the right: ${JSON.stringify(p)}`);
  assert(p[p.length - 2][1] === p[p.length - 1][1] && p[p.length - 2][0] < p[p.length - 1][0], `enters from the left: ${JSON.stringify(p)}`);
});

it("forceBuoyancy, forcePortLink and forceBox follow a node's flow to the right", () => {
  const source = rightward(0, 0, 0, 1), sink = rightward(0, 0, 1, 0);
  forceSimulation([source, sink]).force("buoyancy", forceBuoyancy()).stop().tick();
  assert(source.vx < 0 && sink.vx > 0, `${source.vx}, ${sink.vx}`);
  assert(Math.abs(source.vy) < 1e-9 && Math.abs(sink.vy) < 1e-9);
  // An angle set for all nodes still wins.
  const down = rightward(0, 0, 1, 0);
  forceSimulation([down]).force("buoyancy", forceBuoyancy().angle(Math.PI / 2)).stop().tick();
  assert(down.vy > 0 && Math.abs(down.vx) < 1e-9);

  const a = rightward(0, 0, 0, 1), b = rightward(0, 100, 1, 0);
  forceSimulation([a, b])
      .force("link", forcePortLink([{source: 0, target: 1}]).distance(40).angleStrength(0.2))
      .stop()
      .tick(300);
  const from = portPosition(a, "output", 0), to = portPosition(b, "input", 0);
  const dx = to[0] - from[0], dy = to[1] - from[1];
  assert(dx > 39 && Math.abs(dy) < 3, `heading ${dx}, ${dy}`);

  const nodes = [{...rightward(-500, 50, 1, 0), portLength: 8}, {...rightward(500, 50, 0, 1), portLength: 8}];
  forceSimulation(nodes).force("box", forceBox(0, 0, 200, 100).margin(5).strength(0)).stop().tick(10);
  assert.strictEqual(nodes[0].x, 5 + 8 + 10, "an input port left of the node keeps its stub inside");
  assert.strictEqual(nodes[1].x, 200 - 5 - 8 - 10, "an output port right of the node keeps its stub inside");
});
