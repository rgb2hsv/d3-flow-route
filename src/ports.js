// Port geometry of rectangular nodes. A node is centered at (x, y) and is width × height. Its data
// flows down (node.flow "down", the default) or to the right (node.flow "right"). Flowing down, its
// `inputs` input ports sit evenly spaced along its top edge and its `outputs` output ports along its
// bottom edge, each sticking out `portLength` (default 0) above or below the rectangle; a connection
// leaves an output port downward ("south") and enters an input port from above. Flowing right, the
// inputs are along the left edge and the outputs along the right, and connections run "east".

function count(node, type) {
  return Math.max(0, (type === "input" ? node.inputs : node.outputs) | 0);
}

// Whether the node's data flows to the right (node.flow "right") rather than down.
export function flowsRight(node) {
  return node.flow === "right";
}

// The way connections leave the node's output ports: "east" when its data flows right, else "south".
export function flowDirection(node) {
  return flowsRight(node) ? "east" : "south";
}

// The [x, y] where a connection meets port `index` of `type` ("input" or "output") on `node`.
export function portPosition(node, type, index) {
  var n = Math.max(1, count(node, type)),
      width = +node.width || 0,
      height = +node.height || 0,
      length = +node.portLength || 0,
      k = (Math.min(Math.max(index | 0, 0), n - 1) + 0.5) / n;
  if (flowsRight(node)) {
    return [type === "input" ? node.x - width / 2 - length : node.x + width / 2 + length, node.y - height / 2 + k * height];
  }
  return [node.x - width / 2 + k * width, type === "input" ? node.y - height / 2 - length : node.y + height / 2 + length];
}

// The node's rectangle: {x, y, width, height}, top-left corner, without its port stubs.
export function nodeBox(node) {
  var width = +node.width || 0, height = +node.height || 0;
  return {x: node.x - width / 2, y: node.y - height / 2, width: width, height: height};
}

// The node's rectangle with its port stubs: the area wires keep clear of. The ports' tips lie on its
// edge, where wires start and end.
export function portBox(node) {
  var box = nodeBox(node), length = +node.portLength || 0,
      before = count(node, "input") > 0 ? length : 0, // above, or to the left when flowing right
      after = count(node, "output") > 0 ? length : 0;
  return flowsRight(node)
      ? {x: box.x - before, y: box.y, width: box.width + before + after, height: box.height}
      : {x: box.x, y: box.y - before, width: box.width, height: box.height + before + after};
}

function nodeOf(nodes, d) {
  return typeof d === "object" ? d : nodes[d];
}

// Routes `links` between port nodes with `router` (see routing.js): sets the router's obstacles to
// the nodes' rectangles with their ports (portBox), sets each link's from, to and direction from its
// ports (link.sourcePort, an output index of link.source, and link.targetPort, an input index of
// link.target; both default to 0; the direction from the source's flow), and routes them into
// link.path. Returns router.route(links): false when nothing changed.
export function routePortLinks(router, nodes, links) {
  router.obstacles(nodes.map(portBox));
  for (var i = 0, n = links.length; i < n; ++i) {
    var link = links[i];
    link.from = portPosition(nodeOf(nodes, link.source), "output", link.sourcePort || 0);
    link.to = portPosition(nodeOf(nodes, link.target), "input", link.targetPort || 0);
    link.direction = flowDirection(nodeOf(nodes, link.source));
    if (!link.path) link.path = [];
  }
  return router.route(links);
}
