// Port geometry of rectangular nodes. A node is centered at (x, y) and is width × height; its
// `inputs` input ports sit evenly spaced along its top edge and its `outputs` output ports along its
// bottom edge, each sticking out `portLength` (default 0) above or below the rectangle. A connection
// leaves an output port downward ("south") and enters an input port from above.

function count(node, type) {
  return Math.max(0, (type === "input" ? node.inputs : node.outputs) | 0);
}

// The [x, y] where a connection meets port `index` of `type` ("input" or "output") on `node`.
export function portPosition(node, type, index) {
  var n = Math.max(1, count(node, type)),
      width = +node.width || 0,
      height = +node.height || 0,
      length = +node.portLength || 0,
      x = node.x - width / 2 + (Math.min(Math.max(index | 0, 0), n - 1) + 0.5) * width / n,
      y = type === "input" ? node.y - height / 2 - length : node.y + height / 2 + length;
  return [x, y];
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
      top = count(node, "input") > 0 ? length : 0,
      bottom = count(node, "output") > 0 ? length : 0;
  return {x: box.x, y: box.y - top, width: box.width, height: box.height + top + bottom};
}

function nodeOf(nodes, d) {
  return typeof d === "object" ? d : nodes[d];
}

// Routes `links` between port nodes with `router` (see routing.js): sets the router's obstacles to
// the nodes' rectangles with their ports (portBox), sets each link's from, to and direction from its
// ports (link.sourcePort, an output index of link.source, and link.targetPort, an input index of
// link.target; both default to 0), and routes them into link.path. Returns router.route(links): false when nothing changed.
export function routePortLinks(router, nodes, links) {
  router.obstacles(nodes.map(portBox));
  for (var i = 0, n = links.length; i < n; ++i) {
    var link = links[i];
    link.from = portPosition(nodeOf(nodes, link.source), "output", link.sourcePort || 0);
    link.to = portPosition(nodeOf(nodes, link.target), "input", link.targetPort || 0);
    link.direction = "south";
    if (!link.path) link.path = [];
  }
  return router.route(links);
}
