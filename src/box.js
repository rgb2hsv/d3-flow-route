import constant from "./constant.js";

// Keeps nodes inside a box: its walls push nodes that come near them away (falling off with the cube
// of the distance, as from a charged wall, and pushing no harder than from distanceMin away), and no
// node's extent may leave the box. A node's extent is its rectangle (node.width × node.height, centered
// on it; a point when not set) with its port stubs (node.portLength above it when it has inputs, below
// it when it has outputs; left and right of it when its data flows right, node.flow "right"), grown by
// the margin on every side: room for wires to pass between the node and the wall. Add it last, so that
// it sees the velocities the other forces left.
export default function(x0, y0, x1, y1) {
  var nodes,
      strength = constant(1000),
      strengths,
      margin = constant(0),
      margins,
      clampNodes = true,
      minDistance = 10;

  if (x0 == null) x0 = -Infinity;
  if (y0 == null) y0 = -Infinity;
  if (x1 == null) x1 = Infinity;
  if (y1 == null) y1 = Infinity;

  function repel(d, s) {
    d = Math.max(d, minDistance);
    return s / (d * d * d);
  }

  function force(alpha) {
    for (var i = 0, n = nodes.length, node, m, length, left, right, top, bottom, lo, hi, s; i < n; ++i) {
      node = nodes[i], m = margins[i], length = +node.portLength || 0;
      // How far the node's extent reaches from its center on each side.
      left = right = (+node.width || 0) / 2 + m;
      top = bottom = (+node.height || 0) / 2 + m;
      if (node.flow === "right") {
        if ((node.inputs | 0) > 0) left += length;
        if ((node.outputs | 0) > 0) right += length;
      } else {
        if ((node.inputs | 0) > 0) top += length;
        if ((node.outputs | 0) > 0) bottom += length;
      }
      s = strengths[i] * alpha;
      if (s) {
        node.vx += repel(node.x - left - x0, s) - repel(x1 - node.x - right, s);
        node.vy += repel(node.y - top - y0, s) - repel(y1 - node.y - bottom, s);
      }
      if (!clampNodes) continue;
      // Within the box (centered where it is narrower than the node), and not about to leave it.
      lo = x0 + left, hi = x1 - right;
      if (lo > hi) lo = hi = (lo + hi) / 2; // centered where it is narrower than the node
      if (node.x < lo) node.x = lo;
      else if (node.x > hi) node.x = hi;
      if (node.x + node.vx < lo) node.vx = lo - node.x;
      else if (node.x + node.vx > hi) node.vx = hi - node.x;
      lo = y0 + top, hi = y1 - bottom;
      if (lo > hi) lo = hi = (lo + hi) / 2;
      if (node.y < lo) node.y = lo;
      else if (node.y > hi) node.y = hi;
      if (node.y + node.vy < lo) node.vy = lo - node.y;
      else if (node.y + node.vy > hi) node.vy = hi - node.y;
    }
  }

  function initialize() {
    if (!nodes) return;
    var i, n = nodes.length;
    strengths = new Array(n);
    margins = new Array(n);
    for (i = 0; i < n; ++i) {
      strengths[i] = +strength(nodes[i], i, nodes);
      margins[i] = +margin(nodes[i], i, nodes) || 0;
    }
  }

  force.initialize = function(_) {
    nodes = _;
    initialize();
  };

  force.extent = function(_) {
    return arguments.length ? (x0 = +_[0][0], y0 = +_[0][1], x1 = +_[1][0], y1 = +_[1][1], force) : [[x0, y0], [x1, y1]];
  };

  force.strength = function(_) {
    return arguments.length ? (strength = typeof _ === "function" ? _ : constant(+_), initialize(), force) : strength;
  };

  force.margin = function(_) {
    return arguments.length ? (margin = typeof _ === "function" ? _ : constant(+_), initialize(), force) : margin;
  };

  force.distanceMin = function(_) {
    return arguments.length ? (minDistance = +_, force) : minDistance;
  };

  force.clamp = function(_) {
    return arguments.length ? (clampNodes = !!_, force) : clampNodes;
  };

  return force;
}
