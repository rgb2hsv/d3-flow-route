import constant from "./constant.js";

// A constant pull on each node along a direction, in proportion to its buoyancy: 1 sinks, 0 is
// neutral, -1 floats. By default a node's buoyancy is node.buoyancy, or from its ports when that is
// not set: a source (outputs but no inputs) floats, a sink (inputs but no outputs) sinks, and the rest
// are neutral, so a dataflow reads from top to bottom.
function defaultBuoyancy(node) {
  if (node.buoyancy != null) return +node.buoyancy;
  var inputs = node.inputs | 0, outputs = node.outputs | 0;
  return inputs === 0 && outputs > 0 ? -1 : outputs === 0 && inputs > 0 ? 1 : 0;
}

export default function() {
  var nodes,
      strength = constant(1),
      buoyancy = defaultBuoyancy,
      angle = Math.PI / 2,
      dx = 0,
      dy = 1,
      strengths;

  function force(alpha) {
    for (var i = 0, n = nodes.length, node, s; i < n; ++i) {
      node = nodes[i], s = strengths[i] * alpha;
      node.vx += dx * s;
      node.vy += dy * s;
    }
  }

  function initialize() {
    if (!nodes) return;
    var i, n = nodes.length;
    strengths = new Array(n);
    for (i = 0; i < n; ++i) strengths[i] = +strength(nodes[i], i, nodes) * +buoyancy(nodes[i], i, nodes) || 0;
  }

  function setAngle(_) {
    angle = +_;
    dx = Math.abs(Math.cos(angle)) < 1e-12 ? 0 : Math.cos(angle);
    dy = Math.abs(Math.sin(angle)) < 1e-12 ? 0 : Math.sin(angle);
  }

  force.initialize = function(_) {
    nodes = _;
    initialize();
  };

  force.strength = function(_) {
    return arguments.length ? (strength = typeof _ === "function" ? _ : constant(+_), initialize(), force) : strength;
  };

  force.buoyancy = function(_) {
    return arguments.length ? (buoyancy = typeof _ === "function" ? _ : constant(+_), initialize(), force) : buoyancy;
  };

  force.angle = function(_) {
    return arguments.length ? (setAngle(_), force) : angle;
  };

  return force;
}
