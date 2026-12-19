import constant from "./constant.js";
import jiggle from "./jiggle.js";
import {portPosition} from "./ports.js";

function index(d) {
  return d.index;
}

function find(nodeById, nodeId) {
  var node = nodeById.get(nodeId);
  if (!node) throw new Error("node not found: " + nodeId);
  return node;
}

// A spring between an output port of each link's source and an input port of its target (see
// ports.js), with an angular term that turns the link toward a direction: the springs of a dataflow
// graph, which keep their length and their heading. The direction is by default the way the source's
// data flows: down, or right when its node.flow is "right". A distance or direction accessor that
// returns null keeps the link's length or heading as it is when the force is initialized.
export default function(links) {
  var id = index,
      strength = defaultStrength,
      strengths,
      distance = constant(30),
      distances,
      angleStrength = constant(0.1),
      angleStrengths,
      direction = defaultDirection,
      directions,
      nodes,
      count,
      bias,
      random,
      iterations = 1;

  if (links == null) links = [];

  function defaultDirection(link) {
    return link.source.flow === "right" ? [1, 0] : [0, 1];
  }

  function defaultStrength(link) {
    return 1 / Math.min(count[link.source.index], count[link.target.index]);
  }

  function ends(link) {
    return [portPosition(link.source, "output", link.sourcePort || 0), portPosition(link.target, "input", link.targetPort || 0)];
  }

  function force(alpha) {
    for (var k = 0, n = links.length; k < iterations; ++k) {
      for (var i = 0, link, source, target, e, x, y, l, s, b, u, d, px, py; i < n; ++i) {
        link = links[i], source = link.source, target = link.target, e = ends(link);
        x = e[1][0] + target.vx - e[0][0] - source.vx || jiggle(random);
        y = e[1][1] + target.vy - e[0][1] - source.vy || jiggle(random);
        l = Math.sqrt(x * x + y * y);
        b = bias[i];
        // Length: as forceLink.
        s = (l - distances[i]) / l * alpha * strengths[i];
        target.vx -= x * s * b;
        target.vy -= y * s * b;
        source.vx += x * s * (1 - b);
        source.vy += y * s * (1 - b);
        // Heading: the part of the wanted direction across the link (the sine of the angle between
        // them) turns it, the ends moving apart across it in proportion to its length.
        if ((u = directions[i]) && angleStrengths[i]) {
          d = u[0] * x / l + u[1] * y / l;
          px = u[0] - d * x / l;
          py = u[1] - d * y / l;
          if (d < 0 && Math.abs(px) + Math.abs(py) < 1e-6) px = jiggle(random), py = jiggle(random); // pointing back
          s = l * alpha * angleStrengths[i];
          target.vx += px * s * b;
          target.vy += py * s * b;
          source.vx -= px * s * (1 - b);
          source.vy -= py * s * (1 - b);
        }
      }
    }
  }

  function initialize() {
    if (!nodes) return;

    var i,
        n = nodes.length,
        m = links.length,
        nodeById = new Map(nodes.map((d, i) => [id(d, i, nodes), d])),
        link;

    for (i = 0, count = new Array(n); i < m; ++i) {
      link = links[i], link.index = i;
      if (typeof link.source !== "object") link.source = find(nodeById, link.source);
      if (typeof link.target !== "object") link.target = find(nodeById, link.target);
      count[link.source.index] = (count[link.source.index] || 0) + 1;
      count[link.target.index] = (count[link.target.index] || 0) + 1;
    }

    for (i = 0, bias = new Array(m); i < m; ++i) {
      link = links[i], bias[i] = count[link.source.index] / (count[link.source.index] + count[link.target.index]);
    }

    strengths = new Array(m), initializeStrength();
    distances = new Array(m), initializeDistance();
    angleStrengths = new Array(m), initializeAngleStrength();
    directions = new Array(m), initializeDirection();
  }

  function current(link) {
    var e = ends(link), x = e[1][0] - e[0][0], y = e[1][1] - e[0][1];
    return [x, y, Math.sqrt(x * x + y * y)];
  }

  function initializeStrength() {
    if (!nodes) return;
    for (var i = 0, n = links.length; i < n; ++i) {
      strengths[i] = +strength(links[i], i, links);
    }
  }

  function initializeDistance() {
    if (!nodes) return;
    for (var i = 0, n = links.length, d; i < n; ++i) {
      d = distance(links[i], i, links);
      distances[i] = d == null ? current(links[i])[2] : +d;
    }
  }

  function initializeAngleStrength() {
    if (!nodes) return;
    for (var i = 0, n = links.length; i < n; ++i) {
      angleStrengths[i] = +angleStrength(links[i], i, links);
    }
  }

  function initializeDirection() {
    if (!nodes) return;
    for (var i = 0, n = links.length, d, l; i < n; ++i) {
      d = direction(links[i], i, links);
      if (d == null) d = current(links[i]);
      l = Math.sqrt(d[0] * d[0] + d[1] * d[1]);
      directions[i] = l > 0 ? [d[0] / l, d[1] / l] : null;
    }
  }

  force.initialize = function(_nodes, _random) {
    nodes = _nodes;
    random = _random;
    initialize();
  };

  force.links = function(_) {
    return arguments.length ? (links = _, initialize(), force) : links;
  };

  force.id = function(_) {
    return arguments.length ? (id = _, force) : id;
  };

  force.iterations = function(_) {
    return arguments.length ? (iterations = +_, force) : iterations;
  };

  force.strength = function(_) {
    return arguments.length ? (strength = typeof _ === "function" ? _ : constant(+_), initializeStrength(), force) : strength;
  };

  force.distance = function(_) {
    return arguments.length ? (distance = typeof _ === "function" ? _ : constant(_ == null ? null : +_), initializeDistance(), force) : distance;
  };

  force.angleStrength = function(_) {
    return arguments.length ? (angleStrength = typeof _ === "function" ? _ : constant(+_), initializeAngleStrength(), force) : angleStrength;
  };

  force.direction = function(_) {
    return arguments.length ? (direction = typeof _ === "function" ? _ : constant(_), initializeDirection(), force) : direction;
  };

  return force;
}
