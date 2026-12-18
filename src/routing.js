// Orthogonal connection routing around rectangular obstacles.
//
// evaluate() finds one connection's elbow path around the obstacles (an A*-style search over
// axis-aligned runs that turn at obstacle corners or where they line up with the target); route()
// does every connection of a layout and then separates them: each interior run is centered in the free
// channel it can slide in, and runs of different connections that would lie on top of each other are
// spread into lanes at least laneSpacing apart, ordered to cross as few of their neighbors' stubs as
// possible, then spread evenly across the channel they share (laneSpread; a U-shaped run that wraps
// round a node stays against it). A run that was placed before keeps its place where it still may
// (stableLanes, never further out round a node than the router put it), and runs glide to new places while the
// graph animates (stepLanes). route() skips all of it while the obstacles and the connections' end
// points are unchanged, so calling it on every tick is cheap.
//
// Points are [x, y] arrays. Obstacles are {x, y, width, height} boxes (x and y at the top-left corner).
// A connection is any object with:
//   from      [x, y], where it leaves its source port
//   to        [x, y], where it enters its target port
//   direction "north", "south", "east" or "west": the way the source port faces (and the target port
//             faces the other way); for a port below a node to a port above another node, "south"
//   path      the routed polyline, written by route() (an array of [x, y] points)

var DIRECTION_CODES = {north: 1, south: 2, east: 3, west: 4};
var EPSILON = 1e-3;
var MAX_PATHS = 192;
var LANE_STEP_SECONDS = 0.02;
var INF = Infinity;

function boxPos(box, k) {
  return k === 0 ? box.x : box.y;
}

function boxDim(box, k) {
  return k === 0 ? box.width : box.height;
}

function grow(box, g) {
  return {x: box.x - g, y: box.y - g, width: box.width + 2 * g, height: box.height + 2 * g};
}

function hasArea(box) {
  return box != null && box.width * box.height > 0;
}

function sameBox(a, b) {
  return a.x === b.x && a.y === b.y && a.width === b.width && a.height === b.height;
}

function isVertical(direction) {
  return direction === "north" || direction === "south";
}

function lround(x) {
  return x < 0 ? -Math.round(-x) : Math.round(x);
}

function clamp(x, lo, hi) {
  return Math.min(Math.max(x, lo), hi);
}

function distance(a, b) {
  var dx = b[0] - a[0], dy = b[1] - a[1];
  return Math.sqrt(dx * dx + dy * dy);
}

function pathLength(path) {
  for (var i = 1, sum = 0; i < path.length; ++i) sum += Math.abs(path[i][0] - path[i - 1][0]) + Math.abs(path[i][1] - path[i - 1][1]);
  return sum;
}

function copyPath(path) {
  return path.map(function(p) { return [p[0], p[1]]; });
}

function samePoint(a, b) {
  return a[0] === b[0] && a[1] === b[1];
}

function sign(x) {
  return (x > 0) - (x < 0);
}

// Liang-Barsky clipping of one slab (after Geometric Tools' Clip).
function clip(denom, numer, t) {
  var tolerance = 1.1920929e-7;
  if (denom > tolerance) {
    var u = numer / denom;
    if (u > t[1]) return false;
    if (u > t[0]) t[0] = u;
    return true;
  } else if (denom < -tolerance) {
    var v = numer / denom;
    if (v < t[0]) return false;
    if (v < t[1]) t[1] = v;
    return true;
  }
  return numer <= 0;
}

// Whether the segment from a to b meets the (closed) box.
export function segmentIntersectsBox(a, b, box) {
  var len = distance(a, b);
  if (len < 1.1920929e-7) {
    var mx = 0.5 * (a[0] + b[0]), my = 0.5 * (a[1] + b[1]);
    return mx >= box.x && mx < box.x + box.width && my >= box.y && my < box.y + box.height;
  }
  var dx = (b[0] - a[0]) / len, dy = (b[1] - a[1]) / len;
  var ex = box.width * 0.5, ey = box.height * 0.5;
  var ox = a[0] - box.x - ex, oy = a[1] - box.y - ey;
  var t = [-INF, INF];
  if (clip(+dx, -ox - ex, t) && clip(-dx, +ox - ex, t) && clip(+dy, -oy - ey, t) && clip(-dy, +oy - ey, t)) {
    return t[0] <= len && t[1] >= 0;
  }
  return false;
}

// One axis-aligned run of the search, from start toward a target, stopped by the first obstacle in
// its way; its parent is the run it turned from.
function SearchRun(obstacles, from, to, direction, parent, borderSpace) {
  this.borderSpace = borderSpace;
  this.direction = direction;
  this.distToDest = INF;
  this.manhattanToDest = INF;
  this.pathLength = INF;
  this.depth = 0;
  this.obstacles = obstacles;
  this.children = [];
  this.parent = parent;
  this.start = [from[0], from[1]];
  this.end = [to[0], to[1]];
  this.obstacle = null; // the obstacle that stopped this run; children use it to get past
  this.updatePath();
  this.updateDistToDestination(to);
}

SearchRun.prototype = {
  // Search priority: length so far + heuristic + a penalty per bend (lower is better). A bend costs
  // about two clearances of extra length, so equally long routes prefer fewer elbows.
  priority: function() {
    return this.pathLength + this.manhattanToDest + 2 * this.borderSpace * this.depth;
  },
  addChild: function(child) {
    this.children.push(child);
    child.depth = this.depth + 1;
  },
  backTrack: function() {
    var chain = [];
    for (var run = this; run != null; run = run.parent) chain.push(run);
    var points = [[chain[chain.length - 1].start[0], chain[chain.length - 1].start[1]]];
    for (var i = chain.length - 1; i >= 0; --i) points.push([chain[i].end[0], chain[i].end[1]]);
    return points;
  },
  updatePathLength: function() {
    this.pathLength = distance(this.start, this.end) + (this.parent != null ? this.parent.updatePathLength() : 0);
    return this.pathLength;
  },
  createChildren: function(to) {
    var turns = isVertical(this.direction) ? ["east", "west"] : ["south", "north"];
    var made = [], reached = false;
    for (var i = 0; i < 2; ++i) {
      var child = new SearchRun(this.obstacles, this.end, to, turns[i], this, this.borderSpace);
      made.push(child);
      reached = reached || child.distToDest === 0;
    }
    // A turn that reaches the target is the only one worth keeping.
    for (var j = 0; j < 2; ++j) {
      if (!reached || made[j].distToDest === 0) this.addChild(made[j]);
    }
    return reached;
  },
  findNextBoundary: function(point) {
    var parent = this.parent;
    if (parent != null && hasArea(parent.obstacle)) {
      var rect = parent.obstacle, b = this.borderSpace;
      switch (this.direction) {
        case "north": return [point[0], rect.y - b];
        case "south": return [point[0], rect.y + rect.height + b];
        case "east": return [rect.x + rect.width + b, point[1]];
        case "west": return [rect.x - b, point[1]];
      }
    }
    return point;
  },
  updateDistToDestination: function(target) {
    this.distToDest = distance(this.end, target);
    this.manhattanToDest = Math.abs(this.end[0] - target[0]) + Math.abs(this.end[1] - target[1]);
    return this.distToDest;
  },
  updatePath: function() {
    var s = this.start, e = this.end, b = this.borderSpace;
    switch (this.direction) {
      case "north": e = e[1] >= s[1] ? this.findNextBoundary(s) : [s[0], e[1]]; break;
      case "south": e = e[1] <= s[1] ? this.findNextBoundary(s) : [s[0], e[1]]; break;
      case "east": e = e[0] <= s[0] ? this.findNextBoundary(s) : [e[0], s[1]]; break;
      case "west": e = e[0] >= s[0] ? this.findNextBoundary(s) : [e[0], s[1]]; break;
      default: return;
    }
    e = [e[0], e[1]];
    for (var i = 0, n = this.obstacles.length; i < n; ++i) {
      var o = this.obstacles[i];
      if (segmentIntersectsBox(s, e, o)) {
        switch (this.direction) {
          case "south": e = [s[0], o.y - b]; break;
          case "north": e = [s[0], o.y + o.height + b]; break;
          case "west": e = [o.x + o.width + b, s[1]]; break;
          case "east": e = [o.x - b, s[1]]; break;
        }
        this.obstacle = o;
      }
    }
    // Never run backwards: when the start is already inside an obstacle's clearance (or past the
    // boundary findNextBoundary aimed for), the run is a dead end of length 0, not a reversal that
    // would carry the route back the way it came (into the node a port's stub leaves, say).
    switch (this.direction) {
      case "south": e[1] = Math.max(e[1], s[1]); break;
      case "north": e[1] = Math.min(e[1], s[1]); break;
      case "east": e[0] = Math.max(e[0], s[0]); break;
      case "west": e[0] = Math.min(e[0], s[0]); break;
    }
    this.end = e;
    this.updatePathLength();
  }
};

// Whether run a leaves the queue before run b.
function before(a, b) {
  var pa = a.priority(), pb = b.priority();
  if (pa !== pb) return pa < pb;
  if (a.distToDest !== b.distToDest) return a.distToDest < b.distToDest;
  if (a.depth !== b.depth) return a.depth < b.depth;
  if (a.start[0] !== b.start[0]) return a.start[0] > b.start[0];
  return a.start[1] > b.start[1];
}

function Heap() {
  this.items = [];
}

Heap.prototype = {
  size: function() {
    return this.items.length;
  },
  push: function(item) {
    var items = this.items, i = items.length;
    items.push(item);
    while (i > 0) {
      var p = (i - 1) >> 1;
      if (!before(items[i], items[p])) break;
      var t = items[i]; items[i] = items[p]; items[p] = t;
      i = p;
    }
  },
  pop: function() {
    var items = this.items, top = items[0], last = items.pop();
    if (items.length > 0) {
      items[0] = last;
      var i = 0, n = items.length;
      for (;;) {
        var l = 2 * i + 1, r = l + 1, m = i;
        if (l < n && before(items[l], items[m])) m = l;
        if (r < n && before(items[r], items[m])) m = r;
        if (m === i) break;
        var t = items[i]; items[i] = items[m]; items[m] = t;
        i = m;
      }
    }
    return top;
  }
};

function find(parent, i) {
  while (parent[i] !== i) {
    parent[i] = parent[parent[i]];
    i = parent[i];
  }
  return i;
}

function unite(parent, a, b) {
  a = find(parent, a);
  b = find(parent, b);
  if (a !== b) parent[Math.max(a, b)] = Math.min(a, b);
}

function iota(n) {
  var out = new Array(n);
  for (var i = 0; i < n; ++i) out[i] = i;
  return out;
}

// Sign of each segment's run along x and along y, to tell when moving a run flipped a neighbor.
function segmentSigns(path) {
  var out = [];
  for (var i = 0; i + 1 < path.length; ++i) {
    var dx = path[i + 1][0] - path[i][0], dy = path[i + 1][1] - path[i][1];
    out.push((dx > EPSILON) - (dx < -EPSILON));
    out.push((dy > EPSILON) - (dy < -EPSILON));
  }
  return out;
}

function pathBounds(path) {
  var x0 = path[0][0], y0 = path[0][1], x1 = x0, y1 = y0;
  for (var i = 1; i < path.length; ++i) {
    x0 = Math.min(x0, path[i][0]); y0 = Math.min(y0, path[i][1]);
    x1 = Math.max(x1, path[i][0]); y1 = Math.max(y1, path[i][1]);
  }
  return {x: x0, y: y0, width: x1 - x0, height: y1 - y0};
}

// Drops repeated points and points in line with both neighbors.
export function tidyPath(path) {
  function same(a, b) { return Math.abs(a - b) < EPSILON; }
  var out = [];
  for (var k = 0; k < path.length; ++k) {
    var p = path[k], back = out[out.length - 1];
    if (back && same(back[0], p[0]) && same(back[1], p[1])) continue;
    out.push(p);
    // Drop a middle point that is in line with its neighbors. Where the run doubles back, too (the
    // spike adds nothing, and later passes expect runs to alternate between x and y), but not at a
    // port's stub end, the second or second to last point: dropping that could point the stub into
    // its node.
    while (out.length >= 3) {
      var a = out[out.length - 3], b = out[out.length - 2], c = out[out.length - 1];
      var stubEnd = out.length === 3 || k + 1 === path.length;
      var forward = same(a[0], b[0]) ? (b[1] - a[1]) * (c[1] - b[1]) >= 0 : (b[0] - a[0]) * (c[0] - b[0]) >= 0;
      if (((same(a[0], b[0]) && same(b[0], c[0])) || (same(a[1], b[1]) && same(b[1], c[1]))) && (forward || !stubEnd)) {
        out.splice(out.length - 2, 1);
      } else {
        break;
      }
    }
  }
  if (out.length === 1 && path.length > 1) out.push(path[path.length - 1]);
  path.length = 0;
  for (var i = 0; i < out.length; ++i) path.push(out[i]);
  return path;
}

// Inserts a corner between consecutive points that are not in line along x or y.
function orthogonalize(path, portsVertical) {
  for (var i = 0; i + 1 < path.length; ++i) {
    var a = path[i], b = path[i + 1];
    if (Math.abs(a[0] - b[0]) < EPSILON || Math.abs(a[1] - b[1]) < EPSILON) continue;
    var verticalFirst;
    if (i + 2 === path.length) verticalFirst = !portsVertical; // arrive along the port's axis
    else if (i === 0) verticalFirst = portsVertical; // leave along the port's axis
    else verticalFirst = Math.abs(path[i - 1][1] - a[1]) < EPSILON; // turn from the previous run
    path.splice(i + 1, 0, verticalFirst ? [a[0], b[1]] : [b[0], a[1]]);
  }
}

// Slides segment k of an orthogonal path (path[k] to path[k + 1]) across by delta (along y for a run
// along x, and the other way round), keeping the path orthogonal: its neighbors stretch. A port's stub
// (the first or last segment) keeps its port: a stub `stub` long stays at the port and a jog over to the
// moved part is inserted. Returns how many points were inserted before k (0 or 2).
export function moveSegment(path, k, delta, stub) {
  var n = path.length;
  if (k < 0 || k + 1 >= n || delta === 0) return 0;
  var alongX = Math.abs(path[k][1] - path[k + 1][1]) < EPSILON && Math.abs(path[k][0] - path[k + 1][0]) >= EPSILON;
  var across = alongX ? 1 : 0, along = 1 - across, inserted = 0, a, b, keep, end;
  // A stub keeps its port: the first `stub` of it stays, and a jog leads over to the moved part.
  if (k === 0) {
    a = path[0][along], b = path[1][along];
    keep = Math.min(stub, 0.5 * Math.abs(b - a));
    end = [path[0][0], path[0][1]];
    end[along] = a + (b > a ? keep : -keep);
    path.splice(1, 0, end, [end[0], end[1]]); // the stub's end, and the jog's far end (moved below)
    k += 2;
    inserted = 2;
  }
  if (k + 1 === path.length - 1) {
    var last = path.length - 1;
    a = path[last][along], b = path[last - 1][along];
    keep = Math.min(stub, 0.5 * Math.abs(b - a));
    end = [path[last][0], path[last][1]];
    end[along] = a + (b > a ? keep : -keep);
    path.splice(last, 0, end, [end[0], end[1]]);
  }
  path[k][across] += delta;
  path[k + 1][across] += delta;
  return inserted;
}

// Four boxes around the outside of `extent`, thick enough that nothing routes around them.
function walls(extent) {
  if (extent == null) return [];
  var x0 = extent[0][0], y0 = extent[0][1], x1 = extent[1][0], y1 = extent[1][1], t = 1e5;
  return [
    {x: x0 - t, y: y0 - t, width: x1 - x0 + 2 * t, height: t}, // top
    {x: x0 - t, y: y1, width: x1 - x0 + 2 * t, height: t}, // bottom
    {x: x0 - t, y: y0, width: t, height: y1 - y0}, // left
    {x: x1, y: y0, width: t, height: y1 - y0} // right
  ];
}

function Router() {
  this._borderSpace = 10;
  this._laneSpacing = 0;
  this._separateLanes = true;
  this._routeMemory = true;
  this._stableLanes = true;
  this._laneSpread = 2;
  this._laneMotion = false;
  this._laneFrequency = 8;
  this._nodeSpringStrength = 4;
  this._nodeSpringLength = 0;
  this._laneAcceleration = 300;
  this._laneDamping = 1;
  this._debugSprings = false;
  this._incrementalLanes = true;
  this._optimizePeriod = 0;
  this._shortcutPeriod = 1;
  this._shortcutStart = null; // when remembered routes were last checked for shortcuts; null: never
  this._clock = defaultClock;
  this._optimizeStart = null; // when the last optimization ran (clock seconds); null: never
  this.optimizePending = false;
  this.holdLayout = false;
  this.searches = 0;
  this.obstacleList = []; // the nodes' boxes, then the walls of the bounds
  this.nodeObstacles = [];
  this._bounds = null;
  this.userRoutes = new Map();
  this.routedObstacles = [];
  this.lastFinal = new Map();
  this.lastRoutes = new Map();
  this.passFixed = new Set();
  this.passMovable = new Set();
  this.incrementalPass = false;
  this.lastRuns = [new Map(), new Map()];
  this.laneItems = [[], []];
  this.lanePairs = [[], []];
  this.neighborsBuiltFor = [-1, -1];
  this.springs = [];
  this.routeKey = null;
  this.routeConnections = [];
}

function defaultClock() {
  return (typeof performance === "object" && performance.now ? performance.now() : Date.now()) / 1000;
}

Router.prototype = {
  // Sets the obstacles (the nodes' boxes): {x, y, width, height}, top-left corner. Read again on every
  // call, so pass the boxes where the nodes are now.
  obstacles: function(boxes) {
    if (!arguments.length) return this.nodeObstacles;
    this.nodeObstacles = boxes.map(function(b) { return {x: +b.x, y: +b.y, width: +b.width, height: +b.height}; });
    this.obstacleList = this.nodeObstacles.concat(walls(this._bounds));
    return this;
  },
  // The region routes keep within, [[x0, y0], [x1, y1]], or null (the default) for none. Its edges are
  // walls the router treats as obstacles: searches stop at them, lanes do not slide past them, and the
  // node springs push moving runs off them.
  bounds: function(extent) {
    if (!arguments.length) return this._bounds && [this._bounds[0].slice(), this._bounds[1].slice()];
    this._bounds = extent == null ? null : [[+extent[0][0], +extent[0][1]], [+extent[1][0], +extent[1][1]]];
    this.obstacleList = this.nodeObstacles.concat(walls(this._bounds));
    return this.invalidate();
  },
  // Clearance kept from obstacles and port stub length; lane spacing follows it unless set.
  borderSpacing: function(b) {
    if (!arguments.length) return this._borderSpace;
    if (+b !== this._borderSpace) this.invalidate();
    this._borderSpace = +b;
    return this;
  },
  // Distance between parallel runs of different connections (0, the default: the border spacing).
  laneSpacing: function(s) {
    if (!arguments.length) return this._laneSpacing > 0 ? this._laneSpacing : this._borderSpace;
    if (+s !== this._laneSpacing) this.invalidate();
    this._laneSpacing = +s;
    return this;
  },
  // Whether route() centers and spreads the interior runs (on by default).
  separateLanes: function(b) {
    if (!arguments.length) return this._separateLanes;
    if (!!b !== this._separateLanes) this.invalidate();
    this._separateLanes = !!b;
    return this;
  },
  // Whether a run that was placed before keeps its last position (or the nearest one it may still
  // take) instead of re-centering, so elbows do not flutter as nodes move (on by default).
  stableLanes: function(b) {
    if (!arguments.length) return this._stableLanes;
    if (!!b !== this._stableLanes) this.invalidate();
    this._stableLanes = !!b;
    return this;
  },
  // How far apart lanes of runs that share a channel would like to be, as a multiple of the lane
  // spacing (2 by default): spread evenly at this gap where the channel has room, closer where it has
  // not (never below the lane spacing). 1 or less leaves them where the hard spacing put them.
  laneSpread: function(factor) {
    if (!arguments.length) return this._laneSpread;
    if (+factor !== this._laneSpread) this.invalidate();
    this._laneSpread = +factor;
    return this;
  },
  // Whether the runs move to their places over time (stepLanes()) instead of jumping there: turn it on
  // while the simulation runs. Off, the default, route() puts every run straight at its place.
  laneMotion: function(b) {
    if (!arguments.length) return this._laneMotion;
    this._laneMotion = !!b;
    return this;
  },
  // How fast runs move to their places: the motion's natural frequency, in radians per second (8 by
  // default: settled in about 0.6s).
  laneFrequency: function(omega) {
    if (!arguments.length) return this._laneFrequency;
    this._laneFrequency = +omega;
    return this;
  },
  // How strongly a moving run is pushed off a node it comes near (4 by default; 0 turns it off): a
  // spring between the run and each node it runs alongside, nodeSpringLength() long, that pushes while
  // the run is closer than that, with `strength` times the stiffness pulling runs to their places.
  nodeSpringStrength: function(strength) {
    if (!arguments.length) return this._nodeSpringStrength;
    this._nodeSpringStrength = +strength;
    return this;
  },
  // How near a node a run must come for its spring to push (0, the default: the border spacing).
  nodeSpringLength: function(length) {
    if (!arguments.length) return this._nodeSpringLength > 0 ? this._nodeSpringLength : this._borderSpace;
    this._nodeSpringLength = +length;
    this.neighborsBuiltFor = [-1, -1]; // their reach depends on it: search all until the next layout
    return this;
  },
  // The most a moving run may accelerate, in lane spacings per second squared (300 by default): eases
  // a long move in instead of jolting.
  laneAcceleration: function(a) {
    if (!arguments.length) return this._laneAcceleration;
    this._laneAcceleration = +a;
    return this;
  },
  // The runs' damping ratio (1, the default: critically damped, no overshoot; below 1 they swing past
  // their places and settle, above 1 they creep in).
  laneDamping: function(zeta) {
    if (!arguments.length) return this._laneDamping;
    this._laneDamping = +zeta;
    return this;
  },
  // Keeps the springs of the last layout or motion step for springList(): for each run, to what lies
  // nearest it on each side (of what it runs alongside): a node spring to a node that pushes it, or a
  // lane link to the next run. Off by default.
  debugSprings: function(b) {
    if (!arguments.length) return this._debugSprings;
    this._debugSprings = !!b;
    this.neighborsBuiltFor = [-1, -1]; // their reach depends on it: search all until the next layout
    if (!b) this.springs = [];
    return this;
  },
  // The springs debugSprings() keeps: {kind: "node" | "lane", from, to, stretch} (stretch > 0 pulls,
  // < 0 pushes, 0 at rest).
  springList: function() {
    return this.springs;
  },
  // How often, in seconds of the clock, route() re-optimizes the layout (0, the default: every call).
  // In between it only keeps the constraints: a remembered route stays unless it breaks one, and the
  // lanes hold the places the last optimization gave them. Use 1 while the simulation runs, so routes
  // and lanes do not chase every tick.
  optimizePeriod: function(seconds) {
    if (!arguments.length) return this._optimizePeriod;
    this._optimizePeriod = +seconds;
    return this;
  },
  // Whether the last route() held the layout (see optimizePeriod()) and owes an optimization.
  isOptimizePending: function() {
    return this.optimizePending;
  },
  // The clock optimizePeriod() is measured on: a function returning seconds.
  clock: function(fn) {
    if (!arguments.length) return this._clock;
    this._clock = fn;
    return this;
  },
  // Whether route() keeps each connection's previous route (its turn points, carried over to where the
  // ports now are) for as long as it breaks no constraint, searching again only when it does (on by
  // default).
  routeMemory: function(b) {
    if (!arguments.length) return this._routeMemory;
    if (!!b !== this._routeMemory) this.invalidate();
    this._routeMemory = !!b;
    if (!b) this.lastRoutes.clear();
    return this;
  },
  // How often, in seconds on the clock, route() searches again for remembered routes with more than two
  // turns, and takes the new route when it is shorter by more than two border spacings (1 by default;
  // 0: every route(); Infinity: never). Without it a remembered route keeps a detour that the layout
  // has since made needless (a wide loop round a node that moved away, say). It does not run while the
  // layout is held (optimizePeriod()).
  shortcutPeriod: function(seconds) {
    if (!arguments.length) return this._shortcutPeriod;
    this._shortcutPeriod = +seconds;
    return this;
  },
  // Whether route() lays out only the lanes near what changed, when it can (on by default).
  incrementalLanes: function(b) {
    if (!arguments.length) return this._incrementalLanes;
    this._incrementalLanes = !!b;
    return this;
  },
  // How many A* searches have run (for tests and profiling).
  searchCount: function() {
    return this.searches;
  },
  // Makes the next route() recompute even if the layout looks unchanged.
  invalidate: function() {
    this.routeKey = null;
    this._shortcutStart = null; // and check remembered routes for shortcuts
    return this;
  },
  // Forgets the last positions stableLanes() keeps runs at.
  forgetLanes: function() {
    this.lastRuns[0].clear();
    this.lastRuns[1].clear();
    this.laneItems = [[], []];
    return this.invalidate();
  },
  // A route the user drew for `connection`: route() keeps it, its stubs following the ports as the
  // nodes move, as long as its stubs still fit; other connections' runs keep clear of its runs.
  setUserRoute: function(connection, path) {
    this.userRoutes.set(connection, copyPath(path));
    return this.invalidate();
  },
  // Lets route() route `connection` again.
  clearUserRoute: function(connection) {
    if (this.userRoutes.delete(connection)) this.invalidate();
    return this;
  },
  hasUserRoute: function(connection) {
    return this.userRoutes.has(connection);
  },

  // The orthogonal path from `from` to `to` around the obstacles, leaving `from` toward `direction`.
  evaluate: function(from, to, direction) {
    this.searches++;
    var borderSpace = this._borderSpace, obstacles = this.obstacleList;
    var origFrom = [from[0], from[1]], origTo = [to[0], to[1]];
    from = [from[0], from[1]];
    to = [to[0], to[1]];
    switch (direction) {
      case "south": from[1] += borderSpace; to[1] -= borderSpace; break;
      case "north": from[1] -= borderSpace; to[1] += borderSpace; break;
      case "east": from[0] += borderSpace; to[0] -= borderSpace; break;
      case "west": from[0] -= borderSpace; to[0] += borderSpace; break;
    }
    // The search leaves from and arrives at those points, a clearance out along the ports' stubs. One
    // inside a node's box moves further out along its stub until it is a clearance clear: otherwise
    // the search would arrive inside the node, be turned back by it, and leave a run that overshoots
    // its turn and doubles back.
    for (var i = 0; i < obstacles.length; ++i) {
      var box = obstacles[i], x0 = box.x, x1 = box.x + box.width, y0 = box.y, y1 = box.y + box.height;
      var inside = function(p) { return p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1; };
      if (inside(from)) {
        switch (direction) {
          case "south": from[1] = y1 + borderSpace; break;
          case "north": from[1] = y0 - borderSpace; break;
          case "east": from[0] = x1 + borderSpace; break;
          case "west": from[0] = x0 - borderSpace; break;
        }
      }
      if (inside(to)) {
        switch (direction) {
          case "south": to[1] = y0 - borderSpace; break;
          case "north": to[1] = y1 + borderSpace; break;
          case "east": to[0] = x0 - borderSpace; break;
          case "west": to[0] = x1 + borderSpace; break;
        }
      }
    }
    var queue = new Heap(), root = new SearchRun(obstacles, from, to, direction, null, borderSpace);
    queue.push(root);
    // The goal when one is reached; otherwise the run that got closest, so a crowded layout still gets
    // a path that heads the right way.
    var optNode = root, count = 0, history = new Map();
    while (queue.size() > 0 && count < MAX_PATHS) {
      var head = queue.pop();
      if (head.distToDest === 0) {
        optNode = head;
        break;
      }
      if (head.distToDest < optNode.distToDest) optNode = head;
      count++;
      // Runs already queued, by direction and rounded end points; one is queued again only when
      // reached more cheaply.
      head.createChildren(to);
      for (var c = 0; c < head.children.length; ++c) {
        var child = head.children[c], st = child.start, ed = child.end;
        var code = child.direction + "," + lround(st[0]) + "," + lround(st[1]) + "," + lround(ed[0]) + "," + lround(ed[1]);
        var p = child.priority(), seen = history.get(code);
        if (seen === undefined || p < seen) {
          history.set(code, p);
          queue.push(child);
        }
      }
    }
    var path = optNode.backTrack();
    path[0] = origFrom;
    var vertical = isVertical(direction), lastVertical = isVertical(optNode.direction);
    if (optNode.distToDest === 0 && vertical === lastVertical) path[path.length - 1] = origTo;
    else path.push(origTo);
    orthogonalize(path, vertical);
    tidyPath(path);
    if (path.length > 4) {
      this.simplifyPath(path);
      tidyPath(path);
    }
    if (path.length === 2 && Math.abs(origFrom[0] - origTo[0]) > EPSILON && Math.abs(origFrom[1] - origTo[1]) > EPSILON) {
      // Not reached and not in line: a plain Z half way.
      var x2 = origFrom[0] + (origTo[0] - origFrom[0]) * 0.5, y2 = origFrom[1] + (origTo[1] - origFrom[1]) * 0.5;
      path = vertical
          ? [origFrom, [origFrom[0], y2], [origTo[0], y2], origTo]
          : [origFrom, [x2, origFrom[1]], [x2, origTo[1]], origTo];
    }
    return path;
  },

  // Folds zigzags of four runs (each turning from the last) into one corner where that clears the nodes.
  simplifyPath: function(path) {
    var obstacles = this.obstacleList;
    function vert(k) { return Math.abs(path[k][0] - path[k + 1][0]) < EPSILON && Math.abs(path[k][1] - path[k + 1][1]) >= EPSILON; }
    function horiz(k) { return Math.abs(path[k][1] - path[k + 1][1]) < EPSILON && Math.abs(path[k][0] - path[k + 1][0]) >= EPSILON; }
    for (var i = 0; i < path.length - 4; ++i) {
      // Only a zigzag of four runs turning at every corner folds into one corner: the last run then
      // carries on from it in line. Each run's direction is read from its points, not its index.
      var zigzag = true;
      for (var k = i; k < i + 4 && zigzag; ++k) {
        if (vert(k) === horiz(k)) zigzag = false; // slanted or of no length
        else if (k > i && vert(k) === vert(k - 1)) zigzag = false; // no turn
      }
      if (!zigzag) continue;
      var st = path[i], end = path[i + 3];
      var stNext = vert(i) ? [st[0], end[1]] : [end[0], st[1]];
      var reduce = true;
      for (var o = 0; o < obstacles.length; ++o) {
        if (segmentIntersectsBox(path[i + 1], stNext, obstacles[o]) || segmentIntersectsBox(stNext, end, obstacles[o])) {
          reduce = false;
          break;
        }
      }
      if (reduce) {
        path[i + 1] = stNext;
        path.splice(i + 2, 2);
        i = -1;
      }
    }
  },

  // Whether the plain elbow between ports at `from` and `to` (a stub out of each, one run half way
  // between) is clear of every node: then a route with more turns has outlived what it went round.
  plainElbowClear: function(from, to, direction) {
    var borderSpace = this._borderSpace, vertical = isVertical(direction);
    if (!vertical && direction !== "east" && direction !== "west") return false;
    var along = vertical ? 1 : 0;
    var s = direction === "north" || direction === "west" ? -1 : 1;
    if (s * (to[along] - from[along]) < 2 * borderSpace) return false; // ports too close
    var mid = 0.5 * (from[along] + to[along]);
    var a = [from[0], from[1]], b = [from[0], from[1]], c = [to[0], to[1]], d = [to[0], to[1]];
    a[along] = from[along] + s * 0.5 * borderSpace; // past the port's own node edge
    b[along] = mid;
    c[along] = mid;
    d[along] = to[along] - s * 0.5 * borderSpace;
    for (var i = 0; i < this.obstacleList.length; ++i) {
      var box = grow(this.obstacleList[i], -1);
      if (segmentIntersectsBox(a, b, box) || segmentIntersectsBox(b, c, box) || segmentIntersectsBox(c, d, box)) return false;
    }
    return true;
  },

  // `previous` (an earlier route) carried over to ports at `from` and `to`: only the corners at its two
  // stubs move, so it stays orthogonal. Returns null when it no longer fits: a stub would point the
  // wrong way or be shorter than half the border spacing, or an interior run would cut a node (unless
  // `avoidNodes` is false: then only the stubs are checked).
  reuseRoute: function(previous, from, to, direction, avoidNodes) {
    if (avoidNodes === undefined) avoidNodes = true;
    var n = previous.length;
    if (n < 4) return null; // a straight route or one with a single elbow: nothing to choose
    var borderSpace = this._borderSpace, obstacles = this.obstacleList;
    var k = isVertical(direction) ? 0 : 1; // the coordinate a stub keeps: x for north-south ports
    var out = copyPath(previous);
    out[0] = [from[0], from[1]];
    out[n - 1] = [to[0], to[1]];
    out[1][k] = from[k];
    out[n - 2][k] = to[k];
    var i;
    // Orthogonal throughout (moving a stub's corner along must not skew the run after it).
    for (i = 0; i + 1 < n; ++i) {
      if (Math.abs(out[i][0] - out[i + 1][0]) > EPSILON && Math.abs(out[i][1] - out[i + 1][1]) > EPSILON) return null;
    }
    // The stubs leave and enter along the port's direction, at least half a border spacing long. A port
    // that moved onto its stub's corner pushes the first (or last) run out to a full border spacing, as
    // long as the segment after it keeps its direction.
    var s = direction === "north" || direction === "west" ? -1 : 1;
    var along = 1 - k, minStub = 0.5 * borderSpace;
    var direction3 = function(j) { return out[j + 1][along] - out[j][along]; };
    var prior, at;
    if (s * (out[1][along] - out[0][along]) < minStub) {
      prior = direction3(2);
      at = out[0][along] + s * borderSpace;
      out[1][along] = at;
      out[2][along] = at;
      if (n > 3 && direction3(2) * prior <= 0) return null;
    }
    if (s * (out[n - 1][along] - out[n - 2][along]) < minStub) {
      prior = direction3(n - 4);
      at = out[n - 1][along] - s * borderSpace;
      out[n - 2][along] = at;
      out[n - 3][along] = at;
      if (direction3(n - 4) * prior <= 0) return null;
    }
    if (s * (out[1][along] - out[0][along]) < minStub) return null;
    if (s * (out[n - 1][along] - out[n - 2][along]) < minStub) return null;
    if (!avoidNodes) return out;
    // No run may cut a node. (Keeping clear of them is the lane pass's job.)
    var clearance = -1;
    var blocked = function(a, b, g) {
      for (var j = 0; j < obstacles.length; ++j) {
        if (segmentIntersectsBox(a, b, grow(obstacles[j], g))) return true;
      }
      return false;
    };
    var firstBlocker = function(j) {
      for (var m = 0; m < obstacles.length; ++m) {
        if (segmentIntersectsBox(out[j], out[j + 1], grow(obstacles[m], clearance))) return obstacles[m];
      }
      return null;
    };
    // A node that drifted across an interior run: slide the run sideways past it (keeping the turns;
    // its two neighbors must keep their directions), a border spacing clear, if that clears it.
    for (var pass = 0; pass < 3; ++pass) {
      var moved = false;
      for (i = 1; i + 2 < n; ++i) {
        var box = firstBlocker(i);
        if (box == null) continue;
        var across = Math.abs(out[i][1] - out[i + 1][1]) < EPSILON ? 1 : 0; // the run slides in this
        var lo = boxPos(box, across) - borderSpace;
        var hi = boxPos(box, across) + boxDim(box, across) + borderSpace;
        var now = out[i][across];
        var dirBefore = out[i][across] - out[i - 1][across];
        var dirAfter = out[i + 2][across] - out[i + 1][across];
        var minBefore = i - 1 === 0 ? minStub : 1, minAfter = i + 2 === n - 1 ? minStub : 1;
        var nearLo = Math.abs(now - lo) <= Math.abs(hi - now), sides = nearLo ? [lo, hi] : [hi, lo];
        var slid = false;
        for (var q = 0; q < 2; ++q) {
          var v = sides[q], bef = v - out[i - 1][across], aft = out[i + 2][across] - v;
          if (bef * dirBefore <= 0 || Math.abs(bef) < minBefore) continue;
          if (aft * dirAfter <= 0 || Math.abs(aft) < minAfter) continue;
          var pa = out[i][across], pb = out[i + 1][across];
          out[i][across] = v;
          out[i + 1][across] = v;
          if (firstBlocker(i) == null && (i - 1 === 0 || firstBlocker(i - 1) == null) && (i + 2 === n - 1 || firstBlocker(i + 1) == null)) {
            slid = true;
            break;
          }
          out[i][across] = pa;
          out[i + 1][across] = pb;
        }
        if (!slid) return null;
        moved = true;
      }
      if (!moved) break;
    }
    for (i = 1; i + 2 < n; ++i) {
      if (blocked(out[i], out[i + 1], clearance)) return null;
    }
    var leave = [out[0][0], out[0][1]], enter = [out[n - 1][0], out[n - 1][1]];
    leave[along] += s * minStub;
    enter[along] -= s * minStub;
    if (blocked(leave, out[1], -1) || blocked(out[n - 2], enter, -1)) return null;
    return out;
  },

  // What route() depends on, for `connections` as they are now.
  layoutKey: function(connections) {
    var key = [this._borderSpace, this.laneSpacing(), this._separateLanes ? 1 : 0];
    this.obstacleList.forEach(function(b) { key.push(b.x, b.y, b.width, b.height); });
    connections.forEach(function(c) {
      key.push(c.from[0], c.from[1], c.to[0], c.to[1], DIRECTION_CODES[c.direction] || 0);
    });
    return key;
  },

  // Routes every connection, then separates their runs. Returns false, leaving the paths alone, when
  // nothing it depends on changed since the last call.
  route: function(connections) {
    var self = this, key = this.layoutKey(connections), borderSpace = this._borderSpace;
    var unrouted = connections.some(function(c) { return !c.path || c.path.length === 0; });
    // Re-optimize now, or only keep the constraints until the period is up (optimizePeriod()).
    var now = this._clock();
    var due = this._optimizePeriod <= 0 || this._optimizeStart == null || now - this._optimizeStart >= this._optimizePeriod;
    if (!unrouted && this.routeKey != null && sameArray(key, this.routeKey) && !(this.optimizePending && due) &&
        sameArray(connections, this.routeConnections)) {
      return false;
    }
    var catchingUp = this.optimizePending; // a layout held back is due now: lay out everything
    var shortcuts = due && this._routeMemory && this._shortcutPeriod < INF &&
        (this._shortcutStart == null || now - this._shortcutStart >= this._shortcutPeriod);
    if (shortcuts) this._shortcutStart = now;
    this.holdLayout = !due;
    this.optimizePending = this.holdLayout;
    if (due) this._optimizeStart = now;
    // Route each connection lazily: with route memory, its previous route (moved to its ports) stays as
    // long as it breaks none of the constraints; the A* search runs only for a connection whose route
    // broke one, or that has none yet.
    var routes = new Map(), obstacles = this.obstacleList;
    // What changed since the last route(): a remembered route whose ports have not moved and whose area
    // no changed obstacle comes near needs no checking again.
    var changedObstacles = [], allChanged = this.routedObstacles.length !== obstacles.length, k;
    if (!allChanged) {
      for (k = 0; k < obstacles.length; ++k) {
        if (!sameBox(this.routedObstacles[k], obstacles[k])) changedObstacles.push(this.routedObstacles[k], obstacles[k]);
      }
    }
    var untouched = function(path) {
      if (allChanged || path.length === 0) return false;
      var b = grow(pathBounds(path), 2 * borderSpace); // the stubs' and plain elbows' reach, and clearance
      for (var j = 0; j < changedObstacles.length; ++j) {
        var o = changedObstacles[j];
        if (o.x < b.x + b.width && o.x + o.width > b.x && o.y < b.y + b.height && o.y + o.height > b.y) return false;
      }
      return true;
    };
    // User routes of connections that are gone are dropped.
    var live = new Set(connections);
    this.userRoutes.forEach(function(path, c) { if (!live.has(c)) self.userRoutes.delete(c); });
    // Which connections' routes are as they were (and so, with nothing near them changed, their lanes).
    var asBefore = new Set();
    connections.forEach(function(c) {
      var from = c.from, to = c.to, direction = c.direction, kept;
      // A route the user drew stays, its stubs following the ports, while they fit.
      if (self.userRoutes.has(c)) {
        kept = self.reuseRoute(self.userRoutes.get(c), from, to, direction, false);
        if (kept) {
          self.userRoutes.set(c, kept);
          c.path = copyPath(kept);
          if (self._routeMemory) routes.set(c, copyPath(c.path));
          return;
        }
        self.userRoutes.delete(c);
      }
      var reused = false;
      if (self._routeMemory) {
        var last = self.lastRoutes.get(c);
        if (last && last.length >= 2 && samePoint(last[0], from) && samePoint(last[last.length - 1], to) && untouched(last)) {
          c.path = copyPath(last); // nothing it depends on changed
          reused = true;
          asBefore.add(c);
        } else if (last && (kept = self.reuseRoute(last, from, to, direction)) &&
            (self.holdLayout || !(kept.length > 4 && self.plainElbowClear(from, to, direction)))) {
          c.path = kept;
          reused = true;
        }
      }
      if (reused && shortcuts && c.path.length > 4) {
        // A detour the layout no longer needs gives way to a clearly shorter route.
        var fresh = self.evaluate(from, to, direction);
        if (pathLength(fresh) < pathLength(c.path) - 2 * borderSpace) {
          c.path = fresh;
          asBefore.delete(c);
          // Its runs take their new places: stable lanes would put them back on the detour.
          self.lastRuns[0].delete(c);
          self.lastRuns[1].delete(c);
        }
      } else if (!reused) {
        c.path = self.evaluate(from, to, direction);
      }
      if (self._routeMemory) routes.set(c, copyPath(c.path));
    });
    this.lastRoutes = routes; // connections that are gone are dropped
    this.routedObstacles = obstacles.slice();
    if (this._separateLanes) {
      // Incrementally, when lanes jump to their places and the connections are those of the last pass:
      // connections whose routes changed are laid out again with the unchanged ones near them; the ring
      // beyond those takes part as fixed runs, which the others keep clear of; the rest keep their last
      // paths and lane memory.
      var incremental = this._incrementalLanes && !this._laneMotion && !this._debugSprings && !allChanged &&
          !this.holdLayout && !catchingUp && this.lastFinal.size === connections.length;
      incremental = incremental && connections.every(function(c) { return self.lastFinal.has(c); });
      if (!incremental) {
        this.separate(connections);
      } else {
        var reach = 8 * this.laneSpacing() + 2 * borderSpace; // how far a lane change reaches
        var isNear = function(a, b) {
          return a.x - reach < b.x + b.width && b.x < a.x + a.width + reach &&
              a.y - reach < b.y + b.height && b.y < a.y + a.height + reach;
        };
        var changed = [], ring = [], pass = [];
        this.passFixed = new Set();
        this.passMovable = new Set();
        connections.forEach(function(c) {
          if (c.path.length === 0 || asBefore.has(c)) return;
          changed.push(pathBounds(c.path), pathBounds(self.lastFinal.get(c)));
          self.passMovable.add(c);
        });
        // The unchanged ones near a change move with it, ...
        connections.forEach(function(c) {
          if (self.passMovable.has(c) || c.path.length === 0) return;
          var box = pathBounds(self.lastFinal.get(c));
          if (changed.some(function(b) { return isNear(box, b); })) {
            self.passMovable.add(c);
            ring.push(box);
          }
        });
        ring = ring.concat(changed);
        // ... those near them stay as they were but are kept clear of, and the rest keep theirs.
        connections.forEach(function(c) {
          if (self.passMovable.has(c)) {
            pass.push(c);
            return;
          }
          c.path = copyPath(self.lastFinal.get(c));
          if (c.path.length === 0) return;
          var box = pathBounds(c.path);
          if (ring.some(function(b) { return isNear(box, b); })) {
            self.passFixed.add(c);
            pass.push(c);
          }
        });
        if (this.passMovable.size > 0) {
          this.incrementalPass = true;
          this.separate(pass);
          this.incrementalPass = false;
        }
        this.passFixed = new Set();
        this.passMovable = new Set();
      }
      this.lastFinal = new Map();
      connections.forEach(function(c) { self.lastFinal.set(c, copyPath(c.path)); });
    }
    this.holdLayout = false;
    this.collectDebugSprings();
    this.routeKey = key;
    this.routeConnections = connections.slice();
    return true;
  },

  // Centers and spreads the interior runs of already routed connections (route() calls this).
  separate: function(connections) {
    connections.forEach(function(c) { tidyPath(c.path); });
    // Vertical runs first (they only occur in detours and in east-west flows), then the horizontal
    // ones, which then see the final x extents.
    this.separateAxis(connections, 1);
    this.separateAxis(connections, 0);
  },

  // The run memory of `connection` along `axis` that the run over [a0, a1] at path index `index`, across
  // at `pos`, was last time, or -1: the one at the same index that overlaps it, else the one that
  // overlaps it most (of equal overlaps, the one nearest across).
  previousRun: function(connection, axis, a0, a1, index, pos) {
    var list = this.lastRuns[axis].get(connection);
    if (!list) return -1;
    var best = 0, bestDistance = 0, found = -1, sameIndex = false;
    for (var k = 0; k < list.length; ++k) {
      var m = list[k], overlap = Math.min(a1, m.a1) - Math.max(a0, m.a0);
      if (overlap <= 0) continue;
      var same = m.index === index, dist = Math.abs(m.anchor - pos);
      var better = same !== sameIndex ? same : Math.abs(overlap - best) > 0.5 ? overlap > best : dist < bestDistance;
      if (found < 0 || better) {
        best = overlap;
        bestDistance = dist;
        sameIndex = same;
        found = k;
      }
    }
    return found;
  },

  previousPosition: function(connection, axis, a0, a1, index, pos) {
    var k = this.previousRun(connection, axis, a0, a1, index, pos);
    return k < 0 ? NaN : this.lastRuns[axis].get(connection)[k].anchor;
  },

  // Fills each lane item's nearRuns and nearNodes (a sweep along: only overlapping pairs).
  buildNeighbors: function(axis) {
    var along = axis, across = 1 - axis, items = this.laneItems[axis], obstacles = this.obstacleList;
    // Across, only what may come within reach of where the item can be (its hard limits).
    var reach = Math.max(this.nodeSpringLength(), this._debugSprings ? 4 * this.laneSpacing() : 0);
    var spans = [], i;
    for (i = 0; i < items.length; ++i) {
      items[i].nearRuns = [];
      items[i].nearNodes = [];
      spans.push({a0: items[i].a0, a1: items[i].a1, index: i, node: false});
    }
    for (i = 0; i < obstacles.length; ++i) {
      var b0 = boxPos(obstacles[i], along);
      spans.push({a0: b0, a1: b0 + boxDim(obstacles[i], along), index: i, node: true});
    }
    spans.sort(function(x, y) { return x.a0 - y.a0; });
    var open = [];
    spans.forEach(function(s) {
      // Drop those that end before this one starts by a pixel or more (no overlap of a pixel).
      open = open.filter(function(o) { return o.a1 - s.a0 >= 1; });
      open.forEach(function(o) {
        if (Math.min(o.a1, s.a1) - s.a0 < 1) return;
        if (s.node && o.node) return;
        if (!s.node && !o.node) {
          var x = items[s.index], y = items[o.index];
          if (Math.max(x.hardLo, y.hardLo) - Math.min(x.hardHi, y.hardHi) > reach) return;
          x.nearRuns.push(o.index);
          y.nearRuns.push(s.index);
        } else {
          var run = s.node ? o : s, node = s.node ? s : o, item = items[run.index];
          var lo = boxPos(obstacles[node.index], across), hi = lo + boxDim(obstacles[node.index], across);
          if (Math.max(item.hardLo, lo) - Math.min(item.hardHi, hi) > reach) return;
          item.nearNodes.push(node.index);
        }
      });
      open.push(s);
    });
    this.neighborsBuiltFor[axis] = obstacles.length;
  },

  // What lies nearest laneItems[axis][i], shown at `at`, on the low (side < 0) or high side: another
  // run of the same axis, a node's edge, or nothing.
  nearest: function(axis, i, at, side) {
    var along = axis, across = 1 - axis, items = this.laneItems[axis], item = items[i], obstacles = this.obstacleList;
    var best = {kind: "none", edge: 0, o0: 0, o1: 0, run: -1, obstacle: -1}, bestGap = INF;
    function consider(kind, edge, b0, b1, run, obstacle) {
      var o0 = Math.max(item.a0, b0), o1 = Math.min(item.a1, b1);
      if (o1 - o0 < 1) return; // not alongside (touching an end, where the stubs meet, is not)
      var gap = side < 0 ? at - edge : edge - at;
      if (gap < 0 || (kind === "run" && gap <= 0) || gap >= bestGap) return;
      bestGap = gap;
      best = {kind: kind, edge: edge, o0: o0, o1: o1, run: run, obstacle: obstacle === undefined ? -1 : obstacle};
    }
    function node(box, k) {
      var lo = boxPos(box, across), hi = lo + boxDim(box, across);
      if (at > lo && at < hi) return; // across it: the hard limits deal with that
      var b0 = boxPos(box, along);
      consider("node", side < 0 ? hi : lo, b0, b0 + boxDim(box, along), -1, k);
    }
    var j;
    if (this.neighborsBuiltFor[axis] === obstacles.length && item.nearRuns) {
      for (j = 0; j < item.nearNodes.length; ++j) node(obstacles[item.nearNodes[j]], item.nearNodes[j]);
      for (j = 0; j < item.nearRuns.length; ++j) {
        var r = items[item.nearRuns[j]];
        consider("run", r.shown, r.a0, r.a1, item.nearRuns[j]);
      }
      return best;
    }
    obstacles.forEach(node);
    for (j = 0; j < items.length; ++j) {
      if (j !== i) consider("run", items[j].shown, items[j].a0, items[j].a1, j);
    }
    return best;
  },

  // The push of the node springs on laneItems[axis][i] shown at `at`: from the node nearest it on each
  // side, unless a run lies nearer (it shields the node), as an acceleration per unit stiffness
  // (multiply by ω²); adds the springs to `out` if given, and their stiffness to `stiffness.value`.
  nodePush: function(axis, i, at, out, stiffness) {
    var item = this.laneItems[axis][i];
    if (this._nodeSpringStrength <= 0 || item.fixed) return 0;
    var along = axis, across = 1 - axis, rest = this.nodeSpringLength(), push = 0;
    for (var side = -1; side <= 1; side += 2) {
      var n = this.nearest(axis, i, at, side);
      if (n.kind !== "node") continue; // nothing there, or a run shields the node
      var gap = Math.abs(at - n.edge);
      if (gap >= rest) continue;
      push += -side * this._nodeSpringStrength * (rest - gap); // away from it
      if (stiffness) stiffness.value += this._nodeSpringStrength;
      if (out) {
        var mid = 0.5 * (n.o0 + n.o1), from = [0, 0], to = [0, 0];
        from[along] = mid; from[across] = at;
        to[along] = mid; to[across] = n.edge;
        out.push({kind: "node", from: from, to: to, stretch: gap - rest, obstacle: n.obstacle, o0: n.o0, o1: n.o1});
      }
    }
    return push;
  },

  // Rebuilds the debug springs from the lanes as shown now (debugSprings()). Each is drawn across between
  // two things it actually joins: from a wire's run to the run of another wire, or to the edge of the
  // node it pushes off (spring.obstacle: its index in obstacles()), where the two lie alongside each
  // other. One with nowhere like that (runs of a shared trunk that are not alongside the other) is left
  // out.
  collectDebugSprings: function() {
    this.springs = [];
    if (!this._debugSprings) return;
    var spacing = this.laneSpacing(), springs = this.springs;
    for (var axis = 0; axis < 2; ++axis) {
      var along = axis, across = 1 - axis, items = this.laneItems[axis], linked = new Set();
      // Where the lane's runs are drawn: [lo, hi] along, and their place across.
      var segments = function(lane) {
        var list = [];
        lane.runs.forEach(function(r) {
          var p = r[0].path, index = r[1];
          if (index < 0 || index + 1 >= p.length) return;
          var a = p[index], b = p[index + 1];
          if (Math.abs(a[across] - b[across]) > EPSILON) return;
          list.push({lo: Math.min(a[along], b[along]), hi: Math.max(a[along], b[along]), at: a[across]});
        });
        return list;
      };
      // The longest stretch where a segment of `list` lies alongside [lo, hi] (or a segment of `other`).
      var alongside = function(list, lo, hi, other) {
        var best = null, bestLength = 0;
        list.forEach(function(sa) {
          (other || [{lo: lo, hi: hi, at: NaN}]).forEach(function(sb) {
            var o0 = Math.max(sa.lo, sb.lo), o1 = Math.min(sa.hi, sb.hi);
            if (o1 - o0 > bestLength) {
              bestLength = o1 - o0;
              best = {mid: 0.5 * (o0 + o1), from: sa.at, to: sb.at};
            }
          });
        });
        return best;
      };
      var spring = function(kind, mid, a, b, extra) {
        var from = [0, 0], to = [0, 0];
        from[along] = mid; from[across] = a;
        to[along] = mid; to[across] = b;
        var out = {kind: kind, from: from, to: to};
        for (var key in extra) out[key] = extra[key];
        springs.push(out);
      };
      for (var i = 0; i < items.length; ++i) {
        var item = items[i];
        if (item.fixed || item.runs.length === 0) continue;
        var mine = segments(item), pushes = [];
        this.nodePush(axis, i, item.shown, pushes);
        pushes.forEach(function(s) {
          var box = this.obstacleList[s.obstacle], b0 = boxPos(box, along), hit = alongside(mine, b0, b0 + boxDim(box, along));
          if (hit) spring("node", hit.mid, hit.from, s.to[across], {stretch: s.stretch, obstacle: s.obstacle});
        }, this);
        // A lane link to the run nearest it on each side, if that is near enough to matter.
        for (var side = -1; side <= 1; side += 2) {
          var n = this.nearest(axis, i, item.shown, side);
          if (n.kind !== "run" || Math.abs(n.edge - item.shown) > 4 * spacing) continue;
          var pairKey = Math.min(i, n.run) + "," + Math.max(i, n.run);
          if (linked.has(pairKey)) continue;
          linked.add(pairKey);
          var hit = alongside(mine, 0, 0, segments(items[n.run]));
          if (hit) spring("lane", hit.mid, hit.from, hit.to, {stretch: Math.abs(hit.to - hit.from) - spacing});
        }
      }
    }
  },

  // Advances the runs' motion by `seconds`, in steps of at most 20ms: each run is a critically damped
  // mass (laneDamping) pulled to the place the last route() gave it, its acceleration capped, and the hard lane
  // spacing kept at every step. Moves only the runs of `live` connections. Returns whether any run is
  // still moving.
  stepLanes: function(seconds, live) {
    if (!(seconds > 0)) return false;
    var alive = new Set(live), spacing = this.laneSpacing(), w = this._laneFrequency;
    var maxAcceleration = this._laneAcceleration * spacing, zeta = this._laneDamping;
    var moving = false, axes = [1, 0];
    for (var ai = 0; ai < 2; ++ai) {
      var axis = axes[ai], across = 1 - axis, items = this.laneItems[axis], i, item, push;
      if (items.length === 0) continue;
      var steps = Math.max(1, Math.ceil(seconds / LANE_STEP_SECONDS - 1e-3)), dt = seconds / steps;
      var integrated = new Array(items.length);
      for (var s = 0; s < steps; ++s) {
        for (i = 0; i < items.length; ++i) {
          item = items[i];
          integrated[i] = item.shown;
          if (item.fixed) continue;
          // Critically damped: no overshoot, as quick as the frequency allows. The node springs push it
          // off nodes it comes near, in the same motion (damped for their stiffness too).
          var stiffness = {value: 1};
          push = this.nodePush(axis, i, item.shown, null, stiffness);
          var a = clamp(w * w * (item.target - item.shown + push) - 2 * zeta * w * Math.sqrt(stiffness.value) * item.velocity,
              -maxAcceleration, maxAcceleration);
          item.velocity += a * dt;
          item.shown += item.velocity * dt;
          if (item.shown < item.hardLo || item.shown > item.hardHi) {
            item.shown = clamp(item.shown, item.hardLo, item.hardHi);
            item.velocity = 0;
          }
          integrated[i] = item.shown;
        }
        projectShown(items, this.lanePairs[axis], spacing);
        for (i = 0; i < items.length; ++i) {
          item = items[i];
          if (item.fixed) continue;
          // A push from the spacing becomes part of the run's motion.
          item.velocity += (item.shown - integrated[i]) / dt;
          // Settled: land exactly on the target, or, held off it by a node spring, stop where the two
          // balance.
          push = this.nodePush(axis, i, item.shown, null);
          if (Math.abs(item.velocity) < 0.5) {
            if (push === 0 && Math.abs(item.target - item.shown) < 0.05) {
              item.shown = item.target;
              item.velocity = 0;
            } else if (push !== 0 && Math.abs(item.target - item.shown + push) < 0.05) {
              item.velocity = 0;
            }
          }
        }
      }
      for (i = 0; i < items.length; ++i) {
        item = items[i];
        if (item.fixed) continue;
        moving = moving || item.velocity !== 0 ||
            (item.shown !== item.target && Math.abs(item.target - item.shown + this.nodePush(axis, i, item.shown, null)) >= 0.05);
        for (var r = 0; r < item.runs.length; ++r) {
          var connection = item.runs[r][0], index = item.runs[r][1];
          if (!alive.has(connection)) continue;
          connection.path[index][across] = item.shown;
          connection.path[index + 1][across] = item.shown;
        }
        for (var m = 0; m < item.memory.length; ++m) {
          var list = this.lastRuns[axis].get(item.memory[m][0]), k = item.memory[m][1];
          if (!list || k >= list.length) continue;
          list[k].shown = item.shown;
          list[k].velocity = item.velocity;
        }
      }
    }
    this.collectDebugSprings();
    return moving;
  },

  // Spreads the interior runs along x (axis 0, sliding in y) or along y (axis 1, sliding in x).
  separateAxis: function(connections, axis) {
    var self = this, along = axis, across = 1 - axis, spacing = this.laneSpacing(), borderSpace = this._borderSpace;
    var obstacles = this.obstacleList, lastRuns = this.lastRuns[axis];
    var margin = 0.6 * borderSpace; // clearance from obstacles while sliding
    var portStub = borderSpace; // shortest stub out of / into a port
    var innerStub = 0.5 * borderSpace; // shortest run between two elbows
    // When the lane spacing needs the room: stubs half as long, runs between elbows 1px, and 1px from a
    // node instead of the clearance.
    var hardPortStub = 0.5 * borderSpace, hardInnerStub = 1, hardMargin = 1;
    var reach = 8 * spacing; // how far a run with an open side may slide
    var runs = [], i, k;

    connections.forEach(function(c) {
      var p = c.path, n = p.length, i, r;
      for (i = 1; i + 2 < n; ++i) {
        var a = p[i], b = p[i + 1];
        if (Math.abs(a[across] - b[across]) > EPSILON) continue;
        // Sliding moves both end points across, so both neighbors must run across too.
        if (Math.abs(p[i - 1][along] - a[along]) > EPSILON || Math.abs(p[i + 2][along] - b[along]) > EPSILON) continue;
        r = {connection: c, index: i, pos: a[across], a0: Math.min(a[along], b[along]), a1: Math.max(a[along], b[along]),
          fixed: false, previous: NaN, previousShown: NaN};
        if (r.a1 - r.a0 < EPSILON) continue;
        // Two sets of limits: soft ones (lo, hi: the clearances it would like) that desired places and
        // the even spread keep to, and hard ones (never into a node, never bending a neighbor
        // backwards) that only the lane spacing may push a run out to.
        var lo = -INF, hi = INF, hardLo = -INF, hardHi = INF;
        var limitBy = function(farEnd, minLength, hardMinLength) {
          if (farEnd < r.pos) {
            lo = Math.max(lo, farEnd + minLength);
            hardLo = Math.max(hardLo, farEnd + hardMinLength);
          } else {
            hi = Math.min(hi, farEnd - minLength);
            hardHi = Math.min(hardHi, farEnd - hardMinLength);
          }
        };
        var farA = p[i - 1][across], farB = p[i + 2][across];
        limitBy(farA, i - 1 === 0 ? portStub : innerStub, i - 1 === 0 ? hardPortStub : hardInnerStub);
        limitBy(farB, i + 2 === n - 1 ? portStub : innerStub, i + 2 === n - 1 ? hardPortStub : hardInnerStub);
        r.stubs = [[a[along], farA > r.pos ? 1 : -1], [b[along], farB > r.pos ? 1 : -1]];
        var zShape = (farA < r.pos) !== (farB < r.pos);
        r.uShape = !zShape;
        // The obstacles beside the run. The clearance applies across only.
        for (var o = 0; o < obstacles.length; ++o) {
          var box = obstacles[o], o0 = boxPos(box, along), o1 = o0 + boxDim(box, along);
          if (o1 < r.a0 || o0 > r.a1) continue;
          var t0 = boxPos(box, across), u0 = t0 + boxDim(box, across), t = t0 - margin, u = u0 + margin;
          if (u0 <= r.pos) {
            lo = Math.max(lo, Math.min(u, r.pos));
            hardLo = Math.max(hardLo, u0 + hardMargin);
          } else if (t0 >= r.pos) {
            hi = Math.min(hi, Math.max(t, r.pos));
            hardHi = Math.min(hardHi, t0 - hardMargin);
          } else if (0.5 * (t0 + u0) < r.pos) { // already overlapping: just do not go further in
            lo = hardLo = Math.max(lo, r.pos);
          } else {
            hi = hardHi = Math.min(hi, r.pos);
          }
        }
        if (lo === -INF) lo = r.pos - reach;
        if (hi === INF) hi = r.pos + reach;
        if (hardLo === -INF) hardLo = r.pos - 3 * reach;
        if (hardHi === INF) hardHi = r.pos + 3 * reach;
        lo = Math.min(lo, r.pos);
        hi = Math.max(hi, r.pos);
        r.hardLo = Math.min(hardLo, lo);
        r.hardHi = Math.max(hardHi, hi);
        r.lo = lo;
        r.hi = hi;
        // A Z-shaped elbow sits best in the middle of its channel; a U-shaped one where the router put
        // it. But a run that was already placed stays where it was, or as close as it now may.
        r.desired = zShape ? 0.5 * (lo + hi) : r.pos;
        if (self._stableLanes) {
          r.previous = self.previousPosition(c, axis, r.a0, r.a1, r.index, r.pos);
          var pk = self.previousRun(c, axis, r.a0, r.a1, r.index, r.pos);
          if (pk >= 0) r.previousShown = lastRuns.get(c)[pk].shown;
          // Holding the layout (optimizePeriod()), it stays at the place it was given.
          if (pk >= 0 && self.holdLayout) r.desired = clamp(lastRuns.get(c)[pk].target, lo, hi);
          else if (!isNaN(r.previous)) {
            var remembered = r.previous;
            // A U-shaped run is not kept further out than the router put it (its legs would grow: a
            // wide loop round a node that has since moved away), only as far in.
            if (!zShape) remembered = r.stubs[0][1] > 0 ? Math.max(remembered, r.pos) : Math.min(remembered, r.pos);
            r.desired = clamp(remembered, lo, hi);
          }
        }
        if (self.userRoutes.has(c) || self.passFixed.has(c)) { // it stays: others keep clear of it
          r.fixed = true;
          r.lo = r.hi = r.hardLo = r.hardHi = r.desired = r.pos;
        }
        runs.push(r);
      }
      // The port stubs along this axis take part as fixed runs, so interior runs do not end up on top
      // of or in line with them.
      var ends = [0, n - 2];
      for (var e = 0; e < 2; ++e) {
        i = ends[e];
        if (n < 3 || (i === n - 2 && i === 0)) break;
        var sa = p[i], sb = p[i + 1];
        if (Math.abs(sa[across] - sb[across]) > EPSILON) continue;
        r = {connection: c, index: i, fixed: true, previous: NaN, previousShown: NaN};
        r.pos = r.lo = r.hi = r.hardLo = r.hardHi = r.desired = sa[across];
        r.a0 = Math.min(sa[along], sb[along]);
        r.a1 = Math.max(sa[along], sb[along]);
        if (r.a1 - r.a0 < EPSILON) continue;
        var corner = i === 0 ? sb : sa, farEnd = (i === 0 ? p[2] : p[n - 3])[across];
        r.stubs = [[corner[along], farEnd > r.pos ? 1 : -1], [0, 0]];
        runs.push(r);
      }
    });

    if (runs.length === 0) { // nothing to move: nothing to remember either (but what a pass left out)
      this.laneItems[axis] = [];
      this.lanePairs[axis] = [];
      if (this.incrementalPass) {
        lastRuns.forEach(function(v, c) { if (self.passMovable.has(c)) lastRuns.delete(c); });
      } else {
        lastRuns.clear();
      }
      this.buildNeighbors(axis);
      return;
    }

    // Runs next to a shared source (or destination) port, on the same line, form one item: they share a
    // trunk.
    var nr = runs.length, parent = iota(nr);
    var keyOf = function(p) { return lround(p[0] * 2) + "," + lround(p[1] * 2); };
    var bySource = new Map(), byDestination = new Map();
    var join = function(map, key, i) {
      var atPort = map.get(key);
      if (!atPort) map.set(key, atPort = []);
      atPort.forEach(function(other) { if (Math.abs(runs[other].pos - runs[i].pos) < 0.5) unite(parent, i, other); });
      atPort.push(i);
    };
    for (i = 0; i < nr; ++i) {
      var rp = runs[i].connection.path;
      if (runs[i].fixed) continue;
      if (runs[i].index === 1) join(bySource, keyOf(rp[0]), i);
      if (runs[i].index + 3 === rp.length) join(byDestination, keyOf(rp[rp.length - 1]), i);
    }
    var items = [], itemOf = new Array(nr).fill(-1);
    for (i = 0; i < nr; ++i) {
      var root = find(parent, i);
      if (itemOf[root] < 0) {
        itemOf[root] = items.length;
        items.push({runs: [], lo: -INF, hi: INF, hardLo: -INF, hardHi: INF, desired: 0, pos: 0, y: 0,
          a0: INF, a1: -INF, stubs: [], fixed: false, uShape: true, ends: [], previous: 0, previousShown: 0, hasPrevious: true, anchor: 0});
      }
      var item = items[itemOf[root]], r = runs[i];
      item.runs.push(i);
      item.lo = Math.max(item.lo, r.lo);
      item.hi = Math.min(item.hi, r.hi);
      item.hardLo = Math.max(item.hardLo, r.hardLo);
      item.hardHi = Math.min(item.hardHi, r.hardHi);
      item.desired += r.desired;
      item.pos += r.pos;
      item.a0 = Math.min(item.a0, r.a0);
      item.a1 = Math.max(item.a1, r.a1);
      item.stubs.push(r.stubs[0], r.stubs[1]);
      item.fixed = item.fixed || r.fixed;
      item.uShape = item.uShape && !!r.uShape;
      item.previous += r.fixed ? r.pos : r.previous;
      item.previousShown += r.fixed ? r.pos : r.previousShown;
      item.hasPrevious = item.hasPrevious && (r.fixed || !isNaN(r.previous));
      var cp = r.connection.path;
      item.ends.push(keyOf(cp[0]), keyOf(cp[cp.length - 1]));
    }
    items.forEach(function(item) {
      var m = item.runs.length;
      item.desired /= m;
      item.pos /= m;
      item.previous /= m;
      item.previousShown /= m;
      if (item.fixed || item.lo > item.hi) item.lo = item.hi = item.pos; // fixed, or the members disagree
      if (item.fixed || item.hardLo > item.hardHi) item.hardLo = item.hardHi = item.pos;
      item.hardLo = Math.min(item.hardLo, item.lo);
      item.hardHi = Math.max(item.hardHi, item.hi);
      item.desired = clamp(item.desired, item.lo, item.hi);
      item.y = item.desired;
    });
    var ni = items.length;
    // Runs that end within about a lane of each other along still read as one line: keep them apart
    // too. Two fixed stubs cannot move, and connections sharing a port may share a trunk.
    var mayConflict = function(a, b) {
      if (a.fixed && b.fixed) return false;
      if (Math.min(a.a1, b.a1) - Math.max(a.a0, b.a0) < -1.5 * spacing) return false;
      for (var e = 0; e < a.ends.length; ++e) if (b.ends.indexOf(a.ends[e]) >= 0) return false;
      return true;
    };
    // The pairs that may conflict and can come within reach across, in (i, j) order, i < j: found with
    // a sweep along.
    var spreadGap = Math.max(this._laneSpread, 1) * spacing, candidates = [];
    (function() {
      var order = iota(ni).sort(function(a, b) { return items[a].a0 - items[b].a0; });
      var alongSlack = 1.5 * spacing, acrossReach = 4 * spreadGap + spacing, open = [];
      order.forEach(function(i) {
        open = open.filter(function(o) { return items[o].a1 - items[i].a0 >= -alongSlack; });
        open.forEach(function(o) {
          var a = items[i], b = items[o];
          if (Math.max(a.hardLo, b.hardLo) - Math.min(a.hardHi, b.hardHi) > acrossReach) return;
          if (!mayConflict(a, b)) return;
          candidates.push([Math.min(i, o), Math.max(i, o)]);
        });
        open.push(i);
      });
      candidates.sort(function(x, y) { return x[0] - y[0] || x[1] - y[1]; });
    })();
    // Stubs that cross `other` when `item` lies on its smaller-across side.
    var crossings = function(item, other) {
      var count = 0;
      item.stubs.forEach(function(s) { if (s[1] > 0 && s[0] > other.a0 + EPSILON && s[0] < other.a1 - EPSILON) count++; });
      other.stubs.forEach(function(s) { if (s[1] < 0 && s[0] > item.a0 + EPSILON && s[0] < item.a1 - EPSILON) count++; });
      return count;
    };
    // Pushes the pairs of `constraints` (first, second) at least `spacing` apart, each side as far as its
    // hard bounds allow, until they settle: the lane spacing comes before the clearances.
    var constraints = [];
    var project = function() {
      for (var sweep = 0; sweep < 200; ++sweep) {
        var worst = 0;
        for (var c = 0; c < constraints.length; ++c) {
          var a = items[constraints[c][0]], b = items[constraints[c][1]];
          var violation = a.y + spacing - b.y;
          if (violation <= 1e-3) continue;
          worst = Math.max(worst, violation);
          var roomA = Math.max(a.y - a.hardLo, 0), roomB = Math.max(b.hardHi - b.y, 0);
          var da = Math.min(0.5 * violation, roomA), db = Math.min(violation - da, roomB);
          da = Math.min(violation - db, roomA);
          a.y -= da;
          b.y += db;
        }
        if (worst <= 1e-3) break;
      }
    };
    var violation = function() {
      var worst = 0;
      constraints.forEach(function(c) { worst = Math.max(worst, items[c[0]].y + spacing - items[c[1]].y); });
      return worst;
    };
    // Pairs that must be a lane apart, found as the lanes spread (the set only grows, so this ends).
    var conflicts = new Map(); // "i,j" -> [i, j]
    // Orders every group of conflicting items by lanes: interval coloring (first fit by start along)
    // puts runs that do not conflict on a shared lane; lanes go in the order their runs already sit.
    // The fallback for when the crossing-based order needs more lanes than there is room for.
    var byLanes = false;
    var sortedConflicts = function() {
      return Array.from(conflicts.values()).sort(function(x, y) { return x[0] - y[0] || x[1] - y[1]; });
    };
    var orientByLanes = function() {
      var group = iota(ni), pairs = sortedConflicts(), laneKey = new Array(ni).fill(0), members = new Map();
      pairs.forEach(function(p) { unite(group, p[0], p[1]); });
      pairs.forEach(function(p) { if (!members.has(find(group, p[0]))) members.set(find(group, p[0]), []); });
      for (var i = 0; i < ni; ++i) {
        var list = members.get(find(group, i));
        if (list) list.push(i);
      }
      members.forEach(function(list) {
        list.sort(function(a, b) {
          return items[a].a0 - items[b].a0 || items[a].desired - items[b].desired || a - b;
        });
        var lanes = [];
        list.forEach(function(i) {
          var lane = -1;
          for (var l = 0; l < lanes.length && lane < 0; ++l) {
            var clash = lanes[l].some(function(j) { return mayConflict(items[i], items[j]) || items[i].fixed !== items[j].fixed; });
            if (!clash) lane = l;
          }
          if (lane < 0) {
            lane = lanes.length;
            lanes.push([]);
          }
          lanes[lane].push(i);
        });
        // A lane's place across: where its runs would like to be on average.
        lanes.forEach(function(lane) {
          var sum = 0;
          lane.forEach(function(i) { sum += items[i].desired; });
          lane.forEach(function(i) { laneKey[i] = sum / lane.length; });
        });
      });
      constraints = pairs.map(function(p) {
        var i = p[0], j = p[1], iFirst = laneKey[i] < laneKey[j] || (laneKey[i] === laneKey[j] && i < j);
        return iFirst ? [i, j] : [j, i];
      });
    };
    for (var outer = 0; outer < 8; ++outer) {
      var added = false;
      candidates.forEach(function(c) {
        var key = c[0] + "," + c[1];
        if (Math.abs(items[c[0]].y - items[c[1]].y) < spacing - 1e-2 && !conflicts.has(key)) {
          conflicts.set(key, c);
          added = true;
        }
      });
      if (!added) break;
      // Order each group of conflicting items: one goes before (smaller across than) another when that
      // crosses fewer stubs; a Copeland count over those pairwise votes keeps it consistent. Two runs
      // placed before keep their order (swapping lanes is a visible jump).
      var score = new Array(ni).fill(0), pairs = sortedConflicts();
      pairs.forEach(function(p) {
        var a = items[p[0]], b = items[p[1]];
        var pa = self._laneMotion ? a.previousShown : a.previous, pb = self._laneMotion ? b.previousShown : b.previous;
        var vote = a.hasPrevious && b.hasPrevious && pa !== pb ? (pa < pb ? 1 : -1) : crossings(b, a) - crossings(a, b);
        score[p[0]] += sign(vote);
        score[p[1]] -= sign(vote);
      });
      var order = iota(ni).sort(function(a, b) {
        return score[b] - score[a] || items[a].desired - items[b].desired || items[a].pos - items[b].pos || a - b;
      });
      var rank = new Array(ni);
      for (k = 0; k < ni; ++k) rank[order[k]] = k;
      constraints = pairs.map(function(p) { return rank[p[0]] < rank[p[1]] ? [p[0], p[1]] : [p[1], p[0]]; });
      constraints.sort(function(a, b) { return rank[a[0]] - rank[b[0]] || rank[a[1]] - rank[b[1]]; });
      // Relax: start every item at its desired place and push violated pairs apart.
      if (byLanes) orientByLanes();
      items.forEach(function(item) { item.y = item.desired; });
      project();
      if (!byLanes && violation() > 1e-2) { // no room in that order: fall back to lanes
        byLanes = true;
        orientByLanes();
        items.forEach(function(item) { item.y = item.desired; });
        project();
      }
    }

    // Even spacing: each group of runs that share a channel is laid out on lanes spaced evenly:
    // laneSpread lanes apart where the channel has room, closer where it has not (never below the lane
    // spacing), centered where the group would like to be. The anchors (the hard pass's positions) are
    // what the next layout starts from (stableLanes()).
    items.forEach(function(item) { item.anchor = item.y; });
    var rest = this._laneSpread * spacing;
    if (rest > spacing && !this.holdLayout) {
      var orderPair = function(c) {
        var i = c[0], j = c[1], iFirst = items[i].y < items[j].y || (items[i].y === items[j].y && i < j);
        return iFirst ? [i, j] : [j, i];
      };
      constraints = candidates.filter(function(c) { return Math.abs(items[c[0]].y - items[c[1]].y) < 4 * rest; }).map(orderPair);
      // Groups: movable runs that may conflict and whose channels overlap, linked transitively. U-shaped
      // runs stay out: spread, they would leave the node they wrap round, lengthening both their legs.
      var spreads = function(item) { return !item.fixed && !item.uShape; };
      var group = iota(ni);
      candidates.forEach(function(c) {
        var a = items[c[0]], b = items[c[1]];
        if (!spreads(a) || !spreads(b)) return;
        if (Math.min(a.hi, b.hi) - Math.max(a.lo, b.lo) > 0) unite(group, c[0], c[1]);
      });
      var groups = new Array(ni);
      for (i = 0; i < ni; ++i) groups[i] = [];
      for (i = 0; i < ni; ++i) if (spreads(items[i])) groups[find(group, i)].push(i);
      groups.forEach(function(list) {
        if (list.length < 2) return; // a lone run keeps its place (centered, or where it was)
        list.sort(function(a, b) { return items[a].y - items[b].y || a - b; });
        // Lanes: one past the highest lane of any earlier run it may conflict with.
        var lane = new Array(list.length).fill(0), lanes = 1, k, m;
        for (k = 0; k < list.length; ++k) {
          for (m = 0; m < k; ++m) if (mayConflict(items[list[m]], items[list[k]])) lane[k] = Math.max(lane[k], lane[m] + 1);
          lanes = Math.max(lanes, lane[k] + 1);
        }
        if (lanes < 2) return;
        // The channel: what the runs share, or what any of them has when that is too small.
        var lo = -INF, hi = INF, center = 0;
        list.forEach(function(i) {
          lo = Math.max(lo, items[i].lo);
          hi = Math.min(hi, items[i].hi);
          center += items[i].desired;
        });
        center /= list.length;
        if (hi - lo < (lanes - 1) * spacing) {
          lo = INF;
          hi = -INF;
          list.forEach(function(i) {
            lo = Math.min(lo, items[i].lo);
            hi = Math.max(hi, items[i].hi);
          });
        }
        // As if neighboring lanes were joined by like springs, the outer ones held at the walls: even
        // gaps of the channel, but no wider than the rest length and no narrower than the lane spacing.
        var gap = clamp((hi - lo) / (lanes - 1), spacing, rest), span = gap * (lanes - 1);
        var first = center - 0.5 * span;
        first = Math.min(first, hi - span); // keep the group inside its channel where it fits
        first = Math.max(first, lo);
        for (k = 0; k < list.length; ++k) {
          var item = items[list[k]];
          item.y = clamp(first + gap * lane[k], item.lo, item.hi);
        }
      });
      // Spreading may have brought runs near that were not before: keep those a lane apart too (in the
      // order they now lie; pairs already constrained keep theirs).
      var known = new Set(constraints.map(function(c) { return Math.min(c[0], c[1]) + "," + Math.max(c[0], c[1]); }));
      candidates.forEach(function(c) {
        if (known.has(c[0] + "," + c[1]) || Math.abs(items[c[0]].y - items[c[1]].y) >= 4 * rest) return;
        constraints.push(orderPair(c));
      });
      project(); // a run's own limits may have squeezed a pair below the hard spacing
    }

    // Motion: item.y is now each item's target. Where the runs are shown comes from the last layout (and
    // the steps since, stepLanes()) when they move over time; otherwise they go straight there.
    var lanes = items.map(function(item) {
      var lane = {runs: [], memory: [], target: item.y, shown: item.y, velocity: 0, hardLo: item.hardLo, hardHi: item.hardHi,
        a0: item.a0, a1: item.a1, nearRuns: null, nearNodes: null, fixed: item.fixed};
      if (item.fixed || !self._laneMotion) return lane;
      var shown = 0, velocity = 0, all = true;
      for (var q = 0; q < item.runs.length; ++q) {
        var r = runs[item.runs[q]], pk = self.previousRun(r.connection, axis, r.a0, r.a1, r.index, r.pos);
        if (pk < 0) {
          all = false;
          break;
        }
        var m = lastRuns.get(r.connection)[pk];
        shown += m.shown;
        velocity += m.velocity;
      }
      if (all) {
        lane.shown = clamp(shown / item.runs.length, item.hardLo, item.hardHi);
        lane.velocity = velocity / item.runs.length;
      }
      return lane;
    });
    var pairs = candidates.filter(function(c) { // what the shown places must keep a lane apart
      var reachAcross = 4 * spacing + Math.abs(lanes[c[0]].target - lanes[c[1]].target);
      return Math.abs(lanes[c[0]].shown - lanes[c[1]].shown) < reachAcross;
    });
    if (this._laneMotion) projectShown(lanes, pairs, spacing); // this layout's limits may have moved under them
    for (i = 0; i < ni; ++i) items[i].y = lanes[i].shown;

    // Apply, then undo any connection the move bent backwards or pushed into a node.
    var prior = new Map();
    items.forEach(function(item) {
      item.runs.forEach(function(ri) {
        var r = runs[ri];
        if (Math.abs(item.y - r.pos) < EPSILON) return;
        if (!prior.has(r.connection)) prior.set(r.connection, copyPath(r.connection.path));
        r.connection.path[r.index][across] = item.y;
        r.connection.path[r.index + 1][across] = item.y;
      });
    });
    var hits = function(p) {
      var count = 0;
      for (var i = 1; i + 2 < p.length; ++i) {
        for (var o = 0; o < obstacles.length; ++o) {
          if (segmentIntersectsBox(p[i], p[i + 1], grow(obstacles[o], -1))) count++;
        }
      }
      return count;
    };
    var reverted = new Set();
    prior.forEach(function(old, connection) {
      var signsBefore = segmentSigns(old), signsAfter = segmentSigns(connection.path), flipped = false;
      for (var k = 0; k < signsBefore.length; ++k) if (signsBefore[k] * signsAfter[k] < 0) flipped = true;
      if (flipped || hits(connection.path) > hits(old)) {
        connection.path = old;
        reverted.add(connection);
      }
    });

    // Remember each movable run's anchor for the next layout (stableLanes()); connections that are gone
    // are dropped with the old map. The same items, with their memories, are what stepLanes() moves
    // until the next layout; a connection that was put back stays where the router put it.
    var remembered = new Map(), stepped = [], steppedIndex = new Array(ni).fill(-1);
    items.forEach(function(item, i) {
      var lane = lanes[i], frozen = item.fixed;
      item.runs.forEach(function(ri) { frozen = frozen || reverted.has(runs[ri].connection); });
      item.runs.forEach(function(ri) {
        var r = runs[ri];
        if (r.fixed) return;
        var back = reverted.has(r.connection), list = remembered.get(r.connection);
        if (!list) remembered.set(r.connection, list = []);
        // Held, a run keeps the anchor the last optimization gave it, so the next one starts there.
        var anchor = self.holdLayout && !isNaN(r.previous) ? r.previous : item.anchor;
        list.push({a0: r.a0, a1: r.a1, anchor: back ? r.pos : anchor, shown: back ? r.pos : lane.shown,
          velocity: back ? 0 : lane.velocity, target: back ? r.pos : lane.target, index: r.index});
        lane.runs.push([r.connection, r.index]);
        lane.memory.push([r.connection, list.length - 1]);
      });
      if (frozen) {
        lane.fixed = true;
        lane.target = lane.shown = item.fixed ? item.pos : lane.shown;
        lane.velocity = 0;
        lane.hardLo = lane.hardHi = lane.shown;
        if (!item.fixed) lane.runs = []; // its connection was put back: nothing to move
      }
      steppedIndex[i] = stepped.length;
      stepped.push(lane);
    });
    this.laneItems[axis] = stepped;
    this.lanePairs[axis] = pairs.map(function(p) { return [steppedIndex[p[0]], steppedIndex[p[1]]]; });
    if (this.incrementalPass) { // what the pass did not move remembers what it did
      lastRuns.forEach(function(list, c) { if (!self.passMovable.has(c) && !remembered.has(c)) remembered.set(c, list); });
    }
    this.lastRuns[axis] = remembered;
    this.buildNeighbors(axis);
  }
};

// Keeps the shown places of `items` a lane apart for every pair (ordered by where they are shown,
// except pairs whose targets lie the other way round, which may pass), within their hard limits.
function projectShown(items, pairs, spacing) {
  for (var sweep = 0; sweep < 200; ++sweep) {
    var worst = 0;
    for (var p = 0; p < pairs.length; ++p) {
      var i = pairs[p][0], j = pairs[p][1];
      var shownOrder = items[j].shown - items[i].shown, targetOrder = items[j].target - items[i].target;
      if ((shownOrder > 0 && targetOrder < 0) || (shownOrder < 0 && targetOrder > 0)) continue;
      if (shownOrder < 0 || (shownOrder === 0 && targetOrder < 0)) {
        var t = i; i = j; j = t;
      }
      var a = items[i], b = items[j], violation = a.shown + spacing - b.shown;
      if (violation <= 1e-3) continue;
      worst = Math.max(worst, violation);
      var roomA = Math.max(a.shown - a.hardLo, 0), roomB = Math.max(b.hardHi - b.shown, 0);
      var da = Math.min(0.5 * violation, roomA), db = Math.min(violation - da, roomB);
      da = Math.min(violation - db, roomA);
      a.shown -= da;
      b.shown += db;
    }
    if (worst <= 1e-3) break;
  }
}

function sameArray(a, b) {
  if (a.length !== b.length) return false;
  for (var i = 0; i < a.length; ++i) if (a[i] !== b[i]) return false;
  return true;
}

export default function() {
  return new Router();
}
