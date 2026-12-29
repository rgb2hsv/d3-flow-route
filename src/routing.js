// Orthogonal connection routing around rectangular obstacles.
//
// evaluate() finds one connection's elbow path around the obstacles (an A*-style search over
// axis-aligned runs that turn at obstacle corners or where they line up with the target); route()
// does every connection of a layout and then separates them: each interior run is centered in the free
// channel it can slide in, and runs of different connections that would lie on top of each other are
// spread into lanes at least laneSpacing apart, ordered to cross as few of their neighbors' stubs as
// possible (placed exactly: placeLanes, VPSC), then spread evenly by springs between lanes that a sweep
// finds neighboring each other (laneSpread, laneCapture; a U-shaped run that wraps round a node stays
// against it): at the spread where the channel has room, evenly closer where it has not. The spread is
// applied once, to the layout chosen (spreadLanes). A long port leg that crowds another run is split a stub out from its
// port so the rest of it can slide too (splitLegs), and connections still crowded are searched again
// with those spots costly, to find roomier channels (separate). A run that was placed before keeps
// its place where it still may (stableLanes, never further out round a node than the router put it),
// and runs glide to new places while the graph animates (stepLanes). route() skips all of it while the
// obstacles and the connections' end points are unchanged, so calling it on every tick is cheap.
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

// Whether the segment from a to b is clearly apart from the box (by its bounds, with some slack): a quick
// test before segmentIntersectsBox(), which settles the rest.
function apart(a, b, box) {
  return (a[0] < b[0] ? b[0] : a[0]) < box.x - 0.01 || (a[0] < b[0] ? a[0] : b[0]) > box.x + box.width + 0.01 ||
      (a[1] < b[1] ? b[1] : a[1]) < box.y - 0.01 || (a[1] < b[1] ? a[1] : b[1]) > box.y + box.height + 0.01;
}

// One axis-aligned run of the search, from start toward a target, stopped by the first obstacle in
// its way; its parent is the run it turned from. `costly` (optional) lists regions where running along
// `axis` costs `weight` times the length inside on top of the length itself: crowded channels.
function SearchRun(obstacles, from, to, direction, parent, borderSpace, costly) {
  this.borderSpace = borderSpace;
  this.costly = costly || null;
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
    this.pathLength = distance(this.start, this.end) + this.congestion() + (this.parent != null ? this.parent.pathLength : 0);
    return this.pathLength;
  },
  // The extra cost of this run in the costly regions it runs along.
  congestion: function() {
    if (!this.costly) return 0;
    var s = this.start, e = this.end, axis = Math.abs(s[1] - e[1]) < EPSILON ? 0 : 1, extra = 0;
    var costly = this.costly.across(axis, s[1 - axis]), a0 = Math.min(s[axis], e[axis]), a1 = Math.max(s[axis], e[axis]);
    for (var i = 0; i < costly.length; ++i) {
      var r = costly[i];
      var inside = (a1 < r.a1 ? a1 : r.a1) - (a0 > r.a0 ? a0 : r.a0);
      if (inside > 0) extra += r.weight * inside;
    }
    return extra;
  },
  createChildren: function(to) {
    var turns = isVertical(this.direction) ? ["east", "west"] : ["south", "north"];
    var made = [], reached = false;
    for (var i = 0; i < 2; ++i) {
      var child = new SearchRun(this.obstacles, this.end, to, turns[i], this, this.borderSpace, this.costly);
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
      if (apart(s, e, o)) continue;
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

// The costly regions of a search, by the line a run lies on. Runs keep to few lines (a clearance off the
// nodes' edges, and the ports'), so the regions across each are found once for all the searches.
function CostlyRegions(regions) {
  this.regions = regions;
  this.lines = [new Map(), new Map()];
}

CostlyRegions.prototype.across = function(axis, pos) {
  var found = this.lines[axis].get(pos);
  if (!found) {
    found = this.regions.filter(function(r) { return r.axis === axis && !(pos < r.lo || pos > r.hi); });
    this.lines[axis].set(pos, found);
  }
  return found;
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

// How crowded the runs of `connections` are: for each pair of parallel runs of different connections
// (not sharing a port) less than `spacing` apart, how far short of it they are times how long they run
// side by side. `each`, when given, gets each connection's share: the pairs it is in; `hot`, when given,
// each such pair: {axis, a0, a1 (where they run side by side), lo, hi (where they lie across), c, o}.
function crowding(connections, spacing, each, hot) {
  var runs = [[], []], total = 0;
  connections.forEach(function(c) {
    var p = c.path;
    for (var i = 0; i + 1 < p.length; ++i) {
      var a = p[i], b = p[i + 1], axis = Math.abs(a[1] - b[1]) < EPSILON ? 0 : Math.abs(a[0] - b[0]) < EPSILON ? 1 : -1;
      if (axis < 0) continue;
      runs[axis].push({c: c, pos: a[1 - axis], a0: Math.min(a[axis], b[axis]), a1: Math.max(a[axis], b[axis])});
    }
  });
  runs.forEach(function(list, axis) {
    list.sort(function(x, y) { return x.a0 - y.a0; });
    for (var i = 0; i < list.length; ++i) {
      for (var j = i + 1; j < list.length && list[j].a0 < list[i].a1; ++j) {
        var r = list[i], o = list[j], gap = Math.abs(r.pos - o.pos);
        if (r.c === o.c || gap >= spacing - EPSILON) continue;
        var p = r.c.path, q = o.c.path;
        if (samePoint(p[0], q[0]) || samePoint(p[p.length - 1], q[q.length - 1])) continue;
        var w = (Math.min(r.a1, o.a1) - o.a0) * (spacing - gap);
        total += w;
        if (hot) hot.push({axis: axis, a0: o.a0, a1: Math.min(r.a1, o.a1), lo: Math.min(r.pos, o.pos), hi: Math.max(r.pos, o.pos), c: r.c, o: o.c});
        if (each) {
          each.set(r.c, (each.get(r.c) || 0) + w);
          each.set(o.c, (each.get(o.c) || 0) + w);
        }
      }
    }
  });
  return total;
}

// Whether two routes take the same course: the same turns, each run on the same line (to a pixel).
function sameChannels(a, b) {
  if (a.length !== b.length) return false;
  for (var i = 0; i < a.length; ++i) if (Math.abs(a[i][0] - b[i][0]) > 1 || Math.abs(a[i][1] - b[i][1]) > 1) return false;
  return true;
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
    // A corner lines a point up with each neighbor; between points not at a finite place it would not,
    // and they would take corners without end.
    if (!finitePoint(a) || !finitePoint(b)) continue;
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

function finite(v) {
  return typeof v === "number" && isFinite(v);
}

function finitePoint(p) {
  return p != null && finite(p[0]) && finite(p[1]);
}

// The boxes routes keep clear of: the nodes' boxes, then the walls of the bounds. A box not at a finite
// place or of a finite size (a node whose position is not set, say) is left out rather than stall the
// search. Each keeps its index among the nodes' boxes, the walls theirs after them (springList()).
function obstacleList(boxes, bounds) {
  var list = [];
  boxes.forEach(function(b, i) {
    if (finite(b.x) && finite(b.y) && finite(b.width) && finite(b.height)) {
      list.push({x: b.x, y: b.y, width: b.width, height: b.height, index: i});
    }
  });
  walls(bounds).forEach(function(w, k) {
    w.index = boxes.length + k;
    list.push(w);
  });
  return list;
}

function Router() {
  this._borderSpace = 10;
  this._laneSpacing = 0;
  this._separateLanes = true;
  this._routeMemory = true;
  this._stableLanes = true;
  this._laneSpread = 2;
  this._laneCapture = 3;
  this._nodeGap = null;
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
  this.legs = new Map(); // connection -> {start, end}: port legs split for this separation (splitLegs)
  this.passMovable = new Set();
  this.incrementalPass = false;
  this.lastRuns = [new Map(), new Map()];
  this.laneItems = [[], []];
  this.lanePairs = [[], []];
  this.neighborsBuiltFor = [-1, -1];
  this.neighborsStale = [false, false]; // whether a layout left them to be built when needed
  this.springs = [];
  this.routeKey = null;
  this.layoutAll = false; // the next route() lays out every lane (invalidate())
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
    this.obstacleList = obstacleList(this.nodeObstacles, this._bounds);
    return this;
  },
  // The region routes keep within, [[x0, y0], [x1, y1]], or null (the default) for none. Its edges are
  // walls the router treats as obstacles: searches stop at them, lanes do not slide past them, and the
  // node springs push moving runs off them.
  bounds: function(extent) {
    if (!arguments.length) return this._bounds && [this._bounds[0].slice(), this._bounds[1].slice()];
    this._bounds = extent == null ? null : [[+extent[0][0], +extent[0][1]], [+extent[1][0], +extent[1][1]]];
    this.obstacleList = obstacleList(this.nodeObstacles, this._bounds);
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
  // spacing (2 by default; 1 or less: the lane spacing): springs between neighboring lanes spread them
  // evenly at this gap where the channel has room, and evenly closer where it has not (spreadLanes()).
  laneSpread: function(factor) {
    if (!arguments.length) return this._laneSpread;
    if (+factor !== this._laneSpread) this.invalidate();
    this._laneSpread = +factor;
    return this;
  },
  // How near neighboring lanes must lie for a spring to join them, as a multiple of the lane spacing (3
  // by default): nearer runs spread evenly together, farther ones keep their places. 0 turns the springs
  // off, leaving the lanes where the hard spacing put them.
  laneCapture: function(factor) {
    if (!arguments.length) return this._laneCapture;
    if (+factor !== this._laneCapture) this.invalidate();
    this._laneCapture = +factor;
    return this;
  },
  // How far the spread keeps runs off the nodes beside them, in pixels from the obstacle's edge (null,
  // the default: the border spacing): within it a spring pushes a run away, never pulls it back.
  nodeGap: function(distance) {
    if (!arguments.length) return this._nodeGap == null ? this._borderSpace : this._nodeGap;
    var value = distance == null ? null : +distance;
    if (value !== this._nodeGap) this.invalidate();
    this._nodeGap = value;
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
  // Makes the next route() recompute even if the layout looks unchanged, and lay out every lane, not
  // only those near what changed: a lane setting that changed reaches every lane.
  invalidate: function() {
    this.routeKey = null;
    this.layoutAll = true;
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
    this.routeKey = null; // route again (only what is near it) and check for shortcuts
    this._shortcutStart = null;
    return this;
  },
  // Lets route() route `connection` again.
  clearUserRoute: function(connection) {
    if (this.userRoutes.delete(connection)) { // its route stays until something changes
      this.routeKey = null;
      this._shortcutStart = null;
    }
    return this;
  },
  hasUserRoute: function(connection) {
    return this.userRoutes.has(connection);
  },

  // The orthogonal path from `from` to `to` around the obstacles, leaving `from` toward `direction`.
  evaluate: function(from, to, direction, costly) {
    this.searches++;
    if (costly && !(costly instanceof CostlyRegions)) costly = new CostlyRegions(costly);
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
    var queue = new Heap(), root = new SearchRun(obstacles, from, to, direction, null, borderSpace, costly);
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
        if (!apart(a, b, obstacles[j]) && segmentIntersectsBox(a, b, grow(obstacles[j], g))) return true;
      }
      return false;
    };
    var firstBlocker = function(j) {
      for (var m = 0; m < obstacles.length; ++m) {
        if (!apart(out[j], out[j + 1], obstacles[m]) && segmentIntersectsBox(out[j], out[j + 1], grow(obstacles[m], clearance))) return obstacles[m];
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
    // A connection whose ends are not at a finite place (a node whose position is not set, say) gets no
    // route, and the rest are routed without it.
    connections = connections.filter(function(c) {
      if (finitePoint(c.from) && finitePoint(c.to)) return true;
      c.path = [];
      return false;
    });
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
          !this.holdLayout && !catchingUp && !this.layoutAll && this.lastFinal.size === connections.length;
      if (!this.holdLayout) this.layoutAll = false;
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
  // Lays out the lanes (layoutLanes()); then, where runs are still crowded, searches the connections
  // there again with those spots costly to run along (so they may take another channel), lays out the
  // lanes again and keeps that when it is less crowded. The new routes are remembered (route memory).
  separate: function(connections) {
    this.chooseLayout(connections);
    this.spreadLanes();
  },

  // The layout of separate() before the even spread: the trials compare layouts by crowding before
  // the spread, and only the one chosen is spread.
  chooseLayout: function(connections) {
    var self = this, spacing = this.laneSpacing(), memory = [new Map(this.lastRuns[0]), new Map(this.lastRuns[1])];
    connections.forEach(function(c) { tidyPath(c.path); });
    var start = connections.map(function(c) { return copyPath(c.path); });
    this.layoutLanes(connections);
    var hot = [], spots = [];
    crowding(connections, spacing, null, hot);
    hot.forEach(function(h) {
      spots.push({axis: h.axis, a0: h.a0, a1: h.a1, lo: h.lo - spacing, hi: h.hi + spacing, weight: 1});
    });
    var involved = new Set();
    hot.forEach(function(h) { involved.add(h.c); involved.add(h.o); });
    var changed = new Map(), regions = new CostlyRegions(spots);
    connections.forEach(function(c, i) {
      if (!involved.has(c) || self.userRoutes.has(c) || self.passFixed.has(c) || !c.from || !c.to || !c.direction) return;
      var path = self.evaluate(c.from, c.to, c.direction, regions);
      if (!sameChannels(path, start[i])) changed.set(c, path);
    });
    if (changed.size === 0) return;
    var before = {
      paths: connections.map(function(c) { return c.path; }), score: this.layoutScore,
      lastRuns: this.lastRuns, laneItems: this.laneItems.slice(), lanePairs: this.lanePairs.slice()
    };
    this.lastRuns = memory;
    connections.forEach(function(c, i) { c.path = changed.has(c) ? copyPath(changed.get(c)) : copyPath(start[i]); });
    this.layoutLanes(connections);
    if (this.layoutScore < before.score - EPSILON) {
      if (this._routeMemory) changed.forEach(function(path, c) { if (self.lastRoutes.has(c)) self.lastRoutes.set(c, copyPath(path)); });
      return;
    }
    connections.forEach(function(c, i) { c.path = before.paths[i]; });
    this.lastRuns = before.lastRuns;
    this.laneItems = before.laneItems;
    this.lanePairs = before.lanePairs;
    this.layoutScore = before.score;
    this.neighborsStale = [true, true];
  },

  // Spreads the lanes of the last layout evenly with springs. A sweep along each axis (the runs along x,
  // then along y, then along x again, each seeing where the last pass moved the runs) goes through the lanes
  // as they lie: whenever two lanes become neighbors across (one just above the other, with nothing
  // between them, somewhere along their shared extent) and lie within the capture distance (laneCapture)
  // of each other, a spring joins them. Every spring would like its two lanes laneSpread lane spacings
  // apart, pushing or pulling; the nodes' edges join the sweep too, and a spring to one only pushes, out
  // to nodeGap, as does one to a lane that never moves (a port stub), out to the spread. Each lane is also pulled,
  // weakly, to where the layout put it, never passes its neighbors, and never comes nearer a node than
  // it already was. Lanes in a channel with room come out evenly at the spread; lanes in a channel too
  // narrow for them share it evenly with each other and its walls, nearer than a lane spacing. Runs that share a port get no spring (they may share a line), and U-shaped runs
  // do not move (they would leave the node they wrap round). The springs are solved by projected
  // Gauss-Seidel: each lane in turn goes to the balance of its springs and pull, within its limits. A
  // connection the spread bends backwards or pushes into a node more goes back to where it was.
  spreadLanes: function() {
    var self = this, spacing = this.laneSpacing(), rest = Math.max(this._laneSpread, 1) * spacing;
    var capture = this._laneCapture * spacing;
    if (this.holdLayout || !(capture > 0)) return;
    var nodeRest = this.nodeGap();
    var before = new Map(); // each moved connection's path before the spread
    var placed = new Map(), movedLanes = []; // each lane's place before the spread; [axis, lane] of those moved
    // The runs along x, then along y (which then end where the first pass put them), then along x
    // again: the first pass swept the runs along x with the extents they had before the second moved them.
    [0, 1, 0].forEach(function(axis) {
      var along = axis, across = 1 - axis, lanes = self.laneItems[axis], n = lanes.length, i;
      if (n === 0) return;
      lanes.forEach(function(lane) { if (!placed.has(lane)) placed.set(lane, lane.target); });
      var y = lanes.map(function(lane) { return lane.target; });
      var desired = lanes.map(function(lane) { return placed.get(lane); }); // pulled to where the layout put it
      var moves = lanes.map(function(lane) { return !lane.fixed && lane.runs.length > 0 && !lane.uShape; });
      var lo = lanes.map(function(lane, i) { return Math.max(lane.hardLo, Math.min(lane.lo, desired[i])); });
      var hi = lanes.map(function(lane, i) { return Math.min(lane.hardHi, Math.max(lane.hi, desired[i])); });
      // A lane never passes the far end of a segment beside one of its runs (it would bend it backwards):
      // that end is where the run beyond it lies, so the lane keeps to its side of that run's lane as it
      // moves (or of the end itself, where no lane holds it). beside[i]: [lane or -1, place, 1 above | -1 below].
      var laneOf = new Map(), beside = [];
      lanes.forEach(function(lane, i) {
        lane.runs.forEach(function(r) {
          if (!laneOf.has(r[0])) laneOf.set(r[0], []);
          laneOf.get(r[0])[r[1]] = i;
        });
      });
      lanes.forEach(function(lane, i) {
        var list = [];
        beside.push(list);
        if (!moves[i]) return;
        lane.runs.forEach(function(r) {
          var p = r[0].path, held = laneOf.get(r[0]);
          [[r[1] - 1, r[1] - 2], [r[1] + 2, r[1] + 2]].forEach(function(e) {
            var k = e[0];
            if (k < 0 || k >= p.length) return;
            var v = p[k][across], j = held[e[1]], side = v < y[i] - EPSILON ? -1 : v > y[i] + EPSILON ? 1 : 0;
            if (side !== 0) list.push([j === undefined || j === i ? -1 : j, v, side]);
          });
        });
      });
      // Where each lane lies along now: from its runs' paths, which the pass along the other axis moved.
      var extent = lanes.map(function(lane) {
        if (lane.runs.length === 0) return [lane.a0, lane.a1];
        var a0 = INF, a1 = -INF;
        lane.runs.forEach(function(r) {
          var p = r[0].path, u = p[r[1]][along], v = p[r[1] + 1][along];
          a0 = Math.min(a0, u, v);
          a1 = Math.max(a1, u, v);
        });
        return [a0, a1];
      });
      // Lanes whose runs share a port (every run of each, as a trunk does) may share a line.
      var sharePort = function(a, b) {
        if (a >= n || b >= n) return false;
        var ea = lanes[a].ends, eb = lanes[b].ends;
        for (var e = 0; e < ea.length; ++e) if (eb.indexOf(ea[e]) >= 0) return true;
        return false;
      };
      // The nodes' edges along this axis (each obstacle's two sides across) join the sweep after the
      // lanes, as entries n and up that never move: a lane near one is pushed off it, never pulled.
      self.obstacleList.forEach(function(box) {
        var a0 = boxPos(box, along), a1 = a0 + boxDim(box, along), c = boxPos(box, across);
        [c, c + boxDim(box, across)].forEach(function(edge) {
          y.push(edge);
          desired.push(edge);
          moves.push(false);
          extent.push([a0, a1]);
        });
      });
      var entries = y.length;
      // A spring is as strong as its lanes run alongside each other, saturating: half strength for as
      // long as the spread, nearly full for a long way (SPREAD_STIFFNESS, against each lane's pull of
      // 1). A neighbor that only touches a lane barely pushes it; neighbors alongside for good measure
      // push alike, so a squeezed chain of them shares its room evenly (strength exactly in proportion
      // to the length alongside would let small differences in length tilt it).
      // A spring fades as its lanes start farther apart, from full at the spread to nothing at the
      // capture distance: as lanes drift through it, the spread changes smoothly, not by a jump.
      var fade = function(gap) { return capture > rest ? clamp((capture - gap) / (capture - rest), 0, 1) : 1; };
      // Per entry, the entries its springs join above and below: [entry, strength, least gap].
      var springs = new Map(), up = [], down = [];
      for (i = 0; i < entries; ++i) {
        up.push([]);
        down.push([]);
      }
      // Joins a (below) and b (above) if they are near enough and may move. Two lanes never come nearer
      // than they were or half a lane spacing, whichever is less.
      var link = function(a, b) {
        var gap = y[b] - y[a];
        if ((!moves[a] && !moves[b]) || gap >= capture) return false;
        var key = Math.min(a, b) + "," + Math.max(a, b);
        if (springs.has(key) || sharePort(a, b)) return false;
        var alongside = Math.min(extent[a][1], extent[b][1]) - Math.max(extent[a][0], extent[b][0]);
        alongside = Math.max(alongside, 0);
        var strength = SPREAD_STIFFNESS * alongside / (alongside + rest) * fade(gap);
        var least = a < n && b < n ? Math.max(0, Math.min(gap, 0.5 * spacing)) : 0;
        springs.set(key, [a, b]);
        up[a].push([b, strength, least]);
        down[b].push([a, strength, least]);
        return true;
      };
      // The sweep: lanes open and close along the axis (closing first, so runs that meet end to end are
      // not neighbors); the open ones are kept in order across.
      var sweep = function() {
        var events = [], open = [], added = false;
        for (var j = 0; j < entries; ++j) {
          if (extent[j][1] - extent[j][0] < EPSILON) continue;
          events.push([extent[j][0], 1, j], [extent[j][1], 0, j]);
        }
        events.sort(function(e, f) { return e[0] - f[0] || e[1] - f[1] || e[2] - f[2]; });
        events.forEach(function(e) {
          var v = e[2], k;
          if (e[1] === 1) {
            for (k = 0; k < open.length && (y[open[k]] < y[v] || (y[open[k]] === y[v] && open[k] < v)); ++k);
            open.splice(k, 0, v);
            if (k > 0 && link(open[k - 1], v)) added = true;
            if (k + 1 < open.length && link(v, open[k + 1])) added = true;
          } else {
            k = open.indexOf(v);
            open.splice(k, 1);
            if (k > 0 && k < open.length && link(open[k - 1], open[k])) added = true;
          }
        });
        return added;
      };
      // Where lane j balances: its pull, its springs to lanes that move, and the springs of what never
      // moves (node edges, port stubs) that it would come nearer than their rest (nodeGap, or the
      // spread): those only push, so the ones pressed where it balances are found by trying, from none,
      // until the set settles (it moves one way, so a few tries do).
      var balance = function(j) {
        var sum = desired[j], weight = 1, q, e, r;
        for (q = 0; q < up[j].length; ++q) {
          e = up[j][q];
          if (!moves[e[0]]) continue;
          sum += e[1] * (y[e[0]] - rest);
          weight += e[1];
        }
        for (q = 0; q < down[j].length; ++q) {
          e = down[j][q];
          if (!moves[e[0]]) continue;
          sum += e[1] * (y[e[0]] + rest);
          weight += e[1];
        }
        var to = sum / weight;
        for (var attempt = 0; attempt < 8; ++attempt) {
          var s2 = sum, w2 = weight;
          for (q = 0; q < up[j].length; ++q) {
            e = up[j][q];
            r = e[0] >= n ? nodeRest : rest;
            if (moves[e[0]] || y[e[0]] - to >= r) continue;
            s2 += e[1] * (y[e[0]] - r);
            w2 += e[1];
          }
          for (q = 0; q < down[j].length; ++q) {
            e = down[j][q];
            r = e[0] >= n ? nodeRest : rest;
            if (moves[e[0]] || to - y[e[0]] >= r) continue;
            s2 += e[1] * (y[e[0]] + r);
            w2 += e[1];
          }
          var next = s2 / w2;
          if (Math.abs(next - to) < 1e-6) break;
          to = next;
        }
        return to;
      };
      var solve = function() {
        for (var iteration = 0; iteration < 500; ++iteration) {
          var moved = 0;
          for (var j = 0; j < n; ++j) {
            if (!moves[j]) continue;
            var floor = lo[j], ceiling = hi[j], q;
            for (q = 0; q < up[j].length; ++q) ceiling = Math.min(ceiling, y[up[j][q][0]] - up[j][q][2]);
            for (q = 0; q < down[j].length; ++q) floor = Math.max(floor, y[down[j][q][0]] + down[j][q][2]);
            for (q = 0; q < beside[j].length; ++q) {
              var b = beside[j][q], at = b[0] >= 0 ? y[b[0]] : b[1];
              if (b[2] > 0) ceiling = Math.min(ceiling, at);
              else floor = Math.max(floor, at);
            }
            var to = floor <= ceiling ? clamp(balance(j), floor, ceiling) : clamp(balance(j), lo[j], hi[j]);
            moved = Math.max(moved, Math.abs(to - y[j]));
            y[j] = to;
          }
          if (moved < 0.01) break;
        }
      };
      // Spreading may bring lanes within reach that were not: sweep again, a few times at most.
      for (var round = 0; round < 3 && sweep(); ++round) solve();
      // The spread places become the lanes' targets; while lanes move (laneMotion()), stepLanes() takes
      // them there, otherwise they go now. Each lane keeps the least gap its springs left it (gap), which
      // the motion keeps instead of the lane spacing.
      lanes.forEach(function(lane, i) {
        lane.gap = spacing;
        up[i].concat(down[i]).forEach(function(e) { if (e[0] < n) lane.gap = Math.min(lane.gap, Math.abs(y[e[0]] - y[i])); });
        if (!moves[i] || Math.abs(y[i] - lane.target) < EPSILON) return;
        if (Math.abs(lane.target - placed.get(lane)) < EPSILON) movedLanes.push([axis, lane]);
        lane.target = y[i];
        if (!self._laneMotion) lane.shown = y[i];
        lane.runs.forEach(function(r) {
          if (self._laneMotion) return;
          if (!before.has(r[0])) before.set(r[0], copyPath(r[0].path));
          r[0].path[r[1]][across] = y[i];
          r[0].path[r[1] + 1][across] = y[i];
        });
        lane.memory.forEach(function(m) {
          var list = self.lastRuns[axis].get(m[0]);
          if (!list || m[1] >= list.length) return;
          list[m[1]].target = y[i];
          if (!self._laneMotion) list[m[1]].shown = y[i];
        });
      });
    });
    var undone = new Set();
    before.forEach(function(old, connection) {
      var signsBefore = segmentSigns(old), signsAfter = segmentSigns(connection.path), flipped = false;
      for (var k = 0; k < signsBefore.length; ++k) if (signsBefore[k] * signsAfter[k] < 0) flipped = true;
      if (flipped || self.nodeHits(connection.path) > self.nodeHits(old)) undone.add(connection);
    });
    // A lane moves as one: where any of its runs goes back, all of them do, with what remembers them.
    if (undone.size > 0) movedLanes.forEach(function(m) {
      var axis = m[0], lane = m[1], target = placed.get(lane), across = 1 - axis;
      if (!lane.runs.some(function(r) { return undone.has(r[0]); })) return;
      lane.target = target;
      lane.shown = target;
      lane.runs.forEach(function(r) {
        r[0].path[r[1]][across] = target;
        r[0].path[r[1] + 1][across] = target;
      });
      lane.memory.forEach(function(mem) {
        var list = self.lastRuns[axis].get(mem[0]);
        if (!list || mem[1] >= list.length) return;
        list[mem[1]].target = target;
        list[mem[1]].shown = target;
      });
    });
    if (movedLanes.length > 0) this.collectDebugSprings(); // the springs as the lanes now lie
  },

  // How many times the interior segments of `path` cut into an obstacle (by more than a pixel).
  nodeHits: function(path) {
    var count = 0, obstacles = this.obstacleList;
    for (var i = 1; i + 2 < path.length; ++i) {
      var a = path[i], b = path[i + 1], near = this.obstaclesAlong(0, Math.min(a[0], b[0]), Math.max(a[0], b[0]));
      for (var q = 0; q < near.length; ++q) {
        if (!apart(a, b, obstacles[near[q]]) && segmentIntersectsBox(a, b, grow(obstacles[near[q]], -1))) count++;
      }
    }
    return count;
  },

  // The indices of the obstacles whose extent along `axis` (0: x, 1: y) meets [lo, hi]: found in the
  // obstacles sorted by where they start along it (made again when the obstacles change).
  obstaclesAlong: function(axis, lo, hi) {
    var obstacles = this.obstacleList, index = this.alongIndex;
    if (!index || index.list !== obstacles) {
      index = this.alongIndex = {list: obstacles, axes: [0, 1].map(function(k) {
        var order = iota(obstacles.length).sort(function(a, b) { return boxPos(obstacles[a], k) - boxPos(obstacles[b], k); });
        var longest = 0;
        obstacles.forEach(function(box) { longest = Math.max(longest, boxDim(box, k)); });
        return {order: order, starts: order.map(function(o) { return boxPos(obstacles[o], k); }), longest: longest};
      })};
    }
    var ax = index.axes[axis], starts = ax.starts, from = lo - ax.longest, a = 0, b = starts.length, out = [];
    while (a < b) { // the first that starts at or after `from`: none before it can reach lo
      var mid = (a + b) >> 1;
      if (starts[mid] < from) a = mid + 1;
      else b = mid;
    }
    for (var j = a; j < starts.length && starts[j] <= hi; ++j) {
      var o = ax.order[j];
      if (starts[j] + boxDim(obstacles[o], axis) >= lo) out.push(o);
    }
    return out;
  },

  // Separates the lanes of `connections` from their routes as they are (separate()), trying split port
  // legs where they are crowded. Sets layoutScore: how crowded the result is, bends counted.
  layoutLanes: function(connections) {
    var self = this, spacing = this.laneSpacing(), borderSpace = this._borderSpace;
    connections.forEach(function(c) { tidyPath(c.path); });
    // What the runs remembered before (separateAxis() replaces these maps, and may empty them).
    var paths = new Map(), lastRuns = [new Map(this.lastRuns[0]), new Map(this.lastRuns[1])], last = null;
    connections.forEach(function(c) { paths.set(c, copyPath(c.path)); });
    var outerFixed = this.passFixed, outerMovable = this.passMovable, outerIncremental = this.incrementalPass;
    var snapshot = function() {
      var each = new Map();
      return last = {
        paths: connections.map(function(c) { return c.path; }), each: each,
        score: crowding(connections, spacing, each) + self.bendCost(connections),
        lastRuns: self.lastRuns, laneItems: self.laneItems.slice(), lanePairs: self.lanePairs.slice()
      };
    };
    // Plainly first.
    this.legs = new Map();
    this.separateAxis(connections, 1); // vertical runs first: the horizontal ones then see the final x extents
    this.separateAxis(connections, 0);
    var plain = snapshot();
    this.splitLegs(connections.map(function(c) { return {path: paths.get(c), connection: c}; }), null, true);
    var candidates = new Set();
    this.legs.forEach(function(_, c) { candidates.add(c.connection); });
    this.legs = new Map();
    if (candidates.size === 0) {
      this.layoutScore = plain.score;
      return;
    }
    // Then, where port legs are crowded, again with those split (splitLegs): with all of them, then with
    // only those whose connections that left less crowded. A trial lays out only the connections near
    // the split ones, with those near them held as they are in the plain layout and the rest left so;
    // its lanes join the plain layout's lanes of the rest. The least crowded layout is kept (bends
    // count against it): in a channel too narrow for all of them, freeing a leg can make it worse.
    var reach = 8 * spacing + 2 * borderSpace;
    var isNear = function(a, b) {
      return a.x - reach < b.x + b.width && b.x < a.x + a.width + reach &&
          a.y - reach < b.y + b.height && b.y < a.y + a.height + reach;
    };
    var bounds = new Map();
    connections.forEach(function(c, i) {
      var p = paths.get(c), q = plain.paths[i];
      if (p.length === 0) return;
      var a = pathBounds(p), b = pathBounds(q), x0 = Math.min(a.x, b.x), y0 = Math.min(a.y, b.y);
      bounds.set(c, {x: x0, y: y0, width: Math.max(a.x + a.width, b.x + b.width) - x0, height: Math.max(a.y + a.height, b.y + b.height) - y0});
    });
    var trial = function(allow) {
      var near = [], movable = new Set(), fixed = new Set(), pass = [];
      allow.forEach(function(c) { if (bounds.has(c)) near.push(bounds.get(c)); });
      connections.forEach(function(c) {
        var b = bounds.get(c);
        if (b && !outerFixed.has(c) && near.some(function(n) { return isNear(b, n); })) movable.add(c);
      });
      var moved = [];
      movable.forEach(function(c) { moved.push(bounds.get(c)); });
      connections.forEach(function(c, i) {
        var b = bounds.get(c);
        if (movable.has(c)) {
          c.path = copyPath(paths.get(c));
          pass.push(c);
        } else {
          c.path = plain.paths[i];
          if (b && moved.some(function(m) { return isNear(b, m); })) {
            c.path = copyPath(plain.paths[i]);
            fixed.add(c);
            pass.push(c);
          }
        }
      });
      // The movable connections start from what they remembered before; the rest from the plain layout.
      self.lastRuns = [0, 1].map(function(axis) {
        var m = new Map(plain.lastRuns[axis]);
        movable.forEach(function(c) {
          if (lastRuns[axis].has(c)) m.set(c, lastRuns[axis].get(c));
          else m.delete(c);
        });
        return m;
      });
      self.passMovable = movable;
      self.passFixed = fixed;
      self.incrementalPass = true;
      self.splitLegs(pass, allow);
      self.separateAxis(pass, 1);
      self.separateAxis(pass, 0);
      self.mergeLegs();
      self.passMovable = outerMovable;
      self.passFixed = outerFixed;
      self.incrementalPass = outerIncremental;
      // Lanes: the trial's for the movable connections, the plain layout's for the rest.
      for (var axis = 0; axis < 2; ++axis) {
        var lanes = [], index = new Map(), kept = function(list, own) {
          list.forEach(function(lane, k) {
            var mine = lane.owners.some(function(c) { return movable.has(c); });
            if (own ? mine : !mine) return; // the plain layout's lanes of the rest, the trial's of the movable
            index.set((own ? "p" : "t") + k, lanes.length);
            lanes.push(lane);
          });
        };
        var trialLanes = self.laneItems[axis], trialPairs = self.lanePairs[axis];
        kept(plain.laneItems[axis], true);
        kept(trialLanes, false);
        var pairs = [];
        var add = function(p, prefix) {
          var a = index.get(prefix + p[0]), b = index.get(prefix + p[1]);
          if (a != null && b != null) pairs.push([a, b]);
        };
        plain.lanePairs[axis].forEach(function(p) { add(p, "p"); });
        trialPairs.forEach(function(p) { add(p, "t"); });
        self.laneItems[axis] = lanes;
        self.lanePairs[axis] = pairs;
      }
      return snapshot();
    };
    var all = trial(candidates), best = all.score < plain.score - EPSILON ? all : plain, chosen = new Set();
    candidates.forEach(function(c) { if ((all.each.get(c) || 0) < (plain.each.get(c) || 0) - EPSILON) chosen.add(c); });
    if (chosen.size > 0 && chosen.size < candidates.size) {
      var some = trial(chosen);
      if (some.score < best.score - EPSILON) best = some;
    }
    if (best !== last) {
      connections.forEach(function(c, i) { c.path = best.paths[i]; });
      this.lastRuns = best.lastRuns;
      this.laneItems = best.laneItems;
      this.lanePairs = best.lanePairs;
    }
    this.layoutScore = best.score;
    this.neighborsStale = [true, true];
  },

  // What the bends of `connections` cost against crowding (crowding()): a quarter of a lane spacing
  // squared each, as much as two runs half a lane apart for half a lane along. A split leg adds two.
  bendCost: function(connections) {
    var spacing = this.laneSpacing(), bends = 0;
    connections.forEach(function(c) { bends += Math.max(c.path.length - 2, 0); });
    return 0.25 * bends * spacing * spacing;
  },

  // A port's leg, the first or last run of a path, lies on the port's line and so cannot slide. Where a
  // long one runs less than a lane from another connection's run, it is split a stub out from the port:
  // the stub stays, and past it a jog (two equal points, so no length yet) lets the rest of the leg
  // slide like any interior run. mergeLegs() takes the jogs out again where they were not used. Only
  // the connections in `allow`, when given, are split; a `dryRun` only finds them (this.legs).
  splitLegs: function(connections, allow, dryRun) {
    var self = this, spacing = this.laneSpacing(), stub = this._borderSpace;
    var near = spacing - EPSILON, minLength = 2 * stub + spacing; // a jog costs two bends: only for less than a lane
    this.legs = new Map();
    var segments = [[], []]; // by axis: runs along x (0) and along y (1)
    connections.forEach(function(c) {
      var p = c.path;
      for (var i = 0; i + 1 < p.length; ++i) {
        var a = p[i], b = p[i + 1], axis = Math.abs(a[1] - b[1]) < EPSILON ? 0 : Math.abs(a[0] - b[0]) < EPSILON ? 1 : -1;
        if (axis < 0) continue;
        segments[axis].push({c: c, pos: a[1 - axis], a0: Math.min(a[axis], b[axis]), a1: Math.max(a[axis], b[axis])});
      }
    });
    // Sorted across, so only the runs within reach across are looked at.
    segments.forEach(function(list) { list.sort(function(x, y) { return x.pos - y.pos; }); });
    var crowded = function(c, axis, pos, a0, a1, port) {
      var list = segments[axis], lo = 0, hi = list.length;
      while (lo < hi) { // the first run at or past pos - near
        var mid = (lo + hi) >> 1;
        if (list[mid].pos <= pos - near) lo = mid + 1;
        else hi = mid;
      }
      for (var k = lo; k < list.length && list[k].pos < pos + near; ++k) {
        var o = list[k];
        if (o.c === c || Math.min(a1, o.a1) - Math.max(a0, o.a0) <= spacing) continue;
        var q = o.c.path; // a connection from (or to) the same port may share the leg as a trunk
        if (!(samePoint(q[0], port) || samePoint(q[q.length - 1], port))) return true;
      }
      return false;
    };
    connections.forEach(function(c) {
      var p = c.path, n = p.length;
      if (n < 3 || self.userRoutes.has(c) || self.passFixed.has(c) || (allow && !allow.has(c))) return;
      var leg = function(i, port, corner) {
        var axis = Math.abs(port[0] - corner[0]) < EPSILON ? 1 : Math.abs(port[1] - corner[1]) < EPSILON ? 0 : -1;
        if (axis < 0) return null;
        var length = Math.abs(corner[axis] - port[axis]);
        if (length < minLength) return null;
        var sign = corner[axis] > port[axis] ? 1 : -1, cut = port[axis] + sign * stub;
        var a0 = Math.min(cut, corner[axis]), a1 = Math.max(cut, corner[axis]);
        if (!crowded(c, axis, port[1 - axis], a0, a1, port)) return null;
        var q = port.slice();
        q[axis] = cut;
        return q;
      };
      var end = leg(n - 2, p[n - 1], p[n - 2]), start = leg(0, p[0], p[1]);
      if (end && !dryRun) p.splice(n - 1, 0, end, end.slice());
      if (start && !dryRun) p.splice(1, 0, start, start.slice());
      if (start || end) self.legs.set(c, {start: !!start, end: !!end});
    });
  },

  // Takes out the jogs splitLegs() made that no slide used, and keeps the lanes' and the run memory's
  // path indices in step.
  mergeLegs: function() {
    var self = this;
    if (this.legs.size === 0) return;
    // The lanes with runs of each split connection, found once.
    var lanesOf = [new Map(), new Map()];
    for (var ax = 0; ax < 2; ++ax) {
      (this.laneItems[ax] || []).forEach(function(lane) {
        lane.runs.forEach(function(r) {
          if (!self.legs.has(r[0])) return;
          var list = lanesOf[ax].get(r[0]);
          if (!list) lanesOf[ax].set(r[0], list = []);
          if (list.indexOf(lane) < 0) list.push(lane);
        });
      });
    }
    this.legs.forEach(function(_, c) {
      var old = copyPath(c.path);
      tidyPath(c.path);
      if (c.path.length === old.length) return;
      var p = c.path, n = p.length;
      var remap = function(index) {
        var a = old[index], b = old[index + 1], m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        var axis = Math.abs(a[1] - b[1]) < EPSILON ? 0 : 1;
        for (var j = 0; j + 1 < n; ++j) {
          var u = p[j], v = p[j + 1];
          if (Math.abs(u[1 - axis] - m[1 - axis]) > EPSILON || Math.abs(v[1 - axis] - m[1 - axis]) > EPSILON) continue;
          if (m[axis] >= Math.min(u[axis], v[axis]) - EPSILON && m[axis] <= Math.max(u[axis], v[axis]) + EPSILON) return j;
        }
        return -1;
      };
      for (var axis = 0; axis < 2; ++axis) {
        (lanesOf[axis].get(c) || []).forEach(function(lane) {
          var kept = [];
          lane.runs.forEach(function(r) {
            if (r[0] !== c) return kept.push(r);
            var j = remap(r[1]);
            // A leg that went back onto its port's line is its port's leg again: it no longer moves.
            if (j <= 0 || j + 2 >= n) {
              lane.fixed = true;
              lane.velocity = 0;
              lane.hardLo = lane.hardHi = lane.target = lane.shown;
              return;
            }
            kept.push([c, j]);
          });
          lane.runs = kept;
        });
        var list = self.lastRuns[axis].get(c);
        if (list) list.forEach(function(m) { var j = remap(m.index); if (j >= 0) m.index = j; });
      }
    });
    this.legs = new Map();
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

  // Fills each lane item's nearRuns and nearNodes (a sweep along: only overlapping pairs).
  buildNeighbors: function(axis) {
    this.neighborsStale[axis] = false;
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
    if (this.neighborsStale[axis]) this.buildNeighbors(axis);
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
          if (hit) spring("node", hit.mid, hit.from, s.to[across], {stretch: s.stretch, obstacle: box.index});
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
        // The rest of a split port leg (splitLegs): its jog has no length yet, so that side does not
        // limit it, and it would rather stay on its port's line.
        var legs = self.legs.get(c), legStart = !!legs && legs.start && i === 2, legEnd = !!legs && legs.end && i + 4 === n;
        if (!legStart) limitBy(farA, i - 1 === 0 ? portStub : innerStub, i - 1 === 0 ? hardPortStub : hardInnerStub);
        if (!legEnd) limitBy(farB, i + 2 === n - 1 ? portStub : innerStub, i + 2 === n - 1 ? hardPortStub : hardInnerStub);
        r.stubs = [[a[along], legStart ? 0 : farA > r.pos ? 1 : -1], [b[along], legEnd ? 0 : farB > r.pos ? 1 : -1]];
        r.legStart = legStart;
        r.legEnd = legEnd;
        var leg = legStart || legEnd;
        var zShape = leg || (farA < r.pos) !== (farB < r.pos);
        r.uShape = !zShape;
        // The obstacles beside the run. The clearance applies across only.
        var beside = self.obstaclesAlong(along, r.a0, r.a1);
        for (var q = 0; q < beside.length; ++q) {
          var box = obstacles[beside[q]], o0 = boxPos(box, along), o1 = o0 + boxDim(box, along);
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
        r.desired = zShape && !leg ? 0.5 * (lo + hi) : r.pos;
        if (self._stableLanes) {
          var pk = self.previousRun(c, axis, r.a0, r.a1, r.index, r.pos);
          r.previous = pk < 0 ? NaN : lastRuns.get(c)[pk].anchor;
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
        // The jog of a split port leg stays a stub out from its port; the run past it is what slides.
        var jog = !!legs && ((legs.start && i === 1) || (legs.end && i + 3 === n));
        if (jog || self.userRoutes.has(c) || self.passFixed.has(c)) { // it stays: others keep clear of it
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
      this.neighborsStale[axis] = true;
      return;
    }

    // Runs next to a shared source (or destination) port, on the same line, form one item: they share a
    // trunk. Every run of an item shares one port: a run next to both its ports (the middle of a plain
    // elbow) joins one trunk or the other, so that runs of connections that share no port are not
    // chained into one item (and drawn on top of each other).
    var nr = runs.length, parent = iota(nr), common = new Array(nr);
    var keyOf = function(p) { return lround(p[0] * 2) + "," + lround(p[1] * 2); };
    var bySource = new Map(), byDestination = new Map();
    var join = function(map, key, i) {
      var atPort = map.get(key);
      if (!atPort) map.set(key, atPort = []);
      atPort.forEach(function(other) {
        if (Math.abs(runs[other].pos - runs[i].pos) >= 0.5) return;
        var a = find(parent, i), b = find(parent, other);
        if (a === b || common[a].indexOf(key) < 0 || common[b].indexOf(key) < 0) return;
        var shared = common[a].filter(function(k) { return common[b].indexOf(k) >= 0; });
        unite(parent, a, b);
        common[find(parent, a)] = shared;
      });
      atPort.push(i);
    };
    for (i = 0; i < nr; ++i) {
      var rp = runs[i].connection.path;
      common[i] = [];
      if (runs[i].fixed) continue;
      // Kept apart: a source and a destination at the same point are not one port.
      if (runs[i].index === 1 || runs[i].legStart) common[i].push("s" + keyOf(rp[0]));
      if (runs[i].index + 3 === rp.length || runs[i].legEnd) common[i].push("d" + keyOf(rp[rp.length - 1]));
    }
    for (i = 0; i < nr; ++i) {
      if (runs[i].fixed) continue;
      common[i].forEach(function(key) { join(key[0] === "s" ? bySource : byDestination, key, i); });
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
      // The ports the item's runs share (a fixed run: its connection's), which runs of other items at
      // the same ports may share a line with.
      var cp = r.connection.path;
      if (r.fixed) item.ends.push("s" + keyOf(cp[0]), "d" + keyOf(cp[cp.length - 1]));
      else common[root].forEach(function(key) { if (item.ends.indexOf(key) < 0) item.ends.push(key); });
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
      var q, s;
      for (q = 0; q < item.stubs.length; ++q) {
        s = item.stubs[q];
        if (s[1] > 0 && s[0] > other.a0 + EPSILON && s[0] < other.a1 - EPSILON) count++;
      }
      for (q = 0; q < other.stubs.length; ++q) {
        s = other.stubs[q];
        if (s[1] < 0 && s[0] > item.a0 + EPSILON && s[0] < item.a1 - EPSILON) count++;
      }
      return count;
    };
    // The pairs [first, second] that keep at least a lane spacing apart, second after first.
    var constraints = [];
    var hardLos = items.map(function(item) { return item.hardLo; }), hardHis = items.map(function(item) { return item.hardHi; });
    // Places every item for the constraints, as near its desired place as they allow and within lo and
    // hi where they leave room (see placeLanes), then within its hard limits: where the lane spacing
    // and those cannot both be kept, the hard limits win (the springs then share the room, spreadLanes()).
    // Returns the places before the hard limits.
    var place = function(lo, hi) {
      var y = placeLanes({desired: items.map(function(item) { return item.desired; }), lo: lo, hi: hi,
        fixed: items.map(function(item) { return item.fixed; }), constraints: constraints, gap: spacing});
      items.forEach(function(item, i) { item.y = clamp(y[i], item.hardLo, item.hardHi); });
      return y;
    };
    // How far past its hard limits the lane spacing pushed the farthest item.
    var excess = function(y) {
      var worst = 0;
      items.forEach(function(item, i) { worst = Math.max(worst, item.hardLo - y[i], y[i] - item.hardHi); });
      return worst;
    };
    // Pairs that must be a lane apart, found as the lanes spread (the set only grows, so this ends).
    var conflicts = new Uint8Array(candidates.length); // by candidate
    // Orders every group of conflicting items by lanes: interval coloring (first fit by start along)
    // puts runs that do not conflict on a shared lane; lanes go in the order their runs already sit.
    // The fallback for when the crossing-based order needs more lanes than there is room for.
    var byLanes = false;
    var sortedConflicts = function() {
      return candidates.filter(function(_, k) { return conflicts[k]; }); // in (i, j) order, as they are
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
    // How far `order` (items, smaller across first) overshoots the hard limits when each item of the
    // `pairs` comes at least a lane after those before it: each item as low as it may go, after its
    // predecessors. `worst` is the first item that overshoots, `tight` the predecessor that pushed it.
    var overshoot = function(order, pairs) {
      var rank = new Array(ni), before = new Array(ni), y = new Array(ni), over = 0, worst = -1, tight = -1;
      order.forEach(function(k, r) { rank[k] = r; });
      pairs.forEach(function(p) {
        var first = rank[p[0]] < rank[p[1]] ? p[0] : p[1], second = first === p[0] ? p[1] : p[0];
        (before[second] || (before[second] = [])).push(first);
      });
      order.forEach(function(k) {
        var v = items[k].hardLo, from = -1;
        (before[k] || []).forEach(function(j) { if (y[j] + spacing > v) v = y[j] + spacing, from = j; });
        y[k] = v;
        var o = v - items[k].hardHi;
        if (o > 1e-3) {
          over += o;
          if (worst < 0) worst = k, tight = from;
        }
      });
      return {over: over, worst: worst, tight: tight};
    };
    // The order the crossings prefer can be one no placement fits: say two runs both before a fixed
    // stub when only one of them has room on that side. Then the run that pushed the first one past
    // its limit moves to just after it (or that one to just before it), while that lessens the
    // overshoot.
    var repairOrder = function(order, pairs) {
      var current = overshoot(order, pairs);
      for (var step = 0; step < 4 * ni && current.over > 1e-3 && current.tight >= 0; ++step) {
        var worst = current.worst, tight = current.tight, best = null, bestOrder = null;
        [[tight, worst, 1], [worst, tight, 0]].forEach(function(move) {
          var next = order.filter(function(k) { return k !== move[0]; });
          next.splice(next.indexOf(move[1]) + move[2], 0, move[0]);
          var e = overshoot(next, pairs);
          if (!best || e.over < best.over) best = e, bestOrder = next;
        });
        if (best.over >= current.over - 1e-3) break;
        order = bestOrder;
        current = best;
      }
      return order;
    };
    for (var outer = 0; outer < 8; ++outer) {
      var added = false;
      for (k = 0; k < candidates.length; ++k) {
        if (!conflicts[k] && Math.abs(items[candidates[k][0]].y - items[candidates[k][1]].y) < spacing - 1e-2) {
          conflicts[k] = 1;
          added = true;
        }
      }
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
      var order = repairOrder(iota(ni).sort(function(a, b) {
        return score[b] - score[a] || items[a].desired - items[b].desired || items[a].pos - items[b].pos || a - b;
      }), pairs);
      var rank = new Array(ni);
      for (k = 0; k < ni; ++k) rank[order[k]] = k;
      constraints = pairs.map(function(p) { return rank[p[0]] < rank[p[1]] ? [p[0], p[1]] : [p[1], p[0]]; });
      constraints.sort(function(a, b) { return rank[a[0]] - rank[b[0]] || rank[a[1]] - rank[b[1]]; });
      if (byLanes) orientByLanes();
      var placed = place(hardLos, hardHis);
      if (!byLanes && excess(placed) > 1e-2) { // no room in that order: fall back to lanes
        byLanes = true;
        orientByLanes();
        place(hardLos, hardHis);
      }
    }

    // The anchors (the places before the even spread, spreadLanes()) are what the next layout starts
    // from (stableLanes()).
    items.forEach(function(item) { item.anchor = item.y; });

    // Motion: item.y is now each item's target. Where the runs are shown comes from the last layout (and
    // the steps since, stepLanes()) when they move over time; otherwise they go straight there.
    var lanes = items.map(function(item) {
      var lane = {runs: [], memory: [], target: item.y, shown: item.y, velocity: 0, hardLo: item.hardLo, hardHi: item.hardHi,
        a0: item.a0, a1: item.a1, nearRuns: null, nearNodes: null, fixed: item.fixed,
        lo: item.lo, hi: item.hi, desired: item.desired, uShape: item.uShape, // for spreadLanes()
        gap: spacing, // how far it keeps from conflicting runs (less where the springs share a channel)
        ends: item.ends, // the ports all its runs share
        owners: item.runs.map(function(ri) { return runs[ri].connection; })}; // fixed runs' too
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
    var reverted = new Set();
    prior.forEach(function(old, connection) {
      var signsBefore = segmentSigns(old), signsAfter = segmentSigns(connection.path), flipped = false;
      for (var k = 0; k < signsBefore.length; ++k) if (signsBefore[k] * signsAfter[k] < 0) flipped = true;
      if (flipped || self.nodeHits(connection.path) > self.nodeHits(old)) {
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
    this.neighborsStale[axis] = true;
  }
};

// Lane placement. Each run's place across is a variable; the router asks for every variable to be as
// near its desired place as may be, every constrained pair a lane apart, and each variable within its
// limits: a small quadratic program, solved exactly below.

var HEAVY = 1e6; // the weight of a variable that should not move
var SPREAD_STIFFNESS = 30; // the spreading springs' strength, against each lane's pull of 1 to its place

// The places y nearest the desired ones (minimizing Σ weight·(y − desired)²) with y[right] − y[left] ≥ gap
// for each constraint [left, right, gap]: VPSC (Dwyer, Marriott and Stuckey, "Fast node overlap
// removal", 2005). `order` lists the variables so that every constraint goes forward in it. Variables
// held together by tight constraints form blocks that move as one, each to its best place; a block is
// split where it holds a part in that would rather move off (a negative Lagrange multiplier), until no
// block does. `warm`, if given, marks the constraints that were tight in a like problem: the blocks
// start from those, and it is left marking the ones tight now.
function vpsc(desired, weight, cons, order, warm) {
  var n = desired.length, m = cons.length, i, k;
  var ins = [], outs = [], block = new Array(n), offset = new Array(n).fill(0);
  var active = new Array(m).fill(false), lm = new Array(m).fill(0);
  for (i = 0; i < n; ++i) {
    ins.push([]);
    outs.push([]);
    block[i] = {vars: [i], posn: desired[i], sum: weight[i], at: weight[i] * desired[i]};
  }
  for (k = 0; k < m; ++k) {
    outs[cons[k][0]].push(k);
    ins[cons[k][1]].push(k);
  }
  var posn = function(v) { return block[v].posn + offset[v]; };
  // A block's best place: Σ weight·(desired − offset) / Σ weight over its variables.
  var update = function(b) {
    var sum = 0, at = 0;
    b.vars.forEach(function(v) { sum += weight[v]; at += weight[v] * (desired[v] - offset[v]); });
    b.sum = sum;
    b.at = at;
    b.posn = at / sum;
  };
  var violation = function(k) { return posn(cons[k][0]) + cons[k][2] - posn(cons[k][1]); };
  // Joins v's block to the block across v's most violated incoming constraint, while there is one.
  var mergeAt = function(v) {
    var list = ins[v];
    for (;;) {
      var best = -1, most = 1e-9;
      for (var q = 0; q < list.length; ++q) {
        var c = list[q];
        if (active[c]) continue;
        var u = cons[c][0], from = block[u], into = block[v];
        if (from === into) continue;
        var x = from.posn + offset[u] + cons[c][2] - (into.posn + offset[v]);
        if (x > most) most = x, best = c;
      }
      if (best < 0) return;
      merge(best);
    }
  };
  var satisfied = function() {
    for (var k = 0; k < m; ++k) {
      if (!active[k] && block[cons[k][0]] !== block[cons[k][1]] && violation(k) > 1e-6) return false;
    }
    return true;
  };
  var satisfy = function() {
    for (var pass = 0; pass < n + 2; ++pass) {
      order.forEach(mergeAt);
      if (satisfied()) return;
    }
  };
  // The Lagrange multipliers of the active constraints of v's block, through the tree they form.
  var dfdv = function(v, via) {
    var d = weight[v] * (posn(v) - desired[v]);
    var list = outs[v], q, k;
    for (q = 0; q < list.length; ++q) if (active[k = list[q]] && k !== via) d += lm[k] = dfdv(cons[k][1], k);
    list = ins[v];
    for (q = 0; q < list.length; ++q) if (active[k = list[q]] && k !== via) d -= lm[k] = -dfdv(cons[k][0], k);
    return d;
  };
  // Joins the blocks across constraint k, which becomes tight.
  var merge = function(k) {
    var l = cons[k][0], r = cons[k][1], from = block[l], into = block[r], shift = offset[r] - cons[k][2] - offset[l];
    if (from.vars.length > into.vars.length) from = block[r], into = block[l], shift = -shift; // move the smaller
    from.vars.forEach(function(u) {
      offset[u] += shift;
      block[u] = into;
      into.vars.push(u);
      into.sum += weight[u];
      into.at += weight[u] * (desired[u] - offset[u]);
    });
    into.posn = into.at / into.sum;
    active[k] = true;
  };
  if (warm) for (k = 0; k < m; ++k) if (warm[k] && block[cons[k][0]] !== block[cons[k][1]]) merge(k);
  satisfy();
  for (var iteration = 0; iteration < 4 * n + 10; ++iteration) {
    // Each block splits at its most negative multiplier, if it has one.
    var seen = new Set(), splits = [];
    order.forEach(function(v) {
      var b = block[v];
      if (seen.has(b)) return;
      seen.add(b);
      dfdv(b.vars[0], -1);
      var split = -1, least = -1e-6;
      for (var i = 0; i < b.vars.length; ++i) {
        for (var q = 0, list = ins[b.vars[i]]; q < list.length; ++q) {
          if (active[list[q]] && lm[list[q]] < least) least = lm[list[q]], split = list[q];
        }
      }
      if (split >= 0) splits.push(split);
    });
    if (!splits.length) break;
    splits.forEach(function(split) {
      active[split] = false;
      var old = block[cons[split][0]], left = {vars: [], posn: 0, sum: 0, at: 0}, stack = [cons[split][0]];
      while (stack.length) {
        var v = stack.pop();
        if (block[v] !== old) continue;
        block[v] = left;
        left.vars.push(v);
        outs[v].forEach(function(c) { if (active[c]) stack.push(cons[c][1]); });
        ins[v].forEach(function(c) { if (active[c]) stack.push(cons[c][0]); });
      }
      old.vars = old.vars.filter(function(v) { return block[v] === old; });
      update(left);
      update(old);
    });
    satisfy();
  }
  if (warm) for (k = 0; k < m; ++k) warm[k] = active[k];
  var y = new Array(n);
  for (i = 0; i < n; ++i) y[i] = posn(i);
  // A safety net for rounding: any constraint still short is pushed out, half each way.
  for (var sweep = 0; sweep < 20; ++sweep) {
    var worst = 0;
    for (k = 0; k < m; ++k) {
      var short = y[cons[k][0]] + cons[k][2] - y[cons[k][1]];
      if (short <= 1e-6) continue;
      worst = Math.max(worst, short);
      y[cons[k][0]] -= 0.5 * short;
      y[cons[k][1]] += 0.5 * short;
    }
    if (worst <= 1e-6) break;
  }
  return y;
}

// An order of n variables in which every constraint [left, right] goes forward (any left over by a
// cycle come last).
function topoOrder(n, cons) {
  var indegree = new Array(n).fill(0), outs = [], order = [], i;
  for (i = 0; i < n; ++i) outs.push([]);
  cons.forEach(function(c) { outs[c[0]].push(c[1]); indegree[c[1]]++; });
  for (i = 0; i < n; ++i) if (indegree[i] === 0) order.push(i);
  for (var h = 0; h < order.length; ++h) {
    outs[order[h]].forEach(function(j) { if (--indegree[j] === 0) order.push(j); });
  }
  if (order.length < n) {
    var placed = new Set(order);
    for (i = 0; i < n; ++i) if (!placed.has(i)) order.push(i);
  }
  return order;
}

// Places lanes: o.desired, o.lo, o.hi and o.fixed give each variable's desired place, limits and
// whether it may move; each pair [first, second] of o.constraints keeps second at least o.gap after
// first (they must not form a cycle). Each variable comes as near its desired place as that allows,
// within its limits where the gaps leave room (where they do not, the gaps win). The groups of
// variables linked by constraints are placed apart, each exactly in one step (vpsc). Returns the places.
function placeLanes(o) {
  var n = o.desired.length, y = new Array(n), group = iota(n), groups = new Map(), i;
  // A fixed variable never moves, so a gap to it is only a limit on the other: the groups do not join
  // through it (fixed runs, such as port stubs, would otherwise chain most of a layout into one group).
  var lo = o.lo.slice(), hi = o.hi.slice(), constraints = [];
  o.constraints.forEach(function(c) {
    var a = c[0], b = c[1];
    if (o.fixed[a] && o.fixed[b]) return;
    if (o.fixed[a]) lo[b] = Math.max(lo[b], o.desired[a] + o.gap);
    else if (o.fixed[b]) hi[a] = Math.min(hi[a], o.desired[b] - o.gap);
    else constraints.push(c);
  });
  constraints.forEach(function(c) { unite(group, c[0], c[1]); });
  for (i = 0; i < n; ++i) {
    var root = find(group, i);
    if (!groups.has(root)) groups.set(root, {vars: [], cons: []});
    groups.get(root).vars.push(i);
  }
  constraints.forEach(function(c) { groups.get(find(group, c[0])).cons.push(c); });
  groups.forEach(function(g) {
    var vars = g.vars, m = vars.length, local = new Map(), j;
    if (m === 1) {
      var v = vars[0];
      // Between limits that leave no room (fixed runs a lane each side, too close), the middle.
      y[v] = o.fixed[v] ? o.desired[v] : lo[v] > hi[v] ? 0.5 * (lo[v] + hi[v]) : clamp(o.desired[v], lo[v], hi[v]);
      return;
    }
    vars.forEach(function(v, j) { local.set(v, j); });
    var fixed = vars.map(function(v) { return !!o.fixed[v]; });
    // The gaps, then the limits: each variable lies between two heavy ones of its own at its limits
    // (heavy rather than fixed: limits the gaps leave no room for give way).
    var cons = g.cons.map(function(c) { return [local.get(c[0]), local.get(c[1]), o.gap]; });
    var limits = [], weight = fixed.map(function(f) { return f ? HEAVY : 1; });
    for (j = 0; j < m; ++j) {
      if (fixed[j]) continue;
      cons.push([m + limits.length, j, 0], [j, m + limits.length + 1, 0]);
      limits.push(lo[vars[j]], hi[vars[j]]);
      weight.push(HEAVY, HEAVY);
    }
    var desired = vars.map(function(v) { return o.desired[v]; }).concat(limits);
    var x = vpsc(desired, weight, cons, topoOrder(m + limits.length, cons), null);
    vars.forEach(function(v, j) { y[v] = x[j]; });
  });
  return y;
}

// Keeps the shown places of `items` a lane apart (or the smaller gap either keeps) for every pair (ordered by where they are shown,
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
      var a = items[i], b = items[j], gap = Math.min(a.gap === undefined ? spacing : a.gap, b.gap === undefined ? spacing : b.gap);
      var violation = a.shown + gap - b.shown;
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
