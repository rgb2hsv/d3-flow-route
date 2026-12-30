# d3-flow-route

Force-directed layout and orthogonal wire routing for dataflow graphs: graphs whose nodes are rectangles with input ports along the top and output ports along the bottom, and whose links run from an output port down to an input port.

d3-flow-route is built on [d3-force](https://github.com/d3/d3-force). It includes everything d3-force has (the simulation and its forces) and adds:

* **Layout forces for port graphs:** springs between ports that turn links to point down the flow, buoyancy that floats sources up and sinks down, and walls that keep nodes and their ports inside a region.
* **An orthogonal router** that draws each link as horizontal and vertical runs around the nodes, spreads parallel runs into lanes, lets links from one port share a trunk, and keeps routes stable while the layout moves.

[![A port graph laid out and routed by d3-flow-route: sources at the top, sinks at the bottom, and every wire drawn as horizontal and vertical runs between them](./examples/port-graph.png)](https://rgb2hsv.github.io/d3-flow-route/examples/port-graph.html)

[Try the interactive demo](https://rgb2hsv.github.io/d3-flow-route/examples/port-graph.html) ([source](./examples/port-graph.html)). Add nodes with the + button (click, or drag one into place), drag nodes, pin or unpin a node with the pin that shows when you hover it (dragged and added nodes start pinned), drag a wire's run to reroute it by hand, drag from a port to a port of the other kind (an output to an input, or back) to connect them, click a wire or node to select it (Shift-, Ctrl- or Cmd-click to select several, and click the background to clear them), delete the selected nodes and wires with the Delete button or key, Shift-drag empty space to pan the view and scroll to zoom it, hover a wire or port to highlight it, switch the flow between top-down and left-right, and tune the settle time, lane spacing and lane spread. The [documentation page](https://rgb2hsv.github.io/d3-flow-route/) explains how the layout and the router work, with figures and a lane playground.

The paper [Auto-Routing for Force-Directed Dataflow Graphs](./paper/main.pdf) (PDF, [source](./paper)) explains how the forces and the router work, and measures them against [libavoid](https://github.com/mjwybrow/adaptagrams).

## Quick start

d3-flow-route is an ES module with three dependencies: [d3-dispatch](https://github.com/d3/d3-dispatch), [d3-quadtree](https://github.com/d3/d3-quadtree) and [d3-timer](https://github.com/d3/d3-timer).

```js
import {
  forceSimulation, forceManyBody, forceCollide,
  forcePortLink, forceBuoyancy, forceBox,
  orthogonalRouter, routePortLinks
} from "d3-flow-route";

// A node is centered at (x, y), is width × height, and has inputs input ports along its top and
// outputs output ports along its bottom, each sticking out portLength. Give a node flow: "right" to
// put its inputs on its left side and its outputs on its right, for a graph that reads left to right.
const nodes = [
  {id: "a", width: 80, height: 30, inputs: 0, outputs: 2, portLength: 10},
  {id: "b", width: 80, height: 30, inputs: 1, outputs: 1, portLength: 10},
  {id: "c", width: 80, height: 30, inputs: 2, outputs: 0, portLength: 10}
];

// A link runs from output port sourcePort of its source to input port targetPort of its target.
const links = [
  {source: "a", sourcePort: 0, target: "b", targetPort: 0},
  {source: "a", sourcePort: 1, target: "c", targetPort: 0},
  {source: "b", sourcePort: 0, target: "c", targetPort: 1}
];

const box = forceBox(0, 0, width, height).margin(20);
const router = orthogonalRouter().bounds(box.extent());

const simulation = forceSimulation(nodes)
    .force("charge", forceManyBody().strength(-500))
    .force("collide", forceCollide(d => Math.hypot(d.width, d.height) / 2 + 12))
    .force("link", forcePortLink(links).id(d => d.id).distance(50))
    .force("buoyancy", forceBuoyancy())
    .force("box", box); // last

// Route when the graph changes (here, when the layout comes to rest, and in a drag's end handler),
// not on every tick; while nodes move, draw the wires however suits (the example draws placeholders).
// The router remembers its last routing: only the wires near what moved are routed and laid out again.
function reroute() {
  routePortLinks(router, nodes, links); // sets each link.path: [[x, y], …]
  draw();
}
simulation.on("tick", draw).on("end", reroute);
```

Draw each link as a polyline through *link*.path.

## API reference

For **forceSimulation**, **forceLink**, **forceManyBody**, **forceCollide**, **forceCenter**, **forceX**, **forceY** and **forceRadial**, see the [d3-force documentation](https://d3js.org/d3-force). They work the same here.

### Ports

**portPosition**(*node*, *type*, *index*) returns the [*x*, *y*] position of a node's input port (*type* "input") or output port (*type* "output") at *index*: ports are spaced evenly along the node's top (inputs) or bottom (outputs) edge, at the end of a stub *node*.portLength (default 0) long. When *node*.flow is "right", the data flows left to right instead: inputs are spaced down the node's left edge and outputs down its right edge.

**flowsRight**(*node*) returns whether *node*.flow is "right". **flowDirection**(*node*) returns the way wires leave the node's outputs: "east" when it flows right, otherwise "south".

**nodeBox**(*node*) returns the node's rectangle, {x, y, width, height}, with *x* and *y* its top-left corner.

**portBox**(*node*) returns the node's rectangle extended by its port stubs: up by *node*.portLength when it has inputs, and down when it has outputs (left and right when it flows right). The router uses these as obstacles, so wires keep clear of ports too.

**routePortLinks**(*router*, *nodes*, *links*) sets the router's obstacles to the nodes' port boxes, sets each link's *from* and *to* to its ports and its *direction* to its source's flowDirection, and routes the links. It returns what *router*.route returns.

### Forces

**forcePortLink**(*links*) is a spring between each link's ports, like [forceLink](https://d3js.org/d3-force/link) with the same *id*, *strength*, *distance* (default 30) and *iterations*. It adds a turning term: *link*.angleStrength(*strength*) (default 0.1) turns each link toward *link*.direction(*direction*) (default: the source's flow, [0, 1] down or [1, 0] right). A distance or direction accessor that returns null keeps the link's length or heading as it is when the force is initialized.

**forceBuoyancy**() pulls each node along *buoyancy*.angle(*angle*) (default null: along each node's flow, down or right) with *buoyancy*.strength(*strength*) (default 1) times the node's buoyancy: 1 sinks, 0 is neutral and −1 floats. By default a node's buoyancy is *node*.buoyancy if set; otherwise sources (no inputs) float and sinks (no outputs) sink, balanced: along each direction the sources' lift in all equals the sinks' pull, each pulling 1 on average, so a graph with more of one than the other does not drift. *buoyancy*.balanced(false) has every source float −1 and every sink sink 1 instead.

**forceBox**(*x0*, *y0*, *x1*, *y1*) keeps each node inside the box: its rectangle, its port stubs (on the sides its flow puts them) and *box*.margin(*margin*) (default 0) around them. Leave a margin of about two router border spacings so wires have room to pass between nodes and the walls. The walls also push nearby nodes away, falling off with the cube of the distance (*box*.strength, default 1000; *box*.distanceMin, default 10). *box*.clamp(false) keeps only the push. *box*.extent() returns [[*x0*, *y0*], [*x1*, *y1*]]. Add this force last, so it sees the velocities the other forces left.

### Router

**orthogonalRouter**() returns a router. It routes connections, objects with {from, to, direction, path}, where *direction* ("south", "north", "east" or "west") is the way the wire leaves *from* and enters *to*. *router*.route(*connections*) sets each connection's *path*.

**Obstacles and bounds**

* *router*.obstacles(*boxes*) sets the boxes, {x, y, width, height}, that routes go around.
* *router*.bounds([[*x0*, *y0*], [*x1*, *y1*]]) keeps routes inside a region: its edges act as obstacles. Pass the box force's extent. null (the default) means no bounds.
* *router*.borderSpacing(*spacing*) sets the clearance kept from obstacles and the length of port stubs (default 10).

**Routing**

* Each route is found with an A* search over horizontal and vertical runs, preferring fewer bends.
* *router*.evaluate(*from*, *to*, *direction*[, *costly*]) searches one route. *costly* lists regions, {axis, a0, a1, lo, hi, weight}, where a run along *axis* (0: x, 1: y) lying across between *lo* and *hi* costs *weight* times its length between *a0* and *a1* on top of its length, so the search prefers another channel.
* *router*.route(*connections*) returns false, and leaves the paths as they are, when nothing it depends on has changed. A connection whose *from* or *to* is not a finite point (say, from a node whose position is not set) gets an empty *path*, and an obstacle not at a finite place or of a finite size is ignored; the rest are routed as usual.
* *router*.routeMemory(*memory*) keeps each route's bends while they still fit, so routes don't flip as nodes move (on by default).
* *router*.shortcutPeriod(*seconds*) sets how often a remembered route with more than two bends is searched again (default 1, and after *router*.invalidate()). The new route replaces it when it is shorter by more than two border spacings, so detours the layout no longer needs don't linger. Infinity turns this off.
* *router*.optimizePeriod(*seconds*) re-optimizes routes at most this often while the layout moves (default 0: every route).
* *router*.invalidate() makes the next route() recompute everything, laying out every lane again. The lane settings (*laneSpacing*, *laneSpread*, *laneCapture*, *nodeGap* and the rest) call it when they change, so a new setting reaches every wire at the next route(). Without it, route() searches again only the connections whose ports moved or that a moved obstacle comes near, and lays out again only the lanes near them, so routing after one node moves is cheap and the wires far from it stay as they were.

**Lanes**

* *router*.separateLanes(*separate*) turns lane separation on or off (on by default). Runs are centered in their channels, runs of different connections are spread into lanes, and connections from one port share a trunk (runs of connections that share no port never do).
* *router*.laneSpacing(*spacing*) sets the minimum gap between lanes (default: the border spacing).
* *router*.laneSpread(*factor*) spreads runs that share a channel evenly, this many lane spacings apart where there is room (default 2). A U-shaped run that wraps around a node stays against it.
* *router*.laneCapture(*factor*) sets how near, in lane spacings, neighboring runs must lie for a spring to join them (default 3). A spring fades from full strength at the spread to nothing at this distance. 0 turns the springs off.
* *router*.nodeGap(*distance*) sets how far the spread pushes runs off the nodes beside them, in pixels from the obstacle's edge (default: the border spacing). Set it to the spread gap to space runs as far from nodes as from each other.
* Lanes are first placed by solving for them: each run comes as close to where it wants to be (centered in its channel, or where it was) as keeping every nearby run of another connection a lane spacing away allows. This is solved exactly with the VPSC algorithm (Dwyer, Marriott and Stuckey). A run's limits weigh in very heavily rather than as constraints, so where a channel is too narrow, the lane spacing wins and the run is clamped to its limits afterward. Placement runs in rounds, up to eight, since spreading the lanes can bring new runs within a lane spacing of each other. Runs that never move, such as port stubs, only limit the runs beside them, so the problem breaks into small independent groups. The springs described above then nudge the lanes evenly apart.
* The even spread comes from springs. A sweep through the runs along x, then one through the runs along y, then the runs along x again (their ends have moved), joins every two lanes that become neighbors across, within *laneCapture* lane spacings, with a spring that would like them *laneSpread* spacings apart, pushing or pulling. A spring's strength grows with how far the two runs lie alongside each other, saturating (half strength over the spread's length, nearly full over a long way), so a neighbor that only touches a run barely pushes it, and fades to nothing as its runs start farther apart, so the spread changes smoothly as runs drift through the capture distance. The nodes' edges join the sweep too, so runs are pushed off the nodes beside them out to *nodeGap*; a spring to a node edge, or to a run that never moves such as a port stub, only pushes. Each lane is also pulled weakly to where the solver put it, never passes its neighbors, never comes nearer a node than it was, and never passes the far end of a segment beside it (which would bend that segment backward). Two lanes a spring joins never come nearer than they were or half a lane spacing, whichever is less: the sweep builds a graph, not a chain, so a run with more neighbors on one side is pushed harder from it, and would otherwise be pressed onto the run on its other side. The springs are solved by projected Gauss-Seidel: each lane in turn moves to the balance of its springs. A group of lanes in a wide channel comes out evenly at the spread. In a channel too narrow for them, the springs are squeezed between the walls and share the room evenly, closer than a lane, instead of the lanes in the middle keeping a lane apart while those at the edges stack on top of each other. Runs that share a port get no spring, since they may share a line. The spread is applied once, to the layout the router chose; the layouts it compares (with and without split legs, and the crowding re-search) are compared before spreading.
* Runs along x and runs along y are spread alike. A port's leg (a path's first or last run) lies on its port's line; where a long one runs less than a lane spacing from another connection's run, it is split a border spacing out from the port, and the rest of it slides into a lane like any other run, leaving a short jog by the port. The router tries the layout without splits, with every crowded leg split, and with only the legs whose connections came out less crowded (each trial lays out only the connections near the split legs), and keeps the least crowded of these. Bends count against a layout, a quarter of a lane spacing squared each, so a split that barely helps is not worth its two bends.
* Where runs are still less than a lane spacing apart, the connections there are searched again with those spots costly to run along (see *router*.evaluate), so a wire may take a roomier channel, and the lanes are laid out again. The new layout is kept, and its routes remembered, only when it is less crowded.
* *router*.stableLanes(*stable*) keeps a run where it was while it still may (on by default), but never farther out around a node than the router placed it.

**Lane motion**

While the layout moves, runs can glide to their new places as springs instead of jumping there.

* *router*.laneMotion(true) turns this on. *router*.stepLanes(*seconds*, *connections*) advances it, and returns whether any run is still moving.
* *router*.laneFrequency(*omega*) sets the springs' natural frequency (default 8 rad/s).
* *router*.laneDamping(*zeta*) sets their damping ratio (default 1, critically damped).
* *router*.laneAcceleration(*a*) caps how fast a run accelerates (default 300 lane spacings/s²).
* *router*.nodeSpringStrength(*strength*) and *router*.nodeSpringLength(*length*) set the node springs that push moving runs off nodes closer than *length* (default 4, and the border spacing).

**User routes**

* *router*.setUserRoute(*connection*, *path*) keeps a hand-drawn route. Its stubs follow the ports as nodes move, as long as they still fit. *router*.clearUserRoute(*connection*) drops it.
* **moveSegment**(*path*, *k*, *delta*, *stub*) slides run *k* of *path* across by *delta*, in place. Its neighbors stretch, and a port's stub keeps *stub* of its length at the port. Use it to let users drag a wire's run.

**Debugging**

* *router*.debugSprings(true) makes the router report its springs, and *router*.springList() returns them.
* Each spring is {kind, from, to, stretch}. A "lane" spring joins a run to the run of another connection. A "node" spring joins a run to the edge of the obstacle it pushes off; its *obstacle* is that obstacle's index in *router*.obstacles(). Springs are only reported where the two things they join lie alongside each other.

**Helpers**

* **tidyPath**(*path*) removes repeated and collinear points from a path, in place.
* **segmentIntersectsBox**(*a*, *b*, *box*) returns whether the segment from *a* to *b* crosses *box*.

## Development

```bash
pnpm install
```

```bash
pnpm test
```

```bash
pnpm lint
```

`pnpm run prepublishOnly` builds `dist/d3-flow-route.mjs`, `dist/d3-flow-route.min.mjs`, `dist/d3-flow-route.js` and `dist/d3-flow-route.min.js`. The UMD builds extend the global `d3`.

## Credits

d3-flow-route is a fork of [d3-force](https://github.com/d3/d3-force) by Mike Bostock. Its port graph forces and router are modeled on a dataflow graph system's force layout and avoidance routing. It is released under the [ISC license](./LICENSE).
