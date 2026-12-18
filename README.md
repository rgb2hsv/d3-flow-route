# d3-force

<a href="https://d3js.org"><img src="https://github.com/d3/d3/raw/main/docs/public/logo.svg" width="256" height="256"></a>

This module implements a [velocity Verlet](https://en.wikipedia.org/wiki/Verlet_integration) numerical integrator for simulating physical forces on particles. Force simulations can be used to visualize [networks](https://observablehq.com/@d3/force-directed-graph/2?intent=fork) and [hierarchies](https://observablehq.com/@d3/force-directed-tree?intent=fork), and to resolve [collisions](./d3-force/collide.md) as in [bubble charts](http://www.nytimes.com/interactive/2012/09/06/us/politics/convention-word-counts.html).

## Resources

* [Documentation](https://d3js.org/d3-force)
* [Examples](https://observablehq.com/@d3/-/collection/d3-force)
* [Releases](https://github.com/d3/d3-force/releases)
* [Getting help](https://d3js.org/community)


## Port graphs

Forces and a connection router for dataflow graphs whose nodes are rectangles with ports. A node is centered at (*x*, *y*) and is *width* × *height*; its *inputs* input ports sit evenly spaced along its top edge and its *outputs* output ports along its bottom edge, each sticking out *portLength* (default 0). Links run from an output port (*link*.sourcePort, an index into *link*.source's outputs) down to an input port (*link*.targetPort). See [examples/port-graph.html](./examples/port-graph.html).

```js
const simulation = d3.forceSimulation(nodes)
    .force("charge", d3.forceManyBody().strength(-500))
    .force("collide", d3.forceCollide(d => Math.hypot(d.width, d.height) / 2 + 12))
    .force("link", d3.forcePortLink(links).distance(50))
    .force("buoyancy", d3.forceBuoyancy())
    .force("box", d3.forceBox(0, 0, width, height)); // last

const router = d3.orthogonalRouter();
simulation.on("tick", () => {
  router.laneMotion(true).optimizePeriod(1);
  d3.routePortLinks(router, nodes, links); // sets link.path
  router.stepLanes(secondsSinceLastTick, links);
});
simulation.on("end", () => {
  router.laneMotion(false).optimizePeriod(0).invalidate();
  d3.routePortLinks(router, nodes, links);
});
```

**forcePortLink**(*links*) is a spring between each link's ports, like [forceLink](https://d3js.org/d3-force/link) with the same *id*, *strength*, *distance* and *iterations*, plus a turning term: *link*.angleStrength(*strength*) (default 0.1) turns each link toward *link*.direction(*direction*) (default [0, 1], down). A distance or direction accessor that returns null keeps the link's length or heading as it is when the force is initialized.

**forceBuoyancy**() pulls each node along *buoyancy*.angle(*angle*) (default π/2, down) with *buoyancy*.strength(*strength*) (default 1) times its buoyancy: 1 sinks, 0 is neutral, −1 floats. By default a node's buoyancy is *node*.buoyancy, or from its ports: sources (no inputs) float and sinks (no outputs) sink.

**forceBox**(*x0*, *y0*, *x1*, *y1*) keeps every node's rectangle, with its port stubs and *box*.margin(*margin*) (default 0) around it, inside the box, and its walls push nodes that come near them away (*box*.strength, default 1000, falling off with the cube of the distance; *box*.distanceMin, default 10). *box*.clamp(false) leaves only the push. Add it last.

**orthogonalRouter**() routes connections ({from, to, direction, path}) around the obstacles set by *router*.obstacles(*boxes*), and inside *router*.bounds([[*x0*, *y0*], [*x1*, *y1*]]) when set (its edges act as obstacles too: pass the box's extent, with a box margin of about two border spacings so wires have room at the edges), with an A* search over axis-aligned runs, then separates them: runs are centered in their channels, runs of different connections are spread into lanes at least *router*.laneSpacing() apart (default: *router*.borderSpacing(), 10) and evenly across their channel (*router*.laneSpread, default 2; a U-shaped run that wraps round a node stays against it), connections from one port share a trunk, and a run keeps its place while it may (*router*.stableLanes). With *router*.routeMemory (on by default) a route keeps its turns while it still fits, so routes do not flip as nodes move; every *router*.shortcutPeriod(*seconds*) (default 1, and after *router*.invalidate()) a remembered route with more than two turns is searched again and replaced when the new route is shorter by more than two border spacings, so detours the layout no longer needs do not linger. *router*.route(*connections*) returns false and does nothing when nothing changed. While the layout moves, *router*.laneMotion(true) and *router*.stepLanes(*seconds*, *connections*) glide runs to their places as springs (*router*.laneFrequency, default 8 rad/s; *router*.laneDamping, default 1, critically damped; *router*.laneAcceleration, default 300 lane spacings/s²), pushed off nodes closer than *router*.nodeSpringLength (default: the border spacing) by node springs (*router*.nodeSpringStrength, default 4), and *router*.optimizePeriod(*seconds*) re-optimizes at most that often. *router*.setUserRoute(*connection*, *path*) keeps a hand-drawn route (see **moveSegment**(*path*, *k*, *delta*, *stub*)); *router*.debugSprings(true) and *router*.springList() expose the routing springs for drawing: each ({kind, from, to, stretch}) joins a run to the run of another connection (kind "lane") or to the edge of the obstacle it pushes off (kind "node", with *obstacle* its index in *router*.obstacles()), where the two lie alongside each other.

**routePortLinks**(*router*, *nodes*, *links*) sets the router's obstacles to the nodes' rectangles with their ports and each link's ends from its ports, and routes the links. **portPosition**(*node*, *type*, *index*), **nodeBox**(*node*) and **portBox**(*node*) (the rectangle with its port stubs) give the geometry.
