// libavoid (through libavoid-js, WebAssembly) behind the few calls the experiments make of a router: the
// same obstacles (each node with its port stubs, and four walls), the same ports, clearance and lane spacing.
import {AvoidLib} from "libavoid-js";
import {portBox, portPosition} from "../../src/index.js";
import {SPACING} from "./graphs.mjs";

await AvoidLib.load();
const A = AvoidLib.getInstance();
const pinOf = (kind, port) => (kind === "input" ? 100 : 200) + port;

export class Libavoid {
  constructor(g, {bend = 2 * SPACING, nudge = SPACING, crossing = 0, trunks = false, legs = false, unify = false} = {}) {
    this.g = g;
    const r = this.router = new A.Router(A.RouterFlag.OrthogonalRouting), P = A.RoutingParameter, O = A.RoutingOption;
    r.setRoutingParameter(P.shapeBufferDistance, SPACING);
    r.setRoutingParameter(P.idealNudgingDistance, nudge);
    r.setRoutingParameter(P.segmentPenalty, bend);
    r.setRoutingParameter(P.crossingPenalty, crossing);
    // The defaults here are those that did best: libavoid's own, but for the unifying step (on by default),
    // which can take seconds (measure.mjs unify). With trunks, wires of one port may share a line, as in our router; with legs, port legs are nudged, too.
    r.setRoutingOption(O.nudgeSharedPathsWithCommonEndPoint, !trunks);
    r.setRoutingOption(O.nudgeOrthogonalSegmentsConnectedToShapes, legs);
    r.setRoutingOption(O.performUnifyingNudgingPreprocessingStep, unify);
    const [w, h] = g.box, t = 100, b0 = SPACING;
    // The walls stand a clearance out, since libavoid grows them by it: wires may come up to the box's edge.
    for (const b of [[-t, -t, w + 2 * t, t - b0], [-t, h + b0, w + 2 * t, t], [-t, 0, t - b0, h], [w + b0, 0, t, h]]) r.addShape({x: b[0], y: b[1], width: b[2], height: b[3]});
    this.shapes = new Map(g.nodes.map(n => {
      const box = portBox(n), shape = r.addShape(box);
      for (const [kind, count, y, dir] of [["input", n.inputs, 0, A.ConnDirFlag.ConnDirUp], ["output", n.outputs, 1, A.ConnDirFlag.ConnDirDown]]) {
        for (let k = 0; k < count; ++k) shape.addPin({classId: pinOf(kind, k), x: (portPosition(n, kind, k)[0] - box.x) / box.width, y, directions: dir}).setExclusive(false);
      }
      return [n, shape];
    }));
    this.wires = g.links.map(l => r.addConnector({shape: this.shapes.get(l.source), pin: pinOf("output", l.sourcePort)}, {shape: this.shapes.get(l.target), pin: pinOf("input", l.targetPort)}));
    this.at = new Map(g.nodes.map(n => [n, [n.x, n.y]]));
  }
  route() {
    for (const n of this.g.nodes) {
      const [x, y] = this.at.get(n);
      if (x === n.x && y === n.y) continue;
      this.router.moveShape(this.shapes.get(n), portBox(n));
      this.at.set(n, [n.x, n.y]);
    }
    this.router.processTransaction();
    this.g.links.forEach((l, i) => {
      l.path = this.wires[i].displayRoute().map(p => [p.x, p.y]);
      l.from = portPosition(l.source, "output", l.sourcePort);
      l.to = portPosition(l.target, "input", l.targetPort);
    });
  }
  delete() { this.router.delete(); }
}
