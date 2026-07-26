// Minimal end-to-end example on the bundled Monaco index:
// load → customize (walking speed) → snap → point-to-point → path → isochrone.
// Usage: node examples/demo.mjs
import { readFileSync } from 'node:fs';
import createEngine from '../dist/engine.mjs';

const Module = await createEngine();
const engine = new Module.Engine(readFileSync(new URL('../data/monaco-pedestrian.bin', import.meta.url)));
console.log(`loaded: ${engine.nodeCount()} nodes, ${engine.arcCount()} arcs`);

// Weights are whatever you want them to be — that's the point of CCH.
// Here: geo distance / 1.4 m/s = walking seconds. customize() takes ~ms,
// so per-user weights (slower walker, avoid hills via comfortView, …) are
// runtime decisions, not preprocessing decisions.
const walkSeconds = Uint32Array.from(
  new Uint32Array(engine.geoDistanceView()),
  (d) => Math.max(1, Math.round(d / 1.4)),
);
engine.customize(walkSeconds);

// Casino de Monte-Carlo → Port Hercule
const s = engine.snap(43.7392, 7.4282, 300);
const t = engine.snap(43.7346, 7.4264, 300);
const seconds = engine.distance(s, t);
console.log(`walk ${(seconds / 60).toFixed(1)} min (${seconds} s)`);

const path = new Uint32Array(engine.nodePath(s, t));
const first = engine.nodePosition(path[0]);
console.log(`path: ${path.length} nodes, starts at ${first.lat.toFixed(5)}, ${first.lon.toFixed(5)}`);

// 10-minute isochrone: arrival seconds for EVERY node (infWeight = unreached).
const arrivals = new Uint32Array(engine.sweep(new Uint32Array([s]), new Uint32Array([0]), 600));
const reached = arrivals.filter((x) => x !== engine.infWeight()).length;
console.log(`10-min isochrone: ${reached}/${engine.nodeCount()} nodes reachable`);
