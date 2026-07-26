// P0.1 wasm-side benchmark: node ts/bench.mjs <engine.mjs> <index.bin> [golden.txt]
import { readFileSync } from 'node:fs';

const [engineModulePath, indexPath, goldenPath] = process.argv.slice(2);
const { default: createEngine } = await import('./' + engineModulePath);
const Module = await createEngine();

const bytes = readFileSync(indexPath);
console.log(`index file: ${(bytes.length / 1e6).toFixed(1)} MB`);

let t = performance.now();
const engine = new Module.Engine(bytes);
console.log(`load+decode+cch_build: ${(performance.now() - t).toFixed(0)} ms`);
const n = engine.nodeCount();
console.log(`graph: ${n} nodes, ${engine.arcCount()} arcs, profile ${engine.profile()}`);

// Base weights (what native `golden` uses): geo_distance, or travel_time for car.
const base = engine.profile() === 2
  ? new Uint32Array(engine.travelTimeView())
  : new Uint32Array(engine.geoDistanceView());
t = performance.now();
engine.customize(base);
console.log(`customize(base): ${(performance.now() - t).toFixed(0)} ms`);

if (goldenPath) {
  const golden = readFileSync(goldenPath, 'utf8').trim().split('\n').map(l => l.split(' ').map(Number));
  let mismatches = 0;
  t = performance.now();
  for (const [s, d, want] of golden) {
    const got = engine.distance(s, d);
    if (got !== want) mismatches++;
  }
  const avg = (performance.now() - t) / golden.length;
  console.log(`golden: ${golden.length} pairs, avg ${(avg * 1000).toFixed(0)} µs/query, mismatches: ${mismatches}`);
}

// Re-customize with walking-time weights (the "speed slider" path).
const dist = new Uint32Array(engine.geoDistanceView());
const weights = new Uint32Array(dist.length);
for (let i = 0; i < dist.length; i++) weights[i] = Math.max(1, Math.round(dist[i] / 1.4));
t = performance.now();
engine.customize(weights);
console.log(`re-customize(walk 1.4 m/s): ${(performance.now() - t).toFixed(0)} ms`);

// one-to-many: 3000 pinned targets (Swiss-scale stop count magnitude), 20 sources
const targets = new Uint32Array(Array.from({ length: Math.min(3000, n) }, (_, i) => (i * 2654435761) % n));
t = performance.now();
engine.pinTargets(targets);
console.log(`pinTargets(${targets.length}): ${(performance.now() - t).toFixed(0)} ms`);
t = performance.now();
for (let i = 0; i < 20; i++) engine.sourceToPinned((i * 40503 + 7) % n);
console.log(`sourceToPinned x20: avg ${((performance.now() - t) / 20).toFixed(1)} ms`);

// isochrone sweep: 30-minute walking budget from one seed
t = performance.now();
const sweep = new Uint32Array(engine.sweep(new Uint32Array([n >> 1]), new Uint32Array([0]), 1800));
const reached = sweep.reduce((acc, x) => acc + (x !== engine.infWeight() ? 1 : 0), 0);
console.log(`sweep(30min walk): ${reached} nodes reached in ${(performance.now() - t).toFixed(0)} ms`);

console.log(`wasm heap: ${(Module.wasmMemory.buffer.byteLength / 1e6).toFixed(0)} MB`);
