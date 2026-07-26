// Verifies the WASM engine against native golden distances and exercises
// the full API surface on the Monaco indexes.
// Usage: node ts/test.mjs <profile> <index.bin> <golden.txt>
import { readFileSync } from 'node:fs';
import createEngine from '../dist/engine.mjs';

const [profileName, indexPath, goldenPath] = process.argv.slice(2);
const Module = await createEngine();

const t0 = performance.now();
const engine = new Module.Engine(readFileSync(indexPath));
const tLoad = performance.now() - t0;

const n = engine.nodeCount();
const m = engine.arcCount();
console.log(`[${profileName}] loaded: ${n} nodes, ${m} arcs, load+cch_build ${tLoad.toFixed(1)} ms`);

// Customize with the same base weights the native golden run uses:
// travel_time for car, geo_distance otherwise.
const weights =
  engine.profile() === 2 ? new Uint32Array(engine.travelTimeView())
                         : new Uint32Array(engine.geoDistanceView());
const t1 = performance.now();
engine.customize(weights);
console.log(`[${profileName}] customize: ${(performance.now() - t1).toFixed(1)} ms`);

// --- golden distance comparison ---
const golden = readFileSync(goldenPath, 'utf8').trim().split('\n')
  .map(l => l.split(' ').map(Number));
let mismatches = 0;
const t2 = performance.now();
for (const [s, d, want] of golden) {
  const got = engine.distance(s, d);
  if (got !== want) { mismatches++; console.error(`MISMATCH ${s}->${d}: wasm=${got} native=${want}`); }
}
const qAvg = (performance.now() - t2) / golden.length;
console.log(`[${profileName}] golden: ${golden.length} pairs, avg ${(qAvg * 1000).toFixed(0)} µs/query, mismatches: ${mismatches}`);

// --- one-to-many / many-to-one consistency ---
const targets = new Uint32Array(Array.from({ length: 50 }, (_, i) => (i * 97 + 11) % n));
engine.pinTargets(targets);
const source = 3 % n;
const oneToMany = new Uint32Array(engine.sourceToPinned(source));
let otmMismatch = 0;
for (let i = 0; i < targets.length; i += 10) {
  const direct = engine.distance(source, targets[i]);
  if (direct !== oneToMany[i]) otmMismatch++;
}
console.log(`[${profileName}] oneToMany: ${targets.length} targets, spot-check mismatches: ${otmMismatch}`);

engine.pinSources(targets);
const manyToOne = new Uint32Array(engine.pinnedToTarget(source));
let mtoMismatch = 0;
for (let i = 0; i < targets.length; i += 10) {
  const direct = engine.distance(targets[i], source);
  if (direct !== manyToOne[i]) mtoMismatch++;
}
console.log(`[${profileName}] manyToOne: spot-check mismatches: ${mtoMismatch}`);

// --- snap + path + sweep smoke ---
const pos = engine.nodePosition(0);
const snapped = engine.snap(pos.lat, pos.lon, 100);
const path = new Uint32Array(engine.nodePath(golden[0][0], golden[0][1]));
const t3 = performance.now();
const sweepResult = new Uint32Array(engine.sweep(
  new Uint32Array([source]), new Uint32Array([0]), 600));
const tSweep = performance.now() - t3;
const reached = sweepResult.filter(x => x !== engine.infWeight()).length;
console.log(`[${profileName}] snap(node0)=${snapped}, path_len=${path.length}, sweep(600): ${reached}/${n} nodes reached in ${tSweep.toFixed(1)} ms`);

const ok = mismatches === 0 && otmMismatch === 0 && mtoMismatch === 0 && snapped === 0;
console.log(`[${profileName}] ${ok ? 'PASS' : 'FAIL'}`);
process.exit(ok ? 0 : 1);
