# routingkit-wasm

[RoutingKit](https://github.com/RoutingKit/RoutingKit)'s **Customizable
Contraction Hierarchies** compiled to WebAssembly — a ~106 KB ES-module street
routing engine that runs in the browser (and Node), plus a compact street-index
format and the native builder that produces indexes from OpenStreetMap.

This is the street engine behind
[multimodal-routing](https://github.com/stprnvsh/multimodal-routing), a fully
client-side multimodal journey planner for Zürich — extracted here because it
is useful on its own.

## Why CCH (and not plain CH)

A classic Contraction Hierarchy bakes the edge weights into hours of
preprocessing. CCH splits that work: the expensive part (nested-dissection
order + hierarchy topology) depends only on the graph *shape* and is done once,
offline. The weights arrive later, at runtime, via `customize()` — which takes
**milliseconds to sub-second** even for a country. That makes per-user metrics
practical in the browser: a slower walking speed, an "avoid busy roads" comfort
weighting, live traffic — all just a new `Uint32Array` away.

```js
import createEngine from './dist/engine.mjs';

const Module = await createEngine();
const engine = new Module.Engine(bytes);          // decode index + rebuild CCH

// your metric, your rules: here geo distance → walking seconds at 1.4 m/s
const w = Uint32Array.from(new Uint32Array(engine.geoDistanceView()),
                           d => Math.max(1, Math.round(d / 1.4)));
engine.customize(w);

const s = engine.snap(43.7392, 7.4282, 300);      // lat, lon, radius m
const t = engine.snap(43.7346, 7.4264, 300);
engine.distance(s, t);                            // seconds, ~0.1 ms/query
```

Try it: `node examples/demo.mjs` (a small Monaco index ships in `data/`).

## Measured (Switzerland pedestrian graph, 2.74 M nodes / 6.8 M arcs, M-series Mac)

| | |
|---|---|
| index size | 28.4 MB raw / 21.0 MB gzipped |
| load + CCH rebuild (one-time) | 2.2 s |
| `customize()` | 0.58 s first / 0.39 s re-customize |
| point-to-point query | ~0.1 ms |
| one-to-many, 3 000 pinned targets | 6.9 ms |
| 30-min isochrone sweep | 83 ms |
| correctness | golden-exact vs native RoutingKit, all profiles |

## API

`new Module.Engine(bytes: Uint8Array)` decodes an index and rebuilds the CCH.

| method | what it does |
|---|---|
| `profile()` | 0 pedestrian · 1 bicycle · 2 car |
| `nodeCount()` / `arcCount()` / `largestComponent()` | graph stats |
| `geoDistanceView()` / `travelTimeView()` / `comfortView()` | per-arc base attributes as `Uint32Array` views into wasm memory (copy before deriving weights) |
| `customize(weights: Uint32Array)` | apply a metric (one u32 per arc, `< 2^31`) |
| `snap(lat, lon, radiusM)` | nearest graph node, `-1` if none in radius |
| `nodePosition(node)` | `{lat, lon}` |
| `distance(s, t)` | shortest-path cost, `infWeight()` if unreachable |
| `nodePath(s, t)` | node sequence of the shortest path (`Uint32Array`) |
| `pinTargets(nodes)` → `sourceToPinned(s)` | one-to-many to a pinned target set |
| `pinSources(nodes)` → `pinnedToTarget(t)` | many-to-one from a pinned source set |
| `sweep(seeds, seedCosts, budget)` | bounded multi-source sweep over the full graph — arrival cost per node (isochrones) |

Returned typed arrays are **views into wasm memory**: valid until the next
engine call, so copy (`new Uint32Array(view)`) anything you keep.

## Index format

Indexes store graph topology (varint degrees, zigzag head deltas), the
nested-dissection order (implicitly — nodes are renumbered by ND rank so the
CCH rebuilds with the identity order), per-arc attributes (varint), and 1e-6
fixed-point delta-coded coordinates. Monaco pedestrian ≈ 173 KB; Switzerland
pedestrian ≈ 28 MB. The engine decodes both the v1 and the compact v2 layout.

Build your own from any `.osm.pbf`:

```bash
# native builder (needs a native RoutingKit build — see native/build.sh)
./build/build_index build pedestrian region.osm.pbf region-pedestrian-v1.bin
./build/build_index convert region-pedestrian-v1.bin region-pedestrian.bin   # v2 packing
./build/build_index check   region-pedestrian.bin
./build/build_index golden  region-pedestrian.bin 100    # native golden pairs
```

Profiles: `pedestrian` and `bicycle` carry geo distance (+ comfort);
`car` carries OSM-model travel time.

## Building

Prebuilt `dist/engine.mjs` + `dist/engine.wasm` are committed — you only need
a toolchain to change the C++.

```bash
git clone https://github.com/RoutingKit/RoutingKit ../RoutingKit

# native builder (for making indexes)
(cd ../RoutingKit && make)
native/build.sh

# wasm engine (needs emscripten; RoutingKit archive must be em++-built with -sUSE_ZLIB=1)
wasm/build.sh
```

## Tests

```bash
test/run.sh          # golden-exact vs native, all three Monaco profiles
node test/bench.mjs dist/engine.mjs data/monaco-pedestrian.bin data/golden-pedestrian.txt
```

## Licenses

- RoutingKit is BSD-2-Clause (see `ROUTINGKIT_LICENSE`) and is statically
  linked into `dist/engine.wasm`.
- Monaco sample data © [OpenStreetMap](https://www.openstreetmap.org/copyright)
  contributors (ODbL).
