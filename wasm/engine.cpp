// multimodal-engine WASM runtime: CCH street engine over an MME1 index.
//
// Loads a prebuilt index (graph + ND order), rebuilds the CCH topology at
// load time (RoutingKit's supported persistence model), and exposes:
//   customize(weights)         — per-user metric, weights computed in JS
//   snap(lat, lon, radius)     — coordinate -> node
//   distance/path(s, t)        — point-to-point
//   pinTargets + sourceToPinned — one-to-many (access: origin -> stops)
//   pinSources + pinnedToTarget — many-to-one (egress: stops -> destination)
//   sweep(seeds, costs, budget) — bounded multi-source Dijkstra arrival grid
// Weights are opaque u32 (must be <= 2^31-1); unit policy lives in JS.

#include "../native/mme_format.h"

#include <routingkit/customizable_contraction_hierarchy.h>
#include <routingkit/geo_position_to_node.h>
#include <routingkit/inverse_vector.h>
#include <routingkit/constants.h>

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <queue>
#include <stdexcept>
#include <vector>

using namespace RoutingKit;
using namespace emscripten;

static const uint32_t MAGIC = 0x314D4D45u;

class Engine {
public:
	explicit Engine(const val& indexBytes) {
		std::vector<uint8_t> buf = convertJSArrayToNumberVector<uint8_t>(indexBytes);
		mme::Index ix = mme::decode(buf.data(), buf.size());
		buf.clear(); buf.shrink_to_fit();
		profile_ = ix.profile;
		first_out = std::move(ix.first_out);
		head = std::move(ix.head);
		geo_distance = std::move(ix.geo_distance);
		travel_time = std::move(ix.travel_time);
		comfort.assign(ix.comfort.begin(), ix.comfort.end());
		latitude = std::move(ix.latitude);
		longitude = std::move(ix.longitude);
		order = std::move(ix.order);
		auto tail = invert_inverse_vector(first_out);
		cch = std::make_unique<CustomizableContractionHierarchy>(order, tail, head);
		buildConnectedSnapper();
	}

	// Connectivity-aware snapping. Nearest-node snapping lands many real-world
	// coordinates (large train stations, platform polygons, private paths) on
	// tiny OSM fragments that are disconnected from the walkable/road network,
	// so any route from there is empty. We restrict snapping to the largest
	// weakly-connected component: build a GeoPositionToNode over only its nodes
	// and map the subset index back to the real node id.
	void buildConnectedSnapper() {
		unsigned n = nodeCount();
		std::vector<unsigned> parent(n);
		for (unsigned i = 0; i < n; ++i) parent[i] = i;
		auto find = [&](unsigned x) {
			while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; }
			return x;
		};
		for (unsigned u = 0; u < n; ++u)
			for (unsigned a = first_out[u]; a < first_out[u + 1]; ++a) {
				unsigned ru = find(u), rv = find(head[a]);
				if (ru != rv) parent[ru] = rv;
			}
		std::vector<unsigned> compSize(n, 0);
		for (unsigned i = 0; i < n; ++i) compSize[find(i)]++;
		unsigned bestRoot = 0, best = 0;
		for (unsigned i = 0; i < n; ++i) if (compSize[i] > best) { best = compSize[i]; bestRoot = i; }
		std::vector<float> lat, lon;
		comp_node_.clear();
		comp_node_.reserve(best); lat.reserve(best); lon.reserve(best);
		for (unsigned i = 0; i < n; ++i)
			if (find(i) == bestRoot) { comp_node_.push_back(i); lat.push_back(latitude[i]); lon.push_back(longitude[i]); }
		conn_snapper_ = GeoPositionToNode(lat, lon);
		largest_component_ = best;
	}

	uint32_t largestComponent() const { return largest_component_; }

	uint32_t profile() const { return profile_; }
	uint32_t nodeCount() const { return first_out.size() - 1; }
	uint32_t arcCount() const { return head.size(); }
	uint32_t infWeight() const { return inf_weight; }

	// Zero-copy views into the arc attribute arrays so JS weight functions
	// can read them without duplicating memory.
	val geoDistanceView() { return val(typed_memory_view(geo_distance.size(), geo_distance.data())); }
	val travelTimeView() { return val(typed_memory_view(travel_time.size(), travel_time.data())); }
	val comfortView() { return val(typed_memory_view(comfort.size(), comfort.data())); }

	void customize(const val& weightsU32) {
		std::vector<unsigned> w = convertJSArrayToNumberVector<unsigned>(weightsU32);
		if (w.size() != arcCount()) throw std::runtime_error("weights length != arc count");
		for (unsigned& x : w) if (x > inf_weight) x = inf_weight;
		weights = std::move(w);
		metric = std::make_unique<CustomizableContractionHierarchyMetric>(*cch, weights);
		metric->customize();
		// Separate query objects: RoutingKit's reset() (used by p2p) clears
		// pinned targets/sources, so p2p and pinned ops must not share state.
		query = std::make_unique<CustomizableContractionHierarchyQuery>(*metric);
		pinned_query.reset();
	}

	int32_t snap(float lat, float lon, float radiusMeters) const {
		auto r = conn_snapper_.find_nearest_neighbor_within_radius(lat, lon, radiusMeters);
		return r.id == invalid_id ? -1 : static_cast<int32_t>(comp_node_[r.id]);
	}

	val nodePosition(uint32_t node) const {
		val o = val::object();
		o.set("lat", latitude.at(node));
		o.set("lon", longitude.at(node));
		return o;
	}

	uint32_t distance(uint32_t s, uint32_t t) {
		requireMetric();
		return query->reset().add_source(s).add_target(t).run().get_distance();
	}

	val nodePath(uint32_t s, uint32_t t) {
		requireMetric();
		query->reset().add_source(s).add_target(t).run();
		// Results live in member buffers: a typed_memory_view over a local
		// vector would dangle the moment this function returns (JS copies
		// from freed heap — intermittently wrong data).
		path_result = query->get_node_path();
		return val(typed_memory_view(path_result.size(), path_result.data()));
	}

	// --- one-to-many: pin the (stop) target set once, then query per origin ---
	void pinTargets(const val& targetsU32) {
		requireMetric();
		pinned_targets = convertJSArrayToNumberVector<unsigned>(targetsU32);
		pinned_query = std::make_unique<CustomizableContractionHierarchyQuery>(*metric);
		pinned_query->pin_targets(pinned_targets);
	}
	val sourceToPinned(uint32_t s) {
		requirePinned();
		otm_result = pinned_query->reset_source().add_source(s).run_to_pinned_targets().get_distances_to_targets();
		return val(typed_memory_view(otm_result.size(), otm_result.data()));
	}

	// --- many-to-one: pin the (stop) source set once, then query per destination ---
	void pinSources(const val& sourcesU32) {
		requireMetric();
		pinned_sources = convertJSArrayToNumberVector<unsigned>(sourcesU32);
		pinned_query = std::make_unique<CustomizableContractionHierarchyQuery>(*metric);
		pinned_query->pin_sources(pinned_sources);
	}
	val pinnedToTarget(uint32_t t) {
		requirePinned();
		otm_result = pinned_query->reset_target().add_target(t).run_to_pinned_sources().get_distances_to_sources();
		return val(typed_memory_view(otm_result.size(), otm_result.data()));
	}

	// Budget-bounded multi-source Dijkstra over the original graph.
	// seeds/costs are parallel arrays; returns per-node arrival cost
	// (inf_weight where unreached). Used for street-level isochrones.
	val sweep(const val& seedNodesU32, const val& seedCostsU32, uint32_t budget) {
		requireMetric();
		auto seeds = convertJSArrayToNumberVector<unsigned>(seedNodesU32);
		auto costs = convertJSArrayToNumberVector<unsigned>(seedCostsU32);
		if (seeds.size() != costs.size()) throw std::runtime_error("seeds/costs length mismatch");
		sweep_result.assign(nodeCount(), inf_weight);
		using QE = std::pair<unsigned, unsigned>;
		std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
		for (size_t i = 0; i < seeds.size(); ++i) {
			unsigned n = seeds[i], c = costs[i];
			if (n < nodeCount() && c <= budget && c < sweep_result[n]) {
				sweep_result[n] = c;
				q.push({c, n});
			}
		}
		while (!q.empty()) {
			auto [d, u] = q.top(); q.pop();
			if (d != sweep_result[u]) continue;
			for (unsigned a = first_out[u]; a < first_out[u + 1]; ++a) {
				unsigned v = head[a];
				unsigned nd = d + weights[a];
				if (nd <= budget && nd < sweep_result[v]) {
					sweep_result[v] = nd;
					q.push({nd, v});
				}
			}
		}
		return val(typed_memory_view(sweep_result.size(), sweep_result.data()));
	}

private:
	void requireMetric() const {
		if (!metric) throw std::runtime_error("call customize() first");
	}
	void requirePinned() const {
		if (!pinned_query) throw std::runtime_error("call pinTargets()/pinSources() first");
	}

	uint32_t profile_ = 0;
	std::vector<unsigned> first_out, head, geo_distance, travel_time, order;
	std::vector<uint8_t> comfort;
	std::vector<float> latitude, longitude;
	std::vector<unsigned> weights, pinned_targets, pinned_sources, sweep_result,
	                      otm_result, path_result;
	std::unique_ptr<CustomizableContractionHierarchy> cch;
	std::unique_ptr<CustomizableContractionHierarchyMetric> metric;
	std::unique_ptr<CustomizableContractionHierarchyQuery> query;        // p2p only
	std::unique_ptr<CustomizableContractionHierarchyQuery> pinned_query; // pinned ops only
	GeoPositionToNode conn_snapper_;      // snaps only into the largest component
	std::vector<unsigned> comp_node_;     // subset index -> real node id
	uint32_t largest_component_ = 0;
};

EMSCRIPTEN_BINDINGS(multimodal_engine) {
	class_<Engine>("Engine")
		.constructor<val>()
		.function("profile", &Engine::profile)
		.function("nodeCount", &Engine::nodeCount)
		.function("arcCount", &Engine::arcCount)
		.function("infWeight", &Engine::infWeight)
		.function("largestComponent", &Engine::largestComponent)
		.function("geoDistanceView", &Engine::geoDistanceView)
		.function("travelTimeView", &Engine::travelTimeView)
		.function("comfortView", &Engine::comfortView)
		.function("customize", &Engine::customize)
		.function("snap", &Engine::snap)
		.function("nodePosition", &Engine::nodePosition)
		.function("distance", &Engine::distance)
		.function("nodePath", &Engine::nodePath)
		.function("pinTargets", &Engine::pinTargets)
		.function("sourceToPinned", &Engine::sourceToPinned)
		.function("pinSources", &Engine::pinSources)
		.function("pinnedToTarget", &Engine::pinnedToTarget)
		.function("sweep", &Engine::sweep);
}
