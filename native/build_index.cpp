// multimodal-engine offline index builder
//
// Usage:
//   build_index build <pedestrian|bicycle|car> <osm.pbf> <out.bin>   (writes v2)
//   build_index convert <in.bin> <out.bin>                           (v1/v2 -> v2)
//   build_index check <index.bin>                                    (CCH vs Dijkstra)
//   build_index golden <index.bin> <count>                           (distances for wasm cross-check)
//
// Format: see mme_format.h (v2 = ND-renumbered nodes + varint sections).

#include "mme_format.h"

#include <routingkit/osm_simple.h>
#include <routingkit/nested_dissection.h>
#include <routingkit/customizable_contraction_hierarchy.h>
#include <routingkit/inverse_vector.h>
#include <routingkit/constants.h>
#include <routingkit/timer.h>

#include <fstream>
#include <iostream>
#include <queue>
#include <random>
#include <string>
#include <vector>

using namespace RoutingKit;
using namespace std;
using mme::Index;

enum Profile : uint32_t { PED = 0, BIKE = 1, CAR = 2 };

static void save_v2(const string& path, const Index& renumbered) {
	auto bytes = mme::encode_v2(renumbered);
	ofstream f(path, ios::binary);
	if (!f) throw runtime_error("cannot open " + path + " for writing");
	f.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
	cerr << "index: " << path << " (" << bytes.size() << " bytes)" << endl;
}

static Index load_any(const string& path) {
	ifstream f(path, ios::binary | ios::ate);
	if (!f) throw runtime_error("cannot open " + path);
	size_t size = f.tellg();
	f.seekg(0);
	vector<uint8_t> buf(size);
	f.read(reinterpret_cast<char*>(buf.data()), size);
	if (!f) throw runtime_error("read failed");
	return mme::decode(buf.data(), buf.size());
}

static void log_msg(const string& msg) { cerr << msg << endl; }

static int cmd_build(const string& profile_name, const string& pbf, const string& out) {
	Index ix;
	long long t = -get_micro_time();
	if (profile_name == "pedestrian") {
		ix.profile = PED;
		auto g = simple_load_osm_pedestrian_routing_graph_from_pbf(pbf, log_msg);
		ix.first_out = std::move(g.first_out); ix.head = std::move(g.head);
		ix.geo_distance = std::move(g.geo_distance);
		ix.latitude = std::move(g.latitude); ix.longitude = std::move(g.longitude);
	} else if (profile_name == "bicycle") {
		ix.profile = BIKE;
		auto g = simple_load_osm_bicycle_routing_graph_from_pbf(pbf, log_msg);
		ix.first_out = std::move(g.first_out); ix.head = std::move(g.head);
		ix.geo_distance = std::move(g.geo_distance);
		ix.latitude = std::move(g.latitude); ix.longitude = std::move(g.longitude);
		ix.comfort = std::move(g.arc_comfort_level);
	} else if (profile_name == "car") {
		ix.profile = CAR;
		auto g = simple_load_osm_car_routing_graph_from_pbf(pbf, log_msg);
		ix.first_out = std::move(g.first_out); ix.head = std::move(g.head);
		ix.geo_distance = std::move(g.geo_distance);
		ix.travel_time = std::move(g.travel_time);
		ix.latitude = std::move(g.latitude); ix.longitude = std::move(g.longitude);
		if (!g.forbidden_turn_from_arc.empty())
			cerr << "note: " << g.forbidden_turn_from_arc.size()
			     << " forbidden turns present in OSM data are not modeled in v1 (free-flow CCH)" << endl;
	} else {
		cerr << "unknown profile: " << profile_name << endl;
		return 1;
	}
	t += get_micro_time();
	cerr << "graph: " << ix.node_count() << " nodes, " << ix.arc_count()
	     << " arcs, loaded in " << t / 1000 << " ms" << endl;

	t = -get_micro_time();
	auto tail = invert_inverse_vector(ix.first_out);
	ix.order = compute_nested_node_dissection_order_using_inertial_flow(
		ix.node_count(), tail, ix.head, ix.latitude, ix.longitude);
	t += get_micro_time();
	cerr << "nd_order: " << t / 1000 << " ms" << endl;

	save_v2(out, mme::renumber_by_order(ix));
	return 0;
}

static int cmd_convert(const string& in, const string& out) {
	Index ix = load_any(in);
	bool identity = true;
	for (unsigned i = 0; i < ix.node_count() && identity; ++i) identity = ix.order[i] == i;
	save_v2(out, identity ? ix : mme::renumber_by_order(ix));
	return 0;
}

// Reference Dijkstra over the CSR graph for correctness checking.
static vector<unsigned> dijkstra(const Index& ix, const vector<unsigned>& w, unsigned s) {
	vector<unsigned> dist(ix.node_count(), inf_weight);
	priority_queue<pair<unsigned, unsigned>, vector<pair<unsigned, unsigned>>, greater<>> q;
	dist[s] = 0;
	q.push({0, s});
	while (!q.empty()) {
		auto [d, u] = q.top(); q.pop();
		if (d != dist[u]) continue;
		for (unsigned a = ix.first_out[u]; a < ix.first_out[u + 1]; ++a) {
			unsigned v = ix.head[a], nd = d + w[a];
			if (nd < dist[v]) { dist[v] = nd; q.push({nd, v}); }
		}
	}
	return dist;
}

static int cmd_check(const string& path) {
	Index ix = load_any(path);
	cerr << "loaded profile=" << ix.profile << " nodes=" << ix.node_count()
	     << " arcs=" << ix.arc_count() << endl;

	long long t = -get_micro_time();
	auto tail = invert_inverse_vector(ix.first_out);
	CustomizableContractionHierarchy cch(ix.order, tail, ix.head);
	t += get_micro_time();
	cerr << "cch_build: " << t / 1000 << " ms (" << cch.cch_arc_count() << " cch arcs)" << endl;

	const vector<unsigned>& w = ix.travel_time.empty() ? ix.geo_distance : ix.travel_time;
	t = -get_micro_time();
	CustomizableContractionHierarchyMetric metric(cch, w);
	metric.customize();
	t += get_micro_time();
	cerr << "customize: " << t / 1000 << " ms" << endl;

	CustomizableContractionHierarchyQuery query(metric);
	mt19937 rng(42);
	unsigned mismatches = 0;
	long long qtime = 0;
	const unsigned N = 30;
	for (unsigned i = 0; i < N; ++i) {
		unsigned s = rng() % ix.node_count(), d = rng() % ix.node_count();
		long long qt = -get_micro_time();
		unsigned got = query.reset().add_source(s).add_target(d).run().get_distance();
		qt += get_micro_time();
		qtime += qt;
		unsigned want = dijkstra(ix, w, s)[d];
		if (got != want) {
			++mismatches;
			cerr << "MISMATCH " << s << "->" << d << " cch=" << got << " dijkstra=" << want << endl;
		}
	}
	cerr << "queries: " << N << ", avg " << qtime / N << " musec, mismatches: " << mismatches << endl;
	return mismatches == 0 ? 0 : 1;
}

// Print native CCH distances for deterministic pairs, for wasm cross-checking.
static int cmd_golden(const string& path, unsigned count) {
	Index ix = load_any(path);
	auto tail = invert_inverse_vector(ix.first_out);
	CustomizableContractionHierarchy cch(ix.order, tail, ix.head);
	const vector<unsigned>& w = ix.travel_time.empty() ? ix.geo_distance : ix.travel_time;
	CustomizableContractionHierarchyMetric metric(cch, w);
	metric.customize();
	CustomizableContractionHierarchyQuery query(metric);
	unsigned n = ix.node_count();
	for (unsigned i = 1; i <= count; ++i) {
		unsigned s = (i * 2654435761u) % n, d = (i * 40503u + 12345u) % n;
		unsigned dist = query.reset().add_source(s).add_target(d).run().get_distance();
		cout << s << " " << d << " " << dist << "\n";
	}
	return 0;
}

int main(int argc, char* argv[]) {
	try {
		vector<string> args(argv + 1, argv + argc);
		if (args.size() == 4 && args[0] == "build") return cmd_build(args[1], args[2], args[3]);
		if (args.size() == 3 && args[0] == "convert") return cmd_convert(args[1], args[2]);
		if (args.size() == 2 && args[0] == "check") return cmd_check(args[1]);
		if (args.size() == 3 && args[0] == "golden") return cmd_golden(args[1], stoul(args[2]));
		cerr << "usage:\n  " << argv[0] << " build <pedestrian|bicycle|car> <osm.pbf> <out.bin>\n  "
		     << argv[0] << " convert <in.bin> <out.bin>\n  "
		     << argv[0] << " check <index.bin>\n  "
		     << argv[0] << " golden <index.bin> <count>" << endl;
		return 1;
	} catch (exception& e) {
		cerr << "error: " << e.what() << endl;
		return 1;
	}
}
