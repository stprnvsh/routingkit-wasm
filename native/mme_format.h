// MME index format, shared between the native builder and the wasm engine.
//
// v2 ("minotor-grade" packing):
//   Nodes are renumbered by ND rank at build time, so the CCH order is the
//   identity permutation and is not stored at all. Adjacency and attributes
//   are varint streams; coordinates are 1e-6 fixed-point deltas.
//
// Layout (little-endian):
//   u32 magic 'MME1' tag | u32 version=2 | u32 profile | u32 node_count
//   u32 arc_count | u32 flags (bit0 travel_time, bit1 comfort)
//   varint[node_count]  out_degree            -> prefix-sum to first_out
//   zigzag[arc_count]   head - tail           (arcs grouped by tail, heads ascending)
//   varint[arc_count]   geo_distance (m)
//   varint[arc_count]   travel_time           (flag bit0)
//   u8    [arc_count]   comfort               (flag bit1)
//   zigzag[node_count]  delta round(lat*1e6)
//   zigzag[node_count]  delta round(lon*1e6)
//
// v1 (legacy flat u32 sections + explicit order array) is still readable.

#ifndef MME_FORMAT_H
#define MME_FORMAT_H

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace mme {

static const uint32_t MAGIC = 0x314D4D45u;

struct Index {
	uint32_t profile = 0;
	std::vector<unsigned> first_out, head, geo_distance, travel_time, order;
	std::vector<unsigned char> comfort;
	std::vector<float> latitude, longitude;
	unsigned node_count() const { return first_out.size() - 1; }
	unsigned arc_count() const { return head.size(); }
};

// --- varint primitives over a byte buffer ---

inline void put_varint(std::vector<uint8_t>& out, uint32_t v) {
	while (v >= 0x80u) { out.push_back(uint8_t(v) | 0x80u); v >>= 7; }
	out.push_back(uint8_t(v));
}

inline void put_zigzag(std::vector<uint8_t>& out, int64_t v) {
	put_varint(out, uint32_t((v << 1) ^ (v >> 63)));
}

struct Reader {
	const uint8_t* p;
	const uint8_t* end;
	uint32_t varint() {
		uint32_t v = 0;
		int shift = 0;
		while (true) {
			if (p >= end) throw std::runtime_error("truncated varint stream");
			uint8_t b = *p++;
			v |= uint32_t(b & 0x7Fu) << shift;
			if (!(b & 0x80u)) return v;
			shift += 7;
			if (shift > 31) throw std::runtime_error("varint overflow");
		}
	}
	int32_t zigzag() {
		uint32_t v = varint();
		return int32_t(v >> 1) ^ -int32_t(v & 1u);
	}
	void bytes(void* dst, size_t n) {
		if (size_t(end - p) < n) throw std::runtime_error("truncated section");
		std::memcpy(dst, p, n);
		p += n;
	}
};

// ---------------------------------------------------------------------------
// v3: like v2, plus
//   - flag bit2 set => "undirected" layout: symmetric arc pairs stored once as
//     edges (u < v, grouped by u, ascending v, chain-delta encoded), followed
//     by an exceptions section of leftover directed arcs. Both arc directions
//     are reconstructed at load; per-node adjacency re-sorted by head, which
//     reproduces the v2 arc ordering (node ids are identical to v2).
//   - adjacency heads are chain-delta encoded (first vs tail as zigzag, then
//     gaps as plain varints, since heads ascend within a node).
//   - coordinates quantized to 1e-5 degrees (~1.1 m, float32 parity).
//
// Layout v3 directed (flags bit2 = 0): as v2 but heads chain-delta, coords 1e-5.
// Layout v3 undirected (flags bit2 = 1):
//   varint edge_count E, varint directed_exception_count X
//   varint[node_count]  forward_degree (edges whose smaller endpoint is this node)
//   per node, per edge:  first: varint (v - u); then: varint gap from prev v
//   varint[E]            geo_distance
//   varint[E]            travel_time   (flag bit0)
//   u8    [E]            comfort       (flag bit1)
//   per exception arc (X times): varint tail, zigzag(head - tail), varint dist
//                                [+ varint travel_time][+ u8 comfort]
//   coords as v3 directed.
// ---------------------------------------------------------------------------

struct SectionStats {
	size_t degrees = 0, heads = 0, dist = 0, ttime = 0, comfort = 0,
	       coords = 0, exceptions = 0;
};

// --- v2 encode (expects an index already renumbered by ND rank; ix.order
//     is ignored and omitted) ---

inline std::vector<uint8_t> encode_v2(const Index& ix) {
	std::vector<uint8_t> out;
	out.reserve(size_t(ix.arc_count()) * 4 + ix.node_count() * 6 + 64);
	uint32_t flags = (ix.travel_time.empty() ? 0u : 1u) | (ix.comfort.empty() ? 0u : 2u);
	uint32_t header[6] = {MAGIC, 2u, ix.profile, ix.node_count(), ix.arc_count(), flags};
	out.resize(sizeof(header));
	std::memcpy(out.data(), header, sizeof(header));

	for (unsigned n = 0; n < ix.node_count(); ++n)
		put_varint(out, ix.first_out[n + 1] - ix.first_out[n]);
	for (unsigned n = 0; n < ix.node_count(); ++n)
		for (unsigned a = ix.first_out[n]; a < ix.first_out[n + 1]; ++a)
			put_zigzag(out, int64_t(ix.head[a]) - int64_t(n));
	for (unsigned a = 0; a < ix.arc_count(); ++a) put_varint(out, ix.geo_distance[a]);
	if (flags & 1u)
		for (unsigned a = 0; a < ix.arc_count(); ++a) put_varint(out, ix.travel_time[a]);
	if (flags & 2u)
		out.insert(out.end(), ix.comfort.begin(), ix.comfort.end());

	int64_t prev = 0;
	for (unsigned n = 0; n < ix.node_count(); ++n) {
		int64_t q = llroundf(ix.latitude[n] * 1e6f);
		put_zigzag(out, q - prev);
		prev = q;
	}
	prev = 0;
	for (unsigned n = 0; n < ix.node_count(); ++n) {
		int64_t q = llroundf(ix.longitude[n] * 1e6f);
		put_zigzag(out, q - prev);
		prev = q;
	}
	return out;
}

// --- decode (auto-detects v1/v2). v2 sets order = identity. ---

inline Index decode(const uint8_t* data, size_t size) {
	if (size < 24) throw std::runtime_error("index too small");
	uint32_t h[6];
	std::memcpy(h, data, sizeof(h));
	if (h[0] != MAGIC) throw std::runtime_error("bad magic");
	uint32_t version = h[1];
	Index ix;
	ix.profile = h[2];
	uint32_t n = h[3], m = h[4], flags = h[5];
	Reader r{data + 24, data + size};

	if (version == 1) {
		auto take_u32 = [&](std::vector<unsigned>& v, size_t count) {
			v.resize(count);
			r.bytes(v.data(), count * 4);
		};
		take_u32(ix.first_out, n + 1);
		take_u32(ix.head, m);
		take_u32(ix.geo_distance, m);
		if (flags & 1u) take_u32(ix.travel_time, m);
		if (flags & 2u) {
			size_t padded = (m + 3u) & ~3u;
			ix.comfort.resize(padded);
			r.bytes(ix.comfort.data(), padded);
			ix.comfort.resize(m);
		}
		ix.latitude.resize(n); r.bytes(ix.latitude.data(), n * 4);
		ix.longitude.resize(n); r.bytes(ix.longitude.data(), n * 4);
		take_u32(ix.order, n);
		return ix;
	}
	if (version != 2) throw std::runtime_error("unsupported version");

	ix.first_out.resize(n + 1);
	ix.first_out[0] = 0;
	for (uint32_t i = 0; i < n; ++i) ix.first_out[i + 1] = ix.first_out[i] + r.varint();
	if (ix.first_out[n] != m) throw std::runtime_error("degree/arc count mismatch");

	ix.head.resize(m);
	{
		size_t a = 0;
		for (uint32_t node = 0; node < n; ++node)
			for (uint32_t k = ix.first_out[node]; k < ix.first_out[node + 1]; ++k)
				ix.head[a++] = uint32_t(int64_t(node) + r.zigzag());
	}
	ix.geo_distance.resize(m);
	for (uint32_t a = 0; a < m; ++a) ix.geo_distance[a] = r.varint();
	if (flags & 1u) {
		ix.travel_time.resize(m);
		for (uint32_t a = 0; a < m; ++a) ix.travel_time[a] = r.varint();
	}
	if (flags & 2u) {
		ix.comfort.resize(m);
		r.bytes(ix.comfort.data(), m);
	}
	ix.latitude.resize(n);
	ix.longitude.resize(n);
	int64_t q = 0;
	for (uint32_t i = 0; i < n; ++i) { q += r.zigzag(); ix.latitude[i] = float(q) * 1e-6f; }
	q = 0;
	for (uint32_t i = 0; i < n; ++i) { q += r.zigzag(); ix.longitude[i] = float(q) * 1e-6f; }

	ix.order.resize(n);
	for (uint32_t i = 0; i < n; ++i) ix.order[i] = i; // identity: graph is ND-renumbered
	return ix;
}

// Renumber a v1-style index (arbitrary node ids + explicit ND order) so that
// node ids equal ND rank; heads re-sorted ascending per node for tight deltas.
inline Index renumber_by_order(const Index& in) {
	unsigned n = in.node_count();
	if (in.order.size() != n) throw std::runtime_error("missing ND order");
	std::vector<unsigned> rank(n);
	for (unsigned i = 0; i < n; ++i) rank[in.order[i]] = i;

	Index out;
	out.profile = in.profile;
	out.first_out.resize(n + 1);
	out.head.resize(in.arc_count());
	out.geo_distance.resize(in.arc_count());
	if (!in.travel_time.empty()) out.travel_time.resize(in.arc_count());
	if (!in.comfort.empty()) out.comfort.resize(in.arc_count());
	out.latitude.resize(n);
	out.longitude.resize(n);

	out.first_out[0] = 0;
	for (unsigned i = 0; i < n; ++i) {
		unsigned o = in.order[i];
		out.first_out[i + 1] = out.first_out[i] + (in.first_out[o + 1] - in.first_out[o]);
		out.latitude[i] = in.latitude[o];
		out.longitude[i] = in.longitude[o];
	}
	for (unsigned i = 0; i < n; ++i) {
		unsigned o = in.order[i];
		unsigned base = out.first_out[i];
		unsigned deg = in.first_out[o + 1] - in.first_out[o];
		// stable sort arcs of this node by new head id
		std::vector<unsigned> idx(deg);
		for (unsigned k = 0; k < deg; ++k) idx[k] = in.first_out[o] + k;
		std::sort(idx.begin(), idx.end(), [&](unsigned x, unsigned y) {
			return rank[in.head[x]] < rank[in.head[y]];
		});
		for (unsigned k = 0; k < deg; ++k) {
			unsigned a = idx[k];
			out.head[base + k] = rank[in.head[a]];
			out.geo_distance[base + k] = in.geo_distance[a];
			if (!in.travel_time.empty()) out.travel_time[base + k] = in.travel_time[a];
			if (!in.comfort.empty()) out.comfort[base + k] = in.comfort[a];
		}
	}
	// order omitted: identity by construction
	return out;
}

} // namespace mme

#endif
