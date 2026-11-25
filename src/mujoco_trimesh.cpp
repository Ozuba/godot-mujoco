#include "mujoco_trimesh.h"

#include <godot_cpp/templates/hash_map.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <map>
#include <mutex>
#include <unordered_map>

namespace godot_mujoco {

namespace {

struct V3 {
	double x, y, z;
	V3 operator+(const V3 &o) const { return { x + o.x, y + o.y, z + o.z }; }
	V3 operator-(const V3 &o) const { return { x - o.x, y - o.y, z - o.z }; }
	V3 operator*(double s) const { return { x * s, y * s, z * s }; }
	double dot(const V3 &o) const { return x * o.x + y * o.y + z * o.z; }
	V3 cross(const V3 &o) const { return { y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x }; }
	double length() const { return std::sqrt(dot(*this)); }
};

struct P2 {
	double x, y;
	bool operator<(const P2 &o) const { return x < o.x || (x == o.x && y < o.y); }
};

double cross2(const P2 &o, const P2 &a, const P2 &b) {
	return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

// Convex hull, counter-clockwise, collinear points removed (Andrew's monotone chain).
std::vector<P2> hull(std::vector<P2> pts) {
	std::sort(pts.begin(), pts.end());
	pts.erase(std::unique(pts.begin(), pts.end(), [](const P2 &a, const P2 &b) { return std::abs(a.x - b.x) < 1e-9 && std::abs(a.y - b.y) < 1e-9; }), pts.end());
	if (pts.size() < 3) {
		return pts;
	}
	std::vector<P2> h(2 * pts.size());
	size_t k = 0;
	for (size_t i = 0; i < pts.size(); i++) {
		while (k >= 2 && cross2(h[k - 2], h[k - 1], pts[i]) <= 1e-12) {
			k--;
		}
		h[k++] = pts[i];
	}
	for (size_t i = pts.size() - 1, t = k + 1; i > 0; i--) {
		while (k >= t && cross2(h[k - 2], h[k - 1], pts[i - 1]) <= 1e-12) {
			k--;
		}
		h[k++] = pts[i - 1];
	}
	h.resize(k - 1);
	return h;
}

double area(const std::vector<P2> &h) {
	double a = 0;
	for (size_t i = 0; i < h.size(); i++) {
		const P2 &p = h[i], &q = h[(i + 1) % h.size()];
		a += p.x * q.y - q.x * p.y;
	}
	return 0.5 * std::abs(a);
}

int64_t quant(double v, double step) {
	return (int64_t)std::llround(v / step);
}

struct Tri {
	V3 p[3];
	V3 n;
	double d;
};

} // namespace

TrimeshPieces trimesh_pieces_from_faces(const PackedVector3Array &p_faces, const Basis &p_basis, double p_thickness) {
	TrimeshPieces out;
	// Triangles grouped by plane: normal and offset quantized to 1e-4 (a tenth of a millimetre for offsets).
	std::map<std::array<int64_t, 4>, std::vector<Tri>> planes;
	for (int64_t i = 0; i + 2 < p_faces.size(); i += 3) {
		Tri t;
		for (int k = 0; k < 3; k++) {
			Vector3 v = p_basis.xform(p_faces[i + k]);
			t.p[k] = { v.x, v.y, v.z };
		}
		V3 n = (t.p[2] - t.p[0]).cross(t.p[1] - t.p[0]); // Godot's front faces wind clockwise
		double len = n.length();
		if (len < 1e-12) {
			continue; // degenerate
		}
		out.triangles++;
		t.n = n * (1.0 / len);
		t.d = t.n.dot(t.p[0]);
		planes[{ quant(t.n.x, 1e-4), quant(t.n.y, 1e-4), quant(t.n.z, 1e-4), quant(t.d, 1e-4) }].push_back(t);
	}
	for (auto &kv : planes) {
		std::vector<Tri> &tris = kv.second;
		V3 n = tris[0].n;
		double d = tris[0].d;
		V3 u = std::abs(n.x) < 0.9 ? V3{ 1, 0, 0 } : V3{ 0, 1, 0 };
		u = u - n * u.dot(n);
		u = u * (1.0 / u.length());
		V3 v = n.cross(u);
		// Polygons start as the triangles. Union-find over triangle ids; each root owns the original vertices
		// of everything merged into it, so neighbours are still found after collinear hull vertices drop out.
		size_t count = tris.size();
		std::vector<std::vector<P2>> poly(count);
		std::vector<double> poly_area(count);
		std::vector<int> parent(count);
		std::vector<std::vector<int64_t>> owned(count); // vertex keys
		std::unordered_map<int64_t, std::vector<int>> at_vertex;
		auto vkey = [](const P2 &p) { return quant(p.x, 1e-5) * 1000003LL ^ quant(p.y, 1e-5); };
		for (size_t i = 0; i < count; i++) {
			std::vector<P2> pts;
			for (int k = 0; k < 3; k++) {
				pts.push_back({ tris[i].p[k].dot(u), tris[i].p[k].dot(v) });
			}
			poly[i] = hull(pts);
			poly_area[i] = area(poly[i]);
			parent[i] = (int)i;
			for (const P2 &p : pts) {
				int64_t key = vkey(p);
				owned[i].push_back(key);
				at_vertex[key].push_back((int)i);
			}
		}
		std::function<int(int)> find = [&](int i) { return parent[i] == i ? i : (parent[i] = find(parent[i])); };
		std::vector<int> work;
		for (size_t i = 0; i < count; i++) {
			work.push_back((int)i);
		}
		while (!work.empty()) {
			int a = work.back();
			work.pop_back();
			if (find(a) != a) {
				continue;
			}
			bool merged = false;
			for (size_t ki = 0; ki < owned[a].size() && !merged; ki++) {
				for (int other : at_vertex[owned[a][ki]]) {
					int b = find(other);
					if (b == a) {
						continue;
					}
					// The union is convex (and the two don't overlap) exactly when its hull adds no area.
					std::vector<P2> pts = poly[a];
					pts.insert(pts.end(), poly[b].begin(), poly[b].end());
					std::vector<P2> h = hull(pts);
					double sum = poly_area[a] + poly_area[b];
					if (std::abs(area(h) - sum) > 1e-10 + 1e-7 * sum) {
						continue;
					}
					poly[a] = std::move(h);
					poly_area[a] = sum;
					parent[b] = a;
					owned[a].insert(owned[a].end(), owned[b].begin(), owned[b].end());
					owned[b].clear();
					poly[b].clear();
					merged = true;
					break;
				}
			}
			if (merged) {
				work.push_back(a);
			}
		}
		for (size_t i = 0; i < count; i++) {
			if (find((int)i) != (int)i || poly[i].size() < 3) {
				continue;
			}
			std::vector<float> verts;
			for (int side = 0; side < 2; side++) {
				double off = side == 0 ? d : d - p_thickness;
				for (const P2 &p : poly[i]) {
					V3 x = u * p.x + v * p.y + n * off;
					verts.insert(verts.end(), { (float)x.x, (float)x.y, (float)x.z });
				}
			}
			out.pieces.push_back(std::move(verts));
		}
	}
	return out;
}

std::shared_ptr<const TrimeshPieces> trimesh_pieces(const Ref<ConcavePolygonShape3D> &p_shape, const Basis &p_basis, double p_thickness) {
	static std::mutex mutex;
	static std::unordered_map<std::string, std::shared_ptr<const TrimeshPieces>> cache;
	PackedVector3Array faces = p_shape->get_faces();
	// Key: the face data (FNV-1a), the basis and the thickness. A shape edited in place gets a new key.
	uint64_t h = 1469598103934665603ULL;
	const uint8_t *bytes = reinterpret_cast<const uint8_t *>(faces.ptr());
	for (size_t i = 0; i < (size_t)faces.size() * sizeof(Vector3); i++) {
		h = (h ^ bytes[i]) * 1099511628211ULL;
	}
	char key[256];
	snprintf(key, sizeof(key), "%016llx/%lld/%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g/%.6g", (unsigned long long)h, (long long)faces.size(),
			p_basis[0][0], p_basis[0][1], p_basis[0][2], p_basis[1][0], p_basis[1][1], p_basis[1][2], p_basis[2][0], p_basis[2][1], p_basis[2][2], p_thickness);
	std::lock_guard<std::mutex> lock(mutex);
	auto it = cache.find(key);
	if (it != cache.end()) {
		return it->second;
	}
	if (cache.size() > 64) {
		cache.clear();
	}
	auto pieces = std::make_shared<const TrimeshPieces>(trimesh_pieces_from_faces(faces, p_basis, p_thickness));
	cache[key] = pieces;
	return pieces;
}

} // namespace godot_mujoco
