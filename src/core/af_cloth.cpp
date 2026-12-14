#include "af_cloth.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <queue>

namespace af {

void Cloth::build(const std::vector<int> &first, int rows, bool closed) {
	first_ = first;
	rows_ = rows;
	const int nc = int(first_.size());
	closed_ = closed && nc > 2;
	edges_.clear();
	hinges_.clear();
	const int pairs = closed_ ? nc : nc - 1;
	// down the columns, root to hem (Gauss-Seidel order: the fixed row first)
	for (int c = 0; c < nc; c++) {
		for (int r = 0; r + 1 < rows_; r++) {
			edges_.push_back({ particle(c, r), particle(c, r + 1), 0.0f, 0 });
		}
	}
	// across the rows (row 0 is fixed on both ends)
	for (int r = 1; r < rows_; r++) {
		for (int k = 0; k < pairs; k++) {
			edges_.push_back({ particle(k, r), particle((k + 1) % nc, r), 0.0f, 1 });
		}
	}
	// one diagonal per cell, alternating like a checkerboard (B -> C where c + r is even, A -> D where
	// it is odd): with the same diagonal everywhere a shear (a skirt turning round the body) one way
	// shortens every diagonal and meets only their soft side
	std::vector<std::array<int, 3>> tris;
	for (int k = 0; k < pairs; k++) {
		const int k1 = (k + 1) % nc;
		for (int r = 0; r + 1 < rows_; r++) {
			const int A = particle(k, r), B = particle(k1, r), C = particle(k, r + 1), D = particle(k1, r + 1);
			if ((k + r) % 2 == 0) {
				edges_.push_back({ B, C, 0.0f, 2 });
				tris.push_back({ A, B, C });
				tris.push_back({ B, D, C });
			} else {
				edges_.push_back({ A, D, 0.0f, 2 });
				tris.push_back({ A, B, D });
				tris.push_back({ A, D, C });
			}
		}
	}
	// a hinge on every edge two triangles share
	std::vector<std::array<int, 4>> te; // lo, hi, triangle, opposite vertex
	for (int t = 0; t < int(tris.size()); t++) {
		for (int e = 0; e < 3; e++) {
			const int u = tris[t][e], v = tris[t][(e + 1) % 3], o = tris[t][(e + 2) % 3];
			te.push_back({ std::min(u, v), std::max(u, v), t, o });
		}
	}
	std::sort(te.begin(), te.end());
	for (size_t e = 0; e + 1 < te.size(); e++) {
		if (te[e][0] != te[e + 1][0] || te[e][1] != te[e + 1][1]) {
			continue;
		}
		hinges_.push_back({ te[e][3], te[e + 1][3], te[e][0], te[e][1] });
		e++;
	}
	edge_lambda_.assign(edges_.size(), 0.0f);
	hinge_lambda_.assign(hinges_.size(), Vec3());
	tether_rest_.assign(size_t(nc * rows_), 0.0f);
	tethers_.clear();
}

void Cloth::set_rest(const std::vector<Vec3> &rest) {
	for (Edge &e : edges_) {
		e.rest = length(rest[e.a] - rest[e.b]);
	}
	// the stencil of each hinge (M. Bergou, M. Wardetzky, D. Harmon, D. Zorin, E. Grinspun, "A Quadratic
	// Bending Model for Inextensible Surfaces", SGP 2006, 2): edge x0 -> x1, wings x2 and x3,
	// K = (c03 + c04, c01 + c02, -c01 - c03, -c02 - c04) with c_jk the cotangent of the angle between e_j and
	// e_k (e0 = x1 - x0, e1 = x2 - x0, e2 = x3 - x0, e3 = x2 - x1, e4 = x3 - x1)
	auto cot = [](const Vec3 &a, const Vec3 &b) { return dot(a, b) / std::max(1e-12f, length(cross(a, b))); };
	for (Hinge &hg : hinges_) {
		const Vec3 &x0 = rest[hg.e0], &x1 = rest[hg.e1], &x2 = rest[hg.w1], &x3 = rest[hg.w2];
		const Vec3 e0 = x1 - x0, e1 = x2 - x0, e2 = x3 - x0, e3 = x2 - x1, e4 = x3 - x1;
		const float c01 = cot(e0, e1), c02 = cot(e0, e2), c03 = cot(-e0, e3), c04 = cot(-e0, e4);
		hg.k[0] = c03 + c04;
		hg.k[1] = c01 + c02;
		hg.k[2] = -c01 - c03;
		hg.k[3] = -c02 - c04;
		const float area = 0.5f * (length(cross(e0, e1)) + length(cross(e0, e2)));
		hg.scale = area > 1e-12f ? std::sqrt(3.0f / area) : 0.0f;
	}
	const int nc = columns();
	for (Edge &e : edges_) {
		if (e.kind == 0) {
			float along = 0.0f;
			const int c = int(std::lower_bound(first_.begin(), first_.end(), e.a + 1) - first_.begin()) - 1;
			for (int r = 1; c >= 0 && first_[c] + r <= e.a; r++) {
				along += length(rest[first_[c] + r] - rest[first_[c] + r - 1]);
			}
			e.from_root = along;
		}
	}
	for (int c = 0; c < nc; c++) {
		float along = 0.0f;
		tether_rest_[size_t(c * rows_)] = 0.0f;
		for (int r = 1; r < rows_; r++) {
			along += length(rest[particle(c, r)] - rest[particle(c, r - 1)]);
			tether_rest_[size_t(c * rows_ + r)] = along;
		}
	}
	// long range attachments to the roots of the neighbouring columns too: the shortest path over the
	// rest lattice (an upper bound of the geodesic distance) from each root
	tethers_.clear();
	const int n = nc * rows_;
	auto node = [&](int p) {
		const int c = int(std::lower_bound(first_.begin(), first_.end(), p + 1) - first_.begin()) - 1;
		return c * rows_ + (p - first_[c]);
	};
	std::vector<std::vector<std::pair<int, float>>> adj(static_cast<size_t>(n));
	for (const Edge &e : edges_) {
		const int a = node(e.a), b = node(e.b);
		adj[size_t(a)].push_back({ b, e.rest });
		adj[size_t(b)].push_back({ a, e.rest });
	}
	std::vector<float> dist(static_cast<size_t>(n));
	for (int c0 = 0; c0 < nc; c0++) {
		std::fill(dist.begin(), dist.end(), 1e30f);
		using Item = std::pair<float, int>;
		std::priority_queue<Item, std::vector<Item>, std::greater<Item>> q;
		dist[size_t(c0 * rows_)] = 0.0f;
		q.push({ 0.0f, c0 * rows_ });
		while (!q.empty()) {
			const Item it = q.top();
			q.pop();
			if (it.first > dist[size_t(it.second)]) {
				continue;
			}
			for (const auto &nb : adj[size_t(it.second)]) {
				const float d = it.first + nb.second;
				if (d < dist[size_t(nb.first)]) {
					dist[size_t(nb.first)] = d;
					q.push({ d, nb.first });
				}
			}
		}
		for (int k = -tether_columns_; k <= tether_columns_; k++) {
			int c = c0 + k;
			if (closed_) {
				c = (c + nc) % nc;
			} else if (c < 0 || c >= nc) {
				continue;
			}
			for (int r = 1; r < rows_; r++) {
				tethers_.push_back({ particle(c, r), particle(c0, 0), dist[size_t(c * rows_ + r)] });
			}
		}
	}
}

void Cloth::begin_step() {
	std::fill(edge_lambda_.begin(), edge_lambda_.end(), 0.0f);
	std::fill(hinge_lambda_.begin(), hinge_lambda_.end(), Vec3());
}

void Cloth::solve_edges(std::vector<Vec3> &x, const std::vector<Vec3> &x_prev, const std::vector<float> &w, float h, const ClothParams &p) {
	const float inv_h2 = 1.0f / (h * h);
	const float a_stretch = p.stretch_compliance * inv_h2;
	const float a_compress = p.compress_compliance * inv_h2;
	const float a_shear = p.shear_compliance * inv_h2;
	for (int pass = 0; pass < std::max(1, p.passes); pass++) {
		for (size_t i = 0; i < edges_.size(); i++) {
			const Edge &e = edges_[i];
			const float wsum = w[e.a] + w[e.b];
			if (wsum <= 0.0f) {
				continue;
			}
			const Vec3 d = x[e.a] - x[e.b];
			const float len = length(d);
			if (len < 1e-9f) {
				continue;
			}
			// the free range of its kind: [lo, hi] times the rest length
			float lo = 1.0f, hi = 1.0f;
			if (e.kind == 1) {
				hi = 1.0f + p.hoop_stretch;
			} else if (e.kind == 2) {
				lo = 1.0f - p.shear_range;
				hi = 1.0f + p.shear_range;
			} else if (e.from_root < p.top_length) {
				hi = 1.0f + p.top_stretch;
			}
			float C = 0.0f;
			if (len > e.rest * hi) {
				C = len - e.rest * hi;
			} else if (len < e.rest * lo) {
				C = len - e.rest * lo;
			}
			float &lambda = edge_lambda_[i];
			if (C == 0.0f && lambda == 0.0f) {
				continue;
			}
			// two one-sided constraints: stretched (lambda <= 0) and shrunk (lambda >= 0); the
			// multiplier is projected onto its side (clamped), so an edge that changed side gives back
			// only what it had taken
			const bool stretched = C > 0.0f || (C == 0.0f && lambda < 0.0f);
			const float alpha = stretched ? a_stretch : (e.kind == 2 ? a_shear : a_compress);
			if (C == 0.0f) {
				lambda = 0.0f;
				continue;
			}
			if ((C > 0.0f && lambda > 0.0f) || (C < 0.0f && lambda < 0.0f)) {
				lambda = 0.0f;
			}
			const Vec3 n = d / len;
			// XPBD eq. 26 with beta = damping / compliance (stiffness-proportional): gamma = damping / h
			const float gamma = alpha > 0.0f ? p.damping / h : 0.0f;
			const float damp = gamma > 0.0f ? gamma * dot(n, (x[e.a] - x_prev[e.a]) - (x[e.b] - x_prev[e.b])) : 0.0f;
			const float dl = (-C - alpha * lambda - damp) / ((1.0f + gamma) * wsum + alpha);
			lambda += dl;
			x[e.a] += n * (w[e.a] * dl);
			x[e.b] -= n * (w[e.b] * dl);
		}
	}
}

// A frame of a hinge x0 -> x1 with wings x2, x3: u along the edge, n the normal of the two triangles
// (their area-weighted normals summed, square to u), v = n x u. False when the two triangles have no
// normal between them (folded shut on each other, or both collapsed onto the edge's line).
static bool hinge_frame(const Vec3 &x0, const Vec3 &x1, const Vec3 &x2, const Vec3 &x3, Vec3 &u, Vec3 &v, Vec3 &n) {
	const Vec3 e = x1 - x0;
	const float el = length(e);
	if (el < 1e-9f) {
		return false;
	}
	u = e / el;
	Vec3 m = cross(e, x2 - x0) + cross(x3 - x0, e);
	m = m - u * dot(m, u);
	const float ml = length(m);
	if (ml < 1e-6f * el * el) {
		return false;
	}
	n = m / ml;
	v = cross(n, u);
	return true;
}

void Cloth::solve_bending(std::vector<Vec3> &x, const std::vector<Vec3> &x_prev, const std::vector<float> &w, const std::vector<Vec3> &anim, float h, const ClothParams &p) {
	if (p.bend_compliance < 0.0f) {
		return;
	}
	// isometric bending (Bergou et al. 2006) toward the animated pose's curvature: the constraint is the
	// vector C = scale (L(x) - R L(a)), L = sum k_i x_i of the hinge's stencil, a the animated positions,
	// R the turn of the hinge's frame from the animated pose to the current one (the curvature of the pose
	// carried with the hinge: the skirt hangs as a cone, not flat). Its gradient scale k_i is the same
	// wherever the particles are: a triangle squeezed onto its edge or a fold closed past flat changes
	// neither its direction nor its size, where the gradient of a dihedral angle grows as one over the
	// wing's height (a collapsed triangle's hinge moved its wing by centimetres per step and flipped it).
	// For small folds |C| is the dihedral angle times sqrt(3 |e|^2 / (A1 + A2)) (Bridson et al. 2003, 4).
	// The turn R is held fixed through the solve (the constraint is linear in x), so no angle and no
	// normal enters the gradient
	const float alpha = p.bend_compliance / (h * h);
	for (size_t i = 0; i < hinges_.size(); i++) {
		const Hinge &hg = hinges_[i];
		const int id[4] = { hg.e0, hg.e1, hg.w1, hg.w2 };
		Vec3 L, La, dmp;
		float wk = 0.0f;
		for (int j = 0; j < 4; j++) {
			L += x[id[j]] * hg.k[j];
			La += anim[id[j]] * hg.k[j];
			dmp += (x[id[j]] - x_prev[id[j]]) * hg.k[j];
			wk += w[id[j]] * hg.k[j] * hg.k[j];
		}
		const float s = hg.scale;
		if (wk <= 0.0f || s <= 0.0f) {
			continue;
		}
		Vec3 ua, va, na, u, v, n;
		Vec3 target;
		const bool framed = hinge_frame(x[hg.e0], x[hg.e1], x[hg.w1], x[hg.w2], u, v, n);
		if (framed && hinge_frame(anim[hg.e0], anim[hg.e1], anim[hg.w1], anim[hg.w2], ua, va, na)) {
			target = u * dot(La, ua) + v * dot(La, va) + n * dot(La, na);
		}
		const Vec3 C = (L - target) * s;
		Vec3 &lambda = hinge_lambda_[i];
		const float kk = s * s * wk; // grad C M^-1 grad C^T, the same for the three components
		const Vec3 rhs = -C - lambda * alpha;
		Vec3 dl = rhs / (kk + alpha);
		// the constraint damping (XPBD eq. 26) on the part across the surface (n) only: the part along it
		// is the stencil's change of shape in its plane (L of a sheared or squeezed stencil), which the
		// edges hold; damped too, it fought the hard edges and the course blew up within a frame (stretch
		// 25-35 in every phase)
		if (framed && alpha > 0.0f && p.damping > 0.0f) {
			const float gamma = p.damping / h;
			const float rn = dot(rhs, n) - gamma * s * dot(dmp, n);
			dl += n * (rn / ((1.0f + gamma) * kk + alpha) - dot(rhs, n) / (kk + alpha));
		}
		lambda += dl;
		for (int j = 0; j < 4; j++) {
			x[id[j]] += dl * (w[id[j]] * s * hg.k[j]);
		}
	}
}

void Cloth::solve_tethers(std::vector<Vec3> &x, const std::vector<float> &w, const ClothParams &p) const {
	if (p.tether_slack < 0.0f) {
		return;
	}
	const float k = 1.0f + p.tether_slack;
	for (const Tether &t : tethers_) {
		if (w[t.p] <= 0.0f) {
			continue;
		}
		const float lim = t.rest * k;
		const Vec3 d = x[t.p] - x[t.root];
		const float l2 = length_sq(d);
		if (l2 > lim * lim) {
			x[t.p] = x[t.root] + d * (lim / std::sqrt(l2));
		}
	}
}

Quat Cloth::frame(const std::vector<Vec3> &pos, int c, int r) const {
	const int nc = columns();
	const Vec3 down = pos[particle(c, std::min(r + 1, rows_ - 1))] - pos[particle(c, std::max(r - 1, 0))];
	const int cl = closed_ ? (c + nc - 1) % nc : std::max(c - 1, 0);
	const int cr = closed_ ? (c + 1) % nc : std::min(c + 1, nc - 1);
	const Vec3 across = pos[particle(cr, r)] - pos[particle(cl, r)];
	const Vec3 y = normalized(down, Vec3(0, -1, 0));
	Vec3 z = cross(across, y);
	z = length_sq(z) > 1e-14f ? normalized(z) : any_perpendicular(y);
	const Vec3 xx = cross(y, z);
	return quat_from_basis(xx, y, z);
}

} // namespace af
