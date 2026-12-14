// Timing of the solver core without the engine (Release build):
//   one figure of 382 particles (skirt 12 x 7, hair 16 x 10, cape 10 x 9, ribbons 8 x 6 joints + tips)
//   with 15 capsule and sphere colliders on a body whose legs and arms swing as in a run, stepped at
//   240 Hz for 60 frames of 1/60 s while it moves at 3 m/s and turns;
//   then N figures split over T threads (std::thread, one figure per job, like the engine's worker pool).
//
//   build/tests/af_core_bench [figures=50] [threads=8]
#include "core/af_solver.h"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>

using namespace af;
#ifdef AF_PROFILE
namespace af { extern double g_prof[8]; extern long long g_count[8]; }
#endif

namespace {

constexpr float kPi = 3.14159265358979f;

struct Figure {
	System sys;
	std::vector<Vec3> rest; // particle positions in the root frame
	int bones = 0;

	struct Col {
		ColliderShape shape;
		Vec3 a, b; // ends in the root frame (rest)
		float ra, rb;
		uint32_t layer;
		int swing; // 0 = none, 1 = left leg, 2 = right leg
	};
	std::vector<Col> cols;

	void build() {
		sys.clear();
		struct G {
			GroupKind kind;
			int chains, bones;
			float y0, radius, len, arc, centre;
			uint32_t mask;
		};
		const G gs[] = {
			{ GroupKind::Ring, 12, 6, 0.90f, 0.17f, 0.065f, 2.0f * kPi, 0.0f, 1 }, // skirt
			{ GroupKind::Chains, 16, 9, 1.55f, 0.09f, 0.055f, 1.8f, kPi, 6 }, // back hair
			{ GroupKind::Sheet, 10, 8, 1.32f, 0.17f, 0.095f, 2.2f, kPi, 7 }, // cape
			{ GroupKind::Chains, 8, 5, 0.95f, 0.19f, 0.05f, 1.2f, 0.0f, 1 }, // ribbons on the belt
		};
		for (const G &g : gs) {
			GroupSettings s;
			s.kind = g.kind;
			s.collision_mask = g.mask;
			s.edge_collision = std::getenv("AF_NOEDGE") == nullptr;
			const int gi = sys.add_group(s);
			for (int c = 0; c < g.chains; c++) {
				sys.add_chain(gi, g.bones);
				const float th = g.kind == GroupKind::Ring ? g.arc * c / g.chains : g.centre + g.arc * (float(c) / (g.chains - 1) - 0.5f);
				const Vec3 radial(std::sin(th), 0, std::cos(th));
				for (int j = 0; j <= g.bones; j++) {
					rest.push_back(radial * (g.radius + 0.012f * j) + Vec3(0, g.y0 - g.len * j, 0));
				}
			}
		}
		// a body: legs (layer 1), torso and head (2), arms (4)
		cols = {
			{ ColliderShape::Capsule, Vec3(0.09f, 0.88f, 0), Vec3(0.10f, 0.48f, 0), 0.09f, 0.065f, 1, 1 },
			{ ColliderShape::Capsule, Vec3(-0.09f, 0.88f, 0), Vec3(-0.10f, 0.48f, 0), 0.09f, 0.065f, 1, 2 },
			{ ColliderShape::Capsule, Vec3(0.10f, 0.47f, 0), Vec3(0.11f, 0.08f, 0), 0.065f, 0.04f, 1, 1 },
			{ ColliderShape::Capsule, Vec3(-0.10f, 0.47f, 0), Vec3(-0.11f, 0.08f, 0), 0.065f, 0.04f, 1, 2 },
			{ ColliderShape::Sphere, Vec3(0.10f, 0.47f, 0), Vec3(0.10f, 0.47f, 0), 0.075f, 0.075f, 1, 1 },
			{ ColliderShape::Sphere, Vec3(-0.10f, 0.47f, 0), Vec3(-0.10f, 0.47f, 0), 0.075f, 0.075f, 1, 2 },
			{ ColliderShape::Capsule, Vec3(-0.08f, 0.88f, -0.03f), Vec3(0.08f, 0.88f, -0.03f), 0.11f, 0.11f, 1, 0 },
			{ ColliderShape::Capsule, Vec3(0, 0.95f, -0.02f), Vec3(0, 1.30f, -0.02f), 0.12f, 0.12f, 2, 0 },
			{ ColliderShape::Capsule, Vec3(-0.15f, 1.36f, -0.02f), Vec3(0.15f, 1.36f, -0.02f), 0.09f, 0.09f, 2, 0 },
			{ ColliderShape::Capsule, Vec3(0, 1.40f, 0), Vec3(0, 1.52f, 0), 0.055f, 0.055f, 2, 0 },
			{ ColliderShape::Sphere, Vec3(0, 1.62f, 0.02f), Vec3(0, 1.62f, 0.02f), 0.10f, 0.10f, 2, 0 },
			{ ColliderShape::Capsule, Vec3(0.19f, 1.34f, 0), Vec3(0.23f, 1.08f, 0), 0.05f, 0.045f, 4, 2 },
			{ ColliderShape::Capsule, Vec3(-0.19f, 1.34f, 0), Vec3(-0.23f, 1.08f, 0), 0.05f, 0.045f, 4, 1 },
			{ ColliderShape::Capsule, Vec3(0.23f, 1.08f, 0), Vec3(0.25f, 0.85f, 0.08f), 0.04f, 0.035f, 4, 2 },
			{ ColliderShape::Capsule, Vec3(-0.23f, 1.08f, 0), Vec3(-0.25f, 0.85f, 0.08f), 0.04f, 0.035f, 4, 1 },
		};
		for (const Col &c : cols) {
			ColliderDesc d;
			d.shape = c.shape;
			d.radius_a = c.ra;
			d.radius_b = c.rb;
			d.half_height = 0.5f * length(c.b - c.a);
			d.layer = c.layer;
			d.enabled = std::getenv("AF_NOCOL") == nullptr;
			sys.add_collider(d);
		}
		sys.finalize();
		bones = sys.bone_count();
	}

	void frame(double t, float dt) {
		const float yaw = float(0.8 * std::sin(t * 1.3));
		Xform root{ Quat::from_axis_angle(Vec3(0, 1, 0), yaw), Vec3(float(3.0 * t), 0, 0) };
		sys.root_transform() = root;
		const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
		for (int i = 0; i < sys.particle_count(); i++) {
			sys.anim_position(i) = root * rest[i];
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = root.rot * down;
		}
		for (int g = 0; g < sys.group_count(); g++) {
			sys.backstop_frame(g) = root;
		}
		// running gait: legs swing +-40 degrees about the hip at 1.4 Hz, arms against them
		const Vec3 hip(0, 0.88f, 0), shoulder(0, 1.36f, 0);
		for (int c = 0; c < sys.collider_count(); c++) {
			const Col &k = cols[c];
			const Vec3 axis = normalized(k.b - k.a);
			Quat to_axis = rotation_between(Vec3(0, 1, 0), axis);
			Vec3 mid = (k.a + k.b) * 0.5f;
			if (k.swing != 0) {
				const float side = k.swing == 1 ? 1.0f : -1.0f;
				const bool arm = k.layer == 4;
				const float ang = float((arm ? -0.5 : 0.7) * side * std::sin(t * 2.0 * 3.14159 * 1.4));
				const Quat q = Quat::from_axis_angle(Vec3(1, 0, 0), ang);
				const Vec3 pivot = arm ? shoulder : hip;
				mid = q.rotate(mid - pivot) + pivot;
				to_axis = q * to_axis;
			}
			sys.collider_transform(c) = root * Xform{ to_axis, mid };
		}
		sys.advance(dt);
	}
};

// A persistent worker pool (threads are started once, as in the engine's WorkerThreadPool).
class Pool {
public:
	explicit Pool(int n) {
		for (int i = 0; i < n; i++) {
			workers_.emplace_back([this]() { loop(); });
		}
	}
	~Pool() {
		{
			std::lock_guard<std::mutex> lk(m_);
			stop_ = true;
			gen_++;
		}
		cv_.notify_all();
		for (std::thread &t : workers_) {
			t.join();
		}
	}
	// Runs job(i) for i in [0, count) on the workers and waits.
	void run(int count, const std::function<void(int)> &job) {
		{
			std::lock_guard<std::mutex> lk(m_);
			job_ = &job;
			count_ = count;
			next_ = 0;
			busy_ = int(workers_.size());
			gen_++;
		}
		cv_.notify_all();
		std::unique_lock<std::mutex> lk(m_);
		done_.wait(lk, [this]() { return busy_ == 0; });
	}

private:
	void loop() {
		int seen = 0;
		while (true) {
			const std::function<void(int)> *job;
			int count;
			{
				std::unique_lock<std::mutex> lk(m_);
				cv_.wait(lk, [&]() { return gen_ != seen; });
				seen = gen_;
				if (stop_) {
					return;
				}
				job = job_;
				count = count_;
			}
			for (int i = next_++; i < count; i = next_++) {
				(*job)(i);
			}
			{
				std::lock_guard<std::mutex> lk(m_);
				busy_--;
			}
			done_.notify_one();
		}
	}
	std::vector<std::thread> workers_;
	std::mutex m_;
	std::condition_variable cv_, done_;
	const std::function<void(int)> *job_ = nullptr;
	int count_ = 0, busy_ = 0, gen_ = 0;
	std::atomic<int> next_{ 0 };
	bool stop_ = false;
};

double run_one(Figure &f, int frames) {
	const auto t0 = std::chrono::steady_clock::now();
	for (int k = 0; k < frames; k++) {
		f.frame(k / 60.0, 1.0f / 60.0f);
	}
	const auto t1 = std::chrono::steady_clock::now();
	return std::chrono::duration<double, std::micro>(t1 - t0).count();
}

} // namespace

int main(int argc, char **argv) {
	const int figures = argc > 1 ? std::atoi(argv[1]) : 50;
	const int threads = argc > 2 ? std::atoi(argv[2]) : 8;
	const int frames = 60;

	Figure one;
	one.build();
	run_one(one, 30); // warm-up
	std::vector<double> runs;
	for (int r = 0; r < 7; r++) {
		Figure f;
		f.build();
		runs.push_back(run_one(f, frames) / frames);
	}
	std::sort(runs.begin(), runs.end());
	std::printf("{\"particles\": %d, \"bones\": %d, \"colliders\": %d, \"substep_hz\": 240,\n", one.sys.particle_count(), one.bones, one.sys.collider_count());
	std::printf(" \"one_figure_usec_per_frame_median\": %.1f,\n", runs[runs.size() / 2]);
	std::printf(" \"usec_per_1000_bones_per_frame\": %.1f,\n", runs[runs.size() / 2] * 1000.0 / one.bones);
#ifdef AF_PROFILE
	std::printf("profile (us per frame): inertia+predict %.1f constraints %.1f collisions %.1f velocities %.1f substeps %.1f output %.1f\n",
			g_prof[0] / (8 * frames), g_prof[1] / (8 * frames), g_prof[2] / (8 * frames), g_prof[3] / (8 * frames), g_prof[4] / (8 * frames),
			g_prof[5] / (8 * frames), g_prof[6] / (8 * frames));
	std::printf("counts per frame: point calls %.0f past bounds %.0f | edge calls %.0f past bounds %.0f full %.0f\n", g_count[0] / (8.0 * frames), g_count[1] / (8.0 * frames), g_count[2] / (8.0 * frames), g_count[3] / (8.0 * frames), g_count[4] / (8.0 * frames));
#endif

	std::vector<Figure> many(figures);
	for (Figure &f : many) {
		f.build();
	}
	std::vector<double> batch;
	Pool pool(threads);
	for (int r = 0; r < 5; r++) {
		const auto t0 = std::chrono::steady_clock::now();
		for (int k = 0; k < frames; k++) {
			const double t = (r * frames + k) / 60.0;
			pool.run(figures, [&](int i) { many[i].frame(t, 1.0f / 60.0f); });
		}
		const auto t1 = std::chrono::steady_clock::now();
		batch.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count() / frames);
	}
	std::sort(batch.begin(), batch.end());
	std::printf(" \"figures\": %d, \"threads\": %d, \"many_usec_per_frame_median\": %.1f}\n", figures, threads, batch[batch.size() / 2]);
	return 0;
}
