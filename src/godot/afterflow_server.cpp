#include "afterflow_server.h"
#include "afterflow.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/core/class_db.hpp>

#include <algorithm>
#include <chrono>

namespace godot {

AfterflowServer *AfterflowServer::singleton = nullptr;

static double now_usec() {
	return double(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()) * 1e-3;
}

void AfterflowServer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &AfterflowServer::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &AfterflowServer::is_enabled);
	ClassDB::bind_method(D_METHOD("set_threaded", "threaded"), &AfterflowServer::set_threaded);
	ClassDB::bind_method(D_METHOD("is_threaded"), &AfterflowServer::is_threaded);
	ClassDB::bind_method(D_METHOD("get_node_count"), &AfterflowServer::get_node_count);
	ClassDB::bind_method(D_METHOD("get_last_batch_size"), &AfterflowServer::get_last_batch_size);
	ClassDB::bind_method(D_METHOD("get_last_batch_usec"), &AfterflowServer::get_last_batch_usec);
	ClassDB::bind_method(D_METHOD("get_last_prepare_usec"), &AfterflowServer::get_last_prepare_usec);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "is_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "threaded"), "set_threaded", "is_threaded");
}

void AfterflowServer::create_singleton() {
	if (singleton == nullptr) {
		singleton = memnew(AfterflowServer);
		Engine::get_singleton()->register_singleton("AfterflowServer", singleton);
	}
}

void AfterflowServer::free_singleton() {
	if (singleton != nullptr) {
		Engine::get_singleton()->unregister_singleton("AfterflowServer");
		memdelete(singleton);
		singleton = nullptr;
	}
}

void AfterflowServer::register_node(Afterflow *p_node) {
	if (std::find(nodes.begin(), nodes.end(), p_node) == nodes.end()) {
		nodes.push_back(p_node);
	}
}

void AfterflowServer::unregister_node(Afterflow *p_node) {
	nodes.erase(std::remove(nodes.begin(), nodes.end(), p_node), nodes.end());
	batch.erase(std::remove(batch.begin(), batch.end(), p_node), batch.end());
}

void AfterflowServer::_solve_one(void *p_userdata, uint32_t p_index) {
	AfterflowServer *s = static_cast<AfterflowServer *>(p_userdata);
	s->batch[p_index]->_batch_solve();
}

AfterflowServer::Result AfterflowServer::solve_frame(Afterflow *p_node, double p_delta) {
	if (!enabled) {
		return NOT_HANDLED;
	}
	const uint64_t f = Engine::get_singleton()->get_process_frames();
	if (f != frame) {
		frame = f;
		const double t0 = now_usec();
		batch.clear();
		for (Afterflow *n : nodes) {
			if (n->_batch_prepare(p_delta)) {
				batch.push_back(n);
			}
		}
		const double t1 = now_usec();
		if (threaded && batch.size() > 1) {
			WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
			const int64_t id = pool->add_native_group_task(&AfterflowServer::_solve_one, this, int(batch.size()), -1, true, "Afterflow");
			pool->wait_for_group_task_completion(id);
		} else {
			for (Afterflow *n : batch) {
				n->_batch_solve();
			}
		}
		last_batch = int(batch.size());
		last_prepare_usec = t1 - t0;
		last_usec = now_usec() - t1;
	}
	if (std::find(nodes.begin(), nodes.end(), p_node) == nodes.end()) {
		return NOT_HANDLED;
	}
	return std::find(batch.begin(), batch.end(), p_node) != batch.end() ? SOLVED : SKIPPED;
}

} // namespace godot
