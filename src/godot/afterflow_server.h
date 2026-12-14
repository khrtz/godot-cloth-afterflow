// AfterflowServer: solves every Afterflow node of a frame together, one WorkerThreadPool task per
// figure. The first Afterflow whose skeleton updates in a frame starts the batch: on the main thread
// it reads the inputs of all registered nodes (their animation has been applied by then), the solves
// run in parallel, and each node writes its own result when its skeleton runs its modifiers.
#pragma once

#include <godot_cpp/classes/object.hpp>

#include <vector>

namespace godot {

class Afterflow;

class AfterflowServer : public Object {
	GDCLASS(AfterflowServer, Object)

protected:
	static void _bind_methods();

public:
	static AfterflowServer *get_singleton() { return singleton; }
	static void create_singleton();
	static void free_singleton();

	void register_node(Afterflow *p_node);
	void unregister_node(Afterflow *p_node);
	enum Result {
		NOT_HANDLED, // the server is off: the node solves alone
		SOLVED, // the node's outputs are ready to write
		SKIPPED, // the node is asleep (distance, off screen) or inactive: write nothing this frame
	};
	// Called by a node in its modification; prepares and solves the frame's batch the first time.
	Result solve_frame(Afterflow *p_node, double p_delta);

	void set_enabled(bool p_v) { enabled = p_v; }
	bool is_enabled() const { return enabled; }
	void set_threaded(bool p_v) { threaded = p_v; }
	bool is_threaded() const { return threaded; }
	int get_node_count() const { return int(nodes.size()); }
	int get_last_batch_size() const { return last_batch; }
	double get_last_batch_usec() const { return last_usec; }
	double get_last_prepare_usec() const { return last_prepare_usec; }

private:
	static AfterflowServer *singleton;
	static void _solve_one(void *p_userdata, uint32_t p_index);

	std::vector<Afterflow *> nodes;
	std::vector<Afterflow *> batch;
	uint64_t frame = UINT64_MAX;
	bool enabled = true;
	bool threaded = true;
	int last_batch = 0;
	double last_usec = 0.0;
	double last_prepare_usec = 0.0;
};

} // namespace godot
