// Threaded stepping (SPEC §7.6): MuJoCo steps on a worker thread while the engine continues.
//
// The worker steps d_back. At the start of each tick the main thread waits for the previous step,
// replays the controls and forces written meanwhile onto d_back, prepares the next step there
// (mirrors, moves, adoption), copies d_back into d (what handles and write-back read: the latest
// results, so poses lag one more tick than unthreaded), writes back, and starts the next step.
#include "mujoco_controller.h"
#include "mujoco_world.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cmath>

namespace godot_mujoco {

extern thread_local MujocoWorldState *g_stepping;
extern thread_local mjData *g_step_data;

bool MujocoWorldState::_use_threaded() {
	if (!settings.threaded || settings.step_mode != 0 || Engine::get_singleton()->is_editor_hint()) {
		return false;
	}
	// Controllers run on the worker only if every one promises to touch nothing but its model.
	PackedStringArray unsafe;
	for (MujocoController *c : controllers) {
		if (!c->get_thread_safe()) {
			unsafe.push_back(c->get_name());
		}
	}
	if (!unsafe.is_empty()) {
		if (!warned_threaded_controllers) {
			warned_threaded_controllers = true;
			UtilityFunctions::push_warning("MuJoCo: threaded stepping needs every MujocoController to be thread_safe; stepping on the physics thread. Not thread_safe: " +
					String(", ").join(unsafe));
		}
		return false;
	}
	return true;
}

void MujocoWorldState::wait_step() {
	if (step_thread.joinable()) {
		step_thread.join();
	}
}

void MujocoWorldState::_replay_log(mjData *dd) {
	for (const WriteOp &op : write_log) {
		if (op.kind == 0) {
			dd->ctrl[op.index] = op.v[0];
		} else if (op.kind == 2) {
			dd->qfrc_applied[op.index] = op.v[0];
		} else {
			for (int k = 0; k < 6; k++) {
				dd->xfrc_applied[6 * op.index + k] += op.v[k];
			}
		}
	}
	write_log.clear();
}

void MujocoWorldState::sync_threaded() {
	if (!d_back || !m) {
		return;
	}
	wait_step();
	_replay_log(d_back);
	mj_copyData(d, m, d_back);
}

void MujocoWorldState::begin_state_write() {
	if (d_back && !g_step_data) {
		sync_threaded(); // the write applies to the latest state; forward() hands it to the worker
		state_dirty = true;
	}
}

void MujocoWorldState::write_ctrl(mjData *p_data, int p_actuator, double p_value) {
	p_data->ctrl[p_actuator] = p_value;
	if (d_back && p_data == d) {
		WriteOp op{ 0, p_actuator, { p_value, 0, 0, 0, 0, 0 } };
		write_log.push_back(op);
	}
}

void MujocoWorldState::write_qfrc(mjData *p_data, int p_dof, double p_value) {
	p_data->qfrc_applied[p_dof] = p_value;
	if (d_back && p_data == d) {
		WriteOp op{ 2, p_dof, { p_value, 0, 0, 0, 0, 0 } };
		write_log.push_back(op);
	}
}

void MujocoWorldState::add_xfrc(mjData *p_data, int p_body, const mjtNum p_wrench[6]) {
	for (int k = 0; k < 6; k++) {
		p_data->xfrc_applied[6 * p_body + k] += p_wrench[k];
	}
	if (d_back && p_data == d) {
		WriteOp op{ 1, p_body, { p_wrench[0], p_wrench[1], p_wrench[2], p_wrench[3], p_wrench[4], p_wrench[5] } };
		write_log.push_back(op);
	}
}

void MujocoWorldState::_threaded_tick(double p_delta) {
	if (!d_back) {
		d_back = mj_makeData(m);
		mj_copyData(d_back, m, d);
	}
	wait_step();
	if (_report_step_problems()) {
		// The worker's step failed or diverged: d (the last good results) was restarted and
		// copied to d_back. A failure also halted the world, so no step starts this tick.
		write_log.clear();
		if (halted) {
			write_back();
			_update_contacts();
			update_debug_draw();
			return;
		}
	}
	_replay_log(d_back);

	// Prepare the next step on the simulation data.
	std::swap(d, d_back);
	in_threaded_prepare = true;
	_couple_end(d, last_substeps); // the finished step's impulses, one tick late like everything threaded
	_process_pending_mirrors();
	_apply_moves(false);
	_adoption_pass();
	ticks++;
	accumulator += p_delta / m->opt.timestep;
	double whole = std::floor(accumulator + 1e-9);
	accumulator -= whole;
	int n = (int)whole;
	_update_gravity();
	_read_mirrors();
	_couple_begin(d);
	in_threaded_prepare = false;
	std::swap(d, d_back);

	// The main thread sees the latest results, and writes them back.
	mj_copyData(d, m, d_back);
	_drive_adopted();
	uint64_t t_sync = Time::get_singleton()->get_ticks_usec();
	write_back();
	_update_contacts();
	last_sync_usec = (double)(Time::get_singleton()->get_ticks_usec() - t_sync);
	update_debug_draw();
	last_substeps = n;
	substeps_total += n;
	if (world_node) {
		world_node->emit_signal("stepped", d->time);
	}

	// Step on the worker. It touches only m (read) and d_back; controllers are thread_safe.
	step_thread = std::thread([this, n]() {
		uint64_t t0 = Time::get_singleton()->get_ticks_usec();
		g_stepping = this;
		g_step_data = d_back;
		bool ok = _step_substeps(d_back, n); // guarded; the main thread reports at the next tick
		g_stepping = nullptr;
		g_step_data = nullptr;
		if (ok && n > 0) {
			_forward_guarded(d_back);
		}
		mju_zero(d_back->xfrc_applied, 6 * m->nbody);
		mju_zero(d_back->qfrc_applied, m->nv);
		last_step_usec = (double)(Time::get_singleton()->get_ticks_usec() - t0);
	});
}

} // namespace godot_mujoco
