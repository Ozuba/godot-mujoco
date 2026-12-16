// Recoverable MuJoCo errors (DECISIONS.md D78).
//
// MuJoCo reports fatal errors (arena overflow, invalid model data) through its log handler and
// expects the handler not to return: it either exits the process or longjmps out. Returning, as
// a plain push_error handler does, continues MuJoCo with corrupted state and usually crashes.
// mj_guard() runs a block of MuJoCo calls so that such an error longjmps back to it and it
// returns false. This is how MuJoCo's own Python bindings do it.
//
// Rules for a guarded block: between setjmp and the MuJoCo call that fails, no frame may own an
// object with a destructor (longjmp skips destructors). Keep the block to plain MuJoCo calls and
// loops. User code (GDScript controllers) runs inside mj_step through mjcb_control, so the
// control callback suspends the guard with MjGuardSuspend: errors there fall back to being logged.
#pragma once

#include <mujoco/mujoco.h>

#include <type_traits>

namespace godot_mujoco {

using MjGuardFn = void (*)(void *);

// Runs p_fn(p_ctx). False if a MuJoCo error was caught: mj_guard_message() then says which.
bool mj_guard_call(MjGuardFn p_fn, void *p_ctx);

template <typename F>
bool mj_guard(F &&p_f) {
	using T = std::remove_reference_t<F>;
	return mj_guard_call([](void *c) { (*static_cast<T *>(c))(); }, const_cast<void *>(static_cast<const void *>(&p_f)));
}

// The last MuJoCo error caught on this thread.
const char *mj_guard_message();

// While alive, MuJoCo errors on this thread aren't caught: they're logged and MuJoCo continues, as
// before D78. For user code that runs inside a guarded block.
class MjGuardSuspend {
	void *saved;

public:
	MjGuardSuspend();
	~MjGuardSuspend();
	MjGuardSuspend(const MjGuardSuspend &) = delete;
	MjGuardSuspend &operator=(const MjGuardSuspend &) = delete;
};

// Installs the process-wide MuJoCo log handler (warnings to the Godot log, errors to the guard).
void install_mujoco_log_handler();

} // namespace godot_mujoco
