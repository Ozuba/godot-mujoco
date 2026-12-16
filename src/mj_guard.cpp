#include "mj_guard.h"

#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <csetjmp>
#include <cstdio>
#include <cstring>

using namespace godot;

namespace godot_mujoco {

static thread_local std::jmp_buf *tls_jmp = nullptr;
static thread_local char tls_message[2048] = { 0 };

bool mj_guard_call(MjGuardFn p_fn, void *p_ctx) {
	// No objects with destructors in this frame: longjmp returns into it.
	std::jmp_buf buf;
	std::jmp_buf *prev = tls_jmp;
	tls_jmp = &buf;
	if (setjmp(buf) == 0) {
		p_fn(p_ctx);
		tls_jmp = prev;
		return true;
	}
	tls_jmp = prev;
	return false;
}

const char *mj_guard_message() {
	return tls_message;
}

MjGuardSuspend::MjGuardSuspend() :
		saved(tls_jmp) {
	tls_jmp = nullptr;
}

MjGuardSuspend::~MjGuardSuspend() {
	tls_jmp = static_cast<std::jmp_buf *>(saved);
}

static void log_handler(const mjLogMessage *p_msg) {
	if (p_msg->level == mjLOG_ERROR) {
		std::snprintf(tls_message, sizeof(tls_message), "%s%s%s%s%s", p_msg->func ? p_msg->func : "", p_msg->func ? ": " : "",
				p_msg->subject, p_msg->body ? "\n" : "", p_msg->body ? p_msg->body : "");
		if (tls_jmp) {
			std::longjmp(*tls_jmp, 1); // reported by whoever guarded the call
		}
		// Unguarded (compiler internals, user code in a controller): MuJoCo continues, as it did
		// with a returning mju_user_error.
		UtilityFunctions::push_error("MuJoCo error: ", String::utf8(tls_message));
		return;
	}
	if (p_msg->level != mjLOG_WARNING) {
		return; // info and debug traces are opt-in in MuJoCo; not forwarded
	}
	// Attach conflicts (e.g. a model <option> replaced by the world settings) are expected and
	// reported by the world itself (SPEC §5.5).
	if (strstr(p_msg->subject, "Attach conflict")) {
		UtilityFunctions::print_verbose("MuJoCo: ", String::utf8(p_msg->subject));
		return;
	}
	String text = String::utf8(p_msg->subject);
	if (p_msg->body) {
		text += "\n" + String::utf8(p_msg->body);
	}
	UtilityFunctions::push_warning("MuJoCo: ", text);
}

void install_mujoco_log_handler() {
	mju_setLogHandler(log_handler);
}

} // namespace godot_mujoco
