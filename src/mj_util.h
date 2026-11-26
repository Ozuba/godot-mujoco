// Small helpers shared by the godot-mujoco sources: frame conversions and logging.
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

namespace godot_mujoco {

using namespace godot;

// MuJoCo stores quaternions as (w, x, y, z); Godot as (x, y, z, w).
inline Quaternion quat_from_mj(const mjtNum q[4]) {
	return Quaternion((real_t)q[1], (real_t)q[2], (real_t)q[3], (real_t)q[0]);
}

inline void quat_to_mj(const Quaternion &q, mjtNum out[4]) {
	out[0] = q.w;
	out[1] = q.x;
	out[2] = q.y;
	out[3] = q.z;
}

// Row-major 3x3 (MuJoCo xmat) to Basis. Basis' 9-argument constructor is row-major too.
inline Basis basis_from_mat(const mjtNum m[9]) {
	return Basis((real_t)m[0], (real_t)m[1], (real_t)m[2],
			(real_t)m[3], (real_t)m[4], (real_t)m[5],
			(real_t)m[6], (real_t)m[7], (real_t)m[8]);
}

inline Transform3D xform_from_mat(const mjtNum pos[3], const mjtNum mat[9]) {
	return Transform3D(basis_from_mat(mat), Vector3((real_t)pos[0], (real_t)pos[1], (real_t)pos[2]));
}

inline Transform3D xform_from_quat(const mjtNum pos[3], const mjtNum quat[4]) {
	return Transform3D(Basis(quat_from_mj(quat).normalized()), Vector3((real_t)pos[0], (real_t)pos[1], (real_t)pos[2]));
}

inline Vector3 vec_from_mj(const mjtNum v[3]) {
	return Vector3((real_t)v[0], (real_t)v[1], (real_t)v[2]);
}

inline void vec_to_mj(const Vector3 &v, mjtNum out[3]) {
	out[0] = v.x;
	out[1] = v.y;
	out[2] = v.z;
}

// A rigid frame in double precision, used for placing instances. Godot's Transform3D is
// single precision by default, which is not enough to match MuJoCo to 1e-6 over seconds.
struct Frame {
	mjtNum pos[3] = { 0, 0, 0 };
	mjtNum quat[4] = { 1, 0, 0, 0 };

	static Frame from_transform(const Transform3D &t) {
		Frame f;
		vec_to_mj(t.origin, f.pos);
		Basis b = t.basis.orthonormalized();
		mjtNum mat[9] = { b[0][0], b[0][1], b[0][2], b[1][0], b[1][1], b[1][2], b[2][0], b[2][1], b[2][2] };
		mju_mat2Quat(f.quat, mat);
		mju_normalize4(f.quat);
		return f;
	}

	// this * other
	Frame mul(const Frame &o) const {
		Frame r;
		mjtNum rp[3];
		mju_rotVecQuat(rp, o.pos, quat);
		for (int i = 0; i < 3; i++) {
			r.pos[i] = pos[i] + rp[i];
		}
		mju_mulQuat(r.quat, quat, o.quat);
		mju_normalize4(r.quat);
		return r;
	}

	void apply_point(const mjtNum in[3], mjtNum out[3]) const {
		mjtNum rp[3];
		mju_rotVecQuat(rp, in, quat);
		for (int i = 0; i < 3; i++) {
			out[i] = pos[i] + rp[i];
		}
	}

	void apply_vector(const mjtNum in[3], mjtNum out[3]) const { mju_rotVecQuat(out, in, quat); }

	Frame inverse() const {
		Frame r;
		mju_negQuat(r.quat, quat);
		mjtNum p[3];
		mju_rotVecQuat(p, pos, r.quat);
		for (int i = 0; i < 3; i++) {
			r.pos[i] = -p[i];
		}
		return r;
	}

	bool equals(const Frame &o, mjtNum eps = 1e-12) const {
		for (int i = 0; i < 3; i++) {
			if (mju_abs(pos[i] - o.pos[i]) > eps) {
				return false;
			}
		}
		for (int i = 0; i < 4; i++) {
			if (mju_abs(quat[i] - o.quat[i]) > eps) {
				return false;
			}
		}
		return true;
	}

	static Frame from_pos_quat(const mjtNum p[3], const mjtNum q[4]) {
		Frame f;
		mju_copy3(f.pos, p);
		mju_copy4(f.quat, q);
		return f;
	}

	Transform3D to_transform() const { return xform_from_quat(pos, quat); }
};

// Rotation taking a Z-up model into Godot's Y-up frame: model +Z -> Godot +Y, model +X -> Godot -Z
// (SPEC §5.2). Matrix columns: (0,0,-1), (-1,0,0), (0,1,0); quaternion (0.5, -0.5, 0.5, 0.5).
inline Frame up_axis_frame(int up_axis) {
	Frame f;
	if (up_axis == 0) { // Z
		f.quat[0] = 0.5;
		f.quat[1] = -0.5;
		f.quat[2] = 0.5;
		f.quat[3] = 0.5;
	}
	return f;
}

inline String mj_name(const mjModel *m, int type, int id) {
	const char *n = mj_id2name(m, type, id);
	return n ? String::utf8(n) : String();
}

inline String spec_name(mjsElement *e) {
	const char *n = mjs_getString(mjs_getName(e));
	return n ? String::utf8(n) : String();
}

void install_mujoco_log_handlers();

} // namespace godot_mujoco
