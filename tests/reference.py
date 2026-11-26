#!/usr/bin/env python3
"""Replays tests/project/tests/compare.gd with the official MuJoCo bindings and compares qpos.

usage: reference.py --model panda|go2 --bin <godot qpos file> --source <model xml> [--export <save_mjcf xml>]
                    [--mode replay|compose|controller]
Prints one JSON line with the max joint errors against
  source: the Menagerie MJCF (Z-up) with the world settings, free-joint poses rotated into Y-up;
  export: the world compiled by godot-mujoco and written with MujocoWorld.save_mjcf() (replay mode).
Modes: replay (compare.gd), compose (compose.gd: panda_nohand + hand composed in Godot vs panda.xml),
controller (controller.gd: a per-substep PD controller, run here through mjcb_control).
"""
import argparse, json, math, sys
import numpy as np
import mujoco

TICKS = 300
TICK = 1.0 / 60.0
# Rotation of a Z-up model into Godot's Y-up frame (SPEC §5.2), as (w, x, y, z).
R_UP = np.array([0.5, -0.5, 0.5, 0.5])


def world_options(m, gravity):
    """The world settings of godot-mujoco's defaults (SPEC §5.5) replace the model's <option>."""
    d = mujoco.MjOption()
    for name in ["timestep", "impratio", "tolerance", "ls_tolerance", "noslip_tolerance", "ccd_tolerance",
                 "density", "viscosity", "o_margin", "integrator", "cone", "jacobian", "solver",
                 "iterations", "ls_iterations", "noslip_iterations", "ccd_iterations", "disableflags",
                 "enableflags", "disableactuator", "sdf_initpoints", "sdf_iterations"]:
        if hasattr(d, name):
            setattr(m.opt, name, getattr(d, name))
    for name in ["wind", "magnetic", "o_solref", "o_solimp", "o_friction"]:
        if hasattr(d, name):
            getattr(m.opt, name)[:] = getattr(d, name)
    m.opt.timestep = 0.002
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    m.opt.solver = mujoco.mjtSolver.mjSOL_NEWTON
    m.opt.iterations = 100
    m.opt.tolerance = 1e-8
    m.opt.cone = mujoco.mjtCone.mjCONE_PYRAMIDAL
    m.opt.impratio = 1.0
    m.opt.gravity[:] = gravity


def control(model, k, q, v, ranges, home_ctrl, home_qpos):
    t = k / 60.0
    u = np.zeros(len(ranges))
    for i, (lo, hi) in enumerate(ranges):
        if model == "panda":
            if i < 7:
                c = home_ctrl[i] + 0.3 * math.sin(math.tau * 0.5 * t + i)
            else:
                c = 127.5 + 127.5 * math.sin(math.tau * 0.25 * t)
        else:
            target = home_qpos[7 + i] + 0.2 * math.sin(math.tau * 1.0 * t + i)
            c = 40.0 * (target - q[7 + i]) - 1.0 * v[6 + i]
        u[i] = min(max(c, lo), hi)
    return u


def pd(m, d, home, ranges):
    """Must match PD._substep in tests/project/tests/controller.gd."""
    t = d.time
    for i in range(12):
        target = home[7 + i] + 0.2 * math.sin(math.tau * 1.0 * t + i)
        c = 60.0 * (target - d.qpos[7 + i]) - 2.0 * d.qvel[6 + i]
        d.ctrl[i] = min(max(c, ranges[i][0]), ranges[i][1])


def run(model_name, m, key_qpos, key_ctrl, controller=False):
    d = mujoco.MjData(m)
    k = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home")
    if k >= 0:
        mujoco.mj_resetDataKeyframe(m, d, k)
    else:
        d.qpos[:] = key_qpos
        d.ctrl[:] = key_ctrl
    mujoco.mj_forward(m, d)
    ranges = [tuple(r) for r in m.actuator_ctrlrange]
    home_ctrl = d.ctrl.copy()
    home_qpos = d.qpos.copy()
    rows = [d.qpos.copy()]
    if controller:
        mujoco.set_mjcb_control(lambda mm, dd: pd(mm, dd, home_qpos, ranges))
    else:
        d.ctrl[:] = control(model_name, 0, d.qpos, d.qvel, ranges, home_ctrl, home_qpos)
    acc = 0.0
    for tick in range(1, TICKS + 1):
        # Same accumulator as MujocoWorldState::physics_tick.
        acc += TICK / m.opt.timestep
        whole = math.floor(acc + 1e-9)
        acc -= whole
        for _ in range(int(whole)):
            mujoco.mj_step(m, d)
        rows.append(d.qpos.copy())
        if not controller:
            d.ctrl[:] = control(model_name, tick, d.qpos, d.qvel, ranges, home_ctrl, home_qpos)
    if controller:
        mujoco.set_mjcb_control(None)
    return np.array(rows)


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2])


def rot(q, v):
    return quat_mul(quat_mul(q, np.array([0.0, *v])), q * np.array([1, -1, -1, -1]))[1:]


def errors(m, godot, ref, rotate_free):
    """Max error per joint type over the run; free joints: position (m) and orientation (rad)."""
    hinge = 0.0
    free_pos = 0.0
    free_rot = 0.0
    for j in range(m.njnt):
        a = int(m.jnt_qposadr[j])
        t = int(m.jnt_type[j])
        if t == int(mujoco.mjtJoint.mjJNT_FREE):
            for r in range(godot.shape[0]):
                p, q = ref[r, a:a+3], ref[r, a+3:a+7]
                if rotate_free:
                    p, q = rot(R_UP, p), quat_mul(R_UP, q)
                free_pos = max(free_pos, float(np.max(np.abs(godot[r, a:a+3] - p))))
                # Rotation angle of q_godot * conj(q_ref), robust near zero (acos isn't).
                e = quat_mul(godot[r, a+3:a+7], q * np.array([1, -1, -1, -1]))
                free_rot = max(free_rot, 2 * math.atan2(float(np.linalg.norm(e[1:])), abs(float(e[0]))))
        elif t in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
            hinge = max(hinge, float(np.max(np.abs(godot[:, a] - ref[:, a]))))
    return {"joint_max_err": hinge, "free_pos_max_err": free_pos, "free_rot_max_err": free_rot}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--bin", required=True)
    ap.add_argument("--export", default="")
    ap.add_argument("--source", required=True)
    ap.add_argument("--mode", default="replay", choices=["replay", "compose", "controller"])
    a = ap.parse_args()

    src = mujoco.MjModel.from_xml_path(a.source)
    godot = np.fromfile(a.bin, dtype="<f8").reshape(TICKS + 1, src.nq)

    world_options(src, [0.0, 0.0, -9.8])
    k = mujoco.mj_name2id(src, mujoco.mjtObj.mjOBJ_KEY, "home")
    ref_src = run(a.model, src, src.key_qpos[k], src.key_ctrl[k], controller=(a.mode == "controller"))
    e_src = errors(src, godot, ref_src, rotate_free=True)
    if a.mode != "replay":
        print(json.dumps({"model": a.model, "mode": a.mode, "nq": src.nq, "ticks": TICKS, "source": e_src}))
        return

    exp = mujoco.MjModel.from_xml_path(a.export)
    # The exported world has no keyframe (instances own theirs, SPEC §6.2): start it from the
    # Godot run's own initial qpos and the source keyframe's controls.
    ref_exp = run(a.model, exp, godot[0], src.key_ctrl[k])
    e_exp = errors(src, godot, ref_exp, rotate_free=False)
    # save_mjcf writes rounded numbers, so the export isn't bit-exact; reported for information.
    e_exp["bit_identical"] = bool(np.array_equal(godot, ref_exp))

    print(json.dumps({"model": a.model, "nq": src.nq, "ticks": TICKS, "source": e_src, "export": e_exp}))


if __name__ == "__main__":
    main()
