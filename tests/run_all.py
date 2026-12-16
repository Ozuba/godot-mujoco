#!/usr/bin/env python3
"""Runs every M1 acceptance test (SPEC §13) and prints a pass/fail table with the measured numbers.

usage: tests/run_all.py [--godot PATH] [--skip-render] [--keep] [--smoke]
  --godot        Godot 4.7 editor binary (default: $GODOT, then godot on PATH)
  --skip-render  skip the windowed rendering check (it needs a display)
  --keep         keep the work directory (screenshot, trajectories, exported pck)
  --smoke        a platform check: a few simulation, import and error-recovery tests, without the
                 reference venv, demo, exports or editor (CI on Windows and macOS)
Prerequisites: thirdparty/fetch.sh, and the extension built (see README.md).
"""
import argparse, json, os, platform, shutil, subprocess, sys, tempfile, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJECT = os.path.join(ROOT, "tests", "project")
DEMO = os.path.join(ROOT, "demo")
PY = os.path.join(ROOT, ".venv", "bin", "python")
BIN = os.path.join(ROOT, "addons", "godot_mujoco", "bin")


def godot(args, cwd=None, timeout=300, env=None, crash_ok=False):
    try:
        p = subprocess.run([GODOT] + args, cwd=cwd, capture_output=True, text=True, timeout=timeout, env=env)
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or b"").decode(errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
        return -1, out + "\n(timed out after %d s)" % timeout
    if p.returncode < 0 and not crash_ok:
        what = " ".join(a for a in args if a.startswith("--test=") or a.startswith("--editor-test") or a in ("--import", "--export-pack")) or args[-1]
        CRASHES.append("%s: signal %d" % (what, -p.returncode))
        print("Godot died from signal %d (%s); last output:\n%s" % (-p.returncode, " ".join(args), tail(p.stdout + p.stderr, 30)), flush=True)
    return p.returncode, p.stdout + p.stderr


def tail(text, n):
    return "\n".join("    " + l for l in text.splitlines()[-n:])


CRASHES = []
# On Windows, plain "bash" would find System32's WSL launcher before Git's bash.
BASH = shutil.which("bash") or "bash"


def result_line(output):
    for line in output.splitlines():
        if line.startswith("RESULT "):
            return json.loads(line[7:])
    return None


def import_project(path):
    # The first pass on a fresh project only registers the extension; its importers run on the second.
    # Godot itself aborts at exit after a fresh project's first pass (not in our frames); the second
    # pass must not crash.
    for i in range(2):
        godot(["--headless", "--path", path, "--import"], timeout=600, crash_ok=(i == 0))


def debug_library():
    """The debug library the editor loads on this platform (see godot_mujoco.gdextension)."""
    if sys.platform == "win32":
        return "godot_mujoco.windows.template_debug.x86_64.dll"
    if sys.platform == "darwin":
        return "libgodot_mujoco.macos.template_debug.universal.dylib"
    if platform.machine().lower() in ("aarch64", "arm64"):
        return "linux_arm64/libgodot_mujoco.linux.template_debug.arm64.so"
    return "libgodot_mujoco.linux.template_debug.x86_64.so"


def ensure_addon_link(project):
    """Git checks the projects' addon symlinks out as plain files where symlinks aren't available
    (Windows): put a copy of the addon there instead."""
    link = os.path.join(project, "addons", "godot_mujoco")
    if os.path.isdir(link):
        return
    if os.path.lexists(link):
        os.remove(link)
    shutil.copytree(os.path.join(ROOT, "addons", "godot_mujoco"), link)


def run_test(name, extra=(), override=None, display=False):
    cfg = os.path.join(PROJECT, "override.cfg")
    if override:
        with open(cfg, "w") as f:
            f.write(override)
    try:
        args = ([] if display else ["--headless"]) + ["--path", PROJECT, "--audio-driver", "Dummy"]
        if not display:
            args += ["--fixed-fps", "60"]
        args += ["res://main.tscn", "--", "--test=" + name] + list(extra)
        env = dict(os.environ)
        if display:
            env.setdefault("DISPLAY", ":0")
        code, out = godot(args, env=env)
    finally:
        if override and os.path.exists(cfg):
            os.remove(cfg)
    r = result_line(out)
    if r is None:
        tail = "\n".join(out.splitlines()[-15:])
        return {"passed": False, "error": "no result (exit %d)\n%s" % (code, tail)}
    return r


def downloads_test(work):
    """D77: models dropped into a project as downloaded (.xml MJCF, URDF packages) import as they are."""
    proj = os.path.join(work, "downloads")
    dl = os.path.join(proj, "downloads")
    os.makedirs(os.path.join(proj, "addons"))
    shutil.copytree(os.path.join(ROOT, "addons", "godot_mujoco"), os.path.join(proj, "addons", "godot_mujoco"))
    with open(os.path.join(proj, "project.godot"), "w") as f:
        f.write('config_version=5\n\n[application]\nconfig/name="downloads"\n')
    def write(rel, text):
        path = os.path.join(proj, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)
    # Menagerie, as downloaded: .xml only.
    src = os.path.join(PROJECT, "models", "menagerie", "franka_emika_panda")
    panda = os.path.join(dl, "franka_emika_panda")
    shutil.copytree(os.path.join(src, "assets"), os.path.join(panda, "assets"))
    for n in ("scene.xml", "panda.xml", "hand.xml"):
        shutil.copy(os.path.join(src, n), panda)
    # dm_control style: a model and the fragments it includes.
    write("downloads/suite/common/skybox.xml", '<mujoco>\n  <asset><texture name="sky" type="skybox" builtin="gradient" rgb1=".4 .6 .8" rgb2="0 0 0" width="32" height="32"/></asset>\n</mujoco>\n')
    write("downloads/suite/common/arm_body.xml", '<!-- uses a class the including model defines -->\n<mujoco>\n  <worldbody><body name="arm" pos="0 0 1"><joint name="shoulder" class="arm_joint"/><geom type="capsule" size="0.05" fromto="0 0 0 0.5 0 0"/></body></worldbody>\n</mujoco>\n')
    write("downloads/suite/reacher.xml", '<mujoco model="reacher">\n  <include file="./common/skybox.xml"/>\n  <default><default class="arm_joint"><joint type="hinge" axis="0 0 1" damping="0.1"/></default></default>\n  <include file="./common/arm_body.xml"/>\n</mujoco>\n')
    # A ROS package: package:// meshes without package roots, an ASCII STL, a name differing in case.
    write("downloads/my_robot_description/package.xml", '<?xml version="1.0"?>\n<package format="3"><name>my_robot_description</name><version>0.1.0</version></package>\n')
    v = [(0, 0, 0), (0.1, 0, 0), (0, 0.1, 0), (0, 0, 0.1)]
    stl = "solid t\n" + "".join(" facet normal 0 0 0\n  outer loop\n" + "".join("   vertex %g %g %g\n" % v[i] for i in t) + "  endloop\n endfacet\n"
                                 for t in ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))) + "endsolid t\n"
    write("downloads/my_robot_description/meshes/link.stl", stl)
    inertial = '<inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>'
    urdf = ('<?xml version="1.0"?>\n<robot name="my_robot">\n'
            '  <link name="base"><visual><geometry><mesh filename="package://my_robot_description/meshes/link.stl"/></geometry></visual>'
            '<collision><geometry><mesh filename="package://my_robot_description/meshes/LINK.STL"/></geometry></collision>' + inertial + '</link>\n'
            '  <link name="tip"><collision><geometry><box size="0.05 0.05 0.05"/></geometry></collision>' + inertial + '</link>\n'
            '  <joint name="j1" type="revolute"><parent link="base"/><child link="tip"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/>'
            '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>\n</robot>\n')
    write("downloads/my_robot_description/urdf/my_robot.urdf", urdf)
    write("downloads/my_robot_description/urdf/my_robot_as_xml.xml", urdf)
    # An XML file that has nothing to do with models.
    write("data/settings.xml", '<?xml version="1.0"?><config><volume>3</volume></config>\n')
    write("check.gd", """extends SceneTree
func _init():
	_run.call_deferred()
func _run():
	var r := {}
	for p in ["res://downloads/franka_emika_panda/scene.xml", "res://downloads/suite/reacher.xml",
			"res://downloads/my_robot_description/urdf/my_robot.urdf", "res://downloads/my_robot_description/urdf/my_robot_as_xml.xml"]:
		var m = load(p)
		var inst := MujocoModel3D.new()
		inst.model = m
		root.add_child(inst)
		r[p.get_file()] = {"joints": m.get_joint_names().size() if m else -1}
	for i in 30:
		await physics_frame
	for c in root.get_children():
		if c is MujocoModel3D and c.model:
			r[c.model.resource_path.get_file()]["finite"] = Array(c.get_qpos()).all(func(v): return is_finite(v)) and c.get_qpos().size() > 0
	print("RESULT " + JSON.stringify(r))
	quit()
""")
    # Opened in the editor once, as a user would: no --import pass first.
    code, log = godot(["--headless", "--editor", "--path", proj, "--quit-after", "3000"], timeout=600)
    def importer(rel):
        try:
            with open(os.path.join(proj, rel + ".import")) as f:
                for line in f:
                    if line.startswith("importer="):
                        return line.split("=", 1)[1].strip().strip('"')
        except OSError:
            return None
    expect = {
        "downloads/franka_emika_panda/scene.xml": "godot_mujoco.mjcf",
        "downloads/franka_emika_panda/panda.xml": "godot_mujoco.mjcf",
        "downloads/suite/reacher.xml": "godot_mujoco.mjcf",
        "downloads/suite/common/skybox.xml": "skip",
        "downloads/suite/common/arm_body.xml": "skip",
        "downloads/my_robot_description/package.xml": "skip",
        "downloads/my_robot_description/urdf/my_robot.urdf": "godot_mujoco.urdf",
        "downloads/my_robot_description/urdf/my_robot_as_xml.xml": "godot_mujoco.mjcf",
        "data/settings.xml": "skip",
    }
    got = {k: importer(k) for k in expect}
    code2, log2 = godot(["--headless", "--path", proj, "-s", "res://check.gd"], timeout=300)
    r = result_line(log2) or {}
    errors = [l for l in log.splitlines() if l.startswith("ERROR")]
    ok = got == expect and len(r) == 4 and all(v.get("joints", -1) > 0 and v.get("finite") for v in r.values()) and not errors
    return {"passed": ok, "importers": got, "models": r, "errors": errors[:5],
            "mismatch": {k: got[k] for k in expect if got[k] != expect[k]}}


def main():
    global GODOT
    ap = argparse.ArgumentParser()
    ap.add_argument("--godot", default=os.environ.get("GODOT") or shutil.which("godot"))
    ap.add_argument("--skip-render", action="store_true")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--smoke", action="store_true")
    a = ap.parse_args()
    GODOT = a.godot
    if not GODOT or not os.path.exists(GODOT):
        sys.exit("Godot binary not found: pass --godot or set $GODOT")
    GODOT = os.path.abspath(GODOT)
    if not os.path.exists(os.path.join(BIN, debug_library())):
        sys.exit("extension not built (%s missing): see README.md" % debug_library())

    work = tempfile.mkdtemp(prefix="godot_mujoco_tests_")
    rows = []  # (name, passed, measured)

    def add(name, r, measured):
        if r.get("skip"):
            rows.append((name, None, measured))
            print("  %-38s SKIP" % name, flush=True)
            return
        rows.append((name, bool(r.get("passed")), measured if r.get("passed") or "error" not in r else r["error"].splitlines()[0]))
        print("  %-38s %s" % (name, "PASS" if r.get("passed") else "FAIL"), flush=True)
        if not r.get("passed") and "error" in r:
            print(r["error"])

    def summarize():
        print()
        w = max(len(n) for n, _, _ in rows)
        print("%-*s  %-6s  %s" % (w, "Test", "Result", "Measured"))
        print("-" * (w + 60))
        for n, ok, m in rows:
            print("%-*s  %-6s  %s" % (w, n, "SKIP" if ok is None else ("PASS" if ok else "FAIL"), m))
        failed = [n for n, ok, _ in rows if ok is False]
        print("-" * (w + 60))
        print("%d passed, %d failed, %d skipped in %.0f s." % (
            sum(1 for _, ok, _ in rows if ok), len(failed), sum(1 for _, ok, _ in rows if ok is None), time.time() - t0))
        if CRASHES:
            # A crash after the result line (e.g. on exit) still fails the suite.
            print("Godot crashed (%d): %s" % (len(CRASHES), "; ".join(CRASHES)))
        if a.keep:
            print("Artifacts kept in " + work)
        else:
            shutil.rmtree(work, ignore_errors=True)
        sys.exit(1 if failed or CRASHES else 0)

    t0 = time.time()
    print("Preparing projects ...", flush=True)
    ensure_addon_link(PROJECT)
    subprocess.run([BASH, os.path.join(ROOT, "tests", "setup_models.sh"), PROJECT], check=True, capture_output=True)
    import_project(PROJECT)
    if a.smoke:
        print("Running smoke tests ...", flush=True)
        r = run_test("pendulum")
        add("Pendulum period (< 0.5%)", r, "T=%.6f s, error %.4f%%" % (r.get("period", 0), 100 * r.get("rel_error", 1)) if "period" in r else "")
        r = run_test("import_models")
        add("Models import, build visuals, simulate", r, "")
        r = run_test("api")
        add("Handles and instance API", r, "")
        r = run_test("threaded")
        add("Threaded stepping = unthreaded + 1 tick lag", r, "max diff %s" % r.get("max_diff") if "max_diff" in r else "")
        for case in ("fatal", "fatal_threaded", "diverge"):
            r = run_test("sim_errors", ["--case=" + case])
            add("MuJoCo errors: " + case, r, r.get("error_message", "")[:60])
        summarize()
    ensure_addon_link(DEMO)
    subprocess.run([BASH, os.path.join(ROOT, "tests", "setup_models.sh"), DEMO], check=True, capture_output=True)
    import_project(DEMO)

    print("Running tests ...", flush=True)
    r = run_test("pendulum")
    add("Pendulum period (< 0.5%)", r, "T=%.6f s, analytic %.6f s, error %.4f%%" % (r.get("period", 0), r.get("analytic", 0), 100 * r.get("rel_error", 1)) if "period" in r else "")

    exports = []
    for model, src in (("panda", "franka_emika_panda"), ("go2", "unitree_go2")):
        bin_path = os.path.join(work, model + ".bin")
        xml = os.path.join(work, model, "world.xml")
        r = run_test("compare", ["--model=" + model, "--bin=" + bin_path, "--export=" + xml])
        if r.get("passed"):
            p = subprocess.run([PY, "-I", os.path.join(ROOT, "tests", "reference.py"), "--model", model, "--bin", bin_path,
                                "--export", xml, "--source", os.path.join(ROOT, "thirdparty", "menagerie", src, "scene.xml")],
                               capture_output=True, text=True)
            try:
                ref = json.loads(p.stdout.strip().splitlines()[-1])
                s, e = ref["source"], ref["export"]
                worst = max(s["joint_max_err"], s["free_rot_max_err"])
                r = {"passed": worst < 1e-6 and s["free_pos_max_err"] < 1e-6}
                m = "vs source: joints %.2e rad" % s["joint_max_err"]
                if model == "go2":
                    m += ", base %.2e m / %.2e rad" % (s["free_pos_max_err"], s["free_rot_max_err"])
                m += "; vs save_mjcf export: joints %.2e rad" % e["joint_max_err"]
                exports.append((model, e))
            except Exception as ex:  # noqa: BLE001
                r, m = {"passed": False, "error": "reference failed: %s\n%s" % (ex, p.stderr[-2000:])}, ""
        else:
            m = ""
        add("Menagerie %s vs MuJoCo, 5 s (< 1e-6)" % model, r, m)

    r = run_test("import_models")
    add("Models import, build visuals, simulate", r,
        "visual nodes: panda %s, go2 %s; collada_arm %s Godot scenes" % (
            r.get("panda", {}).get("mesh_nodes"), r.get("go2", {}).get("mesh_nodes"), r.get("collada_scene_visuals")) if r.get("passed") else "")

    r = run_test("api")
    add("Handles and instance API", r, "rest contacts %s, normal force %.3f N, accel %s; teleport, reset, recompile-keeps-state, handle invalidation" % (
        r.get("contacts"), r.get("contact_force_balances_weight", 0), r.get("body_acceleration_world")) if r.get("passed") else "")

    if a.skip_render:
        rows.append(("Models render (windowed)", None, "skipped"))
    else:
        png = os.path.join(work, "render.png")
        r = run_test("render_models", ["--png=" + png], display=True)
        add("Models render (windowed)", r, "coverage %.0f%% of the frame" % (100 * r.get("coverage", 0)) if r.get("passed") else "")

    for threaded in (False, True):
        r = run_test("tick_order", override="[physics]\n3d/run_on_separate_thread=%s\n" % ("true" if threaded else "false"))
        ok = r.get("separate_thread") == threaded
        r["passed"] = r.get("passed") and ok
        add("Tick order, separate thread %s" % ("on" if threaded else "off"), r,
            "%s ticks, %s order violations, %s stale reads" % (r.get("ticks_checked"), r.get("order_violations"), r.get("stale_reads")))

    r = run_test("time_scale")
    add("time_scale 0.5 over 60 s", r, "sim %.13f s vs %.1f s, final error %.1e s, max %.2e s (< dt), substep mismatches %s" % (
        r.get("sim_time", 0), r.get("expected", 0), r.get("final_error", 0), r.get("max_error", 0), r.get("substep_count_mismatches")) if "sim_time" in r else "")

    # ---- M2 -----------------------------------------------------------------------------
    def reference(mode, model, bin_path, source):
        p = subprocess.run([PY, "-I", os.path.join(ROOT, "tests", "reference.py"), "--mode", mode, "--model", model,
                            "--bin", bin_path, "--source", os.path.join(ROOT, "thirdparty", "menagerie", source)],
                           capture_output=True, text=True)
        try:
            return json.loads(p.stdout.strip().splitlines()[-1])["source"], ""
        except Exception as ex:  # noqa: BLE001
            return None, "reference failed: %s\n%s" % (ex, p.stderr[-2000:])

    bin_path = os.path.join(work, "compose.bin")
    r = run_test("compose", ["--bin=" + bin_path])
    m = ""
    if r.get("passed"):
        e, err = reference("compose", "panda", bin_path, "franka_emika_panda/panda.xml")
        r = {"passed": bool(e) and e["joint_max_err"] < 1e-6} if e else {"passed": False, "error": err}
        m = "panda_nohand + hand composed in Godot vs panda.xml: joints %.2e rad" % e["joint_max_err"] if e else ""
    add("M2 composition vs hand-merged MJCF", r, m)

    r = {"passed": bool(exports) and all(e["joint_max_err"] < 1e-6 and e["free_pos_max_err"] < 1e-6 for _, e in exports)}
    add("M2 save_mjcf reloads and reproduces", r, ", ".join("%s %.2e rad" % (n, e["joint_max_err"]) for n, e in exports))

    bin_path = os.path.join(work, "controller.bin")
    r = run_test("controller", ["--bin=" + bin_path])
    m = ""
    if r.get("passed"):
        calls, rate = r.get("controller_calls"), r.get("rate_hz", 0)
        e, err = reference("controller", "go2", bin_path, "unitree_go2/scene.xml")
        r = {"passed": bool(e) and max(e["joint_max_err"], e["free_rot_max_err"], e["free_pos_max_err"]) < 1e-6} if e else {"passed": False, "error": err}
        m = "%s calls at %.1f Hz; vs mjcb_control in MuJoCo: joints %.2e rad, base %.2e m" % (calls, rate, e["joint_max_err"], e["free_pos_max_err"]) if e else ""
    add("M2 _substep PD controller at 500 Hz", r, m)

    r = run_test("state")
    add("M2 save_state / load_state replay", r, "%s ticks replayed, bit identical %s, max diff %s, other world rejected %s" % (
        r.get("ticks_replayed"), r.get("bit_identical"), r.get("max_diff"), r.get("other_world_rejected")) if "bit_identical" in r else "")

    r = run_test("m2_api")
    add("M2 runtime override, code models, settings", r, "override: 0 recompiles, effect %s; code model == XML (diff %s); manual step %s s; space gravity %s; pause; contacts %s" % (
        r.get("runtime_override_takes_effect"), r.get("code_model_matches_xml"), r.get("manual_step"), r.get("space_gravity_followed"), r.get("contact_signal")) if "manual_step" in r else "")

    # ---- M3 -----------------------------------------------------------------------------
    r = run_test("static_drop")
    add("M3 box rests on shared decomposed level", r, "%s convex pieces, at rest (%.1e m/s), penetration %.4f m <= margin %.3f, %s contacts with %s; hull bloat %.3f m" % (
        r.get("convex_pieces"), r.get("speed", 0), r.get("penetration", 0), r.get("margin", 0), r.get("contacts"), r.get("contact_other"),
        r.get("surface_gap", 0)) if "penetration" in r else "")

    jolt = '3d/physics_engine="Jolt Physics"\n'
    r = run_test("decompose_import")
    add("M6 import option: decompose concave meshes", r, "U-shaped mesh in %s pieces: box rests at %.3f m inside the U (hull: on top, %.3f m)" % (
        r.get("pieces"), r.get("decomposed_box_y", 0), r.get("hull_box_y", 0)) if "pieces" in r else "")
    # Reaction coupling: momentum across the engines, over mass ratios, threaded too.
    cases = [("1", "2", "0"), ("1", "2", "1"), ("10", "0.2", "0"), ("0.1", "10", "0")]
    rs = [run_test("coupling", ["--coupling=1", "--ball_mass=" + a, "--box_mass=" + b, "--threaded=" + t]) for a, b, t in cases]
    rk = run_test("coupling", ["--coupling=0", "--ball_mass=0.1", "--box_mass=10"])
    ok = all(x.get("passed") for x in rs)
    worst = max((x.get("momentum_rel_error", 1) for x in rs), default=1)
    emax = max((x.get("energy_ratio", 9) for x in rs), default=9)
    add("Reaction coupling conserves momentum", {"passed": ok}, "4 cases (mass ratios 1:2 threaded and not, 50:1, 1:100): momentum error <= %.1e, energy x%.2f at most; kinematic coupling at 1:100: momentum x%.0f, energy x%.0f" % (
        worst, emax, 1 + rk.get("momentum_rel_error", 0), rk.get("energy_ratio", 0)))
    # Linear and angular momentum through coupling and adoption, threaded and not (behaviour, not fields).
    ms = [run_test("momentum", ["--mode=" + mo, "--threaded=" + t]) for mo in ("couple", "adopt") for t in ("0", "1")]
    add("Momentum through coupling and adoption", {"passed": all(x.get("passed") for x in ms)},
        "spinning L-shaped Godot body hits a MuJoCo box off-centre: linear error <= %.1e, angular <= %.1e (couple, adopt; threaded and not)" % (
            max(x.get("linear_rel_error", 1) for x in ms), max(x.get("angular_rel_error", 1) for x in ms)))
    sm = [run_test("static_mujoco", ["--coupling=" + c]) for c in ("0", "1")]
    add("Static geoms in MuJoCo models", {"passed": all(x.get("passed") for x in sm)},
        "a Godot ball rests on an MJCF worldbody table at %.3f m (top 0.55 + r 0.05); raycasts hit it at %.3f m, collider %s" % (
            sm[0].get("ball_y", 0), sm[0].get("ray_hit_y", 0), (sm[0].get("ray_collider", "") or "").split(":")[0]))
    rr = {}
    for c in ("mujoco_ball", "godot_ball", "godot_ref"):
        for b in ("0", "0.5", "0.9"):
            rr[(c, b)] = run_test("restitution", ["--case=" + c, "--bounce=" + b])
    add("Godot bounce in MuJoCo contacts", {"passed": all(x.get("passed") for x in rr.values())},
        "rebound / drop for bounce 0.5 and 0.9: MuJoCo ball on Godot floor %.2f, %.2f; Godot ball on MuJoCo slab %.2f, %.2f; Godot alone %.2f, %.2f (MuJoCo capped at 0.46)" % tuple(
            rr[(c, b)].get("rebound_ratio", -1) for c in ("mujoco_ball", "godot_ball", "godot_ref") for b in ("0.5", "0.9")))
    r = run_test("isolation")
    add("A failing model is left out, the rest runs", r, "Panda keeps running (%s instance, %.2f s simulated) while a soft body that rejects the implicit integrator is left out with its error; Euler brings it back (%s instances)" % (
        (r.get("arm_runs") or [0, 0])[0], (r.get("arm_runs") or [0, 0])[1], r.get("soft_back_with_euler")) if "arm_runs" in r else "")
    sc = [run_test("scale", ["--threaded=" + t]) for t in ("0", "1")]
    sc_ok = all(x.get("passed") and x.get("go2_standing") and x.get("tick_median_us", 1e9) < 5000 and x.get("tick_p95_us", 1e9) < 10000 for x in sc)
    add("Scale: 10 robots, 300 Godot balls", {"passed": sc_ok}, "world tick median %.1f / p95 %.1f / max %.1f ms (threaded: %.1f / %.1f / %.1f); %s recompiles, %s couplings, stable" % (
        sc[0].get("tick_median_us", 0) / 1000, sc[0].get("tick_p95_us", 0) / 1000, sc[0].get("tick_max_us", 0) / 1000,
        sc[1].get("tick_median_us", 0) / 1000, sc[1].get("tick_p95_us", 0) / 1000, sc[1].get("tick_max_us", 0) / 1000,
        sc[0].get("recompiles"), sc[0].get("couplings")))
    dy = [run_test("dynamics", ["--threaded=" + t]) for t in ("0", "1")]
    d0 = dy[0]
    add("Jacobians, dynamics, computed torque, IK, welds", {"passed": all(x.get("passed") for x in dy)},
        "Jacobian vs finite differences %.1e; inverse dynamics vs M a %.0e; computed-torque tracking %.1e rad; IK to %.1f mm; MJCF weld holds %.1f mm; world weld carries a box %.1f mm (threaded too)" % (
            max(d0.get("jacobian_matches_fd") or [1]), d0.get("inverse_dynamics_linear_in_M", 1), d0.get("computed_torque_tracks", 1),
            1000 * d0.get("ik_reaches_target", 1), 1000 * abs(d0.get("mjcf_weld_holds", 1)), 1000 * d0.get("world_weld_carries_box", 1)) if "computed_torque_tracks" in d0 else "")
    sn = [run_test("scene_nodes", ["--threaded=" + t]) for t in ("0", "1")]
    s0 = sn[0]
    add("Scene nodes: name dropdowns, weld node, attachment contacts", {"passed": all(x.get("passed") for x in sn)},
        "MujocoWeld3D holds a box 0.6 m from the hand while swinging (%.1f mm) and through a recompile (%.1f mm), releases; attachment contact signals; body/keyframe dropdowns (threaded too)" % (
            1000 * s0.get("weld_holds_while_swinging", 1), 1000 * s0.get("weld_survives_recompile", 1)) if "weld_survives_recompile" in s0 and not isinstance(s0.get("weld_survives_recompile"), bool) else "")
    sh = [run_test("shapes", ["--threaded=" + t]) for t in ("0", "1")]
    h0 = sh[0]
    add("Trimeshes and convex shapes exact in MuJoCo", {"passed": all(x.get("passed") for x in sh)},
        "boxes on a trimesh floor/step/platform at %.1f/%.1f/%.1f mm from the true height; %s static pieces for 1812 triangles; balls roll off a spawned and a coupled convex wedge (threaded too)" % (
            1000 * abs(h0.get("box_on_trimesh_floor", 1) - 0.05), 1000 * abs(h0.get("box_on_trimesh_step", 1) - 0.25), 1000 * abs(h0.get("box_on_trimesh_platform", 1) - 0.70), h0.get("static_pieces")) if "box_on_trimesh_floor" in h0 else "")
    cm = {}
    for c in ("static_roll", "static_spin", "mirror_roll", "coupled_spin", "adopted_spin"):
        for m in ("1", "0"):
            cm[(c, m)] = run_test("contact_meta", ["--case=" + c, "--meta=" + m])
    cm[("bouncy", "1")] = run_test("contact_meta", ["--case=static_roll", "--meta=1", "--bounce=0.5"])
    cm[("bad", "1")] = run_test("contact_meta", ["--case=static_roll", "--bad=1"])
    frac = lambda k: cm[k].get("speed_fraction", -1)
    add("Contact metadata: torsional and rolling friction from Godot bodies", {"passed": all(x.get("passed") for x in cm.values())},
        "motion left after 1 s with / without metadata: shared floor rolling %.2f / %.2f, spinning %.2f / %.2f; runtime mirror rolling %.2f / %.2f; coupled ball spinning %.2f / %.2f; adopted %.2f / %.2f; bouncy floor %.2f; invalid metadata ignored %.2f" % (
            frac(("static_roll", "1")), frac(("static_roll", "0")), frac(("static_spin", "1")), frac(("static_spin", "0")),
            frac(("mirror_roll", "1")), frac(("mirror_roll", "0")), frac(("coupled_spin", "1")), frac(("coupled_spin", "0")),
            frac(("adopted_spin", "1")), frac(("adopted_spin", "0")), frac(("bouncy", "1")), frac(("bad", "1"))))
    jolt3 = '3d/physics_engine="Jolt Physics"\n'
    fe = [run_test("floor_escape", ["--seed=" + sd, "--fast=" + f, "--floor=0.2", "--ccd=0"], override="[physics]\n" + jolt3) for sd in ("1", "2") for f in ("0", "1")]
    add("Balls around robots stay above the floor (Jolt)", {"passed": all(x.get("passed") for x in fe)},
        "%d balls thrown at 9 m/s or lobbed at the Go2 onto a 0.2 m floor, %d couplings: %d through the floor" % (
            sum(x.get("balls", 0) for x in fe), sum(x.get("couplings", 0) for x in fe), sum(x.get("fell", 0) for x in fe)))
    r = run_test("perturb")
    add("Mouse drag (MujocoPerturber), monitors", r, "box held at the cursor by %.2f N (weight 9.81), arm link pulled with %.0f N, Godot box lifted to %.2f m; monitors %s" % (
        r.get("force_close_to_weight", 0), (r.get("arm_pulled") or [0, 0])[1], r.get("godot_box_lifted", 0), r.get("monitors_registered")) if "force_close_to_weight" in r else "")
    r = run_test("flex_probe")
    add("Deformables: cloth, soft body, cable, tendon", r, "cloth rests at %.3f, soft cube top %.3f, cable tip %.3f, weight %.3f m (standalone MuJoCo: 0.355, 0.151, 0.246, 0.600)" % (
        r["cloth"]["end_y"], r["soft"]["end_y"], r["cable"]["end_y"], r["tendon"]["end_y"]) if "cloth" in r and r["cloth"].get("end_y") is not None else "")
    # Planes and height fields of models in Godot physics, mocap, tendons, exact rays, deforming
    # visuals and flex proxies, debug draw (D66-D71); Godot Physics and Jolt, threaded and not.
    ft = {}
    for eng, ov in (("godot", None), ("jolt", "[physics]\n" + jolt)):
        for c in ("floor", "visuals", "ray", "mocap"):
            ft[(c, eng, "0")] = run_test("features", ["--case=" + c], override=ov)
    for c in ("mocap", "tendon", "ray", "visuals"):
        ft[(c, "godot", "1")] = run_test("features", ["--case=" + c, "--threaded=1"])
    ft[("tendon", "godot", "0")] = run_test("features", ["--case=tendon"])
    ft[("debug", "godot", "0")] = run_test("features", ["--case=debug"])
    for t in ("0", "1"):
        ft[("frames", "godot", t)] = run_test("features", ["--case=frames", "--threaded=" + t])
        ft[("cloth", "godot", t)] = run_test("features", ["--case=cloth", "--threaded=" + t])
    g = lambda c, k, e="godot", t="0": ft[(c, e, t)].get(k, -1)
    add("Model floors in Godot, mocap, tendons, exact rays", {"passed": all(x.get("passed") for x in ft.values())},
        "Godot ball on an MJCF plane %.3f / height field %.3f m (Jolt %.3f / %.3f; exact 0.55 / 1.35); mocap pose error %.0e through a recompile; tendon length %.4f at limit 0.6, limit force %.1f N, actuator %.1f N; mj_ray hits box top at %.4f, skips transparent geoms; adopted cube's MuJoCo faces %.0e m from Godot's (threaded too)" % (
            g("floor", "ball_on_plane"), g("floor", "ball_on_hfield"), g("floor", "ball_on_plane", "jolt"), g("floor", "ball_on_hfield", "jolt"),
            g("mocap", "pose_after_recompile"), g("tendon", "length"), g("tendon", "limit_force"), g("tendon", "actuator_force"), g("ray", "top_y"), g("frames", "cube_face_error")))
    add("Flex, tendon, skin and height field visuals; flex proxies; debug draw", {"passed": all(ft[k].get("passed") for k in ft if k[0] in ("visuals", "debug", "cloth"))},
        "cloth drawn from %.2f to %.3f m, Godot ray hits it at %.3f m (Jolt too); Godot balls dropped and thrown at a cloth rest in it at %.2f / %.2f m (threaded too); skin follows its bone %s, tendon drawn %s; debug lines: tetrahedron %s (hull), 3x3 height field %s, joint limits %s" % (
            g("visuals", "cloth_start_y"), g("visuals", "cloth_end_y"), g("visuals", "ray_cloth_y"), g("cloth", "dropped_y"), g("cloth", "thrown_y"), g("visuals", "skin_follows_bob"), g("visuals", "tendon_drawn"),
            g("debug", "mesh_lines"), g("debug", "hfield_lines"), g("debug", "limit_lines")))
    r = run_test("raycast", override="[physics]\n" + jolt)
    add("M3 raycast hits moving arm, returns handle", r, "%s/%s rays hit %s; hand moved %.2f m; %s proxies (%s)" % (
        r.get("arm_hits"), r.get("rays"), r.get("hit_bodies"), r.get("hand_travel", 0), r.get("proxies"), r.get("physics_engine")) if "rays" in r else "")

    for threaded in (False, True):
        r = run_test("ball_bounce", override="[physics]\n" + jolt + "3d/run_on_separate_thread=%s\n" % ("true" if threaded else "false"))
        r["passed"] = r.get("passed") and r.get("engine") == "Jolt Physics" and r.get("separate_thread") == threaded
        add("M3 Jolt ball bounces off arm, thread %s" % ("on" if threaded else "off"), r, "closest x %.3f m, comes back at %.2f m/s (%s)" % (
            r.get("closest_x", 0), r.get("max_vx_back", 0), r.get("engine")) if "closest_x" in r else "")

    r = run_test("m3_api")
    add("M3 shape mapping and change tracking", r, "%s shared geoms; rests on height map %.3f, plane %.3f, capsule %.3f; move/add recompile once, still: none" % (
        r.get("shared_geoms"), r.get("rests_on_heightmap_peak", 0), r.get("rests_on_world_boundary", 0), r.get("rests_on_capsule", 0)) if "shared_geoms" in r else "")

    # ---- M4 -----------------------------------------------------------------------------
    r = run_test("mirror_door")
    add("M4 AnimatableBody3D door pushes MuJoCo box", r, "box pushed %.2f m by %.2f m of door travel, max overlap %.3f m" % (
        r.get("box_pushed", 0), r.get("door_travel", 0), r.get("max_overlap", 0)) if "box_pushed" in r else "")
    r = run_test("mirror_wall")
    add("M4 wheeled robot blocked by CharacterBody3D", r, "drove at %.2f m/s, stopped (%.3f m/s), front gap %.3f m (soft contact), person moved %.3f m" % (
        r.get("max_speed", 0), r.get("final_speed", 0), r.get("front_gap", 0), r.get("person_moved", 0)) if "max_speed" in r else "")
    r = run_test("mirror_contacts")
    add("M4 no mirror-static or mirror-mirror contacts", r, "mirror-static %s, mirror-mirror %s, mirror-MuJoCo %s; ball rests on mirror at %.3f m" % (
        r.get("mirror_static_contacts"), r.get("mirror_mirror_contacts"), r.get("mirror_mujoco_contacts"), r.get("ball_rests_on_mirror_at", 0)) if "mirrors" in r else "")

    # ---- Recompile cost (SPEC §6.5, §7.3) -----------------------------------------------
    rb = run_test("recompile_hitch")
    rs = run_test("recompile_hitch", ["--sync=1"])
    rb["passed"] = rb.get("passed") and rs.get("passed")
    add("Recompile without frame hitch; pool spawns", rb, "Panda+Go2 recompile (%.0f ms on a worker): worst frame %.2f ms (steady %.2f) vs %.1f ms synchronous; 10 spawned mirrors: worst frame %.2f ms, 0 recompiles" % (
        rb.get("compile_ms", 0), rb.get("worst_frame_during_recompile_ms", 0), rb.get("worst_steady_frame_ms", 0),
        rs.get("worst_frame_during_recompile_ms", 0), rb.get("worst_frame_spawning_10_ms", 0)) if "compile_ms" in rb else "")
    r = run_test("mirror_pool")
    add("M5 mirror pool: spawn/free without recompile", r, "%s spawned primitive mirrors from the pool, 0 recompiles; spawned door pushes box %.2f m; freed spares return; exhausted pool recompiles once; a convex body gets its exact shape with one more" % (
        r.get("spawned_mirrors"), r.get("spawned_door_pushes", 0)) if "spawned_door_pushes" in r else "")

    # ---- M5 adoption ----------------------------------------------------------------------
    jolt = '3d/physics_engine="Jolt Physics"\n'
    r = run_test("adopt_grasp", override="[physics]\n" + jolt)
    add("M5 arm grasps and lifts a Jolt box (adopted)", r, "lifted %.2f m while adopted; released to Godot, rests at y=%.4f; momentum error Godot->MuJoCo %.1e, MuJoCo->Godot %.1e (float32 storage); %s recompiles" % (
        r.get("lifted", 0), r.get("rests_on_godot_floor", 0), r.get("momentum_godot_to_mujoco", 1), r.get("momentum_mujoco_to_godot", 1), r.get("no_recompiles")) if "lifted" in r else "")
    r = run_test("adopt_exact", override="[physics]\n" + jolt)
    add("M5 exact tool recompiles once, never again", r, "recompiles: first adoption %s, again %s, identical tool %s; momentum error %.1e" % (
        r.get("first_adoption_recompiles_once"), r.get("second_adoption_no_recompile"), r.get("identical_shapes_reuse_slot"), r.get("momentum_exact_slot", 1)) if "first_adoption_recompiles_once" in r else "")

    # ---- M6 performance and threading -------------------------------------------------------
    ra = run_test("perf", ["--scene=arm"])
    rh = run_test("perf", ["--scene=humanoid"])
    ra["passed"] = ra.get("passed") and rh.get("passed")
    add("M6 performance targets (SPEC 11.1)", ra, "arm + %s shared geoms: %.0f us/tick median (target 500); humanoid (%s dofs) on terrain: %.0f us (target 2000); sync %.1f us per 10 bodies (target 100)" % (
        ra.get("shared_geoms"), ra.get("median_tick_us", 0), rh.get("nv"), rh.get("median_tick_us", 0), max(ra.get("sync_us_per_10_bodies", 0), rh.get("sync_us_per_10_bodies", 0))) if "median_tick_us" in ra and "median_tick_us" in rh else "")
    r = run_test("threaded")
    add("M6 threaded stepping = unthreaded + 1 tick lag", r, "bit identical with one tick of lag: %s (max diff %s); main-thread tick %.0f us threaded vs %.0f us" % (
        r.get("identical_with_one_tick_lag"), r.get("max_diff"), r.get("median_main_thread_tick_us_threaded", 0), r.get("median_main_thread_tick_us_unthreaded", 0)) if "max_diff" in r else "")

    # D78: MuJoCo errors halt the world instead of crashing; divergence restarts it from the initial state.
    for case, label in (("fatal", "MuJoCo error: reset, halt, resume"), ("fatal_threaded", "MuJoCo error on the worker thread"),
                        ("diverge", "Divergence restarts from initial state")):
        r = run_test("sim_errors", ["--case=" + case])
        if case == "diverge":
            m = "2 resets detected, restarted at %.4f rad (initial 0.3, MuJoCo's qpos0 is 0)" % r.get("position_3", 0) if "position_3" in r else ""
        else:
            m = "'%s...', state reset (max qpos diff %.0e), halted, resumed by reset()" % (
                r.get("error_message", "")[:40], r.get("qpos_reset_error", 1)) if "error_message" in r else ""
        add(label, r, m)

    out = os.path.join(work, "editor.json")
    code, log = godot(["--headless", "-e", "--path", PROJECT, "--audio-driver", "Dummy", "--", "--editor-test=" + out], timeout=120)
    r = result_line(log) or {"passed": False, "error": "no result (exit %d)" % code}
    gz = r.get("joint_gizmo", {})
    add("Editor behaviour (§9.3) and tools (D75, D76)", r, "compiles (%s visual nodes), %s ticks, write ignored %s, %s recompile for 20 edits, %s for a move, %s nodes saved; warning on bad override %s; dropped model created %s; gizmo dragged %s by %.2f, undo %s, clicked body %s = cast_ray %s" % (
        r.get("visual_nodes"), r.get("ticks"), r.get("write_ignored"), r.get("recompiles_for_20_edits"), r.get("recompiles_for_move"), r.get("saved_node_count"),
        "no_such_joint" in r.get("warnings", {}).get("bad_override", ""), r.get("viewport_drop", {}).get("created"),
        gz.get("dragged"), abs(gz.get("q_after", 0) - gz.get("q_before", 0)), gz.get("undo_restores"), gz.get("tree_selected"), gz.get("cast_ray_body")) if "ticks" in r else "")

    r = downloads_test(work)
    add("Downloaded models import as they are (D77)", r, "%d/%d files imported or set aside as expected (Menagerie .xml, dm_control fragments, ROS package.xml, URDF with package:// + ASCII STL + case, URDF as .xml, unrelated XML); %d models load and simulate; %d import errors%s" % (
        len(r["importers"]) - len(r["mismatch"]), len(r["importers"]), sum(1 for v in r["models"].values() if v.get("finite")), len(r["errors"]),
        "; mismatch %s" % r["mismatch"] if r["mismatch"] else ""))

    # Interaction demo (demo/interaction.tscn): every kind of interaction at once, threaded.
    out = os.path.join(work, "interaction.json")
    code, log = godot(["--headless", "--path", DEMO, "--audio-driver", "Dummy", "--fixed-fps", "60", "res://interaction.tscn",
                       "--", "--smoke=" + out], timeout=300)
    r = result_line(log) or {"passed": False, "error": "no result (exit %d)" % code}
    add("Showcase demo: all eight stations", r, "%s pick-and-place cycles, %s boxes in the bin; Go2 pushed %.2f m, standing %s; crates swept %.2f m; humanoid down the trimesh stairs %s times; %s welds, %s crates delivered; cart-pole within %.2f rad through %s shoves; hammock held %s balls; crane load swung %.2f m on a rope up to %.0f N; pulley weight down %.2f m" % (
        r.get("cycles"), r.get("boxes_in_bin"), r.get("go2_max_push", 0), r.get("go2_standing"), r.get("crates_moved", 0), r.get("humanoid_tumbles"), r.get("welds"), r.get("crates_delivered"), r.get("cartpole_max_angle", 9), r.get("cartpole_shoves"),
        r.get("hammock_balls_held"), r.get("crane_max_swing", 0), r.get("rope_max_force", 0), -r.get("pulley_heavy_lowest", 0)) if "cycles" in r else "")

    # Export test: .pck of the demo, run next to a copy of the engine binary with no sources.
    exp = os.path.join(work, "export")
    os.makedirs(exp)
    pck = os.path.join(exp, "demo.pck")
    _, export_log = godot(["--headless", "--path", DEMO, "--export-pack", "Linux", pck], timeout=600)
    names = subprocess.run([sys.executable, os.path.join(ROOT, "tests", "pck_list.py"), pck], capture_output=True, text=True).stdout.split()
    sources = [n for n in names if n.rsplit(".", 1)[-1] in ("mjcf", "xml", "urdf", "dae", "obj", "stl")]
    run_dir = os.path.join(work, "run")
    os.makedirs(run_dir)
    shutil.copy(pck, run_dir)
    for lib in ("libgodot_mujoco.linux.template_debug.x86_64.so", "libmujoco.so.4.0.1"):
        shutil.copy(os.path.join(BIN, lib), run_dir)
    exe = os.path.join(run_dir, "demo.x86_64")
    try:
        os.link(GODOT, exe)
    except OSError:
        shutil.copy(GODOT, exe)
    def run_pck():
        p = subprocess.run([exe, "--headless", "--main-pack", "demo.pck", "--fixed-fps", "60", "--audio-driver", "Dummy", "res://main.tscn", "--",
                            "--smoke=" + os.path.join(run_dir, "smoke.json")], cwd=run_dir, capture_output=True, text=True, timeout=300)
        if p.returncode < 0:
            CRASHES.append("exported demo: signal %d" % -p.returncode)
        return result_line(p.stdout + p.stderr) or {"passed": False, "error": "no result (exit %d)\n%s" % (p.returncode, tail(p.stdout + p.stderr, 20))}
    r = run_pck()
    if not r.get("passed"):
        r["error"] = r.get("error", "failed") + "\n  export log:\n" + tail(export_log, 25)
    r["passed"] = r.get("passed") and not sources and r.get("source_files_present") is False
    add("Exported .pck runs without sources", r, "pck %.1f MB, %d files, %d source files in pck; panda/go2/collada qpos finite, go2 standing at %.3f m" % (
        os.path.getsize(pck) / 1e6, len(names), len(sources), r.get("go2_base_height", 0)) if "go2_base_height" in r else "")

    # The release library: release exports load it. The editor binary only loads debug libraries,
    # so the release build goes in under the debug name and runs the same exported demo.
    release_lib = os.path.join(BIN, "libgodot_mujoco.linux.template_release.x86_64.so")
    if os.path.exists(release_lib):
        shutil.copy(release_lib, os.path.join(run_dir, "libgodot_mujoco.linux.template_debug.x86_64.so"))
        r = run_pck()
        add("Release library runs the exported demo", r, "template_release build: panda/go2/collada qpos finite, go2 standing at %.3f m" % (
            r.get("go2_base_height", 0)) if "go2_base_height" in r else "")
    else:
        add("Release library runs the exported demo", {"passed": False, "error": "not built"}, "tools/build.sh release first")
    os.remove(exe)

    # A real release export, when Godot's export templates are installed.
    templates = os.path.expanduser("~/.local/share/godot/export_templates/4.7.1.stable/linux_release.x86_64")
    if os.path.exists(templates):
        rel = os.path.join(work, "release")
        os.makedirs(rel)
        rexe = os.path.join(rel, "demo.x86_64")
        godot(["--headless", "--path", DEMO, "--export-release", "Linux", rexe], timeout=600)
        p = subprocess.run([rexe, "--headless", "--fixed-fps", "60", "--audio-driver", "Dummy", "res://main.tscn", "--", "--smoke=" + os.path.join(rel, "smoke.json")],
                           cwd=rel, capture_output=True, text=True, timeout=300)
        r = result_line(p.stdout + p.stderr) or {"passed": False, "error": "no result (exit %d)" % p.returncode}
        add("Release export (official template) runs", r, "go2 standing at %.3f m" % r.get("go2_base_height", 0) if "go2_base_height" in r else "")
    else:
        add("Release export (official template) runs", {"skip": True}, "export templates not installed")

    summarize()


if __name__ == "__main__":
    main()
