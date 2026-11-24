# SPEC §13 M1: at Engine.time_scale = 0.5, MuJoCo's simulated time stays exactly half of
# wall-clock physics time over 60 s, with no drift from the substep accumulator.
extends TestCase

const TICKS := 3600 # 60 s at 60 Hz
const XML := """
<mujoco><worldbody><body><joint type="hinge" axis="0 1 0"/>
<geom type="capsule" fromto="0 0 0 0 0 -1" size="0.02"/></body></worldbody></mujoco>
"""

var world: MujocoWorld
var max_err := 0.0
var err_30 := 0.0
var count_mismatch := 0
var substep_counts := {}

func _ready() -> void:
	Engine.time_scale = 0.5
	world = MujocoWorld.new()
	add_child(world)
	var inst := MujocoModel3D.new()
	inst.model = MujocoModel.from_string(XML)
	add_child(inst)
	world.stepped.connect(_on_stepped)

func _on_stepped(sim_time: float) -> void:
	var s: Dictionary = world.get_stats()
	var ticks: int = s["ticks"]
	var dt: float = s["timestep"]
	var wall := ticks / float(Engine.physics_ticks_per_second)
	var expected := wall * 0.5
	var err := absf(sim_time - expected)
	max_err = maxf(max_err, err)
	# Exact substep count: floor(expected / dt) up to rounding of the exact rational value.
	var exact_substeps := int(floor(expected / dt + 1e-9))
	if int(s["substeps_total"]) != exact_substeps:
		count_mismatch += 1
	substep_counts[s["substeps"]] = substep_counts.get(s["substeps"], 0) + 1
	if ticks == TICKS / 2:
		err_30 = err
	if ticks >= TICKS:
		Engine.time_scale = 1.0
		finish(max_err < dt and count_mismatch == 0, {
			"wall_time": wall, "sim_time": sim_time, "expected": expected,
			"final_error": err, "error_at_30s": err_30, "max_error": max_err,
			"substep_count_mismatches": count_mismatch, "substeps_per_tick": substep_counts})
