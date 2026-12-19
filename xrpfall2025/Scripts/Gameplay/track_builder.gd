extends Node

const START_POSITION := Vector3.ZERO
const START_FACING := Vector3.FORWARD

const TrackGeometry = preload("res://Scripts/Gameplay/track_geometry.gd")
const START_RADIUS_M := TrackGeometry.START_RADIUS_M
const UNITS_PER_METRE := TrackGeometry.UNITS_PER_METRE
const PATH_STEP_M := TrackGeometry.PATH_STEP_M
var geometry := TrackGeometry.new()

# Extra distance out before the finish button hides, so it doesn't flicker at the edge
const FINISH_MARGIN_M := 0.03
# The path: a point every this far driven (metres), drawn as a road this half-wide
# (metres, as real_track.tscn)
const ROAD_HALF_WIDTH_M := 0.22225
const ROAD_COLOR := Color(0.165, 0.196, 0.259)
# Width of the white edge lines, as real_track.tscn's, in metres
const EDGE_LINE_M := 0.02

# The lap can be finished once the path is at least this long (metres)
const MIN_LAP_M := 1.5
# Seconds between the TRACE YOUR TRACK box's nudges
const PROMPT_BUMP_EVERY_S := 1.8
const PROMPT_TRACE := ["TRACE YOUR TRACK", "Drive the path you want, then come back into the checkered circle to finish"]
const PROMPT_LINE_UP := ["LINE UP TO FINISH", "Put the real kart right where it started, facing the same way, then press FINISH TRACK"]

const TRACKS_DIR := "user://tracks"
const TRACK_TEMPLATE := "res://real_track.tscn"
# Fusion records the lap here and makes the AprilTag map from it (fusion_track_mapper.py)
const RECORDING_DIR := "user://track_recording"
const TAG_MAP_TIMEOUT_MS := 60000
# Fusion's corrected lap must be this close (fraction) to the game's lap length, or
# the map isn't used
const LAP_LENGTH_TOLERANCE := 0.3
const RACE_SETUP_SCENE := "res://Scenes/GameplayScenes/customization_screen.tscn"

# Path recording:
#   OFF         - not building yet
#   WAIT_EXIT   - in the circle; starts when the kart drives out
#   RECORDING   - the path follows the kart
#   WAIT_ENTER  - cleared; waiting for the kart to re-enter the circle
#   FINISHED    - lap closed; the save / restart popup is up
enum PathMode { OFF, WAIT_EXIT, RECORDING, WAIT_ENTER, FINISHED }

@onready var player = $CarManager/Player
@onready var hud: Control = $CanvasLayer/HUD
@onready var popup: Control = $PopupLayer/TrackBuilderPopup
@onready var build_button: Button = $CanvasLayer/BuildButton
@onready var trace_prompt: Control = $CanvasLayer/TracePrompt
@onready var finish_button: Button = $CanvasLayer/FinishButton
@onready var restart_group: Control = $CanvasLayer/RestartGroup
@onready var clear_group: Control = $CanvasLayer/ClearGroup
@onready var ground_mesh: Node3D = $Ground/MeshInstance3D
@onready var minimap: Control = $MinimapSystem/Minimap
@onready var finished_popup: Control = $PopupLayer/TrackFinishedPopup

var start_circle: Node3D
var path_mode := PathMode.OFF
# The path so far, in world units (starts at the circle's centre)
var path_points := PackedVector3Array()
var path_length := 0.0
# Back in the circle with a full lap: the finish button is up
var can_finish := false
# The finished lap for the preview and saving: the road, and the tag map in the
# track's frame (empty: no tags)
var finished_curve: Curve3D
var finished_tags := {}
# Counts up each new start, so a map for a discarded lap isn't used; map_cmd is
# the command making it (0: none)
var attempt := 0
var map_cmd := 0
var recording_tags := false
var path_mesh := ImmediateMesh.new()
var path_material := StandardMaterial3D.new()
var edge_material := StandardMaterial3D.new()


func _ready() -> void:
	player.Init(START_POSITION, null, 0, START_FACING)
	NetworkReceiver.send_fusion_start(null)
	hud.countdown_finished.connect(Callable(player, "RaceStarted"))
	hud.countdown_finished.connect(func(): build_button.visible = true)
	hud.set_process_input(false)
	popup.start_pressed.connect(_on_start_pressed)
	build_button.pressed.connect(_on_build_pressed)
	finish_button.pressed.connect(_on_finish_pressed)
	$CanvasLayer/RestartGroup/RestartButton.pressed.connect(_on_restart_pressed)
	$CanvasLayer/ClearGroup/ClearButton.pressed.connect(_on_clear_pressed)
	finished_popup.save_pressed.connect(_save_track)
	finished_popup.restart_pressed.connect(_on_finished_restart)

	for mat in [path_material, edge_material]:
		mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	path_material.albedo_color = ROAD_COLOR
	edge_material.albedo_color = Color.WHITE
	var path_node := MeshInstance3D.new()
	path_node.name = "Path"
	path_node.mesh = path_mesh
	path_node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(path_node)


func _on_start_pressed() -> void:
	hud.set_process_input(true)
	hud.start_countdown()


func _on_build_pressed() -> void:
	build_button.disabled = true
	build_button.pivot_offset = build_button.size / 2.0
	var outro := create_tween().set_parallel()
	outro.tween_property(build_button, "scale", Vector2.ONE * 0.6, 0.15) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(build_button, "modulate:a", 0.0, 0.15)
	outro.chain().tween_callback(func(): build_button.visible = false)

	_place_start_circle()
	_pop_in(trace_prompt, 0.08)
	_start_prompt_bump()
	_pop_in(restart_group, 0.12)
	_pop_in(clear_group, 0.12)


func _on_restart_pressed() -> void:
	_place_start_circle()


func _on_clear_pressed() -> void:
	_clear_path()
	path_mode = PathMode.WAIT_ENTER


func _physics_process(_delta: float) -> void:
	if path_mode == PathMode.OFF or not is_instance_valid(start_circle):
		return
	var body := _kart_body()
	if body == null:
		return
	var at := body.global_position
	var centre := start_circle.global_position
	var from_centre := Vector2(at.x - centre.x, at.z - centre.z).length() / UNITS_PER_METRE
	var inside := from_centre <= START_RADIUS_M
	match path_mode:
		PathMode.WAIT_EXIT:
			if not inside:
				# the path runs from the middle of the circle, where the track starts
				path_mode = PathMode.RECORDING
				if recording_tags:
					NetworkReceiver.send_fusion_cmd({"cmd": "lap_start"})
				_add_path_point(centre)
				_add_path_point(at)
		PathMode.RECORDING:
			# in the circle the path pauses while the kart lines up; driving out continues it
			var near := from_centre <= START_RADIUS_M + (FINISH_MARGIN_M if can_finish else 0.0)
			var was_waiting := can_finish
			_set_can_finish(near and path_length >= MIN_LAP_M * UNITS_PER_METRE)
			if can_finish and not was_waiting:
				# where it came in, which is where the track ends (_without_lining_up)
				_add_path_point(at)
			if not can_finish and path_points[-1].distance_to(Vector3(at.x, 0.0, at.z)) >= PATH_STEP_M * UNITS_PER_METRE:
				_add_path_point(at)
		PathMode.WAIT_ENTER:
			if inside:
				path_mode = PathMode.WAIT_EXIT


func _set_can_finish(can: bool) -> void:
	if can == can_finish:
		return
	can_finish = can
	if can:
		_set_prompt(PROMPT_LINE_UP)
		finish_button.disabled = false
		_pop_in(finish_button, 0.0)
		# focused, so the wheel's X (or a gamepad's A) presses it while driving
		finish_button.grab_focus()
	else:
		_set_prompt(PROMPT_TRACE)
		finish_button.release_focus()
		finish_button.disabled = true
		finish_button.visible = false


func _set_prompt(text: Array) -> void:
	$CanvasLayer/TracePrompt/Column/Title.text = text[0]
	$CanvasLayer/TracePrompt/Column/Subtitle.text = text[1]


func _on_finish_pressed() -> void:
	if path_mode == PathMode.RECORDING and can_finish:
		_finish_lap(start_circle.global_position)


func _add_path_point(at: Vector3) -> void:
	var p := Vector3(at.x, 0.0, at.z)
	if not path_points.is_empty():
		path_length += path_points[-1].distance_to(p)
	path_points.append(p)
	_draw_path()


func _clear_path() -> void:
	_set_can_finish(false)
	path_points.clear()
	path_length = 0.0
	_draw_path()


func _finish_lap(centre: Vector3) -> void:
	path_mode = PathMode.FINISHED
	_set_can_finish(false)
	if recording_tags:
		NetworkReceiver.send_fusion_cmd({"cmd": "lap_end"})
	_add_path_point(centre)
	SoundManager.play_lap_complete()
	# no driving while the popup is up (the name box needs the keyboard); stops the XRP too
	player.SetControlsEnabled(false)
	finished_popup.open(_free_track_name("Track"))
	_prepare_track()


# The finished track for the popup's map: the traced road first, then fusion's
# corrected one with the tags once ready
func _prepare_track() -> void:
	finished_tags = {}
	finished_curve = geometry.track_curve(_path_in_metres())
	_show_preview(recording_tags)
	if not recording_tags:
		return
	var this_attempt := attempt
	var tag_map := await _make_tag_map()
	if attempt != this_attempt:
		return
	if not tag_map.is_empty():
		finished_curve = geometry.track_curve(geometry.corrected_lap(tag_map))
		finished_tags = geometry.tags_in_track_frame(tag_map, finished_curve)
	_show_preview(false)


func _show_preview(working: bool) -> void:
	# the same frame as the tags': +y towards the curve's second point
	var second := finished_curve.get_point_position(1)
	var ahead := Vector2(second.x, -second.z).normalized()
	var right := Vector2(ahead.y, -ahead.x)
	var road := PackedVector2Array()
	var points := finished_curve.get_baked_points()
	for i in range(0, points.size(), 3):
		var p := Vector2(points[i].x, -points[i].z)
		road.append(Vector2(p.dot(right), p.dot(ahead)))
	var tags := []
	for id in finished_tags.get("tags", {}):
		var tag: Dictionary = finished_tags["tags"][id]
		var q: Array = tag["orientation_wxyz"]
		# a tag's z axis points into it, so it faces the other way
		var out := Quaternion(q[1], q[2], q[3], q[0]) * Vector3(0, 0, -1)
		tags.append({"id": id, "at": Vector2(tag["position_m"][0], tag["position_m"][1]),
			"facing": Vector2(out.x, out.y).normalized()})
	finished_popup.show_track(road, ROAD_HALF_WIDTH_M, tags, finished_curve.get_baked_length(), working)


func _on_finished_restart() -> void:
	player.SetControlsEnabled(true)
	_place_start_circle()


# Saves the lap as a track like TRACK_TEMPLATE, with its tag map beside it if tags
# were seen, then opens race setup with it chosen
func _save_track(track_name: String) -> void:
	var track: Node3D = load(TRACK_TEMPLATE).instantiate()
	track.get_node("Final Path").curve = finished_curve
	# copy the template's materials into the new file
	for node in track.get_children():
		if "material" in node and node.material != null:
			node.material = node.material.duplicate()
	track.scene_file_path = ""
	var packed := PackedScene.new()
	var err := packed.pack(track)
	track.free()
	var path := "%s/%s.tscn" % [TRACKS_DIR, _free_track_name(track_name)]
	var map_path := path.get_basename() + ".json"
	if err == OK:
		DirAccess.make_dir_recursive_absolute(TRACKS_DIR)
		err = ResourceSaver.save(packed, path)
	if err != OK:
		push_error("[TrackBuilder] couldn't save the track to %s (error %d)" % [path, err])
		finished_popup.open(track_name)
		return
	print("[TrackBuilder] saved ", ProjectSettings.globalize_path(path))
	# remove a map left over from an old track of the same name
	if FileAccess.file_exists(map_path):
		DirAccess.remove_absolute(map_path)
	if not finished_tags.is_empty():
		_save_tag_map(map_path)
	LevelData.level_path = path
	SceneTransition.change_scene(RACE_SETUP_SCENE)


# Fusion's tag map of the lap (see fusion_track_mapper.py), or empty if there isn't a
# good one (the track is saved without tags)
func _make_tag_map() -> Dictionary:
	var seq := NetworkReceiver.send_fusion_cmd({"cmd": "build_map"}, TAG_MAP_TIMEOUT_MS)
	map_cmd = seq
	var done: Array = [0, false]
	while done[0] != seq:
		done = await NetworkReceiver.fusion_cmd_done
	if map_cmd != seq:
		return {}   # restarted
	map_cmd = 0
	if not done[1]:
		push_warning("[TrackBuilder] no tag map for this track (no tags seen well enough?)")
		return {}
	var data = JSON.parse_string(FileAccess.get_file_as_string(RECORDING_DIR + "/track_map.json"))
	if not data is Dictionary or not data.has("lap_path"):
		push_warning("[TrackBuilder] couldn't read fusion's tag map")
		return {}
	var lap := geometry.corrected_lap(data)
	var length := geometry.path_length(lap)
	var driven := geometry.path_length(_path_in_metres())
	var outside := lap.any(func(p: Vector2): return p.length() > START_RADIUS_M)
	if not outside or absf(length - driven) > driven * LAP_LENGTH_TOLERANCE:
		push_warning("[TrackBuilder] fusion's lap is %.1f m but %.1f m was driven; saving without tags" % [length, driven])
		return {}
	return data


func _save_tag_map(path: String) -> void:
	var file := FileAccess.open(path, FileAccess.WRITE)
	if file == null:
		push_error("[TrackBuilder] couldn't save the tag map to %s" % path)
		return
	file.store_string(JSON.stringify(finished_tags, "  "))
	print("[TrackBuilder] saved its tag map: tags ", ", ".join(finished_tags["tags"].keys()))


# An unused file name: bad characters become "-", then " 2", " 3"... if taken
# ("Track" alone gives "Track 1", "Track 2"...)
func _free_track_name(wanted: String) -> String:
	var base := wanted.strip_edges().validate_filename()
	if base.is_empty():
		base = "Track"
	var numbered := base == "Track"
	var n := 1
	var candidate := "%s %d" % [base, n] if numbered else base
	while FileAccess.file_exists("%s/%s.tscn" % [TRACKS_DIR, candidate]):
		n += 1
		candidate = "%s %d" % [base, n]
	return candidate


# The path in metres around the circle's centre, as (x, z)
func _path_in_metres() -> Array[Vector2]:
	var centre := start_circle.global_position
	var lap: Array[Vector2] = []
	for p in path_points:
		lap.append(Vector2(p.x - centre.x, p.z - centre.z) / UNITS_PER_METRE)
	return geometry.without_lining_up(lap)


func _draw_path() -> void:
	path_mesh.clear_surfaces()
	var trail := PackedVector2Array()
	for p in path_points:
		trail.append(Vector2(p.x, p.z))
	minimap.set_trail(trail, ROAD_HALF_WIDTH_M * UNITS_PER_METRE)
	var n := path_points.size()
	if n < 2:
		return
	var y := ground_mesh.global_position.y + 0.03
	var half := ROAD_HALF_WIDTH_M * UNITS_PER_METRE
	var line := EDGE_LINE_M * UNITS_PER_METRE
	_add_strip(-half, half, y, path_material)
	_add_strip(-half, -half + line, y + 0.04, edge_material)
	_add_strip(half - line, half, y + 0.04, edge_material)


# A strip along the path between two sideways offsets (world units, + = left)
func _add_strip(from: float, to: float, y: float, material: Material) -> void:
	var n := path_points.size()
	path_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLE_STRIP, material)
	for i in n:
		var ahead := path_points[mini(i + 1, n - 1)] - path_points[maxi(i - 1, 0)]
		ahead = ahead.normalized() if ahead.length() > 0.0001 else Vector3.FORWARD
		var side := Vector3(-ahead.z, 0.0, ahead.x)
		var p := path_points[i] + Vector3(0.0, y, 0.0)
		path_mesh.surface_add_vertex(p + side * from)
		path_mesh.surface_add_vertex(p + side * to)
	path_mesh.surface_end()


# Every PROMPT_BUMP_EVERY_S the TRACE YOUR TRACK box grows a touch and rocks
func _start_prompt_bump() -> void:
	# after its pop-in has finished
	await get_tree().create_timer(0.6).timeout
	var bump := trace_prompt.create_tween().set_loops()
	bump.tween_interval(PROMPT_BUMP_EVERY_S)
	bump.tween_callback(func(): trace_prompt.pivot_offset = trace_prompt.size / 2.0)
	bump.tween_property(trace_prompt, "scale", Vector2.ONE * 1.03, 0.14) \
		.set_trans(Tween.TRANS_SINE).set_ease(Tween.EASE_OUT)
	bump.parallel().tween_property(trace_prompt, "rotation", deg_to_rad(-0.8), 0.14) \
		.set_trans(Tween.TRANS_SINE).set_ease(Tween.EASE_OUT)
	bump.tween_property(trace_prompt, "rotation", deg_to_rad(0.8), 0.16) \
		.set_trans(Tween.TRANS_SINE).set_ease(Tween.EASE_IN_OUT)
	bump.tween_property(trace_prompt, "scale", Vector2.ONE, 0.3) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)
	bump.parallel().tween_property(trace_prompt, "rotation", 0.0, 0.3) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)


func _pop_in(control: Control, delay: float) -> void:
	control.modulate.a = 0.0
	control.visible = true
	# laid out first, so it scales from its centre
	await get_tree().process_frame
	control.pivot_offset = control.size / 2.0
	control.scale = Vector2.ONE * 0.7
	var intro := create_tween().set_parallel()
	intro.tween_property(control, "modulate:a", 1.0, 0.2).set_delay(delay)
	intro.tween_property(control, "scale", Vector2.ONE, 0.4) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT).set_delay(delay)


func _place_start_circle() -> void:
	if is_instance_valid(start_circle):
		start_circle.queue_free()
	_clear_path()
	path_mode = PathMode.WAIT_EXIT
	start_circle = geometry.make_start_circle()
	add_child(start_circle)
	attempt += 1
	if map_cmd != 0:
		# a map still being made for the last lap is dropped
		var old_cmd := map_cmd
		map_cmd = 0
		NetworkReceiver.cancel_fusion_cmd(old_cmd)
	recording_tags = player.IsXrpActive()
	if recording_tags:
		NetworkReceiver.send_fusion_cmd({"cmd": "record", "dir": ProjectSettings.globalize_path(RECORDING_DIR)})
	var body := _kart_body()
	var at := body.global_position if body else Vector3.ZERO
	# just above the floor, so it isn't hidden in it
	start_circle.global_position = Vector3(at.x, ground_mesh.global_position.y + 0.1, at.z)
	start_circle.scale = Vector3.ONE * 0.01
	create_tween().tween_property(start_circle, "scale", Vector3.ONE, 0.45) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)
	var radius := START_RADIUS_M * UNITS_PER_METRE
	create_tween().tween_method(func(t: float): minimap.set_start_circle(at, radius, t), 0.0, 1.0, 0.45) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)


func _kart_body() -> Node3D:
	var bodies := player.find_children("*", "CharacterBody3D", true, false)
	return bodies[0] if not bodies.is_empty() else null
