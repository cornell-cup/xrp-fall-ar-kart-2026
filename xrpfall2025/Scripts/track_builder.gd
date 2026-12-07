extends Node

const START_POSITION := Vector3.ZERO
const START_FACING := Vector3.FORWARD

# Back within this distance of the start, the track can be finished; the
# checkered start circle shows it on the floor
const START_RADIUS_M := 0.3
# Once in it, the kart has to get this much further out before the finish button
# goes, so it doesn't flicker on the circle's edge
const FINISH_MARGIN_M := 0.03
# Driving around within this distance of the start at the end of the lap is
# lining up with it (say, past it and back), not part of the track
const LINE_UP_RADIUS_M := 0.6
# Free play's scale (Player.cs FREEPLAYUNITSPERMETRE)
const UNITS_PER_METRE := 50.0
const CIRCLE_COLOR := Color(1, 1, 1)
const FLAG_DARK := Color(0.086, 0.11, 0.157)
# The circle's edge is a checkered band like a finish flag: this wide (in
# metres, centred on START_RADIUS_M), one square across, FLAG_SQUARES around
const CIRCLE_EDGE_M := 0.04
const FLAG_SQUARES := 38
# The see-through checkered wall rising from the circle: how tall (metres), and
# how see-through at the bottom (it fades to clear at the top)
const WALL_HEIGHT_M := 0.35
const WALL_ALPHA := 0.45
# The path: a new point every this far driven (metres), drawn as a road this
# wide (half width in metres, the same as real_track.tscn's road)
const PATH_STEP_M := 0.03
const ROAD_HALF_WIDTH_M := 0.22225
const ROAD_COLOR := Color(0.165, 0.196, 0.259)
# White lines along both edges, like real_track.tscn's (InnerEdge / OuterEdge), in metres
const EDGE_LINE_M := 0.02

# The lap can be finished in the starting circle once the path is at least this
# long (metres), so not straight after leaving it
const MIN_LAP_M := 1.5
# How often the TRACE YOUR TRACK box nudges (seconds between nudges)
const PROMPT_BUMP_EVERY_S := 1.8
# What that box says: while driving, and back in the circle
const PROMPT_TRACE := ["TRACE YOUR TRACK", "Drive the path you want, then come back into the checkered circle to finish"]
const PROMPT_LINE_UP := ["LINE UP TO FINISH", "Put the real kart right where it started, facing the same way, then press FINISH TRACK"]

# Saving: tracks go here as .tscn files laid out like TRACK_TEMPLATE (the race's
# TrackLoader loads them the same way). The path is smoothed over SMOOTH_M and
# made into a curve with a point every TRACK_POINT_STEP_M (metres)
const TRACKS_DIR := "user://tracks"
const TRACK_TEMPLATE := "res://real_track.tscn"
const SMOOTH_M := 0.2
const TRACK_POINT_STEP_M := 0.3
# Fusion records the lap here and makes the AprilTag map from it (track_mapper.py)
const RECORDING_DIR := "user://track_recording"
const TAG_MAP_TIMEOUT_MS := 60000
# The lap as fusion corrected it must be about as long as the one driven in the
# game (within this fraction), or something went wrong and the map isn't used
const LAP_LENGTH_TOLERANCE := 0.3
const RACE_SETUP_SCENE := "res://Scenes/GameplayScenes/customization_screen.tscn"

# Where the path recording is:
#   OFF         - not building yet
#   WAIT_EXIT   - in the starting circle; the path starts when the kart drives out
#   RECORDING   - the path follows the kart
#   WAIT_ENTER  - cleared; waiting for the kart to drive back into the circle
#   FINISHED    - the lap is closed; the save / restart popup is up
enum PathMode { OFF, WAIT_EXIT, RECORDING, WAIT_ENTER, FINISHED }

@onready var player = $CarManager/Player
@onready var hud: Control = $CanvasLayer/HUD
@onready var popup: Control = $PopupLayer/TrackBuilderPopup
# Top centre, where free play's timer is; shows once the countdown ends
@onready var build_button: Button = $CanvasLayer/BuildButton
# Replace the build button once building starts
@onready var trace_prompt: Control = $CanvasLayer/TracePrompt
# Shows while the kart is back in the starting circle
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
# How long the path is so far, in world units
var path_length := 0.0
# Back in the circle with a whole lap driven: the finish button is up
var can_finish := false
# The finished lap, worked out for the preview and then saved: the road, and the tag
# map in the track's frame (empty: no tags)
var finished_curve: Curve3D
var finished_tags := {}
# Counts up with each new start, so a map still being made for a lap that was
# thrown away isn't used; map_cmd is the command making it (0: none)
var attempt := 0
var map_cmd := 0
# Whether fusion is recording this lap for the tag map (only with the XRP connected)
var recording_tags := false
# The saved track's start in the path's frame (metres around the circle's centre)
# and the way it heads there, set by _track_curve
var track_origin := Vector2.ZERO
var track_ahead := Vector2(0, -1)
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

	# the path, drawn on the floor as a road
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


# The button shrinks away, the start circle pops up under the kart, and the
# prompt and the two corner buttons take the button's place
func _on_build_pressed() -> void:
	build_button.disabled = true
	build_button.pivot_offset = build_button.size / 2.0
	var outro := create_tween().set_parallel()
	outro.tween_property(build_button, "scale", Vector2.ONE * 0.6, 0.15) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(build_button, "modulate:a", 0.0, 0.15)
	outro.chain().tween_callback(func(): build_button.visible = false)

	# the circle and the new text start straight away, while the button fades
	_place_start_circle()
	_pop_in(trace_prompt, 0.08)
	_start_prompt_bump()
	_pop_in(restart_group, 0.12)
	_pop_in(clear_group, 0.12)


# Starts the track over from where the kart is now: a new start circle there
# (which also clears the path)
func _on_restart_pressed() -> void:
	_place_start_circle()


# Erases the path driven so far; the start circle stays where it is, and the
# path starts again once the kart has driven back into it and out again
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
			# in the circle the path waits while the kart lines up; driving out
			# again without finishing carries it on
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


# Shows or hides the finish button, and says what to do
func _set_can_finish(can: bool) -> void:
	if can == can_finish:
		return
	can_finish = can
	if can:
		_set_prompt(PROMPT_LINE_UP)
		finish_button.disabled = false
		_pop_in(finish_button, 0.0)
		# selected, so the wheel's X (or a gamepad's A) presses it while driving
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


# FINISH TRACK: the path closes at the circle's centre, and the popup asks
# whether to save the track or start over
func _finish_lap(centre: Vector3) -> void:
	path_mode = PathMode.FINISHED
	_set_can_finish(false)
	if recording_tags:
		NetworkReceiver.send_fusion_cmd({"cmd": "lap_end"})
	_add_path_point(centre)
	SoundManager.play_lap_complete()
	# no driving while the popup is up (the name box needs the keyboard); this
	# also stops the real XRP
	player.SetControlsEnabled(false)
	finished_popup.open(_free_track_name("Track"))
	_prepare_track()


# Works out the finished track for the popup's map: the road as traced straight
# away, then the corrected one with the AprilTags once fusion has placed them
func _prepare_track() -> void:
	finished_tags = {}
	finished_curve = _track_curve(_path_in_metres())
	_show_preview(recording_tags)
	if not recording_tags:
		return
	var this_attempt := attempt
	var tag_map := await _make_tag_map()
	if attempt != this_attempt:
		return
	if not tag_map.is_empty():
		finished_curve = _track_curve(_corrected_lap(tag_map))
		finished_tags = _tags_in_track_frame(tag_map, finished_curve)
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


# RESTART in the finish popup: driving back on, and a new start where the kart is
func _on_finished_restart() -> void:
	player.SetControlsEnabled(true)
	_place_start_circle()


# Saves the lap as a track laid out like TRACK_TEMPLATE (its road, edge lines and
# start line follow the new path), with its AprilTag map beside it if tags were
# seen, then opens the race setup with it chosen
func _save_track(track_name: String) -> void:
	var track: Node3D = load(TRACK_TEMPLATE).instantiate()
	track.get_node("Final Path").curve = finished_curve
	# the template's materials belong to its file; copies are saved in the new one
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
	# a map left over from an old track of the same name isn't this track's
	if FileAccess.file_exists(map_path):
		DirAccess.remove_absolute(map_path)
	if not finished_tags.is_empty():
		_save_tag_map(map_path)
	LevelData.level_path = path
	SceneTransition.change_scene(RACE_SETUP_SCENE)


# Fusion's map of the lap just driven (track_mapper.py says what's in it), or
# empty if there isn't a good one: the track is then saved without tags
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
	var lap := _corrected_lap(data)
	var length := 0.0
	for i in range(1, lap.size()):
		length += lap[i].distance_to(lap[i - 1])
	var traced := _path_in_metres()
	var driven := 0.0
	for i in range(1, traced.size()):
		driven += traced[i].distance_to(traced[i - 1])
	var outside := lap.any(func(p: Vector2): return p.length() > START_RADIUS_M)
	if not outside or absf(length - driven) > driven * LAP_LENGTH_TOLERANCE:
		push_warning("[TrackBuilder] fusion's lap is %.1f m but %.1f m was driven; saving without tags" % [length, driven])
		return {}
	return data


# Fusion's x is right and y forward; the path's (x, z) has forward as -z
func _corrected_lap(tag_map: Dictionary) -> Array[Vector2]:
	var start: Array = tag_map["start"]
	var lap: Array[Vector2] = []
	for p in tag_map["lap_path"]:
		var at := Vector2(p[0] - start[0], -(p[1] - start[1]))
		# as far apart as the path's own points, which the smoothing goes by
		if lap.is_empty() or lap[-1].distance_to(at) >= PATH_STEP_M:
			lap.append(at)
	return _without_lining_up(lap)


# The lap up to where the kart first came back into the circle, if it then stayed
# near it until the finish: driving past the start and back to line up would
# otherwise fold the road over itself
func _without_lining_up(lap: Array[Vector2]) -> Array[Vector2]:
	var farthest := 0
	for i in lap.size():
		if lap[i].length() > lap[farthest].length():
			farthest = i
	var near_from := lap.size()
	while near_from - 1 > farthest and lap[near_from - 1].length() <= LINE_UP_RADIUS_M:
		near_from -= 1
	for i in range(near_from, lap.size()):
		if lap[i].length() <= START_RADIUS_M:
			return lap.slice(0, i + 1)
	return lap


# The tags in the frame fusion has in a race on this track: (0, 0) on the start
# line, +y the way the karts face there, which is towards the curve's second
# point (CarManager.cs)
func _tags_in_track_frame(tag_map: Dictionary, curve: Curve3D) -> Dictionary:
	var right := Vector2(-track_ahead.y, track_ahead.x)
	var second := curve.get_point_position(1)
	var ahead := (right * second.x - track_ahead * second.z).normalized()
	right = Vector2(-ahead.y, ahead.x)
	var start: Array = tag_map["start"]
	# how far that turns fusion's frame, counter-clockwise
	var turn := PI / 2.0 - atan2(-ahead.y, ahead.x)
	var turned := Quaternion(0.0, 0.0, sin(turn / 2.0), cos(turn / 2.0))
	for tag in tag_map["tags"].values():
		var p: Array = tag["position_m"]
		var from_start := Vector2(p[0] - start[0], -(p[1] - start[1])) - track_origin
		tag["position_m"] = [from_start.dot(right), from_start.dot(ahead), p[2]]
		var q: Array = tag["orientation_wxyz"]
		var r := (turned * Quaternion(q[1], q[2], q[3], q[0])).normalized()
		tag["orientation_wxyz"] = [r.w, r.x, r.y, r.z]
		# (its x and y were for the old directions)
		tag.erase("position_std_m")
	tag_map.erase("start")
	tag_map.erase("lap_path")
	# JSON only has floats here; tag_map.py wants version 1
	tag_map["version"] = int(tag_map["version"])
	return tag_map


func _save_tag_map(path: String) -> void:
	var file := FileAccess.open(path, FileAccess.WRITE)
	if file == null:
		push_error("[TrackBuilder] couldn't save the tag map to %s" % path)
		return
	file.store_string(JSON.stringify(finished_tags, "  "))
	print("[TrackBuilder] saved its tag map: tags ", ", ".join(finished_tags["tags"].keys()))


# A file name for the track that isn't taken: the name with any characters a file
# name can't have swapped for "-", then " 2", " 3"... if it's in use. "Track" on
# its own gives "Track 1", "Track 2"...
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
	return _without_lining_up(lap)


# The lap (metres around the circle's centre) as a closed curve in the track's frame. The bits inside
# the starting circle (out from its centre and back in) are left out, so where
# the kart came back in joins straight onto where it left, however it came back:
# a sharp corner there folds the road over itself. The track starts at the point
# of that smoothed loop nearest the circle's centre, pointing along the loop (-Z),
# with a point every TRACK_POINT_STEP_M
func _track_curve(lap: Array[Vector2]) -> Curve3D:
	var outside: Array[int] = []
	for i in lap.size():
		if lap[i].length() > START_RADIUS_M:
			outside.append(i)
	# the loop from where the kart left the circle to where it came back (the
	# curve closes the gap between them)
	var loop: Array[Vector2] = lap.slice(outside[0], outside[-1] + 1)
	var n := loop.size()

	# smoothed: each point is the average of its neighbours within SMOOTH_M
	# (round the loop, so the join is smoothed too)
	var reach := maxi(1, int(round(SMOOTH_M / PATH_STEP_M)))
	var smooth: Array[Vector2] = []
	for i in n:
		var sum := Vector2.ZERO
		for k in range(-reach, reach + 1):
			sum += loop[posmod(i + k, n)]
		smooth.append(sum / (2 * reach + 1))

	# evenly spaced along the loop
	var along: Array[float] = [0.0]
	for i in n:
		along.append(along[-1] + smooth[i].distance_to(smooth[(i + 1) % n]))
	var total: float = along[-1]
	var count := maxi(8, int(round(total / TRACK_POINT_STEP_M)))
	var even: Array[Vector2] = []
	var seg := 0
	for k in count:
		var target := total * k / count
		while along[seg + 1] < target:
			seg += 1
		var t := (target - along[seg]) / maxf(along[seg + 1] - along[seg], 0.000001)
		even.append(smooth[seg].lerp(smooth[(seg + 1) % n], t))

	# start at the point nearest the circle's centre, facing along the loop
	var first := 0
	for k in count:
		if even[k].length() < even[first].length():
			first = k
	var origin := even[first]
	var ahead := (even[(first + 1) % count] - even[(first - 1 + count) % count]).normalized()
	track_origin = origin
	track_ahead = ahead
	var right := Vector2(-ahead.y, ahead.x)
	var points: Array[Vector2] = []
	for k in count:
		var d := even[(first + k) % count] - origin
		points.append(Vector2(d.dot(right), -d.dot(ahead)))

	# a smooth curve through them (Catmull-Rom handles)
	var curve := Curve3D.new()
	curve.closed = true
	curve.bake_interval = 0.01
	for k in count:
		var p := points[k]
		var tangent := (points[(k + 1) % count] - points[(k - 1 + count) % count]) / 6.0
		curve.add_point(Vector3(p.x, 0, p.y), Vector3(-tangent.x, 0, -tangent.y), Vector3(tangent.x, 0, tangent.y))
	return curve


# The path as a flat road on the floor (just under the start circle), and on the minimap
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
	# the road, then a white line along each edge just above it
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


# Every PROMPT_BUMP_EVERY_S the TRACE YOUR TRACK box gives a little nudge: it
# grows a touch and rocks side to side, then settles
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
	# a new start: the path waits for the kart to drive out of the new circle
	_clear_path()
	path_mode = PathMode.WAIT_EXIT
	start_circle = _make_start_circle()
	add_child(start_circle)
	# the tag map's recording starts over with it
	attempt += 1
	if map_cmd != 0:
		# a map still being made for the last lap: the new recording can't wait for it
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
	# the same circle on the minimap, popping up with it
	var radius := START_RADIUS_M * UNITS_PER_METRE
	create_tween().tween_method(func(t: float): minimap.set_start_circle(at, radius, t), 0.0, 1.0, 0.45) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)


# A see-through checkered disc START_RADIUS_M across, edged with a solid checkered band
func _make_start_circle() -> Node3D:
	var radius := START_RADIUS_M * UNITS_PER_METRE
	var edge := CIRCLE_EDGE_M * UNITS_PER_METRE
	var outer := radius + edge / 2.0
	var shader := Shader.new()
	shader.code = """
shader_type spatial;
render_mode unshaded, cull_disabled, shadows_disabled;
uniform float inner;
uniform float outer;
uniform float squares;
uniform vec4 light : source_color;
uniform vec4 dark : source_color;
uniform float fill_alpha;
void fragment() {
	vec2 p = (UV - 0.5) * 2.0 * outer;
	float r = length(p);
	if (r > outer) discard;
	if (r < inner) {
		// see-through checkerboard inside, the same size squares as the band
		vec2 cell = floor(p / (outer - inner));
		ALBEDO = mod(cell.x + cell.y, 2.0) < 1.0 ? light.rgb : dark.rgb;
		ALPHA = fill_alpha;
	} else {
		float around = floor((atan(p.y, p.x) / TAU + 0.5) * squares);
		ALBEDO = mod(around, 2.0) < 1.0 ? light.rgb : dark.rgb;
		ALPHA = 1.0;
	}
}
"""
	var mat := ShaderMaterial.new()
	mat.shader = shader
	mat.set_shader_parameter("inner", radius - edge / 2.0)
	mat.set_shader_parameter("outer", outer)
	mat.set_shader_parameter("squares", float(FLAG_SQUARES))
	mat.set_shader_parameter("light", CIRCLE_COLOR)
	mat.set_shader_parameter("dark", FLAG_DARK)
	mat.set_shader_parameter("fill_alpha", 0.3)
	var mesh := PlaneMesh.new()
	mesh.size = Vector2.ONE * outer * 2.0
	mesh.material = mat
	var circle := MeshInstance3D.new()
	circle.name = "StartCircle"
	circle.mesh = mesh
	circle.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	circle.add_child(_make_start_wall(radius))
	return circle


# A see-through checkered wall rising from the circle's edge, fading out
# towards the top, like a beam marking the start
func _make_start_wall(radius: float) -> MeshInstance3D:
	var height := WALL_HEIGHT_M * UNITS_PER_METRE
	var shader := Shader.new()
	shader.code = """
shader_type spatial;
render_mode unshaded, cull_disabled, shadows_disabled, depth_draw_never;
uniform float height;
uniform float squares;
uniform float square_height;
uniform float alpha;
uniform vec4 light : source_color;
uniform vec4 dark : source_color;
varying vec3 local_pos;
void vertex() {
	local_pos = VERTEX;
}
void fragment() {
	float up = local_pos.y + height * 0.5;
	// same angle as the floor band's squares, so the columns line up with it
	float around = floor((atan(local_pos.z, local_pos.x) / TAU + 0.5) * squares);
	float row = floor(up / square_height);
	ALBEDO = mod(around + row + 1.0, 2.0) < 1.0 ? light.rgb : dark.rgb;
	ALPHA = alpha * (1.0 - up / height);
}
"""
	var mat := ShaderMaterial.new()
	mat.shader = shader
	mat.set_shader_parameter("height", height)
	mat.set_shader_parameter("squares", float(FLAG_SQUARES))
	# squares as tall as they are wide
	mat.set_shader_parameter("square_height", TAU * radius / FLAG_SQUARES)
	mat.set_shader_parameter("alpha", WALL_ALPHA)
	mat.set_shader_parameter("light", CIRCLE_COLOR)
	mat.set_shader_parameter("dark", FLAG_DARK)
	var mesh := CylinderMesh.new()
	mesh.top_radius = radius
	mesh.bottom_radius = radius
	mesh.height = height
	mesh.cap_top = false
	mesh.cap_bottom = false
	mesh.radial_segments = FLAG_SQUARES * 2
	mesh.rings = 1
	mesh.material = mat
	var wall := MeshInstance3D.new()
	wall.name = "Wall"
	wall.mesh = mesh
	wall.position.y = height / 2.0
	wall.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	return wall


func _kart_body() -> Node3D:
	var bodies := player.find_children("*", "CharacterBody3D", true, false)
	return bodies[0] if not bodies.is_empty() else null
