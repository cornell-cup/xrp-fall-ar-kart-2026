extends Node

const START_POSITION := Vector3.ZERO
const START_FACING := Vector3.FORWARD

# Coming back within this distance of the start finishes the track; the red
# start circle shows it on the floor
const START_RADIUS_M := 0.25
# Free play's scale (Player.cs FREEPLAYUNITSPERMETRE)
const UNITS_PER_METRE := 50.0
const CIRCLE_COLOR := Color(1, 1, 1)
const FLAG_DARK := Color(0.086, 0.11, 0.157)
# The circle's edge is a checkered band like a finish flag: this wide (in
# metres, centred on START_RADIUS_M), one square across, FLAG_SQUARES around
const CIRCLE_EDGE_M := 0.04
const FLAG_SQUARES := 32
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

# Driving back into the starting circle finishes the lap, once the path is at
# least this long (metres), so leaving the circle doesn't finish it straight away
const MIN_LAP_M := 1.5
# How often the TRACE YOUR TRACK box nudges (seconds between nudges)
const PROMPT_BUMP_EVERY_S := 1.8

# Saving: tracks go here as .tscn files laid out like TRACK_TEMPLATE (the race's
# TrackLoader loads them the same way). The path is smoothed over SMOOTH_M and
# made into a curve with a point every TRACK_POINT_STEP_M (metres)
const TRACKS_DIR := "user://tracks"
const TRACK_TEMPLATE := "res://real_track.tscn"
const SMOOTH_M := 0.2
const TRACK_POINT_STEP_M := 0.3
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
var path_mesh := ImmediateMesh.new()
var path_material := StandardMaterial3D.new()
var edge_material := StandardMaterial3D.new()


func _ready() -> void:
	player.Init(START_POSITION, null, 0, START_FACING)
	hud.countdown_finished.connect(Callable(player, "RaceStarted"))
	hud.countdown_finished.connect(func(): build_button.visible = true)
	hud.set_process_input(false)
	popup.start_pressed.connect(_on_start_pressed)
	build_button.pressed.connect(_on_build_pressed)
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
	var inside := Vector2(at.x - centre.x, at.z - centre.z).length() <= START_RADIUS_M * UNITS_PER_METRE
	match path_mode:
		PathMode.WAIT_EXIT:
			if not inside:
				# the path runs from the middle of the circle, where the track starts
				path_mode = PathMode.RECORDING
				_add_path_point(centre)
				_add_path_point(at)
		PathMode.RECORDING:
			if inside and path_length >= MIN_LAP_M * UNITS_PER_METRE:
				_finish_lap(centre)
			elif path_points[-1].distance_to(Vector3(at.x, 0.0, at.z)) >= PATH_STEP_M * UNITS_PER_METRE:
				_add_path_point(at)
		PathMode.WAIT_ENTER:
			if inside:
				path_mode = PathMode.WAIT_EXIT


func _add_path_point(at: Vector3) -> void:
	var p := Vector3(at.x, 0.0, at.z)
	if not path_points.is_empty():
		path_length += path_points[-1].distance_to(p)
	path_points.append(p)
	_draw_path()


func _clear_path() -> void:
	path_points.clear()
	path_length = 0.0
	_draw_path()


# Back in the starting circle: the path closes at its centre, and the popup asks
# whether to save the track or start over
func _finish_lap(centre: Vector3) -> void:
	path_mode = PathMode.FINISHED
	_add_path_point(centre)
	SoundManager.play_lap_complete()
	# no driving while the popup is up (the name box needs the keyboard); this
	# also stops the real XRP
	player.SetControlsEnabled(false)
	finished_popup.open(path_length / UNITS_PER_METRE, _free_track_name("Track"))


# RESTART in the finish popup: driving back on, and a new start where the kart is
func _on_finished_restart() -> void:
	player.SetControlsEnabled(true)
	_place_start_circle()


# Saves the lap as a track laid out like TRACK_TEMPLATE (its road, edge lines and
# start line follow the new path), then opens the race setup with it chosen
func _save_track(track_name: String) -> void:
	var curve := _track_curve()
	var track: Node3D = load(TRACK_TEMPLATE).instantiate()
	track.get_node("Final Path").curve = curve
	# the template's materials belong to its file; copies are saved in the new one
	for node in track.get_children():
		if "material" in node and node.material != null:
			node.material = node.material.duplicate()
	track.scene_file_path = ""
	var packed := PackedScene.new()
	var err := packed.pack(track)
	track.free()
	var path := "%s/%s.tscn" % [TRACKS_DIR, _free_track_name(track_name)]
	if err == OK:
		DirAccess.make_dir_recursive_absolute(TRACKS_DIR)
		err = ResourceSaver.save(packed, path)
	if err != OK:
		push_error("[TrackBuilder] couldn't save the track to %s (error %d)" % [path, err])
		finished_popup.open(path_length / UNITS_PER_METRE, track_name)
		return
	print("[TrackBuilder] saved ", ProjectSettings.globalize_path(path))
	LevelData.level_path = path
	SceneTransition.change_scene(RACE_SETUP_SCENE)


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


# The path as a closed curve in the track's frame, in metres. The bits inside
# the starting circle (out from its centre and back in) are left out, so where
# the kart came back in joins straight onto where it left, however it came back:
# a sharp corner there folds the road over itself. The track starts at the point
# of that smoothed loop nearest the circle's centre, pointing along the loop (-Z),
# with a point every TRACK_POINT_STEP_M
func _track_curve() -> Curve3D:
	var centre := start_circle.global_position
	var radius := START_RADIUS_M * UNITS_PER_METRE
	var outside: Array[int] = []
	for i in path_points.size():
		if Vector2(path_points[i].x - centre.x, path_points[i].z - centre.z).length() > radius:
			outside.append(i)
	# the loop from where the kart left the circle to where it came back, in
	# metres around the circle's centre (the curve closes the gap between them)
	var loop: Array[Vector2] = []
	for i in range(outside[0], outside[-1] + 1):
		loop.append(Vector2(path_points[i].x - centre.x, path_points[i].z - centre.z) / UNITS_PER_METRE)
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
