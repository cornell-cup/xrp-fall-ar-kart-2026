extends RefCounted

# Convert traced laps and measured tags to the same track frame.
# Back within this distance of the start (the checkered circle), the track can be finished
const START_RADIUS_M := 0.3
# Driving within this distance of the start at the lap's end is lining up, not track
const LINE_UP_RADIUS_M := 0.6
# Free play's scale (Player.cs FREEPLAYUNITSPERMETRE)
const UNITS_PER_METRE := 50.0
const CIRCLE_COLOR := Color(1, 1, 1)
const FLAG_DARK := Color(0.086, 0.11, 0.157)
# The circle's checkered edge band: this wide (metres, centred on START_RADIUS_M),
# one square across, FLAG_SQUARES around
const CIRCLE_EDGE_M := 0.04
const FLAG_SQUARES := 38
# The wall fades from WALL_ALPHA at the base to transparent at the top.
const WALL_HEIGHT_M := 0.35
const WALL_ALPHA := 0.45
const PATH_STEP_M := 0.03
const SMOOTH_M := 0.2
const TRACK_POINT_STEP_M := 0.3

# The saved track's start and heading in the path's frame (metres from the
# circle's centre), set by track_curve
var track_origin := Vector2.ZERO
var track_ahead := Vector2(0, -1)


func path_length(points: Array[Vector2]) -> float:
	var length := 0.0
	for i in range(1, points.size()):
		length += points[i].distance_to(points[i - 1])
	return length


# Fusion's x is right and y forward; the path's (x, z) has forward as -z
func corrected_lap(tag_map: Dictionary) -> Array[Vector2]:
	var start: Array = tag_map["start"]
	var lap: Array[Vector2] = []
	for p in tag_map["lap_path"]:
		var at := Vector2(p[0] - start[0], -(p[1] - start[1]))
		# spaced like the path's points, which the smoothing assumes
		if lap.is_empty() or lap[-1].distance_to(at) >= PATH_STEP_M:
			lap.append(at)
	return without_lining_up(lap)


# The lap up to where the kart first came back into the circle, if it stayed near
# it after (lining up would otherwise fold the road over itself)
func without_lining_up(lap: Array[Vector2]) -> Array[Vector2]:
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


# The tags in fusion's race frame for this track: (0, 0) at the start line, +y
# towards the curve's second point (as CarManager.cs)
func tags_in_track_frame(tag_map: Dictionary, curve: Curve3D) -> Dictionary:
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
	# JSON only has floats here; fusion_tag_map.py wants version 1
	tag_map["version"] = int(tag_map["version"])
	return tag_map


# The lap (metres from the circle's centre) as a closed curve in the track's frame.
# The parts inside the circle are left out, so the return joins straight onto the
# exit without a sharp corner. It starts at the smoothed loop's point nearest the
# circle's centre, facing along it (-Z), with a point every TRACK_POINT_STEP_M
func track_curve(lap: Array[Vector2]) -> Curve3D:
	var outside: Array[int] = []
	for i in lap.size():
		if lap[i].length() > START_RADIUS_M:
			outside.append(i)
	var loop: Array[Vector2] = lap.slice(outside[0], outside[-1] + 1)
	var n := loop.size()

	# smoothed: each point averages its neighbours within SMOOTH_M, round the loop
	var reach := maxi(1, int(round(SMOOTH_M / PATH_STEP_M)))
	var smooth: Array[Vector2] = []
	for i in n:
		var sum := Vector2.ZERO
		for k in range(-reach, reach + 1):
			sum += loop[posmod(i + k, n)]
		smooth.append(sum / (2 * reach + 1))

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


# A see-through checkered disc of radius START_RADIUS_M, edged with a solid checkered band
func make_start_circle() -> Node3D:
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


# A see-through checkered wall rising from the circle's edge, fading towards the top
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
