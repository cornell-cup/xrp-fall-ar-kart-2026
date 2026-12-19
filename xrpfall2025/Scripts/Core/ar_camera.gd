extends Node

# Owns the backdrop, camera calibration, kart nose and tag labels.
var ar_frame_w: int = 640
var ar_frame_h: int = 480
const AR_LABEL_PIXEL_SIZE: float = 0.2

var video_texture: ImageTexture = null
var ar_backdrop_mesh: MeshInstance3D = null
var ar_camera: Camera3D = null
# The camera's place on the kart, set when AR attaches (used when the XRP isn't driving)
var ar_camera_local: Transform3D = Transform3D.IDENTITY
# Height of the floor under the kart, set when AR attaches. The AR camera stays
# CAM_HEIGHT_M above it and level, so the game kart bobbing doesn't shake the view
var ar_floor_y: float = 0.0
# Only for frames without a pose (frame_pose): the AR camera is placed where the kart
# was this long ago, to match the video. AR objects move before the video: raise it.
# After the video: lower it
const AR_VIDEO_DELAY_S: float = 0.15
# Recent [time, position, heading] of the kart, for placing the AR camera in the past
var _ar_kart_history: Array = []
const AR_HISTORY_S: float = 1.0
# Size of the backdrop quad, set so it exactly covers the real camera's view
var ar_backdrop_size: Vector2 = Vector2.ZERO
# How far in front of the kart camera the backdrop sits. Anything virtual further away
# is hidden behind the video
const AR_BACKDROP_DIST: float = 1000.0
var ar_tag_labels: Dictionary = {}

var _ar_attach_timer: float = 0.0

# Real camera intrinsics in pixels, at the resolution they were calibrated at.
# Must match Camera_params in fusion_config.py
const CAM_FX: float = 550.211
const CAM_FY: float = 548.004
const CAM_CX: float = 635.814
const CAM_CY: float = 359.188
const CAM_CALIB_W: float = 1280.0
const CAM_CALIB_H: float = 720.0
# The Pi camera is mounted upside down, so the AR backdrop rotates the video 180°
const CAM_UPSIDE_DOWN: bool = true
# How far the real camera is tilted up from level (negative = down)
const CAM_TILT_UP_DEG: float = 3.0
# Where the real camera's lens is on the kart, in metres: height above the floor,
# distance ahead of the kart's center, and sideways (positive = right)
const CAM_HEIGHT_M: float = 0.073
const CAM_FORWARD_M: float = 0.061
const CAM_SIDEWAYS_M: float = 0.0


# In AR the real floor is in the video, so these are moved to render layer 2, which
# no camera draws
const AR_HIDDEN_NODES: Array[String] = ["Ground", "TrackLoader", "Finishline"]
const HIDDEN_LAYER: int = 2
# Track pieces still drawn over the video: the start / finish line, and neon buildings
# if the track has them. Add "InnerEdge" and "OuterEdge" to outline the road
const AR_KEPT_NODES: Array[String] = ["StartLine", "NeonBuildings"]
# A track can set ar_show_within_m (metadata on its Track node, as Demo Track does) so
# item boxes, enemy karts, the start / finish line and tag labels only show within that
# many metres of the kart, fading in over about AR_FADE_M. 0 = always shown
const AR_FADE_M: float = 0.3
const TAG_SIZE_M: float = 0.08576   # printed tag size, as TAG_SIZE in fusion_config.py
var ar_show_within_m: float = 0.0


func set_frame(img: Image) -> void:
	if video_texture == null:
		video_texture = ImageTexture.create_from_image(img)
	else:
		video_texture.update(img)

	ar_frame_w = img.get_width()
	ar_frame_h = img.get_height()


func update_view(_delta: float, ar_enabled: bool, xrp_connected: bool, frame_pose: PackedFloat32Array) -> void:
	# AR attaches to the loaded race scene's kart camera; a scene change frees the
	# backdrop, so it reattaches
	if ar_enabled:
		if not is_instance_valid(ar_backdrop_mesh) or not ar_backdrop_mesh.is_inside_tree():
			_ar_attach_timer += _delta
			if _ar_attach_timer > 0.5:
				_ar_attach_timer = 0.0
				attach()
		else:
			_update_ar_camera_fov()
			_place_ar_camera(xrp_connected, frame_pose)
	_update_kart_nose()

# Sets up AR on the current scene's kart camera. Returns false if there isn't one
# yet; _process retries
func attach() -> bool:
	var cam = _find_node_by_name(get_tree().root, "fpsCamera") as Camera3D
	if cam == null:
		return false
	ar_camera = cam
	ar_tag_labels.clear() # old labels were freed along with the old backdrop
	_place_camera(cam)
	ar_camera_local = cam.transform
	_ar_kart_history.clear()
	show_kart_nose(cam)
	_setup_camera_backdrop(cam)
	_update_ar_camera_fov()
	_hide_world()
	print("[AR] AR mode active on %s" % cam.get_path())
	return true


# Where the real camera's optical center lands in the displayed image, 0..1 across and down
func _principal_point() -> Vector2:
	var pp = Vector2(CAM_CX / CAM_CALIB_W, CAM_CY / CAM_CALIB_H)
	return Vector2.ONE - pp if CAM_UPSIDE_DOWN else pp


# Puts the kart camera where the real one is on the kart (CAM_*_M) and tilts it the
# same way. It stays parented to the kart
func _place_camera(cam: Camera3D) -> void:
	var body = _find_kart_body(cam)
	if body == null:
		var forward = - cam.global_transform.basis.z
		forward.y = 0
		cam.global_basis = _ar_camera_basis(forward.normalized())
		return
	ar_floor_y = body.global_position.y
	var shape = body.get_node_or_null("CollisionShape3D") as CollisionShape3D
	if shape != null and shape.shape is BoxShape3D:
		ar_floor_y += shape.position.y - (shape.shape as BoxShape3D).size.y / 2
	cam.global_transform = _ar_camera_transform(body.global_position, _kart_forward(body))


# Where the real camera is when the kart's center is at kart_pos, facing forward
func _ar_camera_transform(kart_pos: Vector3, forward: Vector3) -> Transform3D:
	var units = _units_per_metre()
	var right = forward.cross(Vector3.UP)
	var pos = Vector3(kart_pos.x, ar_floor_y, kart_pos.z) \
		+ Vector3.UP * CAM_HEIGHT_M * units \
		+ forward * CAM_FORWARD_M * units \
		+ right * CAM_SIDEWAYS_M * units
	return Transform3D(_ar_camera_basis(forward), pos)


func _ar_camera_basis(forward: Vector3) -> Basis:
	var tilt = deg_to_rad(CAM_TILT_UP_DEG)
	return Basis.looking_at(forward * cos(tilt) + Vector3.UP * sin(tilt), Vector3.UP)


func _kart_forward(body: Node3D) -> Vector3:
	var forward = - body.global_transform.basis.z
	forward.y = 0
	return forward.normalized()


# Puts the AR camera where the real one was when it took the frame on screen, so AR
# objects match the video however late the frame is
func _place_ar_camera(xrp_connected: bool, frame_pose: PackedFloat32Array) -> void:
	var body = _find_kart_body(ar_camera) if is_instance_valid(ar_camera) else null
	var player = body
	while player != null and not player.has_method("XrpPosition"):
		player = player.get_parent()
	if player == null or not xrp_connected or frame_pose.is_empty():
		_place_ar_camera_in_past(xrp_connected)
		return
	var yaw: float = player.XrpYaw(frame_pose[2])
	ar_camera.global_transform = _ar_camera_transform(
		player.XrpPosition(frame_pose[0], frame_pose[1]), Vector3(-sin(yaw), 0, -cos(yaw)))


# For frames without a pose: puts the AR camera where the kart was AR_VIDEO_DELAY_S
# ago. Without the XRP it rides on the kart as usual
func _place_ar_camera_in_past(xrp_connected: bool) -> void:
	if not is_instance_valid(ar_camera):
		return
	var body = _find_kart_body(ar_camera)
	if body == null or not xrp_connected:
		_ar_kart_history.clear()
		ar_camera.transform = ar_camera_local
		return

	var now = Time.get_ticks_msec() / 1000.0
	var f = _kart_forward(body)
	_ar_kart_history.append([now, body.global_position, atan2(f.z, f.x)])
	while now - _ar_kart_history[0][0] > AR_HISTORY_S:
		_ar_kart_history.pop_front()

	# the samples either side of that moment (or the oldest), and the point between
	var then = now - AR_VIDEO_DELAY_S
	var before = _ar_kart_history[0]
	var after = before
	for sample in _ar_kart_history:
		after = sample
		if sample[0] > then:
			break
		before = sample
	var k = 0.0
	if after[0] > before[0]:
		k = clampf((then - before[0]) / (after[0] - before[0]), 0.0, 1.0)
	var pos: Vector3 = before[1].lerp(after[1], k)
	var heading = lerp_angle(before[2], after[2], k)
	ar_camera.global_transform = _ar_camera_transform(pos, Vector3(cos(heading), 0, sin(heading)))


func _find_kart_body(node: Node) -> CharacterBody3D:
	var n = node.get_parent()
	while n != null:
		if n is CharacterBody3D:
			return n
		n = n.get_parent()
	return null


# World units per metre: tracks are built in metres and scaled up by the track loader
func _units_per_metre() -> float:
	var scene = get_tree().current_scene
	var loader = scene.get_node_or_null("TrackLoader") if scene else null
	if loader != null and loader.get("scale") != null:
		return float(loader.get("scale"))
	return 50.0


# The kart's front in the kart camera's view: a copy of the kart model riding on the
# camera, its front wheels steering with the real ones. Regular mode shows a flattened
# hood; AR shows the hood and front wheels at their real shape
const KART_NOSE_MODEL: String = "res://Assets/3dmodels/kart.glb"
const KART_NOSE_PARTS: Array[String] = ["Chassis", "AxleStubs", "FrontWheel_L", "FrontWheel_R"]
# (AR draws its own axles, ArAxle_L / _R, as the model's stubs can't reach the spread wheels)
const KART_NOSE_PARTS_AR: Array[String] = ["Chassis", "ArAxle_L", "ArAxle_R", "FrontWheel_L", "FrontWheel_R"]
# Where the eye sits in the kart model (it faces +X with Y up). Further back or higher
# shows less of the kart. Regular and AR views differ in width, so each has its own
const KART_NOSE_EYE: Vector3 = Vector3(-1.9, 1.95, 0.0)
const KART_NOSE_EYE_AR: Vector3 = Vector3(-1.0, 2.3, 0.0)
# The nose's body height compared with the model, to flatten the hood (regular mode)
const KART_NOSE_HOOD_HEIGHT: float = 0.6
# How far the nose is tilted down in AR, in degrees (negative = up, into view)
const KART_NOSE_TILT_AR_DEG: float = -4.0
# How much further apart the front wheels are in AR (1 = as modelled), so they cover
# the real kart's wheels in the bottom corners. Each gets an axle out to its hub
const KART_NOSE_WHEEL_SPREAD_AR: float = 1.45
# The AR axles' thickness, and how far from the kart's middle they start
const KART_NOSE_AXLE_RADIUS_AR: float = 0.06
const KART_NOSE_AXLE_INNER_AR: float = 0.5
# How much wider the front wheels are in AR (1 = as modelled). They widen inwards
const KART_NOSE_WHEEL_WIDTH_AR: float = 1.1
# How much bigger the front wheels' radius is in AR (1 = as modelled), staying on the ground
const KART_NOSE_WHEEL_SIZE_AR: float = 1.7
# How much wider the hood is drawn in AR (1 = as modelled)
const KART_NOSE_HOOD_WIDTH_AR: float = 1.15
var _kart_nose: Node3D = null
var _kart_nose_wheel_base: Dictionary = {}
var _kart_nose_ar_axles: Dictionary = {}
var _kart_nose_ar_shown = null
var _kart_nose_chassis_full: Transform3D
var _kart_nose_chassis_flat: Transform3D
# The copy's front wheels, each paired with the real kart's, so they steer together
var _kart_nose_wheels: Array = []

func show_kart_nose(cam: Camera3D) -> void:
	if cam == null:
		return
	var own_model = cam.get_parent()
	for node in own_model.find_children("*", "VisualInstance3D", true, false):
		if not (is_instance_valid(_kart_nose) and _kart_nose.is_ancestor_of(node)):
			node.layers &= ~1
	if is_instance_valid(_kart_nose) and _kart_nose.get_parent() == cam:
		return
	_kart_nose_wheels.clear()
	var scene = load(KART_NOSE_MODEL) as PackedScene
	if scene == null:
		return
	_kart_nose = scene.instantiate() as Node3D
	_kart_nose.name = "KartNose"
	cam.add_child(_kart_nose)
	for node in _kart_nose.find_children("*", "GeometryInstance3D", true, false):
		node.visible = node.name in KART_NOSE_PARTS
		node.layers = 1
		node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		# the same paint as the player's kart (Player.cs renames the wheel meshes "...Mesh"
		# when it puts them on pivots)
		var real_mesh = own_model.find_child(node.name + "Mesh", true, false) as MeshInstance3D
		if real_mesh == null:
			real_mesh = own_model.find_child(node.name, true, false) as MeshInstance3D
		if node is MeshInstance3D and real_mesh != null and node.mesh != null:
			for i in node.mesh.get_surface_count():
				var paint = real_mesh.get_surface_override_material(i)
				if paint != null:
					node.set_surface_override_material(i, paint)
	# squash the body towards its bottom, so it stays on the axles
	var chassis = _kart_nose.find_child("Chassis", true, false) as MeshInstance3D
	if chassis != null:
		var bottom = chassis.get_aabb().position.y
		_kart_nose_chassis_full = chassis.transform
		_kart_nose_chassis_flat = chassis.transform * Transform3D(Basis.from_scale(Vector3(1, KART_NOSE_HOOD_HEIGHT, 1)),
			Vector3(0, bottom * (1 - KART_NOSE_HOOD_HEIGHT), 0))
	_kart_nose_ar_shown = null
	_kart_nose_wheel_base.clear()
	_kart_nose_ar_axles.clear()
	var stubs = _kart_nose.find_child("AxleStubs", true, false) as MeshInstance3D
	for wheel in ["FrontWheel_L", "FrontWheel_R"]:
		var copy = _pivot_nose_wheel(wheel)
		if copy != null:
			_kart_nose_wheel_base[copy] = copy.position
			_kart_nose_ar_axles[copy] = _make_ar_axle(copy, stubs, wheel.replace("FrontWheel", "ArAxle"))
		var real = own_model.find_child(wheel, true, false)
		if copy != null and real != null:
			_kart_nose_wheels.append([copy, real])
	_update_kart_nose()


# Puts one of the nose's wheels on a pivot at its axle, as Player.cs does, so it can
# copy the real wheel's steering and rolling
func _pivot_nose_wheel(wheel: String) -> Node3D:
	var mesh = _kart_nose.find_child(wheel, true, false) as MeshInstance3D
	if mesh == null:
		return null
	var centre = mesh.get_aabb().get_center()
	var model = mesh.get_parent()
	mesh.name = wheel + "Mesh"
	var marks = ShaderMaterial.new()
	marks.shader = load("res://Assets/wheel_marks.gdshader")
	marks.set_shader_parameter("centre", centre)
	marks.set_shader_parameter("radius", mesh.get_aabb().size.y / 2.0)
	mesh.material_overlay = marks
	var pivot = Node3D.new()
	pivot.name = wheel
	model.add_child(pivot)
	pivot.position = mesh.position + centre
	model.remove_child(mesh)
	pivot.add_child(mesh)
	mesh.position = - centre
	return pivot


# A rod in the model's axle material, which AR stretches from inside the hood to a front
# wheel's hub (_show_kart_nose_parts)
func _make_ar_axle(pivot: Node3D, stubs: MeshInstance3D, axle_name: String) -> MeshInstance3D:
	var rod = CylinderMesh.new()
	rod.top_radius = KART_NOSE_AXLE_RADIUS_AR
	rod.bottom_radius = KART_NOSE_AXLE_RADIUS_AR
	rod.height = 1.0 # stretched to length by its scale
	var axle = MeshInstance3D.new()
	axle.name = axle_name
	axle.mesh = rod
	if stubs != null:
		axle.material_override = stubs.get_active_material(0)
	axle.layers = 1
	axle.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	axle.visible = false
	pivot.get_parent().add_child(axle)
	return axle


# Keeps the nose in front of the camera, its wheels turned like the real kart's
func _update_kart_nose() -> void:
	if not is_instance_valid(_kart_nose) or not _kart_nose.is_inside_tree():
		return
	var cam = _kart_nose.get_parent() as Camera3D
	# AR mode switches the kart camera to an off-centre frustum
	var ar = cam.projection == Camera3D.PROJECTION_FRUSTUM
	var eye = KART_NOSE_EYE_AR if ar else KART_NOSE_EYE
	# the off-centre frustum puts the screen's middle off to one side, so turn the
	# kart to face it
	var turn = 0.0
	if ar and is_instance_valid(ar_backdrop_mesh):
		turn = atan2(-ar_backdrop_mesh.position.x, AR_BACKDROP_DIST)
	if _kart_nose_ar_shown != ar:
		_show_kart_nose_parts(ar)
	# the model faces +Z, so it's turned to face the camera's -Z. Placed in world
	# units, as the regular kart camera is scaled up with the kart
	_kart_nose.global_transform = cam.global_transform.orthonormalized() \
		* Transform3D(Basis(Vector3.UP, turn)) \
		* Transform3D(Basis(Vector3.RIGHT, -deg_to_rad(KART_NOSE_TILT_AR_DEG) if ar else 0.0)) \
		* Transform3D(Basis(Vector3.UP, PI), Vector3(0, -eye.y, eye.x))
	for pair in _kart_nose_wheels:
		if is_instance_valid(pair[0]) and is_instance_valid(pair[1]):
			pair[0].rotation = pair[1].rotation


# Shows the whole kart at its real shape in AR, or just the flattened front otherwise
func _show_kart_nose_parts(ar: bool) -> void:
	_kart_nose_ar_shown = ar
	var parts = KART_NOSE_PARTS_AR if ar else KART_NOSE_PARTS
	for node in _kart_nose.find_children("*", "GeometryInstance3D", true, false):
		# the front wheels' meshes were renamed when they got a pivot
		node.visible = node.name.trim_suffix("Mesh") in parts
	var chassis = _kart_nose.find_child("Chassis", true, false) as MeshInstance3D
	if chassis != null:
		chassis.transform = _kart_nose_chassis_full * Transform3D(Basis.from_scale(Vector3(1, 1, KART_NOSE_HOOD_WIDTH_AR))) \
			if ar else _kart_nose_chassis_flat
	# the model's sideways axis is its Z
	var spread = KART_NOSE_WHEEL_SPREAD_AR if ar else 1.0
	var width = KART_NOSE_WHEEL_WIDTH_AR if ar else 1.0
	var size = KART_NOSE_WHEEL_SIZE_AR if ar else 1.0
	for pivot in _kart_nose_wheel_base:
		if is_instance_valid(pivot):
			var base: Vector3 = _kart_nose_wheel_base[pivot]
			var wheel_box = (pivot.get_child(0) as MeshInstance3D).get_aabb()
			# moved in by half of what its width gains, and up by what its radius gains
			var half = wheel_box.size.z / 2.0
			var radius = wheel_box.size.y / 2.0
			pivot.position = Vector3(base.x, base.y + (size - 1.0) * radius,
				base.z * spread - signf(base.z) * (width - 1.0) * half)
			pivot.scale = Vector3(size, size, width)
			# its axle runs along Z from inside the hood to the hub (the cylinder's
			# length is along its Y, so it's laid down first)
			var axle = _kart_nose_ar_axles.get(pivot) as MeshInstance3D
			if is_instance_valid(axle):
				var hub = absf(pivot.position.z)
				var length = maxf(hub - KART_NOSE_AXLE_INNER_AR, 0.01)
				axle.transform = Transform3D(Basis(Vector3.RIGHT, PI / 2).scaled(Vector3(1, 1, length)),
					Vector3(pivot.position.x, pivot.position.y, signf(base.z) * (KART_NOSE_AXLE_INNER_AR + length / 2.0)))


func _setup_camera_backdrop(cam: Camera3D) -> void:
	# the quad covers the real camera's view at AR_BACKDROP_DIST, so each pixel lines
	# up with its direction in the game
	ar_backdrop_size = Vector2(
		AR_BACKDROP_DIST * CAM_CALIB_W / CAM_FX,
		AR_BACKDROP_DIST * CAM_CALIB_H / CAM_FY)
	var mesh = QuadMesh.new()
	mesh.size = ar_backdrop_size

	if video_texture == null:
		var img = Image.create(ar_frame_w, ar_frame_h, false, Image.FORMAT_RGB8)
		img.fill(Color(0.15, 0.15, 0.25))
		video_texture = ImageTexture.create_from_image(img)

	var mat = StandardMaterial3D.new()
	mat.albedo_texture = video_texture
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	if CAM_UPSIDE_DOWN:
		# uv -> 1 - uv rotates the picture 180°
		mat.uv1_scale = Vector3(-1, -1, 1)
		mat.uv1_offset = Vector3(1, 1, 0)

	ar_backdrop_mesh = MeshInstance3D.new()
	ar_backdrop_mesh.mesh = mesh
	ar_backdrop_mesh.material_override = mat
	ar_backdrop_mesh.name = "ARCameraBackdrop"
	ar_backdrop_mesh.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	cam.add_child(ar_backdrop_mesh)
	# shift the quad so the camera's optical center is straight ahead of the game camera
	var pp = _principal_point()
	ar_backdrop_mesh.position = Vector3(
		(0.5 - pp.x) * ar_backdrop_size.x,
		(pp.y - 0.5) * ar_backdrop_size.y,
		- AR_BACKDROP_DIST)


# Sets the kart camera to the real camera's field of view, filling the screen with the
# video. The real camera's optical center is off the picture's middle, so an
# off-center frustum is used, which shows the whole width (~60° instead of ~52°)
func _update_ar_camera_fov() -> void:
	if not is_instance_valid(ar_camera):
		return
	var screen = get_viewport().get_visible_rect().size
	# as much video as fits the screen's shape (full width on a widescreen)
	var shown_w = min(ar_backdrop_size.x, ar_backdrop_size.y * screen.x / screen.y)
	# frustum size and offset are measured at the near plane
	var scale = ar_camera.near / AR_BACKDROP_DIST
	ar_camera.projection = Camera3D.PROJECTION_FRUSTUM
	ar_camera.keep_aspect = Camera3D.KEEP_WIDTH
	ar_camera.size = shown_w * scale
	ar_camera.frustum_offset = Vector2(
		ar_backdrop_mesh.position.x, ar_backdrop_mesh.position.y) * scale


func _hide_world() -> void:
	var scene = get_tree().current_scene
	if scene == null:
		return
	for node_name in AR_HIDDEN_NODES:
		var node = scene.get_node_or_null(node_name)
		if node: _set_layers(node, HIDDEN_LAYER)
	for node_name in AR_KEPT_NODES:
		var node = scene.find_child(node_name, true, false)
		if node: _set_layers(node, 3)
	_limit_ar_distance(scene)


func _limit_ar_distance(scene: Node) -> void:
	var track = scene.get_node_or_null("TrackLoader/Track")
	ar_show_within_m = float(track.get_meta("ar_show_within_m", 0.0)) if track != null else 0.0
	if ar_show_within_m <= 0.0:
		return
	var nodes: Array = [track.get_node_or_null("StartLine"), scene.get_node_or_null("ItemManager")]
	for car in scene.get_node("CarManager").get_children():
		if car.name != "Player":
			nodes.append(car)
	for node in nodes:
		if node != null:
			_set_show_distance(node, ar_show_within_m * _units_per_metre())


# Only drawn within this many world units of the camera (it still moves and collides)
func _set_show_distance(node: Node, distance: float) -> void:
	if node is GeometryInstance3D:
		node.visibility_range_end = distance
		node.visibility_range_end_margin = AR_FADE_M * _units_per_metre()
		node.visibility_range_fade_mode = GeometryInstance3D.VISIBILITY_RANGE_FADE_SELF
	for child in node.get_children():
		_set_show_distance(child, distance)


# How far away a tag is, from how big it looks in the video
func _tag_distance_m(corners: Array) -> float:
	var side := 0.0
	for i in corners.size():
		var a: Array = corners[i]
		var b: Array = corners[(i + 1) % corners.size()]
		side = maxf(side, Vector2(a[0], a[1]).distance_to(Vector2(b[0], b[1])))
	return CAM_FX * ar_frame_w / CAM_CALIB_W * TAG_SIZE_M / side if side > 0.0 else 0.0


func _set_layers(node: Node, layers: int) -> void:
	if node is VisualInstance3D:
		node.layers = layers
	for child in node.get_children():
		_set_layers(child, layers)


func set_tags(data: Dictionary, ar_enabled: bool) -> void:
	ar_frame_w = int(data.get("frame_w", ar_frame_w))
	ar_frame_h = int(data.get("frame_h", ar_frame_h))
	if ar_enabled and is_instance_valid(ar_backdrop_mesh):
		_update_ar_labels(data.get("tags", []))


func _update_ar_labels(tags: Array) -> void:
	var seen_ids := {}

	for tag in tags:
		if not (tag is Dictionary): continue
		var id := int(tag.get("id", -1))
		if id < 0: continue
		var corners: Array = tag.get("corners", [])
		if ar_show_within_m > 0.0 and _tag_distance_m(corners) > ar_show_within_m:
			continue
		seen_ids[id] = true

		var center: Array = tag.get("center", [0.0, 0.0])
		var name: String = str(tag.get("name", "TAG %d" % id))

		var label: Label3D = ar_tag_labels.get(id, null)
		if label == null:
			label = _create_tag_label(name)
			ar_tag_labels[id] = label

		_position_tag_label(label, center, corners)
		label.text = name
		label.visible = true

	for existing_id in ar_tag_labels.keys():
		if not seen_ids.has(existing_id):
			(ar_tag_labels[existing_id] as Label3D).visible = false


func _create_tag_label(text: String) -> Label3D:
	var label = Label3D.new()
	label.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	label.text = text
	label.font_size = 64
	label.modulate = Color(1, 0.9, 0.2)
	label.outline_modulate = Color(0.3, 0.0, 0.0)
	label.outline_size = 8
	label.billboard = BaseMaterial3D.BILLBOARD_DISABLED
	label.no_depth_test = true
	label.pixel_size = AR_LABEL_PIXEL_SIZE
	# Parented to the backdrop so positions are in backdrop-local coords
	ar_backdrop_mesh.add_child(label)
	return label


func _pixel_to_backdrop(px: float, py: float) -> Vector3:
	# pixel coordinates (0..frame_w, 0..frame_h) -> a point on the backdrop, in its local frame
	var u = px / float(ar_frame_w)
	var v = py / float(ar_frame_h)
	if CAM_UPSIDE_DOWN:
		# same 180° rotation as the backdrop's video
		u = 1.0 - u
		v = 1.0 - v
	var x = (u - 0.5) * ar_backdrop_size.x
	var y = (0.5 - v) * ar_backdrop_size.y
	# a small z offset puts the label in front of the backdrop
	return Vector3(x, y, 0.5)


func _position_tag_label(label: Label3D, center: Array, corners: Array) -> void:
	var cx = float(center[0]) if center.size() > 0 else 0.0
	var cy = float(center[1]) if center.size() > 1 else 0.0
	var pos = _pixel_to_backdrop(cx, cy)

	# lift the label above the tag so it doesn't cover it
	var tag_h_px := 0.0
	if corners.size() == 4:
		var ys = corners.map(func(c): return float(c[1]))
		tag_h_px = ys.max() - ys.min()
	var lift = (tag_h_px / float(ar_frame_h)) * ar_backdrop_size.y * 0.6 + 8.0

	label.position = Vector3(pos.x, pos.y + lift, pos.z)


func _find_node_by_name(node: Node, target: String) -> Node:
	if node.name == target:
		return node
	for child in node.get_children():
		var r = _find_node_by_name(child, target)
		if r:
			return r
	return null
