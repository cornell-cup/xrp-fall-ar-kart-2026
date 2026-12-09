extends Node

# ============================================================
# Combined network receiver — fusion + AR UI.
#
# Launches laptop_fusion on startup (the Python script in the editor, the
# folder build in an exported game). From it:
#   - UDP 6000: fused robot pose JSON {x, y, angle}
#   - TCP 6001: raw RGB video frames
#   - UDP 6002: ar_tags JSON, for the labels over AprilTags in AR mode
#
# Sends to Python:
#   - UDP 4003 (localhost): gamepad packets, Python forwards to XRP
# And from the XRP directly:
#   - UDP 6003: "ACK,<seq>" for each gamepad packet, for the round-trip time
#
# AR mode: at startup, prompts "Enable AR Camera?". If yes, the live
# camera feed becomes the world backdrop and labels float over each
# detected AprilTag. The kart pose / gamepad / fusion logic runs the
# same way regardless.
#
# Variable names xrp_x/y/angle/connected/trail kept for backwards-compat
# with Player.cs.
# ============================================================

# The Pi's address, passed to laptop_fusion
const PI_IP: String = "192.168.0.138"

const POSE_PORT: int = 6000
const VIDEO_PORT: int = 6001
const AR_TAGS_PORT: int = 6002
const FUSION_JSON_PORT: int = 6007
const GAMEPAD_RELAY_PORT: int = 4003
const GAMEPAD_RELAY_HOST: String = "127.0.0.1"

# ---- Fused pose ----
var udp_pose_in: PacketPeerUDP = PacketPeerUDP.new()
var pose_last_received: float = 0.0
const POSE_TIMEOUT: float = 8.0
# The race scene, which AR mode attaches to and restarts when the camera comes or goes
const RACE_SCENE: String = "res://Scenes/GameplayScenes/main.tscn"
const FREE_PLAY_SCENE: String = "res://Scenes/GameplayScenes/free_play.tscn"

# ---- Gamepad ----
var udp_gamepad: PacketPeerUDP = PacketPeerUDP.new()
var gamepad_connected: bool = false
# The stick is sent up to 60 times a second, changed or not, so a lost packet (a lost
# "stop" especially) is replaced one frame later
const GAMEPAD_HEADER: int = 0x55
# Stick readings under this count as centered. Many sticks rest a little off
# center (0.08-0.15), which used to get through and keep the kart creeping
const DEADZONE: float = 0.15
# Centred packets sent when gameplay ends (menu, pause, finish), so the robot
# stops right away instead of waiting for its connection-loss failsafe
const STOP_PACKETS: int = 5
var _stop_packets_left: int = 0

# ---- Steering wheel (Thrustmaster TMX) ----
# macOS has no driver for the TMX, so Scripts/wheel_bridge.py reads it over USB
# and sends "WHEEL,<steer>,<gas>,<brake>,<buttons>" here. While it's sending,
# the wheel drives the kart instead of the gamepad
const WHEEL_PORT: int = 6004
# No wheel packet for this long = wheel unplugged (the bridge sends every 50 ms)
const WHEEL_TIMEOUT_MS: int = 500
# How far the wheel turns lock to lock, and how far it has to be turned from
# centre (either way) for full steering. Turning further stays at full steering.
# 180 uses the middle two fifths of the wheel's travel (360° of the 900°):
# half a turn of the wheel for the servo's 60° (STEER_RANGE_DEG in
# xrp_raw_sensors.py), a 3:1 steering ratio. 90 = 1.5:1 (twice as sensitive);
# 450 = the wheel's full turn (7.5:1, like a road car, slower); 60 = 1:1
# (wheel angle = servo angle, quickest)
const WHEEL_ROTATION_DEG: float = 900.0
const WHEEL_FULL_STEER_DEG: float = 180.0
# Steering curve: small turns of the wheel steer gently and it builds up faster
# towards full lock (steering = fraction of full turn ^ this). 1 = linear,
# 2 = half way round gives a quarter of full steering, 3 = gentler still near
# centre. Full lock is full steering whatever the value
const WHEEL_STEER_CURVE: float = 1.00
# The wheel rests a degree or two off centre. Not rescaled, so past it the
# angle still matches 1:1
const WHEEL_STEER_DEADZONE_DEG: float = 2.0
const PEDAL_DEADZONE: float = 0.03
# The horn (the G29's PS button, 0x10000) or the right paddle (0x1000) uses an item
const WHEEL_ITEM_BUTTON: int = 0x10000 | 0x1000
var udp_wheel: PacketPeerUDP = PacketPeerUDP.new()
var wheel_pid: int = -1
var wheel_steer: float = 0.0
var wheel_gas: float = 0.0
var wheel_brake: float = 0.0
var wheel_buttons: int = 0
var _wheel_last_ms: int = -100000
var _wheel_was_connected: bool = false

# ---- Gamepad latency measurement ----
# Every gamepad packet carries a sequence number (0-255); the XRP sends
# "ACK,<seq>" straight back on this port when it applies the packet. The time
# between sending and the ACK is the round trip game -> fusion -> WiFi -> XRP -> game
const LATENCY_PORT: int = 6003
# A packet with no ACK after this long counts as lost
const ACK_LOST_AFTER_MS: int = 1000
var udp_latency: PacketPeerUDP = PacketPeerUDP.new()
var _gamepad_seq: int = 0
var _seq_sent_ms: Dictionary = {} # seq -> Time.get_ticks_msec() when sent
# Stats since the last status line (every 5 s)
var _rtt_count: int = 0
var _rtt_sum_ms: int = 0
var _rtt_max_ms: int = 0
var _acks_lost: int = 0
var _packets_sent: int = 0

# ---- Video TCP ----
# The raw frames (2.8 MB each) are read in their own thread: on the main thread it
# took ~9 ms per frame, longer than a whole game frame on a fast screen
var tcp_connected: bool = false
const VIDEO_RETRY_MS: int = 3000
var _video_thread: Thread = null
var _video_quit: bool = false
# Shared with the thread, only used with _video_mutex locked
var _video_mutex: Mutex = Mutex.new()
var _video_link_up: bool = false
var _video_new: PackedByteArray = PackedByteArray() # the newest frame, until it's shown
var _video_new_size: Vector2i = Vector2i.ZERO
var _video_new_count: int = 0 # frames since the last one shown
var _video_new_pose: PackedFloat32Array = PackedFloat32Array() # see _frame_pose
# Where the kart was in the picture on screen: [cm ahead of the start, cm to its left,
# heading in degrees], like the pose port's. Fusion sends it with each frame. Empty = it
# didn't know (no XRP)
var _frame_pose: PackedFloat32Array = PackedFloat32Array()

# Fusion JSON UDP

var udp_json_cmd: PacketPeerUDP = PacketPeerUDP.new()

# ---- AR tags UDP ----
var udp_ar_tags: PacketPeerUDP = PacketPeerUDP.new()
var ar_frame_w: int = 640
var ar_frame_h: int = 480
const AR_LABEL_PIXEL_SIZE: float = 0.2

# ---- Fusion process ----
var fusion_pid: int = -1
# Python with fusion's packages (numpy, opencv, pupil_apriltags), used to run
# Scripts/laptop_fusion.py directly. Empty = use $AR_KART_PYTHON, or look for
# the ar-kart conda env in the usual places
const FUSION_PYTHON: String = ""
# The Python _find_fusion_python found, so it only searches once
var _fusion_python: String = ""
# How long fusion must stay running to count as started; if it exits sooner
# (e.g. a missing package) the next way of launching it is tried
const FUSION_STARTUP_CHECK_S: float = 3.0
# Fusion's output (prints, errors) is written here, next to the project
const FUSION_LOG_FILE: String = "fusion.log"
var _fusion_stdout: FileAccess = null
var _fusion_stderr: FileAccess = null
var _fusion_log: FileAccess = null

# ---- Latest video frame ----
var video_texture: ImageTexture = null
var _video_confirmed: bool = false
# When the last camera frame arrived (Time.get_ticks_msec), for the menus' camera badge
var last_video_frame_ms: int = -1
# When the current unbroken run of camera frames started, or -1 while there's none
var _video_live_since_ms: int = -1
# The camera counts as connected once frames have kept coming for CAMERA_CONNECT_MS,
# and as gone after CAMERA_TIMEOUT_MS without one. The gap between them stops a
# flaky stream from flipping AR on and off (each flip restarts the race)
const CAMERA_CONNECT_MS: int = 1000
const CAMERA_TIMEOUT_MS: int = 2000

# ---- Robot state (legacy names) ----
var xrp_x: float = 0.0
var xrp_y: float = 0.0
var xrp_angle: float = 0.0
var xrp_connected: bool = false

# ---- AR mode ----
# On while the Pi camera is connected; otherwise the race uses the regular kart camera
var ar_enabled: bool = false
var ar_backdrop_mesh: MeshInstance3D = null
var ar_camera: Camera3D = null
# The camera's place on the kart, set when AR attaches (used when the XRP isn't driving)
var ar_camera_local: Transform3D = Transform3D.IDENTITY
# Height of the floor under the kart, set when AR attaches. The AR camera is kept
# CAM_HEIGHT_M above it and level (tilted only by CAM_TILT_UP_DEG), like the real
# camera, so the game kart bobbing or tipping in the physics doesn't shake the view
var ar_floor_y: float = 0.0
# How much older the video on screen is than the kart's pose (the camera's delay
# minus the pose's own). The AR camera
# is placed where the kart was that long ago, so the track outline stays lined up
# with the video instead of moving with the kart ahead of it.
# Outline moves before the video does: raise it. After the video: lower it.
# (At 0.3 the item boxes trailed the video by 0.14-0.16 s in a screen recording)
# Only used for a frame that came without its own pose (_frame_pose)
const AR_VIDEO_DELAY_S: float = 0.15
# Recent [time, position, heading] of the kart, for placing the AR camera in the past
var _ar_kart_history: Array = []
const AR_HISTORY_S: float = 1.0
# Size of the backdrop quad, set so it exactly covers the real camera's view
var ar_backdrop_size: Vector2 = Vector2.ZERO
# How far in front of the kart camera the backdrop sits. Anything virtual further
# away than this is hidden behind the video, so keep it past the far side of the track
const AR_BACKDROP_DIST: float = 1000.0
# Map of tag_id -> Label3D overlay node.
var ar_tag_labels: Dictionary = {}

var _ar_attach_timer: float = 0.0

# Real camera intrinsics in pixels, at the resolution they were calibrated at.
# Must match Camera_params in laptop_fusion.py
const CAM_FX: float = 550.211
const CAM_FY: float = 548.004
const CAM_CX: float = 635.814
const CAM_CY: float = 359.188
const CAM_CALIB_W: float = 1280.0
const CAM_CALIB_H: float = 720.0
# The Pi camera's picture comes out upside down (the picture-in-picture preview
# flips it both ways too), so the AR backdrop rotates the feed 180°
const CAM_UPSIDE_DOWN: bool = true
# How far the real camera is tilted up from level (negative = down)
const CAM_TILT_UP_DEG: float = 3.0
# Where the real camera's lens sits on the kart, in metres: height above the
# floor, distance ahead of the kart's center, and sideways (positive = right).
# Measure these on the robot; the defaults are where the camera sat on the kart model
const CAM_HEIGHT_M: float = 0.073
const CAM_FORWARD_M: float = 0.061
const CAM_SIDEWAYS_M: float = 0.0


# In AR mode the real floor and gates are in the video, so these virtual pieces
# are moved to render layer 2, which no camera draws, off the kart camera (layer 1)
const AR_HIDDEN_NODES: Array[String] = ["Ground", "TrackLoader", "Finishline"]
const HIDDEN_LAYER: int = 2
# Pieces kept on the kart camera anyway, drawn over the video: the start / finish
# line, and a track's neon buildings if it has any (Demo Track). Add "InnerEdge" and
# "OuterEdge" for an outline of the track
const AR_KEPT_NODES: Array[String] = ["StartLine", "NeonBuildings"]
# A track can have the rest (item boxes, enemy karts, the start / finish line and the tag
# labels) only show close to the kart: within ar_show_within_m metres, saved on its Track
# node (Demo Track). They fade in over about AR_FADE_M. 0 = always shown, as on other tracks
const AR_FADE_M: float = 0.3
const TAG_SIZE_M: float = 0.08576   # the printed tags' size, as in laptop_fusion.py
var ar_show_within_m: float = 0.0

# ---- Debug ----
var debug_timer: float = 0.0
var _frames_dropped_this_period: int = 0
var _frames_shown_this_period: int = 0


# ============================================================
# Setup
# ============================================================

func _get_base_dir() -> String:
	if OS.has_feature("editor"):
		return ProjectSettings.globalize_path("res://")
	else:
		return OS.get_executable_path().get_base_dir()


# Ways to launch fusion, in the order to try them. Each is
# {"name", "path", "args"}. In the editor, running laptop_fusion.py directly
# comes first (no rebuild needed after editing fusion); an exported game uses
# the folder build (fusion/laptop_fusion, PyInstaller --onedir) first
func _fusion_launch_options() -> Array:
	var base = _get_base_dir()
	var options = []

	var python = _find_fusion_python()
	var script = base.path_join("Scripts").path_join("laptop_fusion.py")
	var python_option = null
	if python != "" and FileAccess.file_exists(script):
		# -u: unbuffered, so its output reaches fusion.log right away
		python_option = {"name": "Python script (%s)" % python, "path": python, "args": ["-u", script, PI_IP]}

	var exe = "laptop_fusion.exe" if OS.get_name() == "Windows" else "laptop_fusion"
	var folder_build = base.path_join("fusion").path_join(exe)
	var folder_option = null
	if FileAccess.file_exists(folder_build):
		folder_option = {"name": "folder build", "path": folder_build, "args": [PI_IP]}

	if OS.has_feature("editor"):
		options = [python_option, folder_option]
	else:
		options = [folder_option, python_option]
	return options.filter(func(o): return o != null)


# A Python that can run laptop_fusion.py: FUSION_PYTHON, then $AR_KART_PYTHON,
# then the ar-kart conda env in the usual install locations, then wherever
# conda itself says the env is
func _find_fusion_python() -> String:
	if _fusion_python != "":
		return _fusion_python
	var candidates = []
	if FUSION_PYTHON != "":
		candidates.append(FUSION_PYTHON)
	if OS.get_environment("AR_KART_PYTHON") != "":
		candidates.append(OS.get_environment("AR_KART_PYTHON"))
	var windows = OS.get_name() == "Windows"
	var home = OS.get_environment("USERPROFILE" if windows else "HOME")
	var env_dirs = []
	for conda in ["anaconda3", "miniconda3", "miniforge3", "mambaforge", "opt/anaconda3", "opt/miniconda3", ".conda", "micromamba"]:
		env_dirs.append(home.path_join(conda).path_join("envs").path_join("ar-kart"))
	if not windows:
		for base in ["/opt/anaconda3", "/opt/miniconda3", "/opt/miniforge3",
				"/opt/homebrew/Caskroom/miniconda/base", "/opt/homebrew/Caskroom/miniforge/base",
				"/opt/homebrew/Caskroom/anaconda/base", "/usr/local/Caskroom/miniconda/base",
				"/usr/local/Caskroom/miniforge/base", "/usr/local/anaconda3", "/usr/local/miniconda3"]:
			env_dirs.append(base.path_join("envs").path_join("ar-kart"))
	for env_dir in env_dirs:
		candidates.append(env_dir.path_join("python.exe") if windows else env_dir.path_join("bin").path_join("python"))
	for candidate in candidates:
		if FileAccess.file_exists(candidate):
			_fusion_python = candidate
			return candidate

	# Godot started from the Dock doesn't get the terminal's PATH, so ask conda
	# through the user's shell, which sets conda up in its startup file
	if not windows:
		var output = []
		OS.execute("/bin/zsh", ["-lic", "conda env list 2>/dev/null"], output)
		for line in "\n".join(output).split("\n"):
			var parts = line.strip_edges().split(" ", false)
			if parts.size() >= 2 and parts[0] == "ar-kart":
				var python = parts[-1].path_join("bin").path_join("python")
				if FileAccess.file_exists(python):
					_fusion_python = python
					return python

	push_warning("[NetworkReceiver] No ar-kart Python found. Looked in: %s. Set FUSION_PYTHON in NetworkReceiver.gd to the output of `conda activate ar-kart && which python`" % ", ".join(candidates))
	return ""

# ---- Commands to fusion (control_thread in laptop_fusion.py) ----
# One at a time, each resent until fusion answers that it's done
const CMD_RESEND_MS := 200
# A command was answered (ok: whether it worked), or given up on (ok = false)
signal fusion_cmd_done(seq: int, ok: bool)
var _cmd_seq := 0
var _cmd_pending := {} # the unacked command, or empty
var _cmd_queue: Array[Dictionary] = [] # commands waiting for it
var _cmd_timeouts := {} # seq -> how long to keep trying, ms
var _cmd_started_ms := 0
var _cmd_last_sent_ms := 0
var _tag_map_in_use: Variant = null

# Tells fusion to start over with the kart where it is now as (0, 0), facing
# forward, and which tags to use: a tag map's absolute path, "default" for the
# original track's, or null for none
func send_fusion_start(tag_map: Variant) -> void:
	_tag_map_in_use = tag_map
	# anything still waiting was for the scene before
	_cmd_queue.clear()
	_cmd_timeouts.clear()
	_cmd_pending = {}
	# the pose fusion is being reset to; _process_pose leaves it until the ack
	_frame_pose = PackedFloat32Array()
	xrp_x = 0.0
	xrp_y = 0.0
	xrp_angle = 90.0
	send_fusion_cmd({"cmd": "start", "tag_map": tag_map})

# The countdown is over and the kart is where it will start from. If it can see a tag,
# fusion already knows where that is, and starting over would throw it away (and make
# everything in AR jump). If not, where it is now becomes (0, 0), with the same tags
func reset_fusion_position() -> void:
	if _tag_map_in_use != null:
		var seq := send_fusion_cmd({"cmd": "located"}, 500)
		var scene := get_tree().current_scene
		while true:
			var done: Array = await fusion_cmd_done
			if done[0] == seq:
				if done[1]:
					return
				break
		if get_tree().current_scene != scene:
			return
	send_fusion_start(_tag_map_in_use)

# Sends fusion a command, after any still waiting. Returns its number, which
# fusion_cmd_done gives when it's done
func send_fusion_cmd(cmd: Dictionary, timeout_ms: int = 2000) -> int:
	_cmd_seq += 1
	cmd["seq"] = _cmd_seq
	_cmd_timeouts[_cmd_seq] = timeout_ms
	_cmd_queue.append(cmd)
	if _cmd_pending.is_empty():
		_send_next_cmd()
	return _cmd_seq

# Stops waiting for a command (it counts as not having worked), so the next can go
func cancel_fusion_cmd(seq: int) -> void:
	if _cmd_pending.get("seq", 0) == seq:
		_finish_cmd(false)

func _send_next_cmd() -> void:
	if _cmd_queue.is_empty():
		return
	_cmd_pending = _cmd_queue.pop_front()
	_cmd_started_ms = Time.get_ticks_msec()
	_send_pending_cmd()

func _send_pending_cmd() -> void:
	udp_json_cmd.put_packet(JSON.stringify(_cmd_pending).to_utf8_buffer())
	_cmd_last_sent_ms = Time.get_ticks_msec()

func _finish_cmd(ok: bool) -> void:
	var seq: int = _cmd_pending["seq"]
	_cmd_pending = {}
	_cmd_timeouts.erase(seq)
	_send_next_cmd()
	fusion_cmd_done.emit(seq, ok)

func _process_fusion_cmd() -> void:
	while udp_json_cmd.get_available_packet_count() > 0:
		var reply = JSON.parse_string(udp_json_cmd.get_packet().get_string_from_utf8())
		if reply is Dictionary and not _cmd_pending.is_empty() and reply.get("ack", -1) == _cmd_pending["seq"]:
			var ok: bool = reply.get("ok", false)
			print("[NetworkReceiver] Fusion %s acked, ok: %s" % [_cmd_pending["cmd"], ok])
			_finish_cmd(ok)

	if _cmd_pending.is_empty():
		return
	var now := Time.get_ticks_msec()
	if now - _cmd_started_ms > _cmd_timeouts[_cmd_pending["seq"]]:
		push_warning("[NetworkReceiver] Fusion didn't ack %s" % _cmd_pending["cmd"])
		_finish_cmd(false)
	elif now - _cmd_last_sent_ms > CMD_RESEND_MS:
		_send_pending_cmd()


func _ready() -> void:
	# Pose listener
	var err_pose = udp_pose_in.bind(POSE_PORT, "0.0.0.0")
	if err_pose != OK:
		push_error("[NetworkReceiver] Failed to bind pose port %d (error %d)" % [POSE_PORT, err_pose])
	else:
		print("[NetworkReceiver] Listening for fused pose on UDP %d" % POSE_PORT)

	# AR tags listener
	var err_ar = udp_ar_tags.bind(AR_TAGS_PORT, "0.0.0.0")
	if err_ar != OK:
		push_error("[NetworkReceiver] Failed to bind AR tags port %d (error %d)" % [AR_TAGS_PORT, err_ar])
	else:
		print("[NetworkReceiver] Listening for AR tags on UDP %d" % AR_TAGS_PORT)

	# Gamepad ACKs from the XRP (latency measurement)
	var err_lat = udp_latency.bind(LATENCY_PORT, "0.0.0.0")
	if err_lat != OK:
		push_error("[NetworkReceiver] Failed to bind latency port %d (error %d)" % [LATENCY_PORT, err_lat])

	udp_json_cmd.set_dest_address("127.0.0.1", FUSION_JSON_PORT)


	# Gamepad output
	udp_gamepad.set_dest_address(GAMEPAD_RELAY_HOST, GAMEPAD_RELAY_PORT)
	print("[NetworkReceiver] Gamepad relayed via %s:%d, up to 60 a second" % [
		GAMEPAD_RELAY_HOST, GAMEPAD_RELAY_PORT])

	Input.joy_connection_changed.connect(_on_joy_connection_changed)
	var pads = Input.get_connected_joypads()
	if not pads.is_empty():
		print("[NetworkReceiver] Controller already connected: %s" % Input.get_joy_name(0))

	# Steering wheel input from wheel_bridge.py
	var err_wheel = udp_wheel.bind(WHEEL_PORT, "127.0.0.1")
	if err_wheel != OK:
		push_error("[NetworkReceiver] Failed to bind wheel port %d (error %d)" % [WHEEL_PORT, err_wheel])
	_start_wheel_bridge()

	# The video connection is made (and remade) by its thread, once fusion's video
	# server is up. AR mode follows the camera, see _update_ar_mode
	_start_fusion()
	_video_thread = Thread.new()
	_video_thread.start(_video_reader)


func _process(_delta: float) -> void:
	_drain_fusion_output()
	_process_latency()
	_process_video()
	_process_fusion_cmd()
	_process_pose()
	_process_ar_tags()
	_process_wheel()
	_process_gamepad_send(_delta)

	_update_ar_mode()

	# AR mode attaches to the kart camera of whichever race scene is loaded.
	# Scene changes (title screen -> race, restart) free the old backdrop, so reattach
	if ar_enabled:
		if not is_instance_valid(ar_backdrop_mesh):
			_ar_attach_timer += _delta
			if _ar_attach_timer > 0.5:
				_ar_attach_timer = 0.0
				_try_attach_ar()
		else:
			_update_ar_camera_fov()
			_place_ar_camera()
	_update_kart_nose()

	debug_timer += _delta
	if debug_timer > 5.0:
		debug_timer = 0.0
		var latency_text = "no ACKs"
		if _rtt_count > 0:
			latency_text = "avg %.0f ms, max %d ms" % [float(_rtt_sum_ms) / _rtt_count, _rtt_max_ms]
		print("[NetworkReceiver] Status - TCP: %s | Pose: %s | Gamepad: %s | Video: %s | AR: %s | Frames: %d/%d | Gamepad round trip: %s, %d/%d lost" % [
			"CONNECTED" if tcp_connected else "NONE",
			"active" if xrp_connected else "waiting",
			"wheel" if wheel_connected() else "connected" if gamepad_connected else "none",
			"yes" if _video_confirmed else "no",
			"on" if ar_enabled else "off",
			_frames_shown_this_period,
			_frames_dropped_this_period,
			latency_text, _acks_lost, _packets_sent,
		])
		_frames_shown_this_period = 0
		_frames_dropped_this_period = 0
		_rtt_count = 0
		_rtt_sum_ms = 0
		_rtt_max_ms = 0
		_acks_lost = 0
		_packets_sent = 0


# ============================================================
# Fusion process launcher
# ============================================================

func _start_fusion() -> void:
	_kill_old_fusion()
	await get_tree().create_timer(1.0).timeout

	var log_path = _get_base_dir().path_join(FUSION_LOG_FILE)
	_fusion_log = FileAccess.open(log_path, FileAccess.WRITE)

	var options = _fusion_launch_options()
	if options.is_empty():
		push_error("[NetworkReceiver] No way to start fusion: no ar-kart Python found and no fusion/ folder build (see README)")
		return

	for option in options:
		if option["name"] == "folder build" and OS.get_name() == "macOS":
			# clear the download quarantine on the whole folder (its libraries are in _internal)
			OS.execute("xattr", ["-rd", "com.apple.quarantine", option["path"].get_base_dir()])
			OS.execute("chmod", ["+x", option["path"]])

		_log_fusion_line("=== starting fusion: %s ===" % option["name"])
		var info = OS.execute_with_pipe(option["path"], option["args"], false)
		if info.is_empty():
			_log_fusion_line("=== could not launch ===")
			continue
		fusion_pid = info["pid"]
		_fusion_stdout = info["stdio"]
		_fusion_stderr = info["stderr"]

		await get_tree().create_timer(FUSION_STARTUP_CHECK_S).timeout
		if OS.is_process_running(fusion_pid):
			print("[NetworkReceiver] Fusion started: %s (PID: %d), output in %s" % [option["name"], fusion_pid, log_path])
			return
		_drain_fusion_output()
		push_warning("[NetworkReceiver] Fusion (%s) exited right away, see %s; trying the next way" % [option["name"], log_path])
		fusion_pid = -1

	push_error("[NetworkReceiver] Fusion failed to start every way it was tried, see %s" % log_path)


# Copies whatever fusion has printed into fusion.log. Called every frame: the
# output pipes must be kept drained or fusion would block once they fill
func _drain_fusion_output() -> void:
	for pipe in [_fusion_stdout, _fusion_stderr]:
		if pipe == null:
			continue
		var data = pipe.get_buffer(65536)
		if data.size() > 0 and _fusion_log != null:
			_fusion_log.store_buffer(data)
			_fusion_log.flush()


func _log_fusion_line(line: String) -> void:
	if _fusion_log != null:
		_fusion_log.store_line(line)
		_fusion_log.flush()


func _kill_old_fusion() -> void:
	if OS.get_name() == "Windows":
		OS.execute("taskkill", ["/F", "/IM", "laptop_fusion.exe"])
		# the Python script runs as python.exe, so match it by its command line
		OS.execute("powershell", ["-NoProfile", "-Command",
			"Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*laptop_fusion.py*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"])
	else:
		# matches both the folder build and "python ... laptop_fusion.py"
		OS.execute("pkill", ["-f", "laptop_fusion"])


func _exit_tree() -> void:
	_stop_video_thread()


func _notification(what: int) -> void:
	if what == NOTIFICATION_WM_CLOSE_REQUEST:
		quit_game()


# Quits the game, stopping fusion first. get_tree().quit() on its own would
# leave fusion running in the background
func quit_game() -> void:
	_cleanup()
	get_tree().quit()


func _cleanup() -> void:
	if fusion_pid > 0:
		OS.kill(fusion_pid)
		print("[NetworkReceiver] Fusion stopped (PID: %d)" % fusion_pid)
		fusion_pid = -1
	_kill_old_fusion()
	_drain_fusion_output()
	if _fusion_log != null:
		_fusion_log.close()
		_fusion_log = null
	_stop_video_thread()
	tcp_connected = false
	udp_pose_in.close()
	udp_ar_tags.close()
	udp_latency.close()
	udp_gamepad.close()
	_stop_wheel_bridge()
	udp_wheel.close()


# ============================================================
# Steering wheel bridge
# ============================================================

# Runs Scripts/wheel_bridge.py with fusion's Python. It waits for the wheel by
# itself, so it's started whether or not one is plugged in
func _start_wheel_bridge() -> void:
	_stop_wheel_bridge()
	var python = _find_fusion_python()
	var script = _get_base_dir().path_join("Scripts").path_join("wheel_bridge.py")
	if python == "" or not FileAccess.file_exists(script):
		print("[NetworkReceiver] Wheel bridge not started (needs the ar-kart Python and Scripts/wheel_bridge.py)")
		return
	wheel_pid = OS.create_process(python, ["-u", script])
	if wheel_pid > 0:
		print("[NetworkReceiver] Wheel bridge started (PID: %d)" % wheel_pid)


func _stop_wheel_bridge() -> void:
	if wheel_pid > 0:
		OS.kill(wheel_pid)
		wheel_pid = -1
	# one left over from a run that didn't quit cleanly would keep the wheel claimed
	if OS.get_name() != "Windows":
		OS.execute("pkill", ["-f", "wheel_bridge.py"])


# ============================================================
# AR mode setup
# ============================================================

# Is the Pi camera's video coming in? (see CAMERA_CONNECT_MS)
func camera_connected() -> bool:
	if _video_live_since_ms < 0:
		return false
	var now = Time.get_ticks_msec()
	if now - last_video_frame_ms > CAMERA_TIMEOUT_MS:
		_video_live_since_ms = -1
		return false
	return now - _video_live_since_ms >= CAMERA_CONNECT_MS


# AR mode is on exactly while the camera is connected. AR rebuilds the race's
# kart camera and hides the virtual world, which can't be undone in place, so a
# race that's running when the camera connects or drops restarts in the new mode
func _update_ar_mode() -> void:
	var want_ar = camera_connected()
	if want_ar == ar_enabled:
		return
	ar_enabled = want_ar
	print("[AR] Camera %s, AR mode %s" % ["connected" if want_ar else "lost", "on" if want_ar else "off"])
	var scene = get_tree().current_scene
	if scene != null and scene.scene_file_path in [RACE_SCENE, FREE_PLAY_SCENE]:
		print("[AR] Restarting the race in %s mode" % ("AR" if want_ar else "regular"))
		SceneTransition.change_scene(scene.scene_file_path)
	elif want_ar:
		_try_attach_ar()


# Sets up AR on the current race scene if it has a kart camera. Returns false
# if there isn't one yet (e.g. still on the title screen); _process retries
func _try_attach_ar() -> bool:
	var cam = _find_node_by_name(get_tree().root, "fpsCamera") as Camera3D
	if cam == null:
		return false
	ar_camera = cam
	ar_tag_labels.clear() # old labels were freed along with the old backdrop
	_place_camera(cam)
	ar_camera_local = cam.transform
	_ar_kart_history.clear()
	_hide_own_kart(cam)
	_setup_camera_backdrop(cam)
	_update_ar_camera_fov()
	_hide_world()
	print("[AR] AR mode active on %s" % cam.get_path())
	return true


# Where the real camera's optical center lands in the displayed image, 0..1 across and down
func _principal_point() -> Vector2:
	var pp = Vector2(CAM_CX / CAM_CALIB_W, CAM_CY / CAM_CALIB_H)
	return Vector2.ONE - pp if CAM_UPSIDE_DOWN else pp


# Puts the kart camera where the real one is (CAM_HEIGHT_M / CAM_FORWARD_M /
# CAM_SIDEWAYS_M from the bottom-center of the kart) and tilts it like the real one.
# It stays parented to the kart, so it follows it from then on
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


# Where the real camera is when the kart's center is at kart_pos facing forward:
# CAM_HEIGHT_M above the floor, CAM_FORWARD_M / CAM_SIDEWAYS_M from the center
func _ar_camera_transform(kart_pos: Vector3, forward: Vector3) -> Transform3D:
	var units = _units_per_metre()
	var right = forward.cross(Vector3.UP)
	var pos = Vector3(kart_pos.x, ar_floor_y, kart_pos.z) \
		+ Vector3.UP * CAM_HEIGHT_M * units \
		+ forward * CAM_FORWARD_M * units \
		+ right * CAM_SIDEWAYS_M * units
	return Transform3D(_ar_camera_basis(forward), pos)


# Facing forward, tilted up CAM_TILT_UP_DEG, never rolled
func _ar_camera_basis(forward: Vector3) -> Basis:
	var tilt = deg_to_rad(CAM_TILT_UP_DEG)
	return Basis.looking_at(forward * cos(tilt) + Vector3.UP * sin(tilt), Vector3.UP)


# The way the kart faces, flat on the floor
func _kart_forward(body: Node3D) -> Vector3:
	var forward = - body.global_transform.basis.z
	forward.y = 0
	return forward.normalized()


# Puts the AR camera where the real one was when it took the picture on screen, so the
# two always match however late the picture is. (Both change in the same game frame)
func _place_ar_camera() -> void:
	var body = _find_kart_body(ar_camera) if is_instance_valid(ar_camera) else null
	var player = body
	while player != null and not player.has_method("XrpPosition"):
		player = player.get_parent()
	if player == null or not xrp_connected or _frame_pose.is_empty():
		_place_ar_camera_in_past()
		return
	var yaw: float = player.XrpYaw(_frame_pose[2])
	ar_camera.global_transform = _ar_camera_transform(
		player.XrpPosition(_frame_pose[0], _frame_pose[1]), Vector3(-sin(yaw), 0, -cos(yaw)))


# Puts the AR camera where the kart was AR_VIDEO_DELAY_S ago, to match the video.
# Only while the real XRP is driving the kart; otherwise it rides on the kart as usual
func _place_ar_camera_in_past() -> void:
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

	# the samples just before and after that moment (the oldest one if the
	# history doesn't go back that far yet), and the point between them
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


# The kart's physics body the camera rides on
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


# The camera rides on the player's own kart model, whose wheels and body would
# block part of the view. In real life it's the robot itself, so hide it from
# the kart camera (and from shadows), and show just its front instead
func _hide_own_kart(cam: Camera3D) -> void:
	show_kart_nose(cam)


# The player's own kart in the kart camera's view. It's a copy of the kart model
# riding on the camera, whose front wheels steer with the real ones. In regular
# mode it's just the front, like looking over the hood. In AR it's seen from the
# driver's seat (hood and front wheels, at its real shape)
const KART_NOSE_MODEL: String = "res://Assets/3dmodels/kart.glb"
const KART_NOSE_PARTS: Array[String] = ["Chassis", "AxleStubs", "FrontWheel_L", "FrontWheel_R"]
# (AR draws its own axles, ArAxle_L / _R, as the model's stubs can't reach the spread wheels)
const KART_NOSE_PARTS_AR: Array[String] = ["Chassis", "ArAxle_L", "ArAxle_R", "FrontWheel_L", "FrontWheel_R"]
# Where the eye sits in the kart model (it faces +X with Y up). Further back or
# higher shows less of the kart. The regular kart camera sees a much wider view
# than the AR one (which matches the real camera), so each has its own
const KART_NOSE_EYE: Vector3 = Vector3(-1.9, 1.95, 0.0)
const KART_NOSE_EYE_AR: Vector3 = Vector3(-1.0, 2.3, 0.0)
# How tall the nose's body is drawn compared with the real model, to make the
# hood look flatter (regular mode only). The wheels keep their size
const KART_NOSE_HOOD_HEIGHT: float = 0.6
# How far the AR view tilts the kart down from the camera's straight-ahead, in
# degrees. Negative tilts it up, bringing it up from the bottom of the real
# camera's narrower view
const KART_NOSE_TILT_AR_DEG: float = -4.0
# How much further apart the front wheels are in AR than on the model (1 = as
# modelled), so they cover the real kart's wheels in the camera's bottom corners.
# Each gets an axle from inside the hood out to its hub
const KART_NOSE_WHEEL_SPREAD_AR: float = 1.45
# The AR axles: their thickness, and how far from the kart's middle they start
# (inside the hood), like the model's front axle stubs
const KART_NOSE_AXLE_RADIUS_AR: float = 0.06
const KART_NOSE_AXLE_INNER_AR: float = 0.5
# How much wider the front wheels are drawn in AR (1 = as modelled). They widen
# inwards, keeping their outside edge, so less of the axle shows
const KART_NOSE_WHEEL_WIDTH_AR: float = 1.1
# How much bigger the front wheels' radius is in AR (1 = as modelled). They grow
# from the hub and are raised to keep sitting on the ground
const KART_NOSE_WHEEL_SIZE_AR: float = 1.7
# How much wider the hood is drawn in AR (1 = as modelled)
const KART_NOSE_HOOD_WIDTH_AR: float = 1.15
var _kart_nose: Node3D = null
# Where the copy's front wheels sit on the model, before any spreading
var _kart_nose_wheel_base: Dictionary = {}
# The AR axle drawn for each front wheel's pivot
var _kart_nose_ar_axles: Dictionary = {}
# Which mode's parts the copy is showing (null until first set)
var _kart_nose_ar_shown = null
var _kart_nose_chassis_full: Transform3D
var _kart_nose_chassis_flat: Transform3D
# The copy's front wheels, each paired with the real kart's, so they steer together
var _kart_nose_wheels: Array = []

# Called by Player.cs when the kart is ready, and again when AR attaches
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
		# the same paint as the player's kart (its colour from the race setup)
		# (Player.cs renames the wheel meshes "...Mesh" when it puts them on pivots)
		var real_mesh = own_model.find_child(node.name + "Mesh", true, false) as MeshInstance3D
		if real_mesh == null:
			real_mesh = own_model.find_child(node.name, true, false) as MeshInstance3D
		if node is MeshInstance3D and real_mesh != null and node.mesh != null:
			for i in node.mesh.get_surface_count():
				var paint = real_mesh.get_surface_override_material(i)
				if paint != null:
					node.set_surface_override_material(i, paint)
	# squash the body down towards its bottom, so it stays sitting on the axles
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


# Puts one of the nose's wheels under a node at its axle, like Player.cs does with
# the real kart's, so copying the real wheel's steering and rolling lines up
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


# A plain rod beside a front wheel's pivot, in the model's axle material, which
# AR stretches from inside the hood to the wheel's hub (_show_kart_nose_parts)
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


# Keeps the nose in front of the camera's eye and its wheels turned like the
# real kart's
func _update_kart_nose() -> void:
	if not is_instance_valid(_kart_nose):
		return
	var cam = _kart_nose.get_parent() as Camera3D
	# AR mode switches the kart camera to an off-centre frustum
	var ar = cam.projection == Camera3D.PROJECTION_FRUSTUM
	var eye = KART_NOSE_EYE_AR if ar else KART_NOSE_EYE
	# The off-centre frustum puts the middle of the screen off to one side of the
	# camera's straight-ahead, so turn the kart to face the middle of the screen
	var turn = 0.0
	if ar and is_instance_valid(ar_backdrop_mesh):
		turn = atan2(-ar_backdrop_mesh.position.x, AR_BACKDROP_DIST)
	if _kart_nose_ar_shown != ar:
		_show_kart_nose_parts(ar)
	# the model faces +Z, so it's turned round to face the camera's -Z. Placed in
	# world units, as the regular kart camera is scaled up with the kart model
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
	# Size the quad to the real camera's view at AR_BACKDROP_DIST, so a pixel
	# in the video lines up with the same direction in the game
	ar_backdrop_size = Vector2(
		AR_BACKDROP_DIST * CAM_CALIB_W / CAM_FX,
		AR_BACKDROP_DIST * CAM_CALIB_H / CAM_FY)
	var mesh = QuadMesh.new()
	mesh.size = ar_backdrop_size

	# Use the existing live video texture if it's been created already,
	# or a placeholder if not (will get updated on first frame).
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
	# Shift the quad so the camera's optical center sits straight ahead of the game camera
	var pp = _principal_point()
	ar_backdrop_mesh.position = Vector3(
		(0.5 - pp.x) * ar_backdrop_size.x,
		(pp.y - 0.5) * ar_backdrop_size.y,
		- AR_BACKDROP_DIST)


# Zooms the kart camera so the screen is filled by the video with no gaps,
# using the same field of view as the real camera so virtual objects line up.
# The real camera's optical center isn't in the middle of the picture, so an
# ordinary (centered) view had to crop the wider side down to the narrower one.
# An off-center frustum looks at the middle of the video instead, so the whole
# width fits on screen (~60° across instead of ~52°)
func _update_ar_camera_fov() -> void:
	if not is_instance_valid(ar_camera):
		return
	var screen = get_viewport().get_visible_rect().size
	# as much of the video as fits the screen's shape: the full width on a
	# widescreen, the full height on a narrower window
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


# Only drawn within this many world units of the camera (it still drives, can be picked up, etc.)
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


# ============================================================
# AR overlay updates from incoming tag packets
# ============================================================

func _process_ar_tags() -> void:
	while udp_ar_tags.get_available_packet_count() > 0:
		var pkt = udp_ar_tags.get_packet()
		var msg = pkt.get_string_from_utf8().strip_edges()
		var json = JSON.new()
		var err = json.parse(msg)
		if err != OK:
			continue
		var data = json.data
		if not (data is Dictionary): continue
		if str(data.get("type", "")) != "ar_tags": continue

		ar_frame_w = int(data.get("frame_w", ar_frame_w))
		ar_frame_h = int(data.get("frame_h", ar_frame_h))

		var tags: Array = data.get("tags", [])
		_update_ar_labels(tags)


func _update_ar_labels(tags: Array) -> void:
	if not ar_enabled or not is_instance_valid(ar_backdrop_mesh):
		# Even if AR isn't active visually, still consume the packets
		return

	# Track which IDs are present this frame so we can hide stale ones.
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

	# Hide labels for tags we didn't see this frame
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
	# Convert 2D pixel coordinates (0..frame_w, 0..frame_h) into
	# 3D positions on the backdrop plane, in the backdrop's local frame.
	var u = px / float(ar_frame_w)
	var v = py / float(ar_frame_h)
	if CAM_UPSIDE_DOWN:
		# same 180° rotation as the backdrop's video
		u = 1.0 - u
		v = 1.0 - v
	var x = (u - 0.5) * ar_backdrop_size.x
	var y = (0.5 - v) * ar_backdrop_size.y
	# Tiny z offset so the label sits in front of the backdrop, not behind
	return Vector3(x, y, 0.5)


func _position_tag_label(label: Label3D, center: Array, corners: Array) -> void:
	var cx = float(center[0]) if center.size() > 0 else 0.0
	var cy = float(center[1]) if center.size() > 1 else 0.0
	var pos = _pixel_to_backdrop(cx, cy)

	# Lift the label above the tag by a fraction of its height so it
	# doesn't cover the marker
	var tag_h_px := 0.0
	if corners.size() == 4:
		var ys = corners.map(func(c): return float(c[1]))
		tag_h_px = ys.max() - ys.min()
	var lift = (tag_h_px / float(ar_frame_h)) * ar_backdrop_size.y * 0.6 + 8.0

	label.position = Vector3(pos.x, pos.y + lift, pos.z)


# ============================================================
# TCP video
# ============================================================

func _stop_video_thread() -> void:
	_video_quit = true
	if _video_thread != null:
		_video_thread.wait_to_finish()
		_video_thread = null


# The video thread: connects to fusion, reads frames until the connection ends,
# then tries again
func _video_reader() -> void:
	while not _video_quit:
		var client := StreamPeerTCP.new()
		if client.connect_to_host("127.0.0.1", VIDEO_PORT) == OK:
			_read_video(client)
		client.disconnect_from_host()
		_video_mutex.lock()
		_video_link_up = false
		_video_mutex.unlock()
		var retry_at := Time.get_ticks_msec() + VIDEO_RETRY_MS
		while not _video_quit and Time.get_ticks_msec() < retry_at:
			OS.delay_msec(20)


func _read_video(client: StreamPeerTCP) -> void:
	while client.get_status() == StreamPeerTCP.STATUS_CONNECTING:
		if _video_quit:
			return
		OS.delay_msec(5)
		client.poll()
	if client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		return
	client.set_no_delay(true)
	_video_mutex.lock()
	_video_link_up = true
	_video_mutex.unlock()
	while true:
		# width, height, length, the kart's pose (whether there is one, then _frame_pose's
		# three numbers), then the frame
		var header := _read_video_bytes(client, 28)
		if header.is_empty():
			return
		var w := _read_uint32_be(header, 0)
		var h := _read_uint32_be(header, 4)
		var frame_len := _read_uint32_be(header, 8)
		if w <= 0 or h <= 0 or w > 7680 or h > 4320 or frame_len != w * h * 3:
			print("[NetworkReceiver] Bad video frame (%dx%d, %d bytes), reconnecting" % [w, h, frame_len])
			return
		var frame := _read_video_bytes(client, frame_len)
		if frame.is_empty():
			return
		_video_mutex.lock()
		_video_new = frame
		_video_new_size = Vector2i(w, h)
		_video_new_pose = header.slice(16).to_float32_array() if header.decode_float(12) > 0.5 else PackedFloat32Array()
		_video_new_count += 1
		_video_mutex.unlock()


# Exactly this many bytes, or none if the connection ended or the game is quitting.
# Doesn't block inside Godot's own read, so quitting never waits for a frame
func _read_video_bytes(client: StreamPeerTCP, count: int) -> PackedByteArray:
	var data := PackedByteArray()
	while data.size() < count:
		if _video_quit:
			return PackedByteArray()
		client.poll()
		if client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
			return PackedByteArray()
		var part := client.get_partial_data(count - data.size())
		if part[0] != OK:
			return PackedByteArray()
		if part[1].is_empty():
			OS.delay_msec(1)
		else:
			data.append_array(part[1])
	return data


func _read_uint32_be(data: PackedByteArray, offset: int) -> int:
	return (data[offset] << 24) | (data[offset + 1] << 16) | (data[offset + 2] << 8) | data[offset + 3]


# Shows the newest frame the video thread has read, if there's a new one
func _process_video() -> void:
	_video_mutex.lock()
	var link_up := _video_link_up
	var frames_in_this_batch := _video_new_count
	var latest_data := _video_new
	var latest_w := _video_new_size.x
	var latest_h := _video_new_size.y
	var latest_pose := _video_new_pose
	_video_new_count = 0
	_video_new = PackedByteArray()
	_video_mutex.unlock()

	if tcp_connected and not link_up:
		_video_confirmed = false
		print("[NetworkReceiver] Video TCP disconnected")
	tcp_connected = link_up

	if frames_in_this_batch == 0:
		return

	if frames_in_this_batch > 1:
		_frames_dropped_this_period += frames_in_this_batch - 1

	var img = Image.create_from_data(latest_w, latest_h, false, Image.FORMAT_RGB8, latest_data)
	if img == null:
		return

	if video_texture == null:
		video_texture = ImageTexture.create_from_image(img)
	else:
		video_texture.update(img)

	# (a pose from before a reset fusion hasn't confirmed yet is no use, as in _process_pose)
	_frame_pose = PackedFloat32Array() if _cmd_pending.get("cmd", "") == "start" else latest_pose

	# Keep the AR side's frame size up to date so pixel->backdrop math is correct
	ar_frame_w = latest_w
	ar_frame_h = latest_h

	_frames_shown_this_period += 1
	var now_ms = Time.get_ticks_msec()
	if _video_live_since_ms < 0 or now_ms - last_video_frame_ms > CAMERA_TIMEOUT_MS:
		_video_live_since_ms = now_ms
	last_video_frame_ms = now_ms

	if not _video_confirmed:
		_video_confirmed = true
		print("[NetworkReceiver] Video stream active! (%dx%d RGB)" % [latest_w, latest_h])


# ============================================================
# Gamepad sending
# ============================================================

func _encode_axis(value: float) -> int:
	return clampi(int((value + 1.0) * 127.5), 0, 255)

func _apply_deadzone(value: float) -> float:
	if absf(value) < DEADZONE:
		return 0.0
	# rescaled so just past the deadzone is just above 0, not a jump to 0.15
	return signf(value) * (absf(value) - DEADZONE) / (1.0 - DEADZONE)

# At most about 60 drive packets a second, however fast the screen is: the XRP
# answers each one over the same Wi-Fi, and at 140 a second twice as many were lost.
# A little under a 60 fps frame, so at 60 fps every frame still sends
const GAMEPAD_MIN_GAP_US: int = 15000
var _gamepad_last_sent_us: int = 0

func _process_gamepad_send(_delta: float) -> void:
	var have_pad = not Input.get_connected_joypads().is_empty()
	if have_pad != gamepad_connected:
		gamepad_connected = have_pad
		if have_pad:
			print("[NetworkReceiver] Gamepad connected: %s" % Input.get_joy_name(0))
		else:
			print("[NetworkReceiver] Gamepad disconnected")

	var ly: float
	var rx: float
	if wheel_connected():
		# ly is a stick's up/down: negative = forward. The brake pedal reverses
		ly = _apply_pedal_deadzone(wheel_brake) - _apply_pedal_deadzone(wheel_gas)
		rx = wheel_steering()
	elif gamepad_connected:
		ly = _apply_deadzone(Input.get_joy_axis(0, JOY_AXIS_LEFT_Y))
		rx = _apply_deadzone(Input.get_joy_axis(0, JOY_AXIS_RIGHT_X))
	else:
		return
	var now_us := Time.get_ticks_usec()
	if now_us - _gamepad_last_sent_us < GAMEPAD_MIN_GAP_US:
		return
	_gamepad_last_sent_us = now_us
	# The robot is only driven during gameplay. Leaving it (menus, pause, the
	# countdown, the finish) sends a few centred packets so it stops at once,
	# then nothing, and the XRP's own failsafe keeps the motors off
	if _in_gameplay():
		_stop_packets_left = STOP_PACKETS
		_send_gamepad(ly, rx)
	elif _stop_packets_left > 0:
		_stop_packets_left -= 1
		_send_gamepad(0.0, 0.0)


# True while wheel_bridge.py is sending (it only sends while the wheel is plugged in)
func wheel_connected() -> bool:
	return Time.get_ticks_msec() - _wheel_last_ms < WHEEL_TIMEOUT_MS


# A gamepad or the wheel, for the loading screen and the status bar
func controller_connected() -> bool:
	return wheel_connected() or not Input.get_connected_joypads().is_empty()


func _process_wheel() -> void:
	while udp_wheel.get_available_packet_count() > 0:
		var parts = udp_wheel.get_packet().get_string_from_utf8().split(",")
		if parts.size() != 5 or parts[0] != "WHEEL":
			continue
		wheel_steer = float(parts[1])
		wheel_gas = float(parts[2])
		wheel_brake = float(parts[3])
		var buttons = int(parts[4])
		# horn or right paddle = use item (pressed and released like the gamepad's bumper)
		var item_now = buttons & WHEEL_ITEM_BUTTON != 0
		if item_now != (wheel_buttons & WHEEL_ITEM_BUTTON != 0):
			if item_now:
				Input.action_press("use_item")
			else:
				Input.action_release("use_item")
		wheel_buttons = buttons
		_wheel_last_ms = Time.get_ticks_msec()

	var connected = wheel_connected()
	if connected != _wheel_was_connected:
		_wheel_was_connected = connected
		print("[NetworkReceiver] Steering wheel %s" % ("connected" if connected else "disconnected"))
		if not connected:
			wheel_gas = 0.0
			wheel_brake = 0.0
			wheel_steer = 0.0
			if wheel_buttons & WHEEL_ITEM_BUTTON:
				Input.action_release("use_item")
			wheel_buttons = 0
	_update_wheel_actions()


# Without the XRP, Player.cs drives the virtual kart from the forward/back
# actions (on or off), so the pedals hold those down too. Only changes are
# applied, so the keyboard keeps working alongside it. (Steering doesn't go
# through actions: Player.cs reads wheel_steering() directly)
const WHEEL_ACTION_THRESHOLD: float = 0.3
var _wheel_actions: Dictionary = {} # action -> whether the wheel is holding it

func _update_wheel_actions() -> void:
	var want = {
		"forward": _apply_pedal_deadzone(wheel_gas) > WHEEL_ACTION_THRESHOLD,
		"back": _apply_pedal_deadzone(wheel_brake) > WHEEL_ACTION_THRESHOLD,
	}
	for action in want:
		if want[action] != _wheel_actions.get(action, false):
			_wheel_actions[action] = want[action]
			if want[action]:
				Input.action_press(action)
			else:
				Input.action_release(action)


# Wheel angle -> steering -1..1, full steering at WHEEL_FULL_STEER_DEG. Sent to
# the XRP's servo, and read by Player.cs to steer the kart without the XRP
func wheel_steering() -> float:
	var degrees = wheel_steer * WHEEL_ROTATION_DEG / 2.0
	if absf(degrees) < WHEEL_STEER_DEADZONE_DEG:
		return 0.0
	var amount = minf(1.0, absf(degrees) / WHEEL_FULL_STEER_DEG)
	return signf(degrees) * pow(amount, WHEEL_STEER_CURVE)


func _apply_pedal_deadzone(value: float) -> float:
	if value < PEDAL_DEADZONE:
		return 0.0
	return minf(1.0, (value - PEDAL_DEADZONE) / (1.0 - PEDAL_DEADZONE))


func _send_gamepad(ly: float, rx: float) -> void:
	var axes := PackedByteArray([_encode_axis(ly), _encode_axis(rx)])
	_gamepad_seq = (_gamepad_seq + 1) % 256
	var packet := PackedByteArray()
	packet.append(GAMEPAD_HEADER)
	packet.append(6)
	packet.append(1); packet.append(axes[0])
	packet.append(2); packet.append(axes[1])
	packet.append(3); packet.append(_gamepad_seq) # older XRP scripts ignore idx 3
	_seq_sent_ms[_gamepad_seq] = Time.get_ticks_msec()
	_packets_sent += 1
	udp_gamepad.put_packet(packet)


# Reads the XRP's ACKs and records each packet's round-trip time
func _process_latency() -> void:
	var now = Time.get_ticks_msec()
	while udp_latency.get_available_packet_count() > 0:
		var parts = udp_latency.get_packet().get_string_from_utf8().split(",")
		if parts.size() != 2 or parts[0] != "ACK":
			continue
		var seq = int(parts[1])
		if _seq_sent_ms.has(seq):
			var rtt = now - int(_seq_sent_ms[seq])
			_seq_sent_ms.erase(seq)
			_rtt_count += 1
			_rtt_sum_ms += rtt
			_rtt_max_ms = max(_rtt_max_ms, rtt)
	# no ACK for a while = lost (also clears entries before the sequence number wraps around)
	for seq in _seq_sent_ms.keys():
		if now - int(_seq_sent_ms[seq]) > ACK_LOST_AFTER_MS:
			_seq_sent_ms.erase(seq)
			_acks_lost += 1


# True while a race is loaded and its countdown hasn't finished yet
# True while the player is driving: a race or free play has started (countdown
# over), isn't finished, and isn't paused. Menus have no CarManager/Player
func _in_gameplay() -> bool:
	if get_tree().paused:
		return false
	var scene = get_tree().current_scene
	if scene == null:
		return false
	var player = scene.get_node_or_null("CarManager/Player")
	return player != null and player.HasRaceStarted and not player.FinishedRace


# ============================================================
# Fused pose receiver
# ============================================================

func _process_pose() -> void:
	while udp_pose_in.get_available_packet_count() > 0:
		var pkt = udp_pose_in.get_packet()
		var msg = pkt.get_string_from_utf8().strip_edges()
		var json = JSON.new()
		var err = json.parse(msg)
		if err != OK:
			print("[NetworkReceiver] Pose parse error: ", msg)
			continue
		var data = json.data
		if data is Dictionary:
			if not xrp_connected:
				xrp_connected = true
				print("[NetworkReceiver] Robot pose active!")
			pose_last_received = Time.get_ticks_msec() / 1000.0
			# poses from before a reset fusion hasn't confirmed yet are skipped
			if _cmd_pending.get("cmd", "") != "start":
				xrp_x = float(data.get("x", 0.0))
				xrp_y = float(data.get("y", 0.0))
				xrp_angle = float(data.get("angle", 0.0))

	if xrp_connected:
		var now = Time.get_ticks_msec() / 1000.0
		if now - pose_last_received > POSE_TIMEOUT:
			xrp_connected = false
			print("[NetworkReceiver] Pose stream timed out")


func _on_joy_connection_changed(device_id: int, connected: bool) -> void:
	if connected:
		print("[NetworkReceiver] Controller %d connected: %s" % [device_id, Input.get_joy_name(device_id)])
	else:
		print("[NetworkReceiver] Controller %d disconnected" % device_id)
		if device_id == 0:
			gamepad_connected = false


# ============================================================
# Helpers
# ============================================================

func _find_node_by_name(node: Node, target: String) -> Node:
	if node.name == target:
		return node
	for child in node.get_children():
		var r = _find_node_by_name(child, target)
		if r:
			return r
	return null
