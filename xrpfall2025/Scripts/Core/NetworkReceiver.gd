extends Node

# Receives:
#   - UDP 6000: fused robot pose JSON {x, y, angle}
#   - TCP 6001: raw RGB video frames, each with the kart's pose when it was taken
#   - UDP 6002: ar_tags JSON, for the labels over AprilTags in AR mode
#   - UDP 6003: "ACK,<seq>" from the XRP for each gamepad packet (round-trip time)
#   - UDP 6004: steering wheel readings from fusion_wheel_bridge.py
# Sends:
#   - UDP 4003 (localhost): gamepad packets, which fusion forwards to the XRP
#   - UDP 6007: commands to fusion (send_fusion_cmd)

const PI_IP: String = "192.168.0.138"

const POSE_PORT: int = 6000
const VIDEO_PORT: int = 6001
const AR_TAGS_PORT: int = 6002
const FUSION_JSON_PORT: int = 6007

const ControllerManager = preload("res://Scripts/Core/controller_manager.gd")
const WHEEL_ROTATION_DEG := ControllerManager.WHEEL_ROTATION_DEG
var _controller := ControllerManager.new()
var _view := preload("res://Scripts/Core/ar_camera.gd").new()
var wheel_pid := -1

# Keep the autoload interface used by wheel_menu.gd, the HUD and Player.cs.
var wheel_buttons: int:
	get: return _controller.wheel_buttons
var wheel_steer: float:
	get: return _controller.wheel_steer
var wheel_gas: float:
	get: return _controller.wheel_gas

# Fused pose
var udp_pose_in: PacketPeerUDP = PacketPeerUDP.new()
var pose_last_received: float = - INF
var _drive_pose_ready := false
const POSE_TIMEOUT: float = 8.0
# Stop driving much sooner than we switch the virtual kart to local input.
const DRIVE_POSE_TIMEOUT_S := 0.25
const RACE_SCENE: String = "res://Scenes/GameplayScenes/main.tscn"
const FREE_PLAY_SCENE: String = "res://Scenes/GameplayScenes/free_play.tscn"

# Video TCP
# The raw frames (2.8 MB each) are read in their own thread: on the main thread this
# took ~9 ms per frame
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
# The kart's pose when the frame on screen was taken, sent by fusion with each frame:
# [cm ahead of the start, cm to its left, heading in degrees]. Empty = unknown (no XRP)
var _frame_pose: PackedFloat32Array = PackedFloat32Array()

# Fusion commands (UDP)

var udp_json_cmd: PacketPeerUDP = PacketPeerUDP.new()

# AR tags UDP
var udp_ar_tags: PacketPeerUDP = PacketPeerUDP.new()
# Fusion process
var fusion_pid: int = -1
# A Python with fusion's packages, to run Scripts/Python/laptop_fusion.py. Empty = use
# $AR_KART_PYTHON, or find the ar-kart conda env
const FUSION_PYTHON: String = ""
var _fusion_python: String = ""
# Fusion must keep running this long to count as started; otherwise the next way of
# launching it is tried
const FUSION_STARTUP_CHECK_S: float = 3.0
# Fusion's output (prints, errors) is written here, next to the project
const FUSION_LOG_FILE: String = "fusion.log"
var _fusion_stdout: FileAccess = null
var _fusion_stderr: FileAccess = null
var _fusion_log: FileAccess = null

# Latest video frame
var _video_confirmed: bool = false
# When the last camera frame arrived (Time.get_ticks_msec), for the menus' camera badge
var last_video_frame_ms: int = -1
# When the current unbroken run of camera frames started, or -1 while there's none
var _video_live_since_ms: int = -1
# The camera counts as connected after CAMERA_CONNECT_MS of steady frames, and as gone
# after CAMERA_TIMEOUT_MS without one, so a flaky stream doesn't flip AR on and off
# (each flip restarts the race)
const CAMERA_CONNECT_MS: int = 1000
const CAMERA_TIMEOUT_MS: int = 2000

# Robot state (legacy names)
var xrp_x: float = 0.0
var xrp_y: float = 0.0
var xrp_angle: float = 0.0
var xrp_connected: bool = false

# AR mode
var ar_enabled: bool = false
# Debug
var debug_timer: float = 0.0
var _frames_dropped_this_period: int = 0
var _frames_shown_this_period: int = 0
var _max_video_gap_ms := 0
var _max_video_upload_us := 0


func _get_base_dir() -> String:
	if OS.has_feature("editor"):
		return ProjectSettings.globalize_path("res://")
	var base := OS.get_executable_path().get_base_dir()
	if OS.get_name() == "macOS":
		var resources := base.get_base_dir().path_join("Resources")
		if FileAccess.file_exists(resources.path_join("fusion/laptop_fusion")):
			return resources
	return base


# Ways to launch fusion, in order, as {"name", "path", "args"}: in the editor the
# Python script first, in an exported game the folder build (fusion/) first
func _fusion_launch_options() -> Array:
	var base = _get_base_dir()
	var options = []

	var script = base.path_join("Scripts/Python/laptop_fusion.py")
	var python = _find_fusion_python() if FileAccess.file_exists(script) else ""
	var python_option = null
	if python != "":
		# -u: unbuffered, so its output reaches fusion.log right away
		python_option = {"name": "Python script (%s)" % python, "path": python, "args": ["-B", "-u", "-X", "utf8", script, PI_IP]}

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


# A Python that can run laptop_fusion.py: FUSION_PYTHON, $AR_KART_PYTHON, the ar-kart
# conda env in the usual places, or wherever conda says it is
func _find_fusion_python() -> String:
	if _fusion_python != "":
		return _fusion_python
	if OS.get_name() == "Windows" and not OS.has_feature("editor"):
		var bundled := _get_base_dir().path_join("fusion/python.exe")
		if FileAccess.file_exists(bundled):
			_fusion_python = bundled
			return bundled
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

# Commands to fusion (control_thread in laptop_fusion.py)
# One at a time, each resent until fusion answers
const CMD_RESEND_MS := 200
# A command was answered (ok: whether it worked) or given up on (ok = false)
signal fusion_cmd_done(seq: int, ok: bool)
var _cmd_seq := 0
var _cmd_pending := {} # the unacked command, or empty
var _cmd_queue: Array[Dictionary] = [] # commands waiting for it
var _cmd_timeouts := {} # seq -> how long to keep trying, ms
var _cmd_started_ms := 0
var _cmd_last_sent_ms := 0
var _tag_map_in_use: Variant = null

# Tells fusion to start over with the kart at (0, 0) facing forward, using these tags:
# a tag map's absolute path, "default" for the built-in track's, or null for none
func send_fusion_start(tag_map: Variant) -> void:
	_tag_map_in_use = tag_map
	# anything still waiting was for the scene before
	_cmd_queue.clear()
	_cmd_timeouts.clear()
	_cmd_pending = {}
	# the pose fusion resets to (_process_pose keeps it until the ack)
	_frame_pose = PackedFloat32Array()
	_drive_pose_ready = false
	xrp_x = 0.0
	xrp_y = 0.0
	xrp_angle = 90.0
	send_fusion_cmd({"cmd": "start", "tag_map": tag_map})

# Called when the countdown ends. If a tag has already placed the kart, nothing changes
# (a reset would make everything in AR jump). Otherwise the kart's position becomes (0, 0)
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

# Queues a command for fusion. Returns its number, which fusion_cmd_done reports
func send_fusion_cmd(cmd: Dictionary, timeout_ms: int = 2000) -> int:
	_cmd_seq += 1
	cmd["seq"] = _cmd_seq
	_cmd_timeouts[_cmd_seq] = timeout_ms
	_cmd_queue.append(cmd)
	if _cmd_pending.is_empty():
		_send_next_cmd()
	return _cmd_seq

# Stops waiting for a command (counts as failed), so the next one can go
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
	add_child(_view)
	var err_pose = udp_pose_in.bind(POSE_PORT, "0.0.0.0")
	if err_pose != OK:
		push_error("[NetworkReceiver] Failed to bind pose port %d (error %d)" % [POSE_PORT, err_pose])
	else:
		print("[NetworkReceiver] Listening for fused pose on UDP %d" % POSE_PORT)

	var err_ar = udp_ar_tags.bind(AR_TAGS_PORT, "0.0.0.0")
	if err_ar != OK:
		push_error("[NetworkReceiver] Failed to bind AR tags port %d (error %d)" % [AR_TAGS_PORT, err_ar])
	else:
		print("[NetworkReceiver] Listening for AR tags on UDP %d" % AR_TAGS_PORT)

	udp_json_cmd.set_dest_address("127.0.0.1", FUSION_JSON_PORT)


	_controller.open()
	_start_wheel_bridge()

	# The video thread connects once fusion's video server is up
	_start_fusion()
	_video_thread = Thread.new()
	_video_thread.start(_video_reader)


func _process(_delta: float) -> void:
	_drain_fusion_output()
	_controller.process_latency()
	_process_video()
	_process_fusion_cmd()
	_process_pose()
	_process_ar_tags()
	_process_wheel()
	_controller.send_controls(_can_drive(Time.get_ticks_usec()))
	_update_ar_mode()
	_view.update_view(_delta, ar_enabled, xrp_connected, _frame_pose)

	debug_timer += _delta
	if debug_timer > 5.0:
		debug_timer = 0.0
		print("[NetworkReceiver] Status - TCP: %s | Pose: %s | Gamepad: %s | Video: %s | AR: %s | Frames: %d/%d | Gamepad round trip: %s" % [
			"CONNECTED" if tcp_connected else "NONE",
			"active" if xrp_connected else "waiting",
			"wheel" if wheel_connected() else "connected" if _controller.gamepad_connected else "none",
			"yes" if _video_confirmed else "no",
			"on" if ar_enabled else "off",
			_frames_shown_this_period,
			_frames_dropped_this_period,
			_controller.take_latency_report(),
		])
		if _frames_shown_this_period > 0:
			print("[Video] Godot max frame gap %d ms, max image update %.2f ms" % [
				_max_video_gap_ms, _max_video_upload_us / 1000.0])
		_max_video_upload_us = 0
		_max_video_gap_ms = 0
		_frames_shown_this_period = 0
		_frames_dropped_this_period = 0


# Fusion process launcher

func _start_fusion() -> void:
	if OS.has_feature("editor") or (OS.get_name() != "macOS" and not FileAccess.file_exists(_get_base_dir().path_join("fusion/python.exe"))):
		_kill_old_fusion()
		await get_tree().create_timer(1.0).timeout

	var options = _fusion_launch_options()
	if options.is_empty():
		if OS.get_name() == "macOS" and not OS.has_feature("editor"):
			print("[NetworkReceiver] Offline build without fusion")
		else:
			push_error("[NetworkReceiver] No way to start fusion: no ar-kart Python found and no fusion/ folder build (see README)")
		return

	var log_path = _get_base_dir().path_join(FUSION_LOG_FILE)
	if not OS.has_feature("editor"):
		log_path = OS.get_user_data_dir().path_join(FUSION_LOG_FILE)
	_fusion_log = FileAccess.open(log_path, FileAccess.WRITE)

	for option in options:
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


# Copies fusion's output into fusion.log. Called every frame, as fusion blocks if its
# output pipe fills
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
	_cleanup()


func _notification(what: int) -> void:
	if what == NOTIFICATION_WM_CLOSE_REQUEST:
		quit_game()


func quit_game() -> void:
	get_tree().quit()


func _cleanup() -> void:
	stop_driving()
	_stop_helpers()
	_drain_fusion_output()
	if _fusion_log != null:
		_fusion_log.close()
		_fusion_log = null
	_stop_video_thread()
	tcp_connected = false
	udp_pose_in.close()
	udp_ar_tags.close()
	_controller.close()


func _stop_helpers() -> void:
	if fusion_pid > 0:
		OS.kill(fusion_pid)
		fusion_pid = -1
	if wheel_pid > 0:
		OS.kill(wheel_pid)
		wheel_pid = -1


# Steering wheel bridge

func _start_wheel_bridge() -> void:
	if OS.get_name() != "macOS" or OS.has_feature("editor"):
		_stop_wheel_bridge()
	var bridge = _get_base_dir().path_join("wheel_bridge/wheel_bridge")
	if OS.get_name() == "macOS" and not OS.has_feature("editor") and FileAccess.file_exists(bridge):
		wheel_pid = OS.create_process(bridge, ["--log", OS.get_user_data_dir().path_join("wheel_bridge.log")])
		if wheel_pid <= 0:
			push_warning("Could not start the bundled wheel bridge")
		return
	var script = _get_base_dir().path_join("Scripts/Python/fusion_wheel_bridge.py")
	var python = _find_fusion_python() if FileAccess.file_exists(script) else ""
	if python == "":
		print("[NetworkReceiver] Wheel bridge not started (needs the ar-kart Python and Scripts/Python/fusion_wheel_bridge.py)")
		return
	var args = ["-B", "-u", "-X", "utf8", script]
	if not OS.has_feature("editor"):
		args.append_array(["--log", OS.get_user_data_dir().path_join("wheel_bridge.log")])
	wheel_pid = OS.create_process(python, args)
	if wheel_pid > 0:
		print("[NetworkReceiver] Wheel bridge started (PID: %d)" % wheel_pid)
	else:
		push_warning("Could not start the steering wheel bridge")


func _stop_wheel_bridge() -> void:
	if wheel_pid > 0:
		OS.kill(wheel_pid)
		wheel_pid = -1
	# a bridge left over from a run that didn't quit cleanly would keep the wheel claimed
	if OS.get_name() != "Windows":
		OS.execute("pkill", ["-f", "fusion_wheel_bridge.py"])


# AR mode setup

func camera_connected() -> bool:
	if _video_live_since_ms < 0:
		return false
	var now = Time.get_ticks_msec()
	if now - last_video_frame_ms > CAMERA_TIMEOUT_MS:
		_video_live_since_ms = -1
		return false
	return now - _video_live_since_ms >= CAMERA_CONNECT_MS


# AR mode is on while the camera is connected. AR rebuilds the kart camera and hides
# the virtual world, which can't be undone, so a race restarts when the camera
# connects or drops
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
		_view.attach()


func show_kart_nose(cam: Camera3D) -> void:
	_view.show_kart_nose(cam)


# AR overlay updates from incoming tag packets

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

		_view.set_tags(data, ar_enabled)


# TCP video

func _stop_video_thread() -> void:
	_video_quit = true
	if _video_thread != null:
		_video_thread.wait_to_finish()
		_video_thread = null


# The video thread: connects to fusion and reads frames, reconnecting when needed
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
		# width, height, length, the pose (1 if there is one, then _frame_pose's three
		# numbers), then the frame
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


# Exactly this many bytes, or none if the connection ended or the game is quitting
# (it never blocks, so quitting doesn't wait for a frame)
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

	var upload_start := Time.get_ticks_usec()
	var img = Image.create_from_data(latest_w, latest_h, false, Image.FORMAT_RGB8, latest_data)
	if img == null:
		return

	_view.set_frame(img)
	_max_video_upload_us = maxi(_max_video_upload_us, Time.get_ticks_usec() - upload_start)
	# (ignored while a reset is unconfirmed, as in _process_pose)
	_frame_pose = PackedFloat32Array() if _cmd_pending.get("cmd", "") == "start" else latest_pose

	_frames_shown_this_period += 1
	var now_ms = Time.get_ticks_msec()
	if _video_live_since_ms >= 0:
		_max_video_gap_ms = maxi(_max_video_gap_ms, now_ms - last_video_frame_ms)
	if _video_live_since_ms < 0 or now_ms - last_video_frame_ms > CAMERA_TIMEOUT_MS:
		_video_live_since_ms = now_ms
	last_video_frame_ms = now_ms

	if not _video_confirmed:
		_video_confirmed = true
		print("[NetworkReceiver] Video stream active! (%dx%d RGB)" % [latest_w, latest_h])


func _can_drive(now_us: int) -> bool:
	return _drive_pose_ready and xrp_connected and now_us / 1000000.0 - pose_last_received < DRIVE_POSE_TIMEOUT_S \
		and _cmd_pending.get("cmd", "") != "start" and _in_gameplay()


func stop_driving() -> void:
	_controller.stop_driving()


func _process_wheel() -> void:
	_controller.process_wheel()


func wheel_connected() -> bool:
	return _controller.wheel_connected()


func controller_connected() -> bool:
	return _controller.controller_connected()


func wheel_steering() -> float:
	return _controller.wheel_steering()


func _apply_deadzone(value: float) -> float:
	return _controller.apply_deadzone(value)


# True while the player is driving: a race or free play has started (countdown over),
# isn't finished and isn't paused
func _in_gameplay() -> bool:
	if get_tree().paused:
		return false
	var scene = get_tree().current_scene
	if scene == null:
		return false
	var player = scene.get_node_or_null("CarManager/Player")
	return player != null and player.HasRaceStarted and not player.FinishedRace


# Fused pose receiver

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
		if data is Dictionary and data.has_all(["x", "y", "angle"]):
			if _cmd_pending.get("cmd", "") == "start":
				continue
			if not xrp_connected:
				xrp_connected = true
				print("[NetworkReceiver] Robot pose active!")
			_drive_pose_ready = true
			pose_last_received = Time.get_ticks_usec() / 1000000.0
			xrp_x = float(data.x)
			xrp_y = float(data.y)
			xrp_angle = float(data.angle)

	if xrp_connected:
		var now = Time.get_ticks_msec() / 1000.0
		if now - pose_last_received > POSE_TIMEOUT:
			xrp_connected = false
			print("[NetworkReceiver] Pose stream timed out")
