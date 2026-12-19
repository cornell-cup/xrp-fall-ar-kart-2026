extends RefCounted

# Sends gamepad and wheel input to the XRP and tracks acknowledgements.
const GAMEPAD_RELAY_PORT: int = 4003
const GAMEPAD_RELAY_HOST: String = "127.0.0.1"

# Gamepad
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
var _drive_pad_id := -1

# Steering wheel (Thrustmaster TMX or Logitech G29)
# macOS has no game controller driver for these, so Scripts/Python/fusion_wheel_bridge.py reads the
# wheel and sends "WHEEL,<steer>,<gas>,<brake>,<buttons>" here. While it's sending, the
# wheel drives the kart instead of the gamepad
const WHEEL_PORT: int = 6004
# No wheel packet for this long = wheel unplugged (the bridge sends every 50 ms)
const WHEEL_TIMEOUT_MS: int = 200
# How far the wheel turns lock to lock, and how far it's turned from centre (either
# way) for full steering; further stays at full. 180 = half a turn of the wheel for
# the servo's 40° (STEER_RANGE_DEG in xrp_raw_sensors.py), a 4.5:1 ratio. 90 = twice
# as sensitive, 450 = the wheel's whole range, 40 = 1:1
const WHEEL_ROTATION_DEG: float = 900.0
const WHEEL_FULL_STEER_DEG: float = 180.0
# Steering curve: steering = (fraction of a full turn) ^ this. 1 = linear; 2 = half
# way gives a quarter of full steering (gentler near centre)
const WHEEL_STEER_CURVE: float = 1.00
# The wheel rests a degree or two off centre. Past this the angle isn't rescaled
const WHEEL_STEER_DEADZONE_DEG: float = 2.0
const PEDAL_DEADZONE: float = 0.03
# The horn (the G29's PS button, 0x10000) or the right paddle (0x1000) uses an item
const WHEEL_ITEM_BUTTON: int = 0x10000 | 0x1000
var udp_wheel: PacketPeerUDP = PacketPeerUDP.new()
var wheel_steer: float = 0.0
var wheel_gas: float = 0.0
var wheel_brake: float = 0.0
var wheel_buttons: int = 0
var _wheel_last_ms: int = -100000
var _wheel_was_connected: bool = false

# Gamepad latency measurement
# Each gamepad packet carries a sequence number (0-255), and the XRP sends "ACK,<seq>"
# back on this port when it applies it: the round trip game -> fusion -> XRP -> game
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


func open() -> void:
	var err_lat = udp_latency.bind(LATENCY_PORT, "0.0.0.0")
	if err_lat != OK:
		push_error("[NetworkReceiver] Failed to bind latency port %d (error %d)" % [LATENCY_PORT, err_lat])

	udp_gamepad.set_dest_address(GAMEPAD_RELAY_HOST, GAMEPAD_RELAY_PORT)
	print("[NetworkReceiver] Gamepad relayed via %s:%d, up to 60 a second" % [
		GAMEPAD_RELAY_HOST, GAMEPAD_RELAY_PORT])

	Input.joy_connection_changed.connect(_on_joy_connection_changed)
	var pads = Input.get_connected_joypads()
	if not pads.is_empty():
		print("[NetworkReceiver] Controller already connected: %s" % Input.get_joy_name(pads[0]))

	var err_wheel = udp_wheel.bind(WHEEL_PORT, "127.0.0.1")
	if err_wheel != OK:
		push_error("[NetworkReceiver] Failed to bind wheel port %d (error %d)" % [WHEEL_PORT, err_wheel])


func close() -> void:
	udp_latency.close()
	udp_gamepad.close()
	udp_wheel.close()


func take_latency_report() -> String:
	var latency := "no ACKs"
	if _rtt_count > 0:
		latency = "avg %.0f ms, max %d ms" % [float(_rtt_sum_ms) / _rtt_count, _rtt_max_ms]
	var report := "%s, %d/%d lost" % [latency, _acks_lost, _packets_sent]
	_rtt_count = 0
	_rtt_sum_ms = 0
	_rtt_max_ms = 0
	_acks_lost = 0
	_packets_sent = 0
	return report


func _encode_axis(value: float) -> int:
	return clampi(int((value + 1.0) * 127.5), 0, 255)

func apply_deadzone(value: float) -> float:
	if absf(value) < DEADZONE:
		return 0.0
	# rescaled so just past the deadzone is just above 0, not a jump to 0.15
	return signf(value) * (absf(value) - DEADZONE) / (1.0 - DEADZONE)

# At most ~60 drive packets a second, however fast the screen: at 140 a second twice
# as many were lost. A bit under a 60 fps frame, so each frame still sends at 60 fps
const GAMEPAD_MIN_GAP_US: int = 15000
var _gamepad_last_sent_us: int = 0

# Pause suspends NetworkReceiver, so flush the stops before pausing the tree.
func stop_driving() -> void:
	while _stop_packets_left > 0:
		_stop_packets_left -= 1
		_send_gamepad(0.0, 0.0)
	_drive_pad_id = -1


func send_controls(can_drive: bool) -> void:
	var pads := Input.get_connected_joypads()
	gamepad_connected = not pads.is_empty()
	var wheel := wheel_connected()
	var now_us := Time.get_ticks_usec()
	if now_us - _gamepad_last_sent_us < GAMEPAD_MIN_GAP_US:
		return
	if (wheel or gamepad_connected) and can_drive:
		_gamepad_last_sent_us = now_us
		_stop_packets_left = STOP_PACKETS
		if wheel:
			_drive_pad_id = -1
			var ly := _apply_pedal_deadzone(wheel_brake) - _apply_pedal_deadzone(wheel_gas)
			_send_gamepad(ly, wheel_steering())
		else:
			_drive_pad_id = pads[0]
			_send_gamepad(apply_deadzone(Input.get_joy_axis(_drive_pad_id, JOY_AXIS_LEFT_Y)),
				apply_deadzone(Input.get_joy_axis(_drive_pad_id, JOY_AXIS_RIGHT_X)))
	elif _stop_packets_left > 0:
		_gamepad_last_sent_us = now_us
		_stop_packets_left -= 1
		_send_gamepad(0.0, 0.0)


func wheel_connected() -> bool:
	return Time.get_ticks_msec() - _wheel_last_ms < WHEEL_TIMEOUT_MS


# A gamepad or the wheel, for the loading screen and the status bar
func controller_connected() -> bool:
	return wheel_connected() or not Input.get_connected_joypads().is_empty()


func process_wheel() -> void:
	while udp_wheel.get_available_packet_count() > 0:
		var parts = udp_wheel.get_packet().get_string_from_utf8().split(",")
		if parts.size() != 5 or parts[0] != "WHEEL":
			continue
		wheel_steer = float(parts[1])
		wheel_gas = float(parts[2])
		wheel_brake = float(parts[3])
		var buttons = int(parts[4])
		# PS button or right paddle = use item, like the gamepad's bumper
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
			stop_driving()
			wheel_gas = 0.0
			wheel_brake = 0.0
			wheel_steer = 0.0
			if wheel_buttons & WHEEL_ITEM_BUTTON:
				Input.action_release("use_item")
			wheel_buttons = 0
	_update_wheel_actions()


# Without the XRP, Player.cs drives the kart from the forward/back actions, so the
# pedals press those too (only on changes, so the keyboard still works). Steering
# doesn't use actions: Player.cs reads wheel_steering()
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


# Wheel angle -> steering -1..1 (full at WHEEL_FULL_STEER_DEG). Sent to the XRP's
# servo, and read by Player.cs without the XRP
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


func process_latency() -> void:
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
	# no ACK in time = lost (also clears entries before the sequence number wraps)
	for seq in _seq_sent_ms.keys():
		if now - int(_seq_sent_ms[seq]) > ACK_LOST_AFTER_MS:
			_seq_sent_ms.erase(seq)
			_acks_lost += 1


func _on_joy_connection_changed(device_id: int, connected: bool) -> void:
	if connected:
		print("[NetworkReceiver] Controller %d connected: %s" % [device_id, Input.get_joy_name(device_id)])
	else:
		print("[NetworkReceiver] Controller %d disconnected" % device_id)
		if device_id == _drive_pad_id:
			stop_driving()
