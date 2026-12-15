extends Control

@onready var player_node = get_node("../../CarManager/Player")

# Free play (free_play.tscn): no laps, places or items, so only the timer shows
@export var free_play := false
# Free play only: show the timer at the top (the Track Builder puts its button there instead)
@export var show_timer := true
# Play the calm music instead of a race song, also through the pause menu (Track Builder)
@export var calm_music := false
const FREE_PLAY_TIMER_SIZE := 100

@onready var countdown_label: Label = $CountdownLabel
var countdown_active: bool = false
signal countdown_finished


@onready var item_icon: TextureRect = $CurrentItem
@onready var stored_item_icon: TextureRect = $StoredItem

var item_textures = {
	"Fast": preload("res://Assets/ar_kart_ui/items/item_fast@2x.png"),
	"Slow": preload("res://Assets/ar_kart_ui/items/item_slow@2x.png"),
	"Inverted": preload("res://Assets/ar_kart_ui/items/item_inverted@2x.png")

}

var last_item_type: String = ""

@onready var effect_timer_label: Label = $EffectTimerLabel
@onready var item_popup_label: Label = $ItemPopupLabel
@onready var off_track_banner: Control = $OffTrackBanner
@onready var off_track_label: Label = $OffTrackBanner/Row/OffTrackLabel
# Whether the warning banner was up last frame, so its sound plays once
var warning_was_shown := false

@onready var place_number: Label = $PlaceBadge/Badge/Number
@onready var place_suffix: Label = $PlaceBadge/Badge/Suffix
@onready var lap_number: Label = $LapPanel/Row/LapNumber
var item_popup_tween: Tween = null

@onready var pause_menu: Control = $PauseMenu

var race_time: float = 0.0
var lap_start_time: float = 0.0
var lap_times: Array = [0.0, 0.0, 0.0]
var current_lap: int = 1
var stopwatch_running: bool = false

@onready var stopwatch_label: Label = $Stopwatch/StopwatchLabel

func _ready():
	# The race music starts when the countdown ends; the countdown itself is quiet
	SoundManager.stop_music()


	if not item_icon.texture:
		item_icon.texture = ImageTexture.new()
	item_icon.visible = false
	
	pause_menu.visible = false
	
	bounce_icon()

	if free_play:
		for element in _race_elements():
			element.visible = false
		$Stopwatch.visible = false
		stored_item_icon.visible = false
		stopwatch_label.add_theme_font_size_override("font_size", FREE_PLAY_TIMER_SIZE)
		stopwatch_label.size = Vector2.ZERO
		stopwatch_label.size = stopwatch_label.get_combined_minimum_size()
		return

	get_node("../../CarManager").connect("ItemUsed", Callable(self, "_on_item_used"))


func _race_elements() -> Array:
	return [$LapPanel, $PlaceBadge, $Images]


func _process(delta: float) -> void:
	if free_play:
		if stopwatch_running and not get_tree().paused:
			race_time += delta
			stopwatch_label.text = format_time(race_time)
		return
	if player_node:
		var current_speed = abs(player_node.Speed)
		
		# Telemetry
		$TelemetryWindow/State.text = " State: " + str(state_name(player_node.Current))
		$TelemetryWindow/Position.text = " Position: (%.2f, %.2f)" % [player_node.CurrentPosition.x, player_node.CurrentPosition.z]
		$TelemetryWindow/Speed.text = " Speed: %.2f" % current_speed
		place_number.text = str(player_node.Place)
		place_suffix.text = get_place_suffix(player_node.Place).trim_prefix(str(player_node.Place))
		lap_number.text = str(player_node.Lap)
		
		# Item bar
		var current_state_name = state_name(player_node.Current) 
		if current_state_name != last_item_type:
			update_item_icon(current_state_name)
			last_item_type = current_state_name
			
		var stored_state_name = state_name(player_node.StoredItem)  
		update_stored_item_icon(stored_state_name)
		
		off_track_banner.visible = (player_node.IsWrongWay or player_node.IsOffTrack) and not player_node.FinishedRace
		if off_track_banner.visible and not warning_was_shown:
			SoundManager.play_off_track()
		warning_was_shown = off_track_banner.visible
		if off_track_banner.visible:
			if player_node.IsWrongWay:
				off_track_label.text = "Wrong way! Turn around"
			else:
				off_track_label.text = "Off track! Drive back to the road"
		
		if current_state_name != "Regular":
			effect_timer_label.text = "%.1fs" % player_node.EffectTimeRemaining
			effect_timer_label.visible = true
		else:
			effect_timer_label.visible = false
		
		# Stopwatch
		if stopwatch_running and not get_tree().paused:
			race_time += delta
			stopwatch_label.text = format_time(race_time)
			
			# FinishedRace is checked too because the final crossing doesn't change Lap
			if player_node.Lap != current_lap or player_node.FinishedRace:
				record_lap_time()


func state_name(current: int) -> String:
	match current:
		0:
			return "Inverted"
		1:
			return "Slow"
		2:
			return "Fast"
		3:
			return "Regular"	
		_:
			return "Other"


func get_place_suffix(place_number: int) -> String:
	match place_number:
		1:
			return str(place_number) + "st"
		2:
			return str(place_number) + "nd"
		3:
			return str(place_number) + "rd"
		_:
			return str(place_number) + "th"
			
func start_countdown():
	countdown_label.visible = true
	countdown_active = true
	
	$LapPanel.visible = false
	$PlaceBadge.visible = false
	$TelemetryWindow.visible = false
	$Stopwatch.visible = false
	$Images.visible = false


	race_time = 0.0
	stopwatch_running = false
	stopwatch_label.text = "00:00.00"
	
	countdown_label.modulate = Color.WHITE
	countdown_label.scale = Vector2.ONE
	for number in [3, 2, 1]:
		countdown_label.text = str(number)
		SoundManager.play_countdown_beep()
		await get_tree().create_timer(1.0).timeout

	countdown_label.text = "Go!"
	SoundManager.play_countdown_go()
	await get_tree().create_timer(1.0).timeout
	_end_countdown()


func _end_countdown():
	await get_tree().create_timer(0.5).timeout
	countdown_label.visible = false
	countdown_active = false
	
	$Stopwatch.visible = show_timer or not free_play
	if free_play:
		# top centre of the HUD (laid out by now, unlike in _ready)
		stopwatch_label.global_position = global_position + Vector2((size.x - stopwatch_label.size.x) / 2.0, 40.0)
	else:
		for element in _race_elements():
			element.visible = true
	
	race_time = 0.0
	lap_start_time = 0.0
	current_lap = player_node.Lap
	stopwatch_running = true
	if calm_music:
		SoundManager.play_calm_music()
	else:
		SoundManager.play_race_music()
	
	# the race starts from wherever the XRP is now (see reset_fusion_position)
	NetworkReceiver.reset_fusion_position()
	emit_signal("countdown_finished")


func update_item_icon(item_type: String) -> void:
	if item_type in item_textures:
		item_icon.texture = item_textures[item_type]
		item_icon.visible = true
	else:
		item_icon.visible = false
		

func _input(event):
	if event.is_action_pressed("ui_cancel") && !countdown_active:
		if get_tree().paused:
			_resume_game()
		else:
			_pause_game()

func _pause_game():
	NetworkReceiver.stop_driving()
	get_tree().paused = true
	pause_menu.visible = true
	SoundManager.play_click()
	if not calm_music:
		SoundManager.pause_race_music()

func _resume_game():
	get_tree().paused = false
	pause_menu.visible = false
	SoundManager.play_back()
	if not calm_music:
		SoundManager.resume_race_music()


func _on_resume_button_pressed() -> void:
	_resume_game()


func _on_home_pressed() -> void:
	# the transition unpauses once the screen is covered
	SceneTransition.change_scene("res://Scenes/GameplayScenes/title_screen.tscn")


func record_lap_time():
	var lap_time = race_time - lap_start_time
	lap_start_time = race_time 

	if current_lap - 1 < lap_times.size():
		lap_times[current_lap - 1] = lap_time
	else:
		lap_times.append(lap_time)
		
	var popup_label = $Stopwatch/LapTimePopupLabel  
	popup_label.text = "Lap %d: %s" % [current_lap, format_time(lap_time)]
	popup_label.visible = true
	popup_label.modulate.a = 1.0
	
	var tween := create_tween()
	tween.tween_interval(0.8)
	tween.tween_property(popup_label, "modulate:a", 0.0, 0.5)
	tween.tween_callback(Callable(self, "_hide_lap_popup"))

	$Stopwatch/LapTimesLabel.text = "Lap 1: %s\nLap 2: %s\nLap 3: %s" % [
		format_time(lap_times[0]),
		format_time(lap_times[1]),
		format_time(lap_times[2])
	]
	current_lap = player_node.Lap
	
	if player_node.FinishedRace:
		finished_race()
	elif current_lap == 3:
		SoundManager.play_final_lap()
	else:
		SoundManager.play_lap_complete()
	
# mm:ss.cc
func format_time(time_sec: float) -> String:
	var minutes = int(time_sec) / 60
	var seconds = int(time_sec) % 60
	var milliseconds = int((time_sec - int(time_sec)) * 100)
	return "%02d:%02d.%02d" % [minutes, seconds, milliseconds]

func _hide_lap_popup():
	$Stopwatch/LapTimePopupLabel.visible = false
	$Stopwatch/LapTimePopupLabel.modulate.a = 1.0 

func finished_race():
	stopwatch_running = false
	
	var end_screen = preload("res://Scenes/GameplayScenes/end_screen.tscn").instantiate()
	end_screen.set_lap_times(lap_times, race_time)
	end_screen.set_place(player_node.Place)
	SceneTransition.change_to_node(end_screen)
	
func _on_item_used(user, item: int, target) -> void:
	var item_name = state_name(item)
	# every item the player uses, on top of the item's own sound below
	if user == player_node:
		SoundManager.play_item_use()
	if user == player_node and target == player_node:
		show_item_popup("%s boost!" % item_name)
		SoundManager.play_item_boost()
	elif user == player_node:
		show_item_popup("Hit %s place with %s!" % [get_place_suffix(target.Place), item_name])
	elif target == player_node:
		show_item_popup("Hit by %s!" % item_name)
		if item_name == "Slow":
			SoundManager.play_item_slow()
		elif item_name == "Inverted":
			SoundManager.play_item_inverted()

func show_item_popup(text: String) -> void:
	if item_popup_tween:
		item_popup_tween.kill()
	item_popup_label.text = text
	item_popup_label.visible = true
	item_popup_label.modulate.a = 1.0
	
	item_popup_tween = create_tween()
	item_popup_tween.tween_interval(1.2)
	item_popup_tween.tween_property(item_popup_label, "modulate:a", 0.0, 0.5)
	item_popup_tween.tween_callback(Callable(item_popup_label, "hide"))
	
func update_stored_item_icon(item_type: String) -> void:
	if item_type != "Regular" and item_type in item_textures:
		stored_item_icon.texture = item_textures[item_type]
		stored_item_icon.visible = true
	else:
		stored_item_icon.visible = false
		
func bounce_icon():
	var tween = create_tween()
	tween.set_loops() # loops forever
	tween.tween_property(stored_item_icon, "position:y", stored_item_icon.position.y - 3, 0.7).set_trans(Tween.TRANS_SINE).set_ease(Tween.EASE_OUT)
	tween.tween_property(stored_item_icon, "position:y", stored_item_icon.position.y + 3, 0.7).set_trans(Tween.TRANS_SINE).set_ease(Tween.EASE_IN)
