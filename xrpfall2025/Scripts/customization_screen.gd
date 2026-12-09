extends Control

# The kart colours, in XRP colours, one per card (Car1, Car2, Car3): the body, its
# darker panels, and the trim. Player.cs paints the kart with these from
# user://customization.json
const KART_COLORS := [
	{"body": "#D0112B", "dark": "#8E0A1C", "accent": "#0070FF"},   # XRP red, blue trim
	{"body": "#0070FF", "dark": "#0052C2", "accent": "#D0112B"},   # XRP blue, red trim
	{"body": "#161C28", "dark": "#0B0F17", "accent": "#D0112B"},   # black, red trim
]
const CUSTOMIZATION_FILE := "user://customization.json"

@onready var car_button_group: ButtonGroup = $CarOptions/Car1.button_group
@onready var circuit_button: Button = $MapPanel/MapOptions/Map1
@onready var moonside_button: Button = $MapPanel/MapOptions/Moonside
@onready var custom_button: Button = $MapPanel/MapOptions/FileSelect
@onready var custom_info: Label = $MapPanel/MapOptions/FileSelect/Info
@onready var track_picker: Control = $TrackPicker


func _ready():
	SoundManager.play_select_music()
	var cars := $CarOptions.get_children()
	for i in cars.size():
		cars[i].pressed.connect(_on_car_pressed.bind(i))
	# the card for the colour chosen last time
	var saved := _saved_car()
	if saved >= 0 and saved < cars.size():
		cars[saved].button_pressed = true
	car_button_group.pressed.connect(func(_button): _update_checks())
	_update_checks()

	if LevelData.level_path == LevelData.MOONSIDE_LEVEL_PATH:
		moonside_button.button_pressed = true
	elif LevelData.level_path != LevelData.DEFAULT_LEVEL_PATH:
		_show_custom_track(LevelData.level_path)
	track_picker.track_chosen.connect(_on_custom_track_selected)
	track_picker.canceled.connect(_on_custom_track_canceled)
	track_picker.track_deleted.connect(_on_custom_track_deleted)

# Back to the title (B on the wheel, or Esc). The track picker uses it first when it's open
func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("ui_cancel") and not track_picker.visible:
		get_viewport().set_input_as_handled()
		_on_back_button_pressed()

func _on_back_button_pressed() -> void:
	SceneTransition.change_scene("res://Scenes/GameplayScenes/title_screen.tscn")

func _on_confirm_button_pressed() -> void:
	SceneTransition.change_scene("res://Scenes/GameplayScenes/main.tscn")

func _update_checks() -> void:
	for car in $CarOptions.get_children():
		car.get_node("Check").visible = car.button_pressed

func _on_car_pressed(index: int) -> void:
	save_customization(index)


func _on_circuit_pressed() -> void:
	_choose_built_in(LevelData.DEFAULT_LEVEL_PATH)

func _on_moonside_pressed() -> void:
	_choose_built_in(LevelData.MOONSIDE_LEVEL_PATH)

func _choose_built_in(path: String) -> void:
	LevelData.level_path = path
	custom_info.text = "Load from Track\nBuilder"

func _on_file_select_pressed() -> void:
	track_picker.open()

func _on_custom_track_selected(path: String) -> void:
	LevelData.level_path = path
	_show_custom_track(path)

func _on_custom_track_canceled() -> void:
	if LevelData.level_path == LevelData.DEFAULT_LEVEL_PATH:
		circuit_button.button_pressed = true
	elif LevelData.level_path == LevelData.MOONSIDE_LEVEL_PATH:
		moonside_button.button_pressed = true
	else:
		custom_button.button_pressed = true

# The track chosen for the race was deleted: back to the built-in circuit
func _on_custom_track_deleted(path: String) -> void:
	if LevelData.level_path == path:
		_on_circuit_pressed()
		circuit_button.button_pressed = true

func _show_custom_track(path: String) -> void:
	custom_button.button_pressed = true
	custom_info.text = path.get_file().get_basename()


# Saves the chosen kart colour for Player.cs (car_color is the body, as before)
func save_customization(index: int) -> void:
	var colors: Dictionary = KART_COLORS[index]
	var save_data = {
		"car": index,
		"car_color": colors["body"],
		"car_color_dark": colors["dark"],
		"car_accent": colors["accent"],
	}
	var file = FileAccess.open(CUSTOMIZATION_FILE, FileAccess.WRITE)
	if file == null:
		return
	file.store_string(JSON.stringify(save_data))
	file.close()


# Which card was chosen last time, or -1 if none was saved yet
func _saved_car() -> int:
	if not FileAccess.file_exists(CUSTOMIZATION_FILE):
		return -1
	var data = JSON.parse_string(FileAccess.get_file_as_string(CUSTOMIZATION_FILE))
	if data is Dictionary and data.has("car"):
		return int(data["car"])
	return -1
