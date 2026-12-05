extends Control

# Shown when a Track Builder lap closes: name and save the track, or start over
signal save_pressed(track_name: String)
signal restart_pressed

const CARD_IN_S := 0.4
const CARD_START_SCALE := 0.8

@onready var dim: ColorRect = $Dim
@onready var card: PanelContainer = $Card
@onready var details: Label = $Card/Column/Details
@onready var name_field: LineEdit = $Card/Column/NameField
@onready var save_button: Button = $Card/Column/ButtonRow/SaveButton
@onready var restart_button: Button = $Card/Column/ButtonRow/RestartButton


func _ready() -> void:
	visible = false
	save_button.pressed.connect(_on_save)
	restart_button.pressed.connect(_close.bind(restart_pressed.emit))
	# Enter in the name box saves too
	name_field.text_submitted.connect(func(_text): _on_save())
	# no saving without a name
	name_field.text_changed.connect(func(text): save_button.disabled = text.strip_edges().is_empty())


# lap_m: how long the lap was, in metres; default_name: what the name box starts with
func open(lap_m: float, default_name: String) -> void:
	details.text = "Your lap is %.1f m long. Name it and save it to race on it, or restart to build a new one." % lap_m
	name_field.text = default_name
	save_button.disabled = default_name.strip_edges().is_empty()
	restart_button.disabled = false
	visible = true
	dim.modulate.a = 0.0
	card.modulate.a = 0.0
	await get_tree().process_frame
	card.pivot_offset = card.size / 2.0
	card.scale = Vector2.ONE * CARD_START_SCALE
	var intro := create_tween().set_parallel()
	intro.tween_property(dim, "modulate:a", 1.0, 0.25)
	intro.tween_property(card, "modulate:a", 1.0, 0.2)
	intro.tween_property(card, "scale", Vector2.ONE, CARD_IN_S) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)
	# ready to type over the suggested name
	name_field.grab_focus()
	name_field.select_all()


func _on_save() -> void:
	var track_name := name_field.text.strip_edges()
	if track_name.is_empty() or save_button.disabled:
		return
	_close(save_pressed.emit.bind(track_name))


func _close(then: Callable) -> void:
	save_button.disabled = true
	restart_button.disabled = true
	name_field.release_focus()
	var outro := create_tween().set_parallel()
	outro.tween_property(card, "scale", Vector2.ONE * 0.9, 0.15) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(card, "modulate:a", 0.0, 0.15)
	outro.tween_property(dim, "modulate:a", 0.0, 0.2)
	await outro.finished
	visible = false
	then.call()
