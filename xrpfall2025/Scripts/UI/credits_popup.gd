extends Control

# The title screen's credits: who worked on the game, opened by its CREDITS button

@onready var dim: ColorRect = $Dim
@onready var card: PanelContainer = $Card
@onready var close_button: Button = $Card/Column/CloseButton


func _ready() -> void:
	visible = false
	close_button.pressed.connect(_close)


func _unhandled_input(event: InputEvent) -> void:
	if visible and event.is_action_pressed("ui_cancel"):
		get_viewport().set_input_as_handled()
		_close()


func open() -> void:
	visible = true
	close_button.disabled = false
	dim.modulate.a = 0.0
	card.modulate.a = 0.0
	# wait a frame so the card has its size before the pivot is set
	await get_tree().process_frame
	card.pivot_offset = card.size / 2.0
	card.scale = Vector2.ONE * 0.85
	var intro := create_tween().set_parallel()
	intro.tween_property(dim, "modulate:a", 1.0, 0.2)
	intro.tween_property(card, "modulate:a", 1.0, 0.15)
	intro.tween_property(card, "scale", Vector2.ONE, 0.3) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)


func _close() -> void:
	close_button.disabled = true
	var outro := create_tween().set_parallel()
	outro.tween_property(card, "scale", Vector2.ONE * 0.92, 0.12) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(card, "modulate:a", 0.0, 0.12)
	outro.tween_property(dim, "modulate:a", 0.0, 0.15)
	await outro.finished
	visible = false
