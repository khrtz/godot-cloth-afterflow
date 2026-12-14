extends SkeletonModifier3D
## Records the time when the skeleton reaches it in its modifier list. One placed before and one after
## the modifiers under test give their processing time (both rigs measured the same way).

var stamps: PackedFloat64Array = PackedFloat64Array()
var last_usec := 0


func _process_modification_with_delta(_delta: float) -> void:
	last_usec = Time.get_ticks_usec()
