@tool
class_name SpringColliderDef
extends Resource
## One collision shape for the spring chains: a capsule or a sphere on a bone, or a plane.
## Capsules are Y-aligned in the bone frame (+Y runs along the bone from its head), as
## SpringBoneCollisionCapsule3D is. Lengths are in model units (see [member SpringRig.length_scale]).

enum Shape { CAPSULE, SPHERE, PLANE }

@export var name := ""
@export var shape := Shape.CAPSULE
## Bone the shape follows. Empty for a plane = the plane sits in skeleton space (a floor).
@export var bone := ""
@export var radius := 0.05
## Full capsule height, caps included (as SpringBoneCollisionCapsule3D.height).
@export var height := 0.3
## Offset in the bone frame (or the skeleton frame for a bone-less plane).
@export var offset := Vector3.ZERO
## Euler angles in degrees (YXZ, Godot's order) in the bone frame.
@export var rotation_degrees := Vector3.ZERO
