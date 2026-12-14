@tool
class_name SpringChainGroup
extends Resource
## One group of spring chains (a skirt, a ponytail, a set of hair strands) and the values that drive
## them. A group becomes one SpringBoneSimulator3D with one setting per chain.
##
## Chains are found by bone name: every bone that matches [member root_pattern] and whose parent does
## not match [member member_pattern] starts a chain, which follows children matching
## [member member_pattern] down to its end.
##
## Lengths ([member radius], [member end_length], row radii) are in model units and are multiplied by
## [member SpringRig.length_scale] when the rig is built.

## Where the simulation keeps its "still" frame. See [enum SpringBoneSimulator3D.CenterFrom].
enum Center {
	WORLD,  ## World origin. Steady travel drags the chains behind (drag eats speed every frame).
	NODE,   ## A node that moves and turns with the figure ([member SpringRig.center_node]). Default.
	BONE,   ## A bone of the skeleton ([member center_bone]).
}

const DEFAULT_STIFFNESS := Vector2(1.0, 1.0)   # engine default (1.0)
const DEFAULT_DRAG := 0.4                      # engine default
const DEFAULT_GRAVITY := 0.0                   # engine default
const DEFAULT_RADIUS := 0.02                   # engine default
const DEFAULT_END_LENGTH := 0.1

@export var name := "chain"
## Regular expression on bone names: the first bone of each chain.
@export var root_pattern := ""
## Regular expression on bone names: the bones that belong to a chain. Empty = [member root_pattern].
@export var member_pattern := ""
## Chains with fewer bones than this are skipped.
@export var min_length := 2
## Stiffness at the root (x) and at the tip (y), linear down the chain.
@export var stiffness := DEFAULT_STIFFNESS
@export_range(0.0, 1.0) var drag := DEFAULT_DRAG
@export var gravity := DEFAULT_GRAVITY
@export var gravity_direction := Vector3(0, -1, 0)
## Joint radius for the collisions (model units).
@export var radius := DEFAULT_RADIUS
## Length of the virtual tail added past the last bone, along its +Y (model units).
@export var end_length := DEFAULT_END_LENGTH
@export var center := Center.NODE
## Bone name when [member center] is [constant Center.BONE].
@export var center_bone := ""
## One of SkeletonModifier3D.RotationAxis (3 = all).
@export var rotation_axis := SkeletonModifier3D.ROTATION_AXIS_ALL
## Push against the root's smoothed horizontal acceleration (see [InertiaFeeder]). 0 = off.
@export var inertia_gain := 0.0
## Upper bound of that push (length of external_force).
@export var inertia_max := 1.0
## Colliders this group collides with, by [member SpringColliderDef.name]. Used when
## [member use_all_colliders] is false.
@export var collider_names := PackedStringArray()
@export var use_all_colliders := true
## Per-chain overrides: { "<regex on the chain's root bone name>": { "<json key>": value, ... } }.
## Keys are the JSON keys of [method SpringRigConfig.group_from_dict] ("stiffness", "drag", ...).
@export var overrides := {}
## Per-joint values from the root down: [{ "stiffness", "drag", "gravity", "radius", "axis" }, ...].
## The last row repeats for longer chains. Empty = the curve given by [member stiffness].
@export var rows: Array[Dictionary] = []
## Multiplies the row stiffness (handy in [member overrides] for a stiffer edge chain).
@export var stiffness_mul := 1.0
