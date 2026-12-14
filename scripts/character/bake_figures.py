"""Figure settings for bake_reference.py: everything that depends on the figure.

A figure entry names its blend, armature, rig JSON and record, the meshes to hide while baking, the
collider sets, the cloth pieces and the lattices to write. Add an entry for another figure (the
UnityChanKAGURA check figure: skirt, sleeves, waist wings) and run
``bake_reference.py -- --figure <name>``.

Pieces are solved in list order; a piece can collide with the pieces before it (they get a collision
modifier after their cloth modifier). Keys of a piece:

    name        output key (npz arrays ``<name>``, ``<name>_rest`` ...)
    source      mesh object to copy (its rest mesh, UVs, attributes and materials)
    resample    optional, for lattice meshes stored row by row: dict(nu_src, nu, nv, wrap_u), bilinear;
                or dict(nu_src, spacing, col_step): every col_step-th column resampled at about `spacing`
                along its own length and joined to the next by triangles (columns of different lengths)
    anchor      bone name: the copy moves rigidly with that bone before the cloth (its pinned vertices
                follow it); or "source": keep the source mesh's skin weights (bones the record poses)
    pin         dict(group=<vertex group of the source>) or a function (P, attrs, rig) -> weights 0..1,
                P the rest positions in armature space (Blender axes), attrs the float point attributes
    fabric      key of FABRICS
    colliders   names of collider sets (``collider_sets``) and of earlier pieces. A collider set lists
                objects by name, or proxies dict(name, source, bones=<prefixes kept>, decimate=<ratio>,
                thickness=<m, instead of the figure's collider_thickness>)
    collide_as  thickness when later pieces collide with this one (0 or missing: not a collider)
    solidify    drawn thickness (render_reference.py), outward
    check       closed body meshes under the piece, for the penetration check (check_reference.py)
    self_margin no self collision within this distance (along the cloth) of the pinned band

Lattices: dict(piece, chain (a ``chains`` key of the rig JSON), rows): rows "heads" = the bone origins,
"heads+tip" = and the last bone's tail, an int N = N points at equal arc length along the bone origins
(a planned lattice). Written as ``grid_<chain>_<columns>x<rows>``.
"""

import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def smoothstep(e0, e1, x):
    u = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return u * u * (3 - 2 * u)


# ---- fabrics --------------------------------------------------------------------------------------
# density: kg/m^2 of the simulated surface. drag: uniform drag from a linearised quadratic drag,
# 0.5 rho Cd v_typ x 0.5 (a surface at random orientation). wind_cd: the relative wind's drag coefficient.
# Blender's wind is the same on every face, also on the leeward side that the body shelters; with Cd 0.8
# the run blew the skirt's back panel up like an umbrella. 0.3 is the suction on a leeward panel (the
# front panel's push is taken by the legs it lies on).
# Stiffness values are Blender's, not physical units. With the mass scale of bake_reference.py (0.15 kg a
# vertex) tension 5000 keeps the stretch under hanging below 0.5 % (80 let the skirt stretch 5 % on
# average and 175 % at the worst edge). Bending is chosen by hanging the skirt alone: 20 lets the hem
# radius fall from 23.6 to 20.7 cm, 100 to 21.9, 400 to 23.2 (the built shape). 150 held the flare but
# swung as a stiff bell; 60 hung softly but lost the A-line; 100.
FABRICS = {
    # wool twill with knife pleats: wool 0.3 kg/m^2 (DESIGN.md start value) x 1.5 for the pleat
    # underlays the mesh leaves out -> the skirt weighs ~0.35-0.4 kg, as a real knee-length pleated skirt
    "wool_pleated": dict(density=0.45, drag_cd=1.2, drag_v=0.6, wind_cd=0.3,
                         tension=5000.0, compression=500.0, shear=500.0, bending=100.0,
                         tension_damping=8.0, shear_damping=5.0, bending_damping=0.5,
                         distance=0.004, self_distance=0.002, friction=2.0, self_friction=3.0,
                         impulse_clamp=0.1, self_impulse_clamp=0.1),
    # lined wool cape: wool 0.3 + a thin lining 0.05
    "wool_lined": dict(density=0.35, drag_cd=1.2, drag_v=0.6, wind_cd=0.3,
                       tension=5000.0, compression=500.0, shear=500.0, bending=60.0,
                       tension_damping=8.0, shear_damping=5.0, bending_damping=0.5,
                       distance=0.004, self_distance=0.0015, friction=2.0, self_friction=3.0,
                       impulse_clamp=0.1, self_impulse_clamp=0.1),
    # DESIGN.md start values for other fabrics (not tuned yet)
    "cotton": dict(density=0.15, drag_cd=1.2, drag_v=0.6, wind_cd=0.3,
                   tension=5000.0, compression=300.0, shear=300.0, bending=20.0,
                   tension_damping=5.0, shear_damping=5.0, bending_damping=0.5,
                   distance=0.004, self_distance=0.003, friction=2.0, self_friction=3.0),
    "silk": dict(density=0.08, drag_cd=1.2, drag_v=0.6, wind_cd=0.3,
                 tension=5000.0, compression=200.0, shear=200.0, bending=5.0,
                 tension_damping=5.0, shear_damping=5.0, bending_damping=0.3,
                 distance=0.004, self_distance=0.003, friction=1.5, self_friction=2.0),
}


# ---- the measuring figure (MPFB 2, build_character.py) --------------------------------------------

def _mpfb2_skirt_pin(P, attrs, rig):
    """Under the belt: 1 above its lower edge, fading to 0 in 2.5 cm below it."""
    z0 = rig["measurements"]["skirt"]["z0"]
    return smoothstep(z0 - 0.025, z0, P[:, 2])


def _mpfb2_cape_pin(P, attrs, rig):
    """Shoulders and upper back: above the chains' root line at the back, rising to 4 cm above the
    shoulder joints over the shoulders (there the arm swing pushes the free flaps instead of a pinned
    band); the collar line (top row) always."""
    z_root = rig["measurements"]["cape"]["z_root"]
    sh_z = z_root + 0.035
    psi = np.abs((0.5 - attrs["sm_u"]) * 2 * math.radians(108.0))
    z_pin = z_root + (sh_z + 0.04 - z_root) * smoothstep(math.radians(60), math.radians(95), psi)
    w = smoothstep(z_pin - 0.025, z_pin + 0.02, P[:, 2])
    w[attrs["sm_v"] <= 1e-6] = 1.0
    return w


FIGURES = {
    "mpfb2": dict(
        blend=os.path.join(REPO, "out", "character", "character.blend"),
        rig=os.path.join(REPO, "bench", "character_rig.json"),
        record=os.path.join(REPO, "out", "bench", "rec_afterflow.json"),
        armature="Heroine",
        # chain bones of the record are the bench solver's output, not animation
        solver_bone_prefixes=("skirt_", "cape_", "hair_"),
        hide=["Skirt", "Cape", "HairStrands", "HairDriver", "Heroine.mindfront_eyebrows_09",
              "Heroine.mindfront_eyelashes_01", "Heroine.high-poly", "Collar", "Buckle", "Clasp_l", "Clasp_r"],
        # the suit covers the body but the head and the hands; the whole body under the suit would double
        # every contact. The boots are decimated (31862 vertices). The hands are left out: in the course's
        # idle they hang inside the skirt's bell at its sides, and as colliders (8 mm, and even 3 mm) they
        # snagged the skirt there (edges 3-5x, 8.8 m/s); the hands may pass through the skirt's sides.
        # A hands proxy for a figure whose hands stay outside its cloth:
        #   dict(name="hands", source="Heroine.body", thickness=0.003,
        #        bones=("hand_", "thumb_", "index_", "middle_", "ring_", "pinky_"))
        collider_sets={
            "body": ["Heroine.culturalibre_heroine_suit_1", "Heroine.toigo_bodice-style_top",
                     dict(name="boots", source="Heroine.grinsegold_female_pirate_boots", decimate=0.2)],
            "belt": ["Belt"],
        },
        # 4 mm let the knees carry the skirt's front hem through and snag it (edges stretched 5-15x in
        # the walk); 8 mm with quality 20 and collision quality 8 keeps it outside
        collider_thickness=0.008,
        pieces=[
            dict(name="skirt", source="Skirt", resample=dict(nu_src=224, nu=168, nv=50, wrap_u=True),
                 anchor="pelvis", pin=_mpfb2_skirt_pin, fabric="wool_pleated", colliders=["body"],
                 self_margin=0.06,
                 collide_as=0.006, solidify=0.0028,
                 check=["Heroine.culturalibre_heroine_suit_1", "Heroine.grinsegold_female_pirate_boots"]),
            # the cape's grid has the same 56 rows on every column: 2-3 mm apart on the short columns over
            # the shoulders, which the self collision blows up; 1.4 cm along each column instead. Its 81
            # columns are 3-6 mm apart near the collar, so the cape's self distance is 1.5 mm (3 mm blew
            # it up too; every other column would allow 2 mm but loses the folds)
            dict(name="cape", source="Cape", resample=dict(nu_src=81, spacing=0.014), anchor="spine_03",
                 self_margin=0.03, pin=_mpfb2_cape_pin, fabric="wool_lined",
                 colliders=["body", "belt", "skirt"], solidify=0.0035,
                 check=["Heroine.culturalibre_heroine_suit_1", "Heroine.toigo_bodice-style_top",
                        "Heroine.grinsegold_female_pirate_boots"]),
        ],
        lattices=[
            dict(piece="skirt", chain="skirt", rows="heads"),
            dict(piece="skirt", chain="skirt", rows=10),
            dict(piece="cape", chain="cape", rows="heads+tip"),
        ],
        # the relative wind uses the velocity of this bone
        wind_bone="pelvis",
    ),
}

# the M1 figure (wip 7c6d983): the same body and cloth meshes, the skirt lattice 24 x 10 spaced evenly
# along the hem. The body bones of any record of this body drive it.
FIGURES["mpfb2_m1"] = dict(FIGURES["mpfb2"],
                           blend=os.path.join(REPO, "out", "character", "character_m1.blend"),
                           rig=os.path.join(REPO, "bench", "character_rig_m1.json"),
                           lattices=[dict(piece="skirt", chain="skirt", rows="heads"),
                                     dict(piece="cape", chain="cape", rows="heads+tip")])
