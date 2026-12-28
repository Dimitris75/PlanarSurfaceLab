# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2026 Dimitrios Pana <dimitriospana75@gmail.com>
# SPDX-FileNotice: Part of the FreeCAD project.

################################################################################
#                                                                              #
#   FreeCAD is free software: you can redistribute it and/or modify            #
#   it under the terms of the GNU Lesser General Public License as             #
#   published by the Free Software Foundation, either version 2.1              #
#   of the License, or (at your option) any later version.                     #
#                                                                              #
#   FreeCAD is distributed in the hope that it will be useful,                 #
#   but WITHOUT ANY WARRANTY; without even the implied warranty                #
#   of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.                    #
#   See the GNU Lesser General Public License for more details.                #
#                                                                              #
#   You should have received a copy of the GNU Lesser General Public           #
#   License along with FreeCAD. If not, see https://www.gnu.org/licenses       #
#                                                                              #
################################################################################

"""Z-Level Hybrid (constant-Z contour) generation using native geometry.

Implements a high-performance, geometric-only alternative to OCL-based operations.
Utilizes FreeCAD's native slicing kernel combined with the Path.Area (ClipperLib)
C++ engine for precise tool radius compensation, linear radius sub-sampling,
and robust layer-wise masking. Automatically detects and reconciles CAD floors
to provide a complete hybrid finishing strategy for both steep walls and flat areas.
"""

import math
import FreeCAD
import Path
import Part
from Path.Tool.shape import ToolBitShape

if False:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())


# Geometric tolerance of the Z-Level Hybrid engine (slicing, depth snapping).
# Also passed as the boundary tolerance, which gives the 0.01 mm minimum inset.
GEOMETRY_TOLERANCE = 0.0001

# ---------------------------------------------------------------------------
# Fill selected holes
# ---------------------------------------------------------------------------


def _apply_fill_hole_masks(
    wpc,
    fill_holes_masks,
    fill_mask_idx,
    current_silhouette,
    status,
    floor_geo,
    all_prev_comp,
    z_target,
    loose_tol,
):
    """
    Processes and applies active fill-hole masks for the current layer.

    Masks are activated top-down: once z_target passes a mask's threshold height,
    it becomes active. Processed masks are ultimately discarded from the pending list
    because their geometry is permanently baked into the cumulative keep-out mask.

    Application logic:
    1. Permanent Retention: Every activated mask is unconditionally injected into
       `all_prev_comp`. This creates a permanent keep-out zone, ensuring the tool
       will not fall into the hole on this layer or any subsequent lower layers.
    2. Immediate Fusion: If the current layer is "Mixed" or "Extra" (a floor pass),
       the mask is simultaneously fused into `floor_geo`. This allows the clearing
       pattern for the current floor to smoothly machine across the capped void
       without leaving uncut gaps.

    Args:
        wpc (Part.Circle): Workplane for Path.Area engine.
        fill_holes_masks (list): Sorted list of (max_z, Part.Face) tuples.
        fill_mask_idx (int): Current index into fill_holes_masks.
        current_silhouette (Part.Shape): Model silhouette at current depth.
        status (str): Current layer status — "Pure", "Mixed", or "Extra".
        floor_geo (Part.Shape): Floor geometry for this layer, or None.
        all_prev_comp (Part.Shape): Cumulative mask of previously cleared areas.
        z_target (float): Current layer Z height.
        loose_tol (float): Tolerance for mask activation threshold.

    Returns:
        tuple: (fill_mask_idx, fill_holes_masks, floor_geo, all_prev_comp) — updated values
               for all four mutable state variables.
    """
    if status in ("Mixed", "Extra") and floor_geo is not None:
        merge_engine = Path.Area()
        merge_engine.setPlane(wpc)

    while (
        fill_mask_idx < len(fill_holes_masks)
        and fill_holes_masks[fill_mask_idx][0] >= z_target - loose_tol
    ):

        mask = fill_holes_masks[fill_mask_idx][1]

        # 1.Permanent Retention
        all_prev_comp = _update_machining_mask(
            wpc, all_prev_comp, mask, status="Pure", floor_geo=None
        )

        # 2.Immediate Fusion
        if status in ("Mixed", "Extra") and floor_geo is not None:
            try:
                merge_engine.add(floor_geo)
                merge_engine.add(mask, op=0)
                merged = merge_engine.getShape()
                if merged and not merged.isNull():
                    floor_geo = merged
            except Exception as e:
                Path.Log.warning(f"Failed to fuse hole mask into floor geometry: {e}")

        fill_mask_idx += 1

    # Discard processed masks safely because their geometry is now permanently baked into all_prev_comp
    fill_holes_masks = fill_holes_masks[fill_mask_idx:]
    fill_mask_idx = 0

    return fill_mask_idx, fill_holes_masks, floor_geo, all_prev_comp


def _fuse_coplanar_masks(fill_holes_masks):
    """
    Groups fill-hole masks by Z height and fuses any faces sharing the
    same height into a single shape.

    Args:
        fill_holes_masks (list): List of (max_z, Part.Face) tuples.

    Returns:
        list: List of (max_z, Part.Shape) tuples with co-planar faces fused,
              sorted by Z descending.
    """
    from itertools import groupby

    sorted_list = sorted(fill_holes_masks, key=lambda x: x[0], reverse=True)
    fused_list = []

    for max_z, group in groupby(sorted_list, key=lambda x: x[0]):
        faces = [item[1] for item in group]

        if len(faces) == 1:
            fused_list.append((max_z, faces[0]))
            continue
        try:
            fused = Part.makeCompound(faces)
            fused = fused.removeSplitter()
            fused_list.append((max_z, fused))
            Path.Log.debug(f"_fuse_coplanar_masks: Fused {len(faces)} masks at Z={max_z:.4f}.")
        except Exception as e:
            Path.Log.warning(
                f" Failed to compound {len(faces)} fill selected holes "
                f"at Z={max_z:.4f}: {e}. Using first face only."
            )
            fused_list.append((max_z, faces[0]))

    return fused_list


def _get_selected_faces(base_property):
    """
    Parses the Path operation's 'Base' property to extract all selected Part.Face objects.

    Args:
        base_property (list): The operation's `obj.Base` list of (object, subnames) tuples.

    Returns:
        list: A flat list of all valid Part.Face objects found in the selection.
    """
    extracted_faces = []
    if not base_property:
        return extracted_faces

    for base, subs in base_property:
        for sub in subs:
            if not sub:
                continue
            try:
                shape = base.Shape.getElement(sub)
                if shape and isinstance(shape, Part.Face):
                    extracted_faces.append(shape)
            except Exception as e:
                Path.Log.debug(
                    f"_get_selected_faces: Bypassed invalid sub-element '{sub}' on '{base.Label}': {e!s}"
                )
    return extracted_faces


def fill_selected(base_property):
    """
    Creates flat 2D keep-out masks for user-selected geometry to prevent the
    tool from plunging into specified holes or pockets.

    The generation process follows a strict topographical hierarchy:
    1. Extraction: Parses the operation's Base property for valid Part.Face objects.
    2. Z-Grouping: Groups all faces strictly by their absolute maximum Z-height
       to prevent cross-elevation merging.
    3. Separation: At each Z-level, separates faces into touching groups
       (processed collectively) and isolated faces.
    4. Topographical Routing: Delegates isolated faces to specific capping
       strategies (Flat floors vs. 3D sloped/curved walls) based on their
       geometric properties.
    5. Fusion: Fuses all co-planar masks at each Z-height into a single,
       unified Part.Shape.

    Args:
        base_property (list): The operation's `obj.Base` property containing
            the selected geometry tuples.

    Returns:
        list: A list of tuples `(max_z, mask_shape)`, sorted by Z-height in
            descending order. Returns an empty list on failure or if no valid
            faces are found.
    """
    from . import surface_boundary

    selected_faces = _get_selected_faces(base_property)
    if not selected_faces:
        Path.Log.warning("Fill Selected Holes enabled, but no faces selected. Skipping.")
        return []

    # Group faces STRICTLY by their maximum Z-height
    faces_by_z = {}
    for face in selected_faces:
        z_key = round(face.BoundBox.ZMax, 4)
        if z_key not in faces_by_z:
            faces_by_z[z_key] = []
        faces_by_z[z_key].append(face)

    fill_holes_masks = []

    # Process faces at each Z-level
    for z_level, faces_at_z in faces_by_z.items():
        if len(faces_at_z) > 1:
            touching_groups, isolated_faces = surface_boundary._separate_touching_faces(
                [faces_at_z]
            )
        else:
            touching_groups = []
            isolated_faces = faces_at_z

        # 1. Process touching group faces collectively
        for group in touching_groups:
            cap_face = surface_boundary.create_boundary_face(group, offset=0.0)
            if cap_face and not cap_face.isNull():
                cap_face.translate(FreeCAD.Vector(0, 0, -cap_face.BoundBox.ZMin))
                fill_holes_masks.append((z_level, cap_face))
            else:
                Path.Log.warning(f"Failed to process touching face group at Z={z_level}")

        # 2. Process isolated faces individually based on Topography
        for face in isolated_faces:
            if not face.Wires:
                continue

            # Route the face to the correct capping strategy
            fill_holes_masks.extend(_process_isolated_face(face, z_level))

    if not fill_holes_masks:
        Path.Log.warning("Failed to generate any caps for selected holes.")
        return []

    Path.Log.debug(f"Generated {len(fill_holes_masks)} mask(s).")
    return _fuse_coplanar_masks([(z, _facing_up(mask)) for z, mask in fill_holes_masks])


def _facing_up(cap):
    """
    The cap with every face's normal pointing up (+Z).

    A cap built from a rim wire takes the wire's direction, which mirrored
    geometry (a PartDesign Mirrored, a mirrored pattern) reverses: such caps
    face down. Path.Area then fails on them when they are fused with the
    rest.
    """
    faces = []
    for face in cap.Faces:
        u0, u1, v0, v1 = face.ParameterRange
        if face.normalAt((u0 + u1) / 2, (v0 + v1) / 2).z < 0:
            face = face.reversed()
        faces.append(face)
    if cap.ShapeType == "Face" and len(faces) == 1:
        return faces[0]
    return Part.makeCompound(faces)


def _process_isolated_face(face, z_level):
    """
    Routes an isolated face to the appropriate capping strategy based on
    its topography (Flat vs 3D Wall) and wire count.

    Args:
        face (Part.Face): The isolated face to process.
        z_level (float): The current Z-height grouping.

    Returns:
        list: A list of (z_level, mask_face) tuples.
    """
    from . import surface_boundary

    masks = []
    is_flat = face.BoundBox.ZLength < 1e-5

    if is_flat:
        if len(face.Wires) == 1:
            # Simple single flat cap (e.g., flat pocket floor)
            cap_face = surface_boundary.create_boundary_face([face], offset=0.0)
            if cap_face and not cap_face.isNull():
                cap_face.translate(FreeCAD.Vector(0, 0, -cap_face.BoundBox.ZMin))
                masks.append((z_level, cap_face))
            else:
                Path.Log.warning(f"Failed to process isolated face at Z={z_level}")
        else:
            # Flat face with inner holes (Scenario A)
            masks.extend(_cap_flat_face_holes(face, z_level))
    else:
        # 3D Wall, such as a pipe, tapered, or sloped hole (Scenario B)
        mask_tuple = _cap_3d_wall(face)
        if mask_tuple:
            masks.append(mask_tuple)

    return masks


def _cap_flat_face_holes(face, cap_z):
    """
    Scenario A: Capping inner holes on a mathematically flat surface.
    Sorts wires by size; the largest is the outer boundary, the rest are holes.
    """
    from . import surface_boundary

    masks = []
    # BoundingBox DiagonalLength is a fast, crash-proof way to sort wire size
    sorted_wires = sorted(face.Wires, key=lambda w: w.BoundBox.DiagonalLength)

    # The largest wire is the outer boundary. The rest are the inner holes.
    inner_wires = sorted_wires[:-1]

    for wire in inner_wires:
        if not wire.isClosed():
            continue
        cap_face = surface_boundary.flatten_wire_to_cap(wire, cap_z, translate_to_zero=True)
        if cap_face:
            masks.append((cap_z, cap_face))

    return masks


def _cap_3d_wall(face):
    """
    Scenario B: Extracting and capping the top rim of a 3D wall (e.g., sloped holes).
    Safely ignores vertical seams and crushes 3D splines into flat 2D polygons.
    """
    from . import surface_boundary

    face_zmax = round(face.BoundBox.ZMax, 4)

    top_wire = surface_boundary._extract_top_rim_wire(face)
    if top_wire is None:
        return None

    cap_face = surface_boundary.flatten_wire_to_cap(top_wire, face_zmax, translate_to_zero=True)
    if cap_face:
        return (face_zmax, cap_face)

    return None


# ---------------------------------------------------------------------------
# Boundary preparation
# ---------------------------------------------------------------------------


def extendedBoundBox(wBB, bbBfr, zDep):
    """
    Creates a large, oversized rectangular wire from a given bounding box.

    This wire serves as the absolute outermost boundary or "canvas" for the Z-Level
    strategy. It is intentionally made much larger than the stock to ensure that
    any boolean subtractions near the model's edge have a clean, unambiguous
    area to cut from.

    Args:
        wBB (FreeCAD.BoundBox): The source bounding box (typically from the stock or model).
        bbBfr (float): The buffer or margin distance to expand the box by in X and Y.
        zDep (float): The Z-height at which to create the 2D wire.

    Returns:
        Part.Wire: A closed, rectangular Part.Wire object.
    """
    p1 = FreeCAD.Vector(wBB.XMin - bbBfr, wBB.YMin - bbBfr, zDep)
    p2 = FreeCAD.Vector(wBB.XMax + bbBfr, wBB.YMin - bbBfr, zDep)
    p3 = FreeCAD.Vector(wBB.XMax + bbBfr, wBB.YMax + bbBfr, zDep)
    p4 = FreeCAD.Vector(wBB.XMin - bbBfr, wBB.YMax + bbBfr, zDep)
    return Part.makePolygon([p1, p2, p3, p4, p1])


def getTrimFace(border_face, bbFace, wpc):
    """
    Calculates the 'Outside World' mask used to clip the toolpath.

    This function takes a giant outer boundary (`border_face`) and subtracts the
    model's actual 2D silhouette (`bbFace`) from it. The result is a face with a
    hole in it, representing everything *outside* the area to be machined. This
    "trim face" is used in later boolean operations to ensure the toolpath does
    not extend beyond the model's perimeter.

    Args:
        border_face (Part.Face): The oversized outer boundary created by extendedBoundBox.
        bbFace (Part.Face): The 2D silhouette of the model or stock.
        wpc (Part.Wire): The workplane context for the Path.Area (ClipperLib) engine.

    Returns:
        Part.Shape: The final trim face shape, or an empty shape on failure.
    """
    trim_engine = Path.Area()
    trim_engine.setPlane(wpc)

    # We expand the canvas of the trim_face by 1.0mm so it completely engulfs
    # the border_face during the subtraction in _calculate_cut_area.
    bb = border_face.BoundBox
    p1 = FreeCAD.Vector(bb.XMin - 1.0, bb.YMin - 1.0, 0)
    p2 = FreeCAD.Vector(bb.XMax + 1.0, bb.YMin - 1.0, 0)
    p3 = FreeCAD.Vector(bb.XMax + 1.0, bb.YMax + 1.0, 0)
    p4 = FreeCAD.Vector(bb.XMin - 1.0, bb.YMax + 1.0, 0)
    expanded_canvas = Part.makePolygon([p1, p2, p3, p4, p1])

    trim_engine.add(expanded_canvas)

    if bbFace:
        # Use a copy to avoid mutating the original reference
        bbFace_copy = bbFace.copy()
        bbFace_copy.translate(FreeCAD.Vector(0, 0, -bbFace_copy.BoundBox.ZMin))
        trim_engine.add(bbFace_copy, op=1)

    try:
        trim_face = trim_engine.getShape()

        trim_face = trim_face.removeSplitter()
    except Exception as e:
        Path.Log.debug(f"surface_zlevel.getTrimFace: Removing splitter on trim face failed: {e!s}")
        return None

    return trim_face


# ---------------------------------------------------------------------------
# Adaptive2d real stock outline
# ---------------------------------------------------------------------------


def validate_stock_outline(stock_face, stock_bb, model_bb, tol=0.5):
    """
    Sanity check of the 2D stock outline handed to Adaptive2d.

    Adaptive2d treats everything outside this outline as air, so an outline
    that is misplaced or in another coordinate frame (e.g. a 3+2 setup)
    would send the tool through real material. The outline must:
      - span the stock's XY bounding box (it was built from the stock, shrunk
        by a few hundredths of a millimetre), and
      - enclose the XY bounding box of the model being machined.

    Args:
        stock_face (Part.Shape or None): The 2D stock outline.
        stock_bb (FreeCAD.BoundBox): Bounding box of the job stock.
        model_bb (FreeCAD.BoundBox or None): Bounding box of the machined model.
        tol (float): Allowed mismatch in mm.

    Returns:
        tuple: (valid (bool), reason (str))
    """
    from . import surface_common

    if not stock_face or stock_face.isNull() or not stock_face.Faces:
        return False, "the stock outline is empty"

    f_bb = stock_face.BoundBox
    if (
        abs(f_bb.XMin - stock_bb.XMin) > tol
        or abs(f_bb.XMax - stock_bb.XMax) > tol
        or abs(f_bb.YMin - stock_bb.YMin) > tol
        or abs(f_bb.YMax - stock_bb.YMax) > tol
    ):
        return False, "the stock outline does not match the stock's bounding box"

    if model_bb is not None and not surface_common.xy_box(f_bb, tol).isInside(model_bb):
        return False, "the model extends outside the stock outline"

    return True, ""


def _resolve_adaptive_stock(stock_face, bb_face, radius, adaptive_params):
    """
    Chooses the stock outline handed to Adaptive2d.

    Unless forceInsideOut is set, Adaptive2d treats everything outside the stock
    it is given as air: that region is marked as already cleared, and the tool
    may enter, link and plunge there. The stock must therefore be the real
    material outline. A machining boundary (BaseBoundBox, a negative Boundary
    adjustment, a model outline) is smaller than the stock, and the band between
    the two is real material.

    Args:
        stock_face (Part.Shape or None): 2D outline of the real job stock.
        bb_face (Part.Shape): The tool-centre machining boundary.
        radius (float): Tool radius in mm.
        adaptive_params (dict): Adaptive parameters (never modified).

    Returns:
        tuple: (a2d_stock (Part.Shape), a2d_stock_offset (float), adaptive_params (dict))
    """
    if stock_face and not stock_face.isNull():
        return stock_face, 0.0, adaptive_params

    # No stock outline: the area outside the boundary cannot be trusted to be
    # air, so keep the tool inside the machining area (helix entries only).
    Path.Log.warning(
        "Adaptive: no stock outline available — entries from outside the stock are "
        "disabled (Force inside-out is used)."
    )
    params = dict(adaptive_params)
    params["force_insideout"] = True
    return bb_face, radius - 0.01, params


# ---------------------------------------------------------------------------
# Depth categorization
# ---------------------------------------------------------------------------


def categorize_floor_steps(
    shape,
    start_z,
    final_z,
    step_down,
    clear_planar_only,
    is_triangulated=False,
    tolerance=0.0001,
    tool_radius=0.0,
):
    """Reconciles physical model floors with calculated step-down heights.

    This function generates a top-down list of Z-depths starting from start_z
    to final_z. It then analyzes the model geometry to find horizontal faces
    (floors) and categorizes each depth as 'Pure' (standard step), 'Mixed'
    (step lands on a floor), or 'Extra' (floor exists between standard steps).

    Args:
        shape: The manifold Part.Shape of the model to analyze.
        start_z: The absolute Z-height where machining begins (mm).
        final_z: The absolute target Z-depth (mm).
        step_down: The desired vertical distance between passes (mm).
        clear_planar_only: If True, only clears floors detected as Mixed or Extra.
        is_triangulated (bool): True if the model is a triangulated (mesh-derived) shape.
        tool_radius (float): Floors keep this far from the model above them
            (see _get_fused_floor_geometry).

    Returns:
        A list of tuples: (z_height, status, floor_geometry_at_Z0).
        Statuses are strings: "Pure", "Mixed", or "Extra".
    """
    # 1. Generate standard Z-heights list top-down
    z_heights = []

    floor_match_tol = 0.0005
    curr_z = start_z - step_down

    while curr_z > (final_z + tolerance):
        z_heights.append(round(curr_z, 5))
        curr_z -= step_down

    z_heights.append(round(final_z, 5))

    # 2. Get physical floors from model geometry
    fused_geometry = _get_fused_floor_geometry(
        shape, start_z, final_z, is_triangulated, tool_radius=tool_radius
    )

    final_depth_logic = []
    accounted_floors = set()

    # 3. Match standard steps to physical floors
    for z_std in z_heights:
        match_z = None
        for floor_z in fused_geometry:
            if abs(floor_z - z_std) < floor_match_tol:
                match_z = floor_z
                break

        if match_z is not None:
            if clear_planar_only:
                # We are in "Clear Planar Only" mode. Split the "Mixed" step
                # into two separate virtual passes, "Pure"/"Extra", to avoid
                # clearing areas around floor_geo in the main loop process.
                # Set "Extra" higher to be processed first (required by fill selected holes).
                final_depth_logic.append((z_std + tolerance, "Extra", fused_geometry[match_z]))
                final_depth_logic.append((z_std, "Pure", None))
            else:
                final_depth_logic.append((z_std, "Mixed", fused_geometry[match_z]))
            accounted_floors.add(match_z)
        else:
            final_depth_logic.append((z_std, "Pure", None))

    # 4. Add intermediate floors as 'Extra' steps
    for z_f, geo in fused_geometry.items():
        if z_f not in accounted_floors:
            final_depth_logic.append((z_f, "Extra", geo))

    final_depth_logic.sort(key=lambda x: x[0], reverse=True)
    return final_depth_logic


def _get_fused_floor_geometry(
    shape, start_z, final_z, is_triangulated, tolerance=0.001, tool_radius=0.0
):
    """Identifies and fuses horizontal faces within the machining range.

    Iterates through all faces of the shape, filtering for planar surfaces,
    and fuses coincident faces at the same height into single regions. Each
    region keeps only its part a tool can reach from above:

    - A face with the model's material right above it (its normal points
      down) is no floor (_faces_up).
    - Overhangs: the footprint of the model above (surface_footprint
      .shadows_above) beyond the model's section just above the floor.
      Grown by the tool radius, they are cut away, so a floor partly under
      an overhang keeps its open part. Floors without one are left exact.

    Material rising straight from a floor needs neither: Z-Level subtracts
    the model's own silhouette at that height.

    Args:
        shape: The Part.Shape to analyze.
        start_z: Upper vertical bound for floor detection (mm).
        final_z: Lower vertical bound for floor detection (mm).
        is_triangulated: True if the model is a triangulated (mesh-derived) shape.
        tolerance: Distance threshold for considering faces coplanar (mm).
        tool_radius: How far the visible part keeps from the model above (mm).

    Returns:
        A dictionary: {z_height: fused_face_at_Z0}.
    """

    def _fuse_faces(faces):
        fuse_engine = Path.Area()
        for i in range(len(faces)):
            fuse_engine.add(faces[i])
        try:
            result = fuse_engine.getShape()
        except Exception:
            result = faces[0].multiFuse(faces[1:])
        return result

    def _is_planar(face):
        # Horizontal-floor test based on the face's Z extent, not its normal.
        # - Normal-based tests failed on faces whose normal is reported upside-down
        #   (norm.z = -1) even though they are real, reachable floors.
        # - A Z-extent test is orientation-independent and also rejects slightly
        #   tilted planes (draft faces) that 'norm.z > 0.99' (~8°) would accept.
        # Downward-facing horizontal faces pass this test but leave no visible
        # part, since the model's own material lies above them.
        # findPlane() also accepts flat B-spline faces, which some STEP files hold.
        if face.findPlane(tolerance) is None:
            return False

        return face.BoundBox.ZLength < tolerance

    # Pre-triangulated model - skip floor detection
    if is_triangulated:
        Path.Log.warning(
            "Pre-triangulated model detected. Automatic floor detection disabled for performance. 'Clear Planar Only' disabled."
        )
        return {}

    floor_accumulator = {}

    z_min, z_max = min(start_z, final_z), max(start_z, final_z)

    for face in shape.Faces:
        if _is_planar(face):
            z = round(face.Vertexes[0].Z, 5)
            if (z >= z_min - tolerance) and (z < z_max) and _faces_up(face, shape, tolerance):
                f_copy = face.copy()
                f_copy.translate(FreeCAD.Vector(0, 0, -f_copy.BoundBox.ZMin))

                if z not in floor_accumulator:
                    floor_accumulator[z] = []
                floor_accumulator[z].append(f_copy)

    from . import surface_footprint

    shadows = surface_footprint.shadows_above(
        shape.Faces, floor_accumulator, 0.0, tolerance=tolerance
    )

    fused = {}

    for z, faces in floor_accumulator.items():
        if len(faces) > 1:
            res = _fuse_faces(faces)
        else:
            res = faces[0]
        res = res.removeSplitter()

        # Cut away overhangs, grown by the tool radius (see the docstring)
        if shadows[z]:
            overhang = Part.makeCompound(shadows[z])
            section = _section_above(shape, z, tolerance)
            if section is not None:
                engine = Path.Area()
                engine.add(overhang)
                engine.add(section, op=1)  # Difference
                try:
                    overhang = engine.getShape()
                except Exception as e:
                    Path.Log.debug(f"Z-Level floors: overhang test failed at Z={z:.3f} ({e}).")
            # Slivers along the section's edges (polygon against arcs) are no overhang
            overhang = [f for f in overhang.Faces if f.Area > 0.5 and f.Area > 0.05 * f.Length]
            if overhang:
                grown = Part.makeCompound(overhang)
                if tool_radius > 0.0:
                    grown = grown.removeSplitter()
                    offset_engine = Path.Area()
                    offset_engine.add(grown)
                    offset_engine.setParams(Offset=tool_radius, Fill=2, Coplanar=0)
                    try:
                        grown = offset_engine.getShape()
                    except Exception as e:
                        Path.Log.debug(f"Z-Level floors: overhang offset failed at Z={z:.3f} ({e}).")
                        grown = grown.makeOffset2D(tool_radius, join=0)
                res = res.cut(grown)
        visible = [f for f in res.Faces if f.Area > 0.01]
        if visible:
            fused[z] = visible[0] if len(visible) == 1 else Part.makeCompound(visible)

    return fused


def _faces_up(face, shape, tolerance):
    """
    True when a horizontal face has air above it, False when the model's
    material is right above it (an underside). A face of a valid solid has
    material on one side only, so one point inside the face decides.
    """
    u1, u2, v1, v2 = face.ParameterRange
    for i in range(5):
        for j in range(5):
            u = u1 + (u2 - u1) * (i + 0.5) / 5
            v = v1 + (v2 - v1) * (j + 0.5) / 5
            if face.isPartOfDomain(u, v):
                p = face.valueAt(u, v)
                p.z += 10.0 * tolerance
                return not shape.isInside(p, tolerance, False)
    return True  # No point found: kept, as before the visibility test


def _section_above(shape, z, tolerance):
    """The model's cross-section just above height z, as flat faces at Z = 0
    (a compound), or None where nothing is cut."""
    try:
        wires = shape.slice(FreeCAD.Vector(0, 0, 1), z + 10.0 * tolerance)
        if not wires:
            return None
        section = Part.makeFace(wires, "Part::FaceMakerBullseye")
    except Part.OCCError as e:
        Path.Log.debug(f"Z-Level floors: no section above Z={z:.3f} ({e}).")
        return None
    section.translate(FreeCAD.Vector(0, 0, -section.BoundBox.ZMin))
    return section


# ---------------------------------------------------------------------------
# Z-Level Hybrid layer generation
# ---------------------------------------------------------------------------


def zlevel_hybrid_stack(
    shape,
    categorized_steps,
    border_face,
    trim_face,
    fill_holes_masks,
    tool_params,
    stock_to_leave,
    accuracy_val,
    z_offset,
    wpc,
    start_z,
    rest_sources=None,
):
    """Calculates a stack of 2D clearing areas using geometric slicing and Clipper Booleans.

    This function processes the 3D model layer-by-layer. For each layer, it generates
    a composite silhouette by sub-sampling the model curvature, applies tool radius compensation,
    and resolves the final machining area using a persistent C++ masking engine.
    Uses a dual Squeeze-and-Snap strategy: Pack samples at the tool tip to handle
    high-curvature contact, and snap samples to model floors for precise transitions.
    Linear radius sampling is performed equator-first to enable geometric
    caching on vertical walls.

    Args:
        shape: The source Part.Shape to be machined.
        categorized_steps: List of tuples (z_target, status, floor_geo) from categorization.
        border_face: A Part.Face representing the stock or boundary footprint.
        trim_face: A Part.Face representing the 'Outside World' (forbidden zone).
        fill_holes_masks: A list of tuples, where each tuple is (max_z, mask_face_at_z0).
        tool_params: Dict containing 'radius', 'c_rad', 'is_threeD' (tool_profile).
        stock_to_leave: Horizontal (XY) distance to keep from the model (mm).
        accuracy_val (int): Number of sub-slices per layer for 3D tools.
        z_offset: Vertical (Axial) distance to shift the final paths (mm).
        wpc: The Part.Circle workplane defining the 2D calculation plane.
        start_z: The Start Depth of the operation.
        rest_sources: Rest machining: what previous operations cut (see
            rest_sources()). Each layer then cuts only where they left
            material. None machines everything.

    Returns:
        A list of tuples: (z_target, cut_area_shape, status).
    """
    Path.Log.debug("surface_zlevel.zlevel_hybrid_stack: Starting geometric stack generation.")

    # 1. Initialization
    stack = []

    all_prev_comp = None
    tol = GEOMETRY_TOLERANCE
    loose_tol = 0.0002
    fill_mask_idx = 0  # Fill holes masks list pointer

    is_3d = tool_params["is_threeD"]
    num_slices = accuracy_val if is_3d else 1

    # 2. Pre-load C++ engine
    area_engine = Path.Area()
    area_engine.setPlane(wpc)
    area_engine.add(shape)
    # Configure C++ engine parameters
    params = area_engine.getDefaultParams()
    params["SectionTolerance"] = 0.0001

    # 3. Identify critical snapping depths (Top and floors)
    model_bottom, model_top = shape.BoundBox.ZMin, shape.BoundBox.ZMax
    critical_heights = {
        round(h, 6) for h, status, _ in categorized_steps if status in ["Mixed", "Extra"]
    }

    critical_heights.add(round(model_top, 6))
    if abs(start_z - model_top) > tol:
        critical_heights.add(start_z - tol)

    # 4. Main layer loop
    for z_target, status, floor_geo in categorized_steps:

        # Reject steps strictly above the model top
        if z_target > (model_top - tol):
            Path.Log.warning(
                f"Skipping step at Z={z_target:.3f}mm as it is above the model top (max Z: {model_top:.3f}mm)."
            )
            continue

        # Seed all_prev_comp if the first real cut level is deeper
        # than the tool's corner radius below the model's top
        if not all_prev_comp:
            all_prev_comp = _first_pass_mask(
                shape,
                wpc,
                model_top,
                z_target,
                tool_params,
                stock_to_leave,
                tol,
                critical_heights,
            )

        # Determine the Slice Height (Model Footprint)
        z_slice = max(z_target, model_bottom)

        # The depth at which the tool has submerged from the model_top
        dist_submerged = max(0, model_top - z_slice)
        # Nudge slice height based on whether we are clearing a floor or a wall
        # Standard layers nudge up (+); Floors nudge down (-) to stay inside material
        slice_bias = loose_tol if status in ["Mixed", "Extra"] else -loose_tol

        # A. Generate sampling plan (Height, Radius pairs)
        unique_steps = _generate_sampling_plan(
            z_slice, dist_submerged, tol, critical_heights, num_slices, tool_params
        )

        # B. Generate all 2D slices for this layer
        layer_slices = _generate_layer_slices(
            area_engine,
            params,
            unique_steps,
            z_target,
            slice_bias,
            stock_to_leave,
            model_top,
            model_bottom,
        )

        if not layer_slices or not len(layer_slices) > 0:
            continue

        # C. Fuse all generated slices into a single silhouette for this layer
        fusion = Path.Area()
        fusion.setPlane(wpc)
        for s in layer_slices:
            if not s.isNull():
                fusion.add(s)

        # D. Boolean resolution
        current_silhouette = None
        try:
            # current_silhouette is the union of all 3D contact points at this depth
            current_silhouette = fusion.getShape()
        except Exception as e:
            Path.Log.error(f"Silhouette fusion failed at Z={round(z_target, 3)}. Error: {e!s}")
            continue

        # E. Process and apply active fill hole masks
        if fill_holes_masks:
            fill_mask_idx, fill_holes_masks, floor_geo, all_prev_comp = _apply_fill_hole_masks(
                wpc,
                fill_holes_masks,
                fill_mask_idx,
                current_silhouette,
                status,
                floor_geo,
                all_prev_comp,
                z_target,
                loose_tol,
            )

        # F: Calculate the final cutting area using the new helper
        cut_area = _calculate_cut_area(
            wpc,
            status,
            current_silhouette,
            floor_geo,
            border_face,
            trim_face,
            all_prev_comp,
            z_target,
        )

        # G: Finalize and store the result for this layer
        if cut_area:
            total_shift = z_target + z_offset

            work = cut_area
            if rest_sources:
                work = _rest_cut_area(
                    wpc, cut_area, rest_sources, total_shift, tool_params["radius"]
                )

            if work:
                final_cut = work.copy()
                final_cut.translate(FreeCAD.Vector(0, 0, total_shift))

                # Store target G-code depth, calculated geometry, and metadata
                stack.append((total_shift, final_cut, status))

            # Update Persistent Mask (strictly model silhouette to keep pockets open)
            all_prev_comp = _update_machining_mask(
                wpc, all_prev_comp, current_silhouette, status, floor_geo
            )

    return stack


def _first_pass_mask(
    shape,
    wpc,
    model_top,
    z_target,
    tool_params,
    stock_to_leave,
    tol,
    critical_heights=None,
):
    """
    Seeds all_prev_comp for a first cut level deeper than the tool's corner
    radius below model_top — without this, the first level has no
    "already cleared" context, and a feature that only exists between
    model_top and a deep first step can be silently skipped (the tool's
    own corner sampling isn't guaranteed to reach that far). R/c_rad=0 for
    a flat endmill, so this triggers for virtually any nonzero first step.

    Sections the model at one or more heights strictly between
    first z_target and model_top — using the same Path.Area().makeSections()
    mechanism and unions the results, rather than projecting the model's full
    outline.

    Returns None if the first step is shallow enough that this isn't
    needed, or if it fails.
    """
    radius = tool_params["radius"]
    c_rad = tool_params["c_rad"]
    offset = radius + stock_to_leave

    if (model_top - z_target) <= c_rad:
        return None

    top_h = round(model_top - tol, 6)
    bottom_h = round(z_target + c_rad, 6)
    mid_h = round((top_h + bottom_h) / 2.0, 6)

    sample_heights = {top_h, bottom_h, mid_h}
    if critical_heights:
        sample_heights.update(h for h in critical_heights if bottom_h < h < top_h)

    try:
        section_engine = Path.Area()
        section_engine.setPlane(wpc)
        section_engine.add(shape)
        params = section_engine.getDefaultParams()
        params["SectionTolerance"] = 0.0001
        params["Offset"] = offset
        section_engine.setParams(**params)

        slices = []
        for h in sorted(sample_heights):
            sections = section_engine.makeSections(mode=0, project=False, heights=[h])
            if not sections:
                continue
            sub_face = sections[0].getShape()
            if sub_face and not sub_face.isNull():
                sub_face.translate(FreeCAD.Vector(0, 0, -sub_face.BoundBox.ZMin))
                slices.append(sub_face)

        if not slices:
            Path.Log.warning(
                "Failed to identify the top features of the model for the first roughing pass. "
                "Inspect the generated tool path, or try a smaller step-down."
            )
            return None

        fusion = Path.Area()
        fusion.setPlane(wpc)
        for s in slices:
            fusion.add(s)
        return fusion.getShape()
    except Exception as e:
        Path.Log.warning(
            f"Failed to identify the top features of the model for the first "
            f"roughing pass ({e}). Inspect the generated tool path, or try a smaller step-down."
        )
        return None


def tool_profile(tool_type, radius, corner_radius):
    """Z-Level's model of a tool: (c_rad, is_threeD), or None if Z-Level can't use it.

    Z-Level takes every tool as a bull nose: c_rad is the corner radius, the
    whole radius for a ball end and none for a flat end mill.
    """
    shape_class = ToolBitShape.get_subclass_by_name(tool_type or "")
    if shape_class is None:
        return None
    from .surface_common import is_ball_end

    if is_ball_end(shape_class):
        return radius, True
    if shape_class.name == "Bullnose":
        return corner_radius, corner_radius > 0
    if shape_class.name == "Endmill":
        return 0.0, False
    return None


def _generate_sampling_plan(
    z_target, dist_submerged, tol, critical_heights, num_slices, tool_params
):
    """Generates a sorted, unique list of (height, radius) sampling pairs for 3D tool compensation.

    This function implements the core 'Squeeze-and-Snap' strategy. It calculates a
    distribution of sample points along the tool's corner profile to ensure the generated
    silhouette accurately reflects the tool's 3D shape at a given depth.

    Args:
        z_target (float): The target machining depth for the current layer.
        dist_submerged (float): Vertical distance from the tool tip to the model top.
        tol (float): Geometric tolerance for floating point comparisons.
        critical_heights (set): Absolute Z-heights of physical model floors/top.
        num_slices (int): Base number of samples to generate along the tool profile.
        tool_params (dict): Tool geometry containing 'radius', 'c_rad', 'is_threeD' (tool_profile).

    Returns:
        set: A unique set of (height, radius) tuples representing the points to sample.
    """

    # 1. Setup & Geometry normalization
    # Extract core tool geometry parameters
    # A ball end is a bull nose whose corner radius is the tool radius (tool_profile),
    # so the same formulas serve both.
    R = tool_params["radius"]
    c_rad = tool_params["c_rad"]
    is_3d = tool_params["is_threeD"]

    # 2. Internal math helpers
    # These functions calculate the 3D profile of the tool using the Pythagorean theorem

    def _get_h_from_r(r_target):
        """Inverse Math: For a given horizontal radius (r_target), find the vertical height (h) on the tool's corner."""
        flat_radius = R - c_rad
        # If the target radius is on the flat bottom part of the tool, the height is 0
        if r_target <= flat_radius + 1e-7:
            return 0.0
        # Otherwise, calculate height on the curve using the equation for a circle
        return c_rad - math.sqrt(max(0, c_rad**2 - (r_target - flat_radius) ** 2))

    def _get_r_from_h(h_target):
        """Forward Math: For a given vertical height (h_target), find the horizontal radius (r) on the tool's corner."""
        if not is_3d:
            return R

        # If the height is within the curved portion, calculate the radius
        if h_target < c_rad:
            flat_radius = R - c_rad
            return flat_radius + math.sqrt(max(0, c_rad**2 - (c_rad - h_target) ** 2))
        # If the height is above the corner radius, the tool is at its maximum radius
        return R

    # 3. Generate the Sampling plan
    plan = []

    if is_3d:  # This block handles 3D tools (Ballnose, Bullnose)
        # Determine the widest radius of the tool currently in contact with the model
        max_r = _get_r_from_h(dist_submerged) if dist_submerged < c_rad else R

        # Calculate the vertical 'ceiling' of the tool's 3D profile that is in contact
        h_ceiling = min(c_rad, dist_submerged - tol)

        # A) Squeeze Logic: Generate evenly spaced samples along the tool's contact radius
        min_r = R - c_rad
        squeeze_range = max_r - min_r

        for i in range(num_slices):
            # Linearly interpolate between the minimum contact radius and the maximum
            r_theo = min_r + (squeeze_range / (num_slices - 1)) * i
            plan.append((_get_h_from_r(r_theo), r_theo))

        # B) Snap Logic: Add extra, precise samples that land exactly on physical model floors
        for ch in critical_heights:
            rel_h = ch - z_target
            # Only snap if the floor is within the tool's active 3D contact zone for this layer
            if 0.001 < rel_h < (h_ceiling - 0.001):
                plan.append((rel_h, _get_r_from_h(rel_h)))

        # D) Finalize
        # Convert the plan to a set to automatically remove any duplicate sample points
        # that may have been generated by the squeeze and snap logic. Rounding prevents
        # minor floating-point noise from creating unnecessary extra samples.
        unique_steps = {(round(h, 6), round(r, 6)) for h, r in plan}

    else:  # This block handles simple 2D tools (Flat Endmills)
        # A flat endmill only needs one sample point at its maximum contact radius
        unique_steps = {(0.0, R)}

    return unique_steps


def _generate_layer_slices(
    area_engine,
    params,
    unique_steps,
    z_target,
    slice_bias,
    stock_to_leave,
    model_top,
    model_bottom,
):
    """
    For a single Z-level, generates all the necessary 2D slices based on the tool's 3D profile.

    This function iterates through the provided sampling plan (unique_steps), calculates
    the precise slice height and tool-compensated offset for each sample, and calls the
    C++ Area engine to produce the raw 2D geometry.

    Args:
        area_engine (Path.Area): The pre-configured C++ slicing engine.
        params (dict): The parameter dictionary for the area_engine.
        unique_steps (set): A set of (height, radius) tuples from the sampling plan.
        z_target (float): The base Z-height for the current machining layer.
        slice_bias (float): A small nudge value for the slice height.
        stock_to_leave (float): The horizontal stock to leave.
        model_top (float): The absolute maximum Z of the model.
        model_bottom (float): The absolute minimum Z of the model.

    Returns:
        list: A list of normalized Part.Shape objects representing the slices at Z=0.
    """
    slices = []
    sections = []
    tol = 1e-5

    for h, r_theo in unique_steps:
        r_comp = r_theo + stock_to_leave

        # Synchronized Slicing: Calculate the precise Z for this sample
        slice_z = max(model_bottom + tol, min(z_target + h + slice_bias, model_top - tol))

        # Trigger C++ Slicing with the dynamic offset for this sample
        params["Offset"] = r_comp
        area_engine.setParams(**params)

        sections = area_engine.makeSections(mode=0, project=False, heights=[slice_z])

        if not sections:
            # Note: A fall back strategy can be added here.
            continue

        sub_face = sections[0].getShape()

        # Move results to the machine plane (Z=0) for consistent fusion
        sub_face.translate(FreeCAD.Vector(0, 0, -sub_face.BoundBox.ZMin))
        slices.append(sub_face)
        sections = []

    return slices


def _calculate_cut_area(
    wpc,
    status,
    current_silhouette,
    floor_geo,
    border_face,
    trim_face,
    all_prev_comp,
    z_target,
):
    """
    Calculates the final 2D machining area for a single layer by performing
    a series of boolean (Clipper) operations.

    This function encapsulates the core "what to cut" logic, handling the differences
    between a standard clearing pass and a surgical "Extra" pass for detected floors.

    Args:
        wpc (Part.Circle): The workplane for the Path.Area engine.
        status (str): The status of the layer ("Pure", "Mixed", "Extra").
        current_silhouette (Part.Shape): The tool-compensated model silhouette at Z=0.
        floor_geo (Part.Shape): The detected physical floor geometry at Z=0.
        border_face (Part.Shape): The main stock boundary at Z=0.
        trim_face (Part.Shape): The "outside world" mask to clip the toolpath.
        all_prev_comp (Part.Shape): The cumulative mask of areas already machined in upper layers.
        z_target (float): The current Z-height, used for logging errors.

    Returns:
        Part.Shape: The final, calculated cutting area for the layer, or None on failure.
    """
    layer_engine = Path.Area()
    layer_engine.setPlane(wpc)

    if status == "Extra":
        # Surgical Floor Mode: The area to machine is defined only by the
        # physical floor geometry minus the current model silhouette.
        # Stock = Floor; Material = Stock - Model
        if floor_geo:
            layer_engine.add(floor_geo)
            layer_engine.add(current_silhouette, op=1)  # Subtract model

    else:
        # Standard Mode: The area to machine is the stock boundary, minus the model,
        # minus any areas we've already cleared, and clipped by the trim mask.
        # Stock = Border; Material = (Stock - Model - PreviouslyCleared) - TrimMask
        layer_engine.add(border_face)
        layer_engine.add(current_silhouette, op=1)

        # Rest Machining: subtract material cleared in layers above
        if all_prev_comp:
            layer_engine.add(all_prev_comp, op=1)

    # Apply the 'outside world' mask
    if trim_face:
        layer_engine.add(trim_face, op=1)

    try:
        cut_area = layer_engine.getShape()
    except Exception as e:
        Path.Log.error(f"Layer engine failed at Z={round(z_target, 3)}. Error: {e!s}")
        cut_area = None

    return cut_area


def _update_machining_mask(wpc, all_prev_comp, current_silhouette, status, floor_geo):
    """Updates the persistent cumulative mask with new cleared areas.

    This function maintains a 'shadow' of all material processed in layers
    above the current depth. It performs a C++ union of the previous mask,
    the current model footprint, and any detected physical floors. This
    prevents the tool from air-cutting previously finished surfaces.

    Args:
        wpc (Part.Circle): The workplane for Path.Area operations.
        all_prev_comp (Part.Shape): The cumulative mask from previous layers.
        current_silhouette (Part.Shape): The tool-compensated footprint of
            the current model slice.
        status (str): The layer status ("Pure", "Mixed", or "Extra").
        floor_geo (Part.Face): The physical floor geometry detected at this depth.

    Returns:
        Part.Shape: The updated, dissolved cumulative mask at Z=0.
    """

    mask_engine = Path.Area()
    mask_engine.setPlane(wpc)

    # 1. Add the mask from all layers above
    if all_prev_comp and not all_prev_comp.isNull():
        mask_engine.add(all_prev_comp)

    # 2. Add the current model silhouette (the walls/islands)
    mask_engine.add(current_silhouette)

    # 3. Add physical floors (Mixed or Extra)
    # This treats 'shelves' as solid barriers for all layers below
    if status in ["Mixed", "Extra"] and floor_geo:
        # floor_geo was normalized to Z=0 during categorization
        mask_engine.add(floor_geo)

    # 4. Extract the dissolved result
    try:
        all_prev_comp = mask_engine.getShape()
    except Exception as e:
        Path.Log.error(f"Machining mask update failed: {e!s}")

    return all_prev_comp


# ---------------------------------------------------------------------------
# Rest machining
# ---------------------------------------------------------------------------

REST_BAND = 0.02  # Half width of the band a contour-only layer keeps (mm)
REST_MIN = 0.05  # Material left thinner than this is no rest (mm)
REST_MIN_PATH = 0.1  # Shortest contour a rest layer cuts (mm): corners are short


def _offset(wpc, shapes, offset):
    """The union of the shapes, offset; None when nothing is left."""
    engine = Path.Area()
    engine.setPlane(wpc)
    for shape in shapes:
        engine.add(shape)
    engine.setParams(Offset=offset)
    try:
        result = engine.getShape()
    except Exception as e:
        Path.Log.debug(f"Rest machining: offset failed ({e}).")
        return None
    return result if result and not result.isNull() and result.Faces else None


def _flat(shape):
    flat = shape.copy()
    flat.translate(FreeCAD.Vector(0, 0, -flat.BoundBox.ZMin))
    return flat


def cut_regions(stack, pattern_name, is_adaptive, clear_planar_only, ignore_outer, min_length):
    """
    What each layer of the stack really cut, as tool-centre areas at the
    layer's height: the masks kept for rest machining. Follows
    zlevel_hybrid_to_gcode: a cleared layer covers its whole cut area, a
    contour-only layer a thin band along the contours it follows.
    """
    wpc = Part.makeCircle(1.0)
    regions = []
    for z, cut_area, status in stack:
        if not cut_area or cut_area.isNull() or not cut_area.Wires:
            continue
        cleared = is_adaptive or (
            pattern_name != "None" and (not clear_planar_only or status in ("Mixed", "Extra"))
        )
        if cleared:
            regions.extend(cut_area.Faces)
            continue
        start = 1 if ignore_outer and status != "Extra" else 0
        for wire in cut_area.Wires[start:]:
            if not wire.isClosed() or wire.Length < min_length:
                continue
            face = Part.Face(_flat(wire))
            outer = _offset(wpc, [face], REST_BAND)
            if outer is None:
                continue
            band = Path.Area()
            band.setPlane(wpc)
            band.add(outer)
            inner = _offset(wpc, [face], -REST_BAND)
            if inner is not None:
                band.add(inner, op=1)
            try:
                band = band.getShape()
            except Exception as e:
                Path.Log.debug(f"Rest machining: no contour band at Z={z:.3f} ({e}).")
                continue
            band.translate(FreeCAD.Vector(0, 0, z))
            regions.extend(band.Faces)
    return regions


def rest_sources(operations):
    """
    The cut of previous operations, ready for zlevel_hybrid_stack.
    operations: (masks, tool radius, corner radius) each, the masks as kept
    by cut_regions. Returns [(z, flat masks, radius, corner radius)].
    """
    sources = []
    for masks, radius, c_rad in operations:
        layers = {}
        for face in masks.Faces:
            layers.setdefault(round(face.BoundBox.ZMin, 6), []).append(_flat(face))
        sources.extend((z, faces, radius, c_rad) for z, faces in layers.items())
    return sources


def _reach(radius, c_rad, height):
    """How far from its axis a bull nose tool cuts, height above its tip."""
    if height >= c_rad:
        return radius
    return (radius - c_rad) + math.sqrt(c_rad**2 - (c_rad - height) ** 2)


def _rest_cut_area(wpc, cut_area, sources, z, radius):
    """
    The part of a layer's cut area (tool centres, at Z = 0) that reaches
    material the previous operations left at height z, or None.

    A previous layer at z_i <= z cleared its masks, grown by its tool's
    reach at z - z_i. What this tool would cut, less that, is the rest;
    slivers thinner than REST_MIN are left. This tool's centres within its
    radius of the rest cut it.
    """
    if cut_area.isNull() or not cut_area.Faces:
        return None
    cleared = []
    for z_i, faces, src_radius, c_rad in sources:
        if z_i <= z + GEOMETRY_TOLERANCE:
            grown = _offset(wpc, faces, _reach(src_radius, c_rad, z - z_i))
            if grown is not None:
                cleared.append(grown)

    reach = _offset(wpc, [cut_area], radius)
    if reach is None:
        return None
    engine = Path.Area()
    engine.setPlane(wpc)
    engine.add(reach)
    for shape in cleared:
        engine.add(shape, op=1)  # Difference
    try:
        remaining = engine.getShape()
    except Exception as e:
        Path.Log.warning(f"Rest machining failed at Z={z:.3f}: machining the whole layer ({e}).")
        return cut_area
    if not remaining or remaining.isNull() or not remaining.Faces:
        return None

    # Opening: drop the slivers, then grow by the tool radius
    remaining = _offset(wpc, [remaining], -REST_MIN / 2.0)
    if remaining is None:
        return None
    near = _offset(wpc, [remaining], REST_MIN / 2.0 + radius)
    if near is None:
        return None

    engine = Path.Area()
    engine.setPlane(wpc)
    engine.add(cut_area)
    engine.add(near, op=2)  # Intersection
    try:
        rest = engine.getShape()
    except Exception as e:
        Path.Log.warning(f"Rest machining failed at Z={z:.3f}: machining the whole layer ({e}).")
        return cut_area
    return rest if rest and not rest.isNull() and rest.Faces else None


# ---------------------------------------------------------------------------
# G-code generation
# ---------------------------------------------------------------------------


def zlevel_hybrid_to_gcode(
    stack,
    feed_params,
    height_params,
    pattern_options,
    ignore_outer,
    clear_planar_only,
    step_over,
    start_point,
    radius,
    is_adaptive,
    adaptive_params,
    bb_face,
    stock_face=None,
    min_path_length=None,
):
    """Converts the geometry stack into G-code Path Commands.

    This function iterates through a pre-calculated stack of geometric slices,
    generating perimeter (Waterline) paths and optional floor-clearing patterns.
    It manages tool engagement directions, safety transitions to safe heights,
    and progress reporting.

    Args:
        stack: A list of tuples (z_target, cut_area, status) representing layers.
        feed_params: Dict containing 'horizFeed', 'vertFeed', 'horizRapid', 'vertRapid'.
        height_params: Dict containing 'safe_hght' and 'clearance_hght'.
        pattern_options: Dict containing 'cut_climb', 'cut_pattern', 'pattern_angle',
            'reverse_pattern', 'keep_tool_down', 'keep_down_ratio'.
        ignore_outer: Boolean. If True, skips the outermost boundary (stock edge).
        clear_planar_only: Boolean. If True, only clears floors detected as
            Mixed or Extra.
        step_over: The horizontal step-over distance for clearing patterns (mm).
        start_point: A user-defined Start Point or 'None'.
        radius: The tool radius (mm).
        is_adaptive: True if the CutPattern is Adaptive.
        adaptive_params: Dict containing 'op_type', adaptive_accuracy', 'stock_to_leave',
            'force_insideout', 'finishing_profile', 'lift_distance', 'keep_tool_down',
            'helix_angle', 'helix_diameter', 'helix_min_diameter'
        bb_face: A Part.Face representing the stock or boundary footprint.
        stock_face: A Part.Face with the 2D outline of the real job stock. Adaptive2d
            treats everything outside the stock it is given as air, so this must be
            the real material outline, not the machining boundary.
        min_path_length: Shortest closed contour cut (mm). None: one tool diameter.

    Returns:
        A list of Path.Command objects (G-code).
    """
    Path.Log.debug("surface_zlevel.zlevel_hybrid_to_gcode: Starting G-code generation.")

    # 1. Initialization
    commands = []

    tool_diam = radius * 2
    vert_rapid = feed_params.get("vertRapid", 0.0)
    # Shorter contours are left out (one tool diameter unless given)
    if min_path_length is None:
        min_path_length = tool_diam
    min_adaptive_area = math.pi * (radius**2)

    # Extract heights
    safe_hght = height_params.get("safe_hght", 3.0)
    clear_hght = height_params.get("clearance_hght", 5.0)
    prev_z = height_params.get("start_hght", safe_hght) + 0.1  # Plus 0.1 for safety

    # Extract pattern logic
    cut_climb = pattern_options.get("cut_climb", True)
    pattern_name = pattern_options.get("cut_pattern", "None")
    pattern_angle = pattern_options.get("pattern_angle", 0.0)
    reverse_pattern = pattern_options.get("reverse_pattern", False)
    keep_tool_down = pattern_options.get("keep_tool_down", True)
    keep_down_ratio = pattern_options.get("keep_down_ratio", 2.0) * tool_diam

    # Adaptive: resolve the stock outline handed to Adaptive2d once for all layers
    if is_adaptive:
        from . import adaptive_common as _adaptive

        a2d_stock, a2d_stock_offset, adaptive_params = _resolve_adaptive_stock(
            stock_face, bb_face, radius, adaptive_params
        )

    # 2. Main Layer Processing
    for z_target, cut_area, status in stack:

        if not cut_area or cut_area.isNull() or not cut_area.Wires:
            continue

        # Determine start index (0 = machine stock edge, 1 = ignore stock edge)
        start_w_idx = 1 if ignore_outer and not status in ["Extra"] else 0

        # A: Adaptive Cut Pattern
        if is_adaptive:
            pattern_cmds = _adaptive.generate(
                adaptive_params,
                feed_params,
                radius,
                step_over,
                z_target,
                safe_hght,
                prev_z,
                cut_area,
                min_adaptive_area,
                a2d_stock,
                cut_area_offset=radius,
                bb_face_offset=a2d_stock_offset,
            )

            commands.extend(pattern_cmds)
            if status not in ["Extra"]:
                prev_z = z_target + 0.1  # Plus 0.1 for safety
            continue

        # B: Cut pattern
        should_clear = False
        if pattern_name != "None":
            if clear_planar_only:
                # Targeted mode: only clear physical model floors
                if status in ["Mixed", "Extra"]:
                    should_clear = True
            else:
                # Global mode: clear every depth level
                should_clear = True

        if should_clear:
            # Ensure tool is at a safe level before moving into the pattern
            commands.append(Path.Command("G0", {"Z": safe_hght, "F": vert_rapid}))

            # Dispatch to the high-speed Path.Area pattern engine
            pattern_cmds = _generatePattern(
                cut_area,
                pattern_name,
                pattern_angle,
                cut_climb,
                reverse_pattern,
                z_target,
                step_over,
                keep_tool_down,
                keep_down_ratio,
                start_point,
                radius,
                feed_params,
                safe_hght,
                min_path_length,
            )

            commands.extend(pattern_cmds)

        # C: Perimeters (Waterline Walls)
        if start_w_idx < len(cut_area.Wires):
            # Dynamic magnet point for the perimeter traveling salesperson
            current_peri_start = start_point
            for w_idx in range(start_w_idx, len(cut_area.Wires)):
                wire = cut_area.Wires[w_idx]
                if not wire.isClosed() or wire.Length < min_path_length:
                    continue

                # Geometry cleanup
                wire = wire.removeSplitter()
                wire.fix(1e-6, 1e-6, 1e-4)

                # Rotate the perimeter wire to align with our start point
                if current_peri_start:
                    wire = _reorient_wire_start(wire, current_peri_start)
                    # Update magnet for the next perimeter loop
                    if wire.Vertexes:
                        current_peri_start = wire.Vertexes[0].Point

                # Generate the wire-following path
                commands.extend(
                    _generate_wire_path(
                        wire,
                        z_target,
                        safe_hght,
                        None,
                        feed_params,
                        keep_tool_down,
                        keep_down_ratio,
                        cut_climb,
                        sort_mode=0,
                    )
                )

    if not commands:
        Path.Log.warning(
            "No toolpath generated. The tool may not fit within the defined machining area. "
            "Try increasing the 'Boundary adjustment' or checking your tool diameter."
        )

    # Return to clearance height
    commands.append(Path.Command("G0", {"Z": clear_hght, "F": vert_rapid}))

    return commands


def _reorient_wire_start(wire, start_point):
    """
    Rebuilds a closed wire so that its first edge begins at the vertex
    closest to the provided start_point.
    """
    if not wire.isClosed():
        return wire

    edges = wire.Edges
    if not edges:
        return wire

    closest_idx = 0
    min_dist = float("inf")

    for i, edge in enumerate(edges):
        if not edge.Vertexes:
            continue

        v_start = edge.Vertexes[0].Point
        dist = v_start.distanceToPoint(start_point)

        if dist < min_dist:
            min_dist = dist
            closest_idx = i

    # If it is already oriented correctly, skip rebuilding
    if closest_idx == 0:
        return wire

    # Cycle the edge array
    reordered_edges = edges[closest_idx:] + edges[:closest_idx]

    try:
        new_wire = Part.Wire(reordered_edges)
        return new_wire
    except Exception as e:
        Path.Log.debug(f"Failed to reorient wire: {e}")
        return wire


def _generate_wire_path(
    wire,
    z_target,
    safe_hght,
    start_p,
    feed_params,
    keep_tool_down=False,
    keep_down_ratio=0.0,
    cut_climb=False,
    sort_mode=0,
):
    """Standardizes G-code generation for a single wire segment.

    Args:
        wire (Part.Wire or list): The geometric path or list of paths to follow.
        z_target (float): The target machining depth.
        safe_hght (float): The height for safe rapid transitions.
        start_p (FreeCAD.Vector or None): Where the tool comes from, for a list of
            wires; a single wire is entered where Path.fromShapes begins it.
        feed_params (dict): Dictionary containing 'horizFeed' and 'vertFeed' values.
        keep_tool_down (bool): If True, minimizes Z-retractions between disconnected paths.
        keep_down_ratio (float): The threshold distance for keeping the tool down.
        cut_climb (bool): If True, uses Climb milling; otherwise, Conventional.
        sort_mode (int): The native FreeCAD sorting mode (0 = None, 1 = Inside-Out,
            2 = Outside-In, 3 = Nearest Neighbor).

    Returns:
        list: A list of Path.Command objects.
    """
    commands = []
    orientation = not cut_climb

    # Unsorted, Path.fromShapes cuts a wire from its first point, and reverses
    # a closed wire for orientation, beginning it at the end of its first edge.
    # A start point anywhere else only adds a rapid to it and back.
    if isinstance(wire, Part.Wire) and sort_mode == 0:
        ends = wire.OrderedVertexes
        reversed_loop = orientation and wire.isClosed() and len(ends) > 1
        start_p = ends[1 if reversed_loop else 0].Point

    # Extract feeds and speeds
    h_feed = feed_params.get("horizFeed", 0.0)
    v_feed = feed_params.get("vertFeed", 0.0)

    path_params = {
        "sort_mode": int(sort_mode),
        "shapes": wire,
        "orientation": bool(orientation),
        "feedrate": float(h_feed),
        "feedrate_v": float(v_feed),
        "preamble": False,
        "retraction": float(safe_hght),
        "resume_height": float(safe_hght),
        "arc_plane": 2,  # 2 = XY Plane (Silences the "Sort mode 'None'" warning)
    }

    # Apply the Zero-Bug Fix right at the gate (taken from Area.py)
    if start_p:
        safe_x = start_p.x
        safe_y = start_p.y
        if Path.Geom.isRoughly(safe_x, 0.0):
            safe_x = 0.00001
        if Path.Geom.isRoughly(safe_y, 0.0):
            safe_y = 0.00001

        path_params["start"] = FreeCAD.Vector(safe_x, safe_y, start_p.z)

    if keep_tool_down and keep_down_ratio > 0:
        path_params["threshold"] = keep_down_ratio

    try:
        pp = Path.fromShapes(**path_params)
    except Exception as e:
        Path.Log.error(f"Path.fromShapes failed at Z={z_target}: {e!s}")
        return []

    # Extend Commands list
    commands.extend(pp.Commands)
    # Return commands
    return commands


def _generatePattern(
    cut_area,
    cut_pattern,
    pattern_angle,
    cut_climb,
    reverse_pattern,
    z_target,
    step_over,
    keep_tool_down,
    keep_down_ratio,
    start_point,
    radius,
    feed_params,
    safe_hght,
    min_path_length,
):
    """
    Orchestrates the generation of high-speed 2D infill patterns for a given layer.

    This function utilizes the Clipper-based C++ Path.Area engine to calculate
    clearing geometry (ZigZag, Offset, Line, Grid) within the provided boundaries.
    It applies tool radius compensation, stepover, and angle adjustments.

    Advanced Routing:
    - For 'Offset' patterns, it acts as a Traveling Salesperson optimizer. It
      evaluates the resulting closed loops and dynamically rotates their geometric
      seams (vertices) to align with the tool's current position, eliminating
      unnecessary G0 rapid moves between passes.
    - Start coordinates are passed down raw and are sanitized for engine-specific
      zero-coordinate bugs within the downstream `_generate_wire_path` function.

    Args:
        cut_area (Part.Shape): The boundary face or shape to clear.
        cut_pattern (str): The infill strategy ("ZigZag", "Offset", "Line", "Grid").
        pattern_angle (float): The yaw angle (degrees) for scanline patterns.
        cut_climb (bool): If True, uses Climb milling; otherwise Conventional.
        reverse_pattern (bool): If True, reverses sequence (e.g., Inside-Out)
            or applies a 90-degree orthogonal shift to linear patterns.
        z_target (float): The absolute Z-coordinate for this machining pass.
        step_over (float): The horizontal distance between consecutive passes (mm).
        keep_tool_down (bool): If True, minimizes Z-retractions between cuts.
        keep_down_ratio (float): The threshold distance ratio for keeping the tool down.
        start_point (FreeCAD.Vector or None): A user-defined origin preference.
        radius (float): The tool radius for offset calculation (mm).
        feed_params (dict): Feed rates ('horizFeed', 'vertFeed').
        safe_hght (float): Z-height for safe rapid XY transitions.
        min_path_length (float): The minimum length to keep a generated wire (mm).

    Returns:
        list: A flat list of Path.Command objects representing the pattern G-code.
    """
    Path.Log.debug(
        f"surface_zlevel._generatePattern: Generating {cut_pattern} pattern at Z={z_target}"
    )

    commands = []
    sort_mode = 3

    # 1. Validation Guards
    if not cut_area or cut_area.isNull():
        Path.Log.warning("Pattern generation skipped - Empty cutting area.")
        return []

    # Map UI Strategy to C++ PocketMode
    if cut_pattern == "ZigZag":
        pattern_mode = 1
    elif cut_pattern == "Offset":
        pattern_mode = 2
        sort_mode = 0 if reverse_pattern else 3
    elif cut_pattern == "Line":
        pattern_mode = 5
    elif cut_pattern == "Grid":
        pattern_mode = 6
    else:
        Path.Log.error(f"Unsupported pattern type '{cut_pattern}'")
        return []

    adjusted_angle = float(pattern_angle)
    if reverse_pattern and cut_pattern in ["ZigZag", "Line"]:
        adjusted_angle -= 90.0

    extra_offset = radius - step_over

    for face in cut_area.Faces:
        if face.Area < 1e-7:
            continue

        # Spin up a fresh engine for just this island
        engine = Path.Area()
        engine.add(face)

        params = engine.getParams()
        params["PocketMode"] = pattern_mode
        params["PocketStepover"] = step_over
        params["PocketExtraOffset"] = -extra_offset
        params["Angle"] = adjusted_angle
        params["ToolRadius"] = radius
        params["FromCenter"] = reverse_pattern

        engine.setParams(**params)

        try:
            engine.makePocket()
            res_area = engine.getShape()
        except Exception as e:
            Path.Log.error(f"Pattern G-code generation failed for island at Z={z_target}: {e!s}")
            continue

        if not res_area or res_area.isNull():
            continue

        # 2. Filter and Reorient Wires (The Traveling Salesperson Optimizer)
        filtered_wires = []
        current_start_pt = start_point

        if pattern_mode == 2:  # Offset pattern usually outputs closed loops
            for wire in res_area.Wires:
                if not wire.isClosed() or wire.Length < min_path_length:
                    continue

                # Apply reorientation if a start point exists and the wire is significant
                if current_start_pt and wire.BoundBox.DiagonalLength > 2.0:
                    rotated_wire = _reorient_wire_start(wire, current_start_pt)
                    filtered_wires.append(rotated_wire)

                    # Update magnet point to the end of this wire for the next loop
                    if rotated_wire.Vertexes:
                        current_start_pt = rotated_wire.Vertexes[0].Point
                else:
                    filtered_wires.append(wire)
        else:
            # ZigZag, Line, and Grid patterns don't need reorientation as they are open
            filtered_wires = res_area.Wires

        if not filtered_wires:
            continue

        # 3. Generate G-code for this specific island
        if pattern_mode == 5:  # Line pattern
            # Cut Mode sets every line's direction: the lines step toward the uncut
            # material, which a climb pass (clockwise spindle) keeps on its right.
            # Path.Area's own line directions are mixed, and Path.fromShapes cuts
            # an open wire in its own direction.
            first = filtered_wires[0].OrderedVertexes
            along = first[-1].Point - first[0].Point
            step = filtered_wires[-1].CenterOfMass - filtered_wires[0].CenterOfMass
            steps_left = along.x * step.y - along.y * step.x >= 0
            forward = steps_left != cut_climb

            for wire in filtered_wires:
                ends = wire.OrderedVertexes
                if ((ends[-1].Point - ends[0].Point).dot(along) > 0) != forward:
                    wire = wire.reversed()

                commands.extend(
                    _generate_wire_path(
                        wire,
                        z_target,
                        safe_hght,
                        None,
                        feed_params,
                        keep_tool_down,
                        keep_down_ratio,
                        cut_climb,
                        sort_mode=0,
                    )
                )
        else:  # ZigZag, Offset, Grid patterns
            # Offset rings cut from the center outward (Reverse) have the uncut
            # material outside them, so Climb runs them the other way round.
            ring_climb = cut_climb != reverse_pattern
            # Pass the raw current_start_pt down (it will be sanitized downstream)
            commands.extend(
                _generate_wire_path(
                    filtered_wires,
                    z_target,
                    safe_hght,
                    current_start_pt,
                    feed_params,
                    keep_tool_down,
                    keep_down_ratio,
                    ring_climb,
                    sort_mode,
                )
            )

    return commands
