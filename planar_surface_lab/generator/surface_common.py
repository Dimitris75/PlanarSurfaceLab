# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2025 Dimitrios Pana <dimitriospana75@gmail.com>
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

"""Shared utilities for 3D surface and waterline generators.

Provides OCL cutter and drop-cutter creation, and the face checks the
generators share (triangulated meshes, vertical walls). These are pure
functions with no FreeCAD document access — tool parameters and geometry
are passed in by the operation wrapper.
"""

import FreeCAD
import Path
import Part
import math
from Path.Tool.shape import ToolBitShape

__title__ = "Surface Common Utilities"
__author__ = "sliptonic (Brad Collette)"
__url__ = "https://www.freecad.org"

if False:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())


# ---------------------------------------------------------------------------
# OCL import helper
# ---------------------------------------------------------------------------


_ocl = None


def _get_ocl():
    """Lazily import OCL, trying both package names."""
    global _ocl
    if _ocl is not None:
        return _ocl
    try:
        import ocl

        _ocl = ocl
    except ImportError:
        try:
            import opencamlib as ocl

            _ocl = ocl
        except ImportError:
            raise ImportError(
                "OpenCamLib (ocl) is required for 3D surface operations. "
                "Install it via your package manager or from "
                "https://github.com/aewallin/opencamlib"
            )
    return _ocl


# ---------------------------------------------------------------------------
# OCL Cutter creation
# ---------------------------------------------------------------------------


# The OCL cutter for each ToolBit shape class; the other ball ends take a BallCutter.
_OCL_CUTTER = {
    "Endmill": "CylCutter",
    "Bullnose": "BullCutter",
    "TaperedBallNose": "BallConeCutter",
    "Drill": "ConeCutter",
    "VBit": "ConeCutter",
    "Chamfer": "ConeCutter",
}


def is_ball_end(shape_class):
    """True for a ball-ended tool shape. FreeCAD 26.3's shapes have no ball_end
    flag: there, Ballend and TaperedBallNose are the ball-ended ones."""
    return getattr(shape_class, "ball_end", shape_class.name in ("Ballend", "TaperedBallNose"))


def make_ocl_cutter(
    tool_type,
    diameter,
    corner_radius=0.0,
    flat_radius=0.0,
    edge_height=0.0,
    edge_angle=0.0,
    length_offset=0.0,
    taper_angle=0.0,
    taper_diameter=0.0,
    tip_diameter=0.0,
):
    """Create an OCL cutter from tool parameters.

    Pure function — no FreeCAD document access.  Tool parameters are
    extracted by the operation wrapper before calling this.

    Args:
        tool_type: ToolBit shape name, alias or subtype (e.g. 'Endmill',
                   'ballend', 'v-bit'), as ToolBitShape.get_subclass_by_name reads it.
        diameter: Tool diameter in mm.
        corner_radius: Corner radius for bull-nose cutters.
        flat_radius: Flat radius at tip (derived from diameter and
                     corner_radius for bull-nose).
        edge_height: Cutting edge height in mm.
        edge_angle: Cutting edge full angle in degrees (for V-bits / drills).
        length_offset: Length offset in mm.
        taper_angle: Included taper angle in degrees (tapered ball-nose).
        taper_diameter: Diameter at the top of the taper (tapered ball-nose).
        tip_diameter: Flat tip diameter (V-bit, chamfer); 0 for a sharp tip.

    Returns:
        An ``ocl`` cutter object, or *None* if the tool type is not
        supported.
    """
    ocl = _get_ocl()
    shape_class = ToolBitShape.get_subclass_by_name(tool_type or "")
    cutter_name = None
    if shape_class is not None:
        cutter_name = _OCL_CUTTER.get(shape_class.name)
        if cutter_name is None and is_ball_end(shape_class):
            cutter_name = "BallCutter"

    if cutter_name is None:
        Path.Log.error("Unsupported tool type '{}' for OCL cutter creation.".format(tool_type))
        return None

    if diameter <= 0:
        Path.Log.error("Tool diameter must be positive, got {}".format(diameter))
        return None

    if cutter_name == "CylCutter":
        if edge_height <= 0:
            Path.Log.warning(
                f"The cutting edge height for this tool is set to {edge_height}. Using the tool's diameter as a fallback height."
            )
            edge_height = diameter
        return ocl.CylCutter(diameter, edge_height + length_offset)

    elif cutter_name == "BallCutter":
        if edge_height <= 0:
            edge_height = diameter / 2.0
        return ocl.BallCutter(diameter, edge_height + length_offset)

    elif cutter_name == "BullCutter":
        if edge_height <= 0:
            Path.Log.warning(
                f"The cutting edge height for this Bull-nose tool is set to {edge_height}. Using the tool's diameter as a fallback height."
            )
            edge_height = diameter
        # OCL BullCutter(diameter, minor_radius, length)
        # minor_radius = diameter/2 - flat_radius
        minor_radius = diameter / 2.0 - flat_radius
        if minor_radius < 0:
            minor_radius = 0.0
        return ocl.BullCutter(diameter, minor_radius, edge_height + length_offset)

    elif cutter_name == "BallConeCutter":
        # OCL BallConeCutter(ball diameter, top diameter, half angle in radians):
        # the ball tip, then the taper up to its top diameter
        if 0 < taper_angle < 180 and taper_diameter > diameter:
            return ocl.BallConeCutter(diameter, taper_diameter, math.radians(taper_angle / 2.0))
        Path.Log.warning(
            "Tapered ball-nose without a valid taper angle and top diameter: "
            "modelled as a plain ball end mill, its taper is not checked."
        )
        if edge_height <= 0:
            edge_height = diameter / 2.0
        return ocl.BallCutter(diameter, edge_height + length_offset)

    elif cutter_name == "ConeCutter":
        if not 0 < edge_angle < 180:
            Path.Log.error(f"ConeCutter requires an edge_angle between 0 and 180, got {edge_angle}")
            return None
        half_angle = math.radians(edge_angle / 2.0)
        if tip_diameter > 0:
            if tip_diameter >= diameter:
                Path.Log.error(
                    f"Tip diameter {tip_diameter} must be smaller than the diameter {diameter}"
                )
                return None
            # OCL CylConeCutter(tip diameter, diameter, half angle in radians):
            # the flat tip, then the cone up to the diameter
            return ocl.CylConeCutter(tip_diameter, diameter, half_angle)
        # OCL ConeCutter(diameter, half angle in radians, length above the cone)
        return ocl.ConeCutter(diameter, half_angle, length_offset)

    return None


def make_ocl_operation(kind, stl, cutter, z=None):
    """An OCL drop cutter or waterline (kind: "PathDropCutter", "BatchDropCutter",
    "AdaptivePathDropCutter", "Waterline" or "AdaptiveWaterline") on this mesh
    and cutter.

    Giving it the mesh builds its search tree (0.5 s on a 56,000-triangle mesh):
    keep it to work on the same mesh again.
    """
    operation = getattr(_get_ocl(), kind)()
    operation.setSTL(stl)
    operation.setCutter(cutter)
    if z is not None:
        operation.setZ(z)
    return operation


# ---------------------------------------------------------------------------
# Contour order
# ---------------------------------------------------------------------------


def stack_by_wall(levels, side_tolerance):
    """
    Groups per-height contours into stacks, one per wall or island, top to
    bottom (Waterline order and steep-wall passes, "Wall" order).

    A loop continues the stack whose loop one height up has the most similar
    bounding box: on a drafted wall the box shifts only by about the step
    down times the draft, while another wall's box differs by much more. All
    four box sides are compared, so a boss inside a pocket (nested boxes) is
    not mistaken for the pocket wall. Each stack takes at most one loop per
    height; a loop with no box within side_tolerance on every side starts a
    new stack.

    Args:
        levels (list): Per height, top to bottom, a list of loops.
        side_tolerance (float): Largest shift of any box side between heights.

    Returns:
        list: Stacks, each a list of loops in height order.
    """

    def box(loop):
        xs, ys = [p[0] for p in loop], [p[1] for p in loop]
        return (min(xs), min(ys), max(xs), max(ys))

    stacks = []  # [loops, boxes, index of the last height]
    for index, loops in enumerate(levels):
        boxes = [box(loop) for loop in loops]
        open_stacks = [st for st in stacks if st[2] == index - 1]

        # Every pairing of a loop with a stack that ended one height up, best first.
        candidates = []
        for li, bb in enumerate(boxes):
            for si, stack in enumerate(open_stacks):
                shift = max(abs(bb[k] - stack[1][-1][k]) for k in range(4))
                if shift <= side_tolerance:
                    candidates.append((shift, li, si))
        candidates.sort()

        # Each loop joins at most one stack, and each stack takes at most one loop.
        taken_loops, taken_stacks = set(), set()
        for _shift, li, si in candidates:
            if li in taken_loops or si in taken_stacks:
                continue
            taken_loops.add(li)
            taken_stacks.add(si)
            open_stacks[si][0].append(loops[li])
            open_stacks[si][1].append(boxes[li])
            open_stacks[si][2] = index

        # The loops left over start stacks of their own.
        for li, loop in enumerate(loops):
            if li not in taken_loops:
                stacks.append([[loop], [boxes[li]], index])
    return [st[0] for st in stacks]


# ---------------------------------------------------------------------------
# Shared face checks
# ---------------------------------------------------------------------------


def xy_box(bound_box, margin=0.0):
    """
    The XY extent of bound_box grown by margin, with an unbounded Z range, so
    BoundBox.intersect() and isInside() compare X and Y only.
    """
    return FreeCAD.BoundBox(
        bound_box.XMin - margin,
        bound_box.YMin - margin,
        -math.inf,
        bound_box.XMax + margin,
        bound_box.YMax + margin,
        math.inf,
    )


def _is_triangulated_mesh(faces, sample_size=75, threshold=0.50):
    """
    Heuristically detects whether `faces` come from a mesh-to-shape
    conversion, as opposed to a genuine CAD/BRep model.

    A bare "exactly 3 edges" test isn't enough — plenty of legitimate
    BRep faces on curved/circular parts (a conical wedge, a fillet
    blend, a trimmed cylindrical face) are also bounded by 3 edges while
    remaining curved. A genuine mesh-derived triangle is additionally
    *planar*.

    Args:
        faces (list): Part.Face objects to sample.
        sample_size (int): Maximum number of faces to sample.
        threshold (float): Fraction of sampled faces that must look like
            mesh triangles for the whole set to be flagged as triangulated.

    Returns:
        bool: True if the sampled faces look like a mesh-to-shape conversion.
    """
    if not faces:
        return False

    sample = faces[: min(sample_size, len(faces))]

    def _looks_like_mesh_triangle(face):
        if len(face.Edges) == 3:

            try:
                if isinstance(face.Surface, Part.Plane):
                    return True
            except Exception:
                return False

        return False

    triangle_count = sum(1 for f in sample if _looks_like_mesh_triangle(f))
    return len(sample) > 0 and (triangle_count / len(sample)) > threshold


# ---------------------------------------------------------------------------
# Filter vertical faces
# ---------------------------------------------------------------------------


def _is_vertical(face, tolerance=0.0005):
    """True for a face with no XY footprint (a wall parallel to the tool axis).

    Decided from the surface definition, not from one sampled normal: a
    curved face can have a horizontal normal at its middle (a fillet lying
    along X) and still have area in XY.

        Plane                       normal horizontal
        Cylinder                    axis vertical: every ruling runs along Z
        Extrusion                   extrusion direction vertical
        B-spline / Bezier           horizontal normals over a 3x3 UV grid
        Anything else               never a full wall (cone, sphere, torus...)
    """
    try:
        surf = face.Surface
    except Exception:
        return False
    if isinstance(surf, Part.Plane):
        return abs(surf.Axis.z) < tolerance
    if isinstance(surf, Part.Cylinder):
        return math.hypot(*surf.Axis[0:2]) < tolerance
    if isinstance(surf, Part.SurfaceOfExtrusion):
        return math.hypot(*surf.Direction[0:2]) < tolerance
    if isinstance(surf, (Part.BSplineSurface, Part.BezierSurface)):
        try:
            u1, u2, v1, v2 = face.ParameterRange
            for fu in (0.1, 0.5, 0.9):
                for fv in (0.1, 0.5, 0.9):
                    n = face.normalAt(u1 + (u2 - u1) * fu, v1 + (v2 - v1) * fv)
                    if abs(n.z) >= tolerance:
                        return False
            return True
        except Exception:
            return False
    return False


def _filter_vertical(model_faces, tolerance=0.0005):
    """Removes vertical faces (walls parallel to the tool axis) from a list of
    Part.Face objects. They have no XY footprint, so they add nothing to the
    mesh but triangles. See _is_vertical() for how a wall is recognised.

    Args:
        model_faces (list): A list of Part.Face objects to be filtered.
        tolerance (float, optional): How far from vertical a wall may be
            (Z component of its normal / horizontal component of its axis).
            Defaults to 0.0005.

    Returns:
        list: A new list of Part.Face objects with the vertical faces
            excluded. Returns the original list if filtering would result
            in an empty list.
    """
    filtered = [face for face in model_faces if not _is_vertical(face, tolerance)]
    return filtered if filtered else model_faces
