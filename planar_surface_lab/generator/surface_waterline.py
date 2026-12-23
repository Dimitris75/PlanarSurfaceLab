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

"""Waterline (constant-Z contour) generation using OpenCamLib.

Wraps OCL's Waterline (push-cutter + Weave) and AdaptiveWaterline
algorithms.  Also provides a fallback slice-based waterline using
FreeCAD's shape.slice() for when OCL is not available.
"""

import Path
import time
import math

__title__ = "Surface Waterline Generator"
__author__ = "sliptonic (Brad Collette)"
__url__ = "https://www.freecad.org"

if False:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())


from .surface_common import make_ocl_operation, stack_by_wall

# ---------------------------------------------------------------------------
# OCL Waterline (push-cutter + Weave)
# ---------------------------------------------------------------------------


def waterline(stl, cutter, sampling, z, threads=None, timer=None):
    """Run OCL Waterline (push-cutter + Weave) at a single Z-height.

    This is the primary waterline algorithm.  It uses BatchPushCutter
    internally to push the cutter along X and Y fibers, then builds
    a Weave graph and extracts loops via face-traversal.

    This replaces the ~400-line custom topo-map code in the old
    Waterline.py "OCL Dropcutter" mode.

    Args:
        stl: ``ocl.STLSurf`` mesh.
        cutter: OCL cutter object.
        sampling: Fiber spacing (mm).
        z: Z-height for this waterline slice.
        threads: Number of OpenMP threads (*None* = auto-detect).
        timer: Optional ``timer(stage_name, elapsed_seconds)`` callback.

    Returns:
        List of loops.  Each loop is a list of ``(x, y, z)`` tuples.
    """
    wl = make_ocl_operation("Waterline", stl, cutter, z)
    wl.setSampling(sampling)

    if threads is not None and threads > 0:
        wl.setThreads(threads)

    t0 = time.time()
    wl.run()
    t1 = time.time()

    if timer:
        timer("waterline_z{:.3f}".format(z), t1 - t0)

    raw_loops = wl.getLoops()
    loops = []
    for raw_loop in raw_loops:
        loop = [(pt.x, pt.y, pt.z) for pt in raw_loop]
        loops.append(loop)

    Path.Log.debug("waterline z={:.3f}: {} loops in {:.3f}s".format(z, len(loops), t1 - t0))

    return loops


# ---------------------------------------------------------------------------
# OCL AdaptiveWaterline
# ---------------------------------------------------------------------------


def adaptive_waterline(stl, cutter, sampling, min_sampling, z, threads=None, timer=None):
    """Run OCL AdaptiveWaterline at a single Z-height.

    Adaptive-sampling variant that refines fiber density where the
    contour changes rapidly.  Better quality than fixed-sampling
    Waterline but potentially slower.

    Args:
        stl: ``ocl.STLSurf`` mesh.
        cutter: OCL cutter object.
        sampling: Base fiber spacing (mm).
        z: Z-height for this waterline slice.
        min_sampling: Minimum sampling interval for adaptive refinement.
        threads: Number of OpenMP threads.
        timer: Optional callback.

    Returns:
        List of loops.  Each loop is a list of ``(x, y, z)`` tuples.
    """
    awl = make_ocl_operation("AdaptiveWaterline", stl, cutter, z)
    awl.setSampling(sampling)
    awl.setMinSampling(min_sampling)

    if threads is not None and threads > 0:
        awl.setThreads(threads)

    t0 = time.time()
    awl.run()
    t1 = time.time()

    if timer:
        timer("adaptive_waterline_z{:.3f}".format(z), t1 - t0)

    raw_loops = awl.getLoops()
    loops = []
    for raw_loop in raw_loops:
        loop = [(pt.x, pt.y, pt.z) for pt in raw_loop]
        loops.append(loop)

    Path.Log.debug(
        "adaptive_waterline z={:.3f}: {} loops in {:.3f}s".format(z, len(loops), t1 - t0)
    )

    return loops


# ---------------------------------------------------------------------------
# Multi-height waterline stack
# ---------------------------------------------------------------------------


def waterline_stack(
    stl,
    cutter,
    sampling,
    min_sampling,
    min_z,
    max_z,
    step_down,
    adaptive=False,
    depth_offset=0.0,
    threads=None,
    timer=None,
):
    """Generate waterline contours at multiple Z-heights.

    Convenience function that calls :func:`waterline` or
    :func:`adaptive_waterline` at each Z-level from *max_z* down to
    *min_z* in *step_down* increments.

    Args:
        stl: ``ocl.STLSurf`` mesh.
        cutter: OCL cutter object.
        sampling: Fiber spacing (mm).
        min_sampling: Minimum sampling for adaptive mode.
        min_z: Final depth (lowest Z).
        max_z: Start depth (highest Z).
        step_down: Step-down increment between layers.
        adaptive: If True, use AdaptiveWaterline.
        threads: OpenMP thread count.
        depth_offset: Z offset applied to all output points.
        timer: Optional callback.

    Returns:
        Ordered dict mapping ``z_height`` -> list of loops.
        Each loop is a list of ``(x, y, z)`` tuples.
    """
    from collections import OrderedDict

    # Add a small epsilon to the slicing Z-level to avoid Z-fighting
    # with simplified planar meshes.
    epsilon = 0.001

    # Compute Z-heights from max_z down to min_z
    z_heights = []
    z = max_z
    while z >= min_z - 1e-6:
        z_heights.append(z)
        z -= step_down

    # Ensure min_z is included
    if z_heights and abs(z_heights[-1] - min_z) > 1e-6:
        z_heights.append(min_z)

    result = OrderedDict()

    t0 = time.time()

    for z in z_heights:
        zh = z + epsilon
        if adaptive:
            loops = adaptive_waterline(
                stl,
                cutter,
                sampling,
                min_sampling,
                zh,
                threads=threads,
                timer=timer,
            )
        else:
            loops = waterline(
                stl,
                cutter,
                sampling,
                zh,
                threads=threads,
                timer=timer,
            )

        if not loops:
            Path.Log.debug("waterline_stack: no loops at z={:.3f}, skipping".format(zh))
            continue

        # Apply depth offset
        if abs(depth_offset) > 1e-9:
            offset_loops = []
            for loop in loops:
                offset_loops.append([(pt[0], pt[1], pt[2] + depth_offset) for pt in loop])
            result[zh] = offset_loops
        else:
            result[zh] = loops

    t1 = time.time()
    if timer:
        timer("waterline_stack_total", t1 - t0)

    Path.Log.debug(
        "waterline_stack: {} heights, {} total loops in {:.3f}s".format(
            len(z_heights),
            sum(len(v) for v in result.values()),
            t1 - t0,
        )
    )

    return result


# ---------------------------------------------------------------------------
# G-code generation from waterline data
# ---------------------------------------------------------------------------


def _reorient_loop_start(loop, start_pt):
    """
    Cycles a raw list of (x,y,z) points so the first point is closest
    to the given start_pt (x, y).
    """
    if not loop or not start_pt:
        return loop

    min_dist = float("inf")
    closest_idx = 0

    for i, pt in enumerate(loop):
        dist = math.hypot(pt[0] - start_pt[0], pt[1] - start_pt[1])
        if dist < min_dist:
            min_dist = dist
            closest_idx = i

    if closest_idx == 0:
        return loop

    # Cycle the list
    return loop[closest_idx:] + loop[:closest_idx]


def _pop_nearest_loop(remaining, tool_xy, open_ids=()):
    """
    Removes and returns the contour nearest to the tool, or the first one
    before the first cut (tool_xy None). A loop can be entered at any of its
    points; an open chain (its id in open_ids) only at its start.
    """
    if not tool_xy:
        return remaining.pop(0)

    best_idx = 0
    best_dist = float("inf")
    for i, loop in enumerate(remaining):
        for pt in loop[:1] if id(loop) in open_ids else loop:
            d = math.hypot(pt[0] - tool_xy[0], pt[1] - tool_xy[1])
            if d < best_dist:
                best_dist = d
                best_idx = i
    return remaining.pop(best_idx)


def _pop_nearest_stack(stacks, tool_xy, open_ids=()):
    """Removes and returns the stack whose top contour is nearest to the tool."""
    tops = [stack[0] for stack in stacks]
    top = _pop_nearest_loop(tops, tool_xy, open_ids)
    stack = next(st for st in stacks if st[0] is top)
    stacks.remove(stack)
    return stack


def _order_loops(waterline_data, cut_climb, order="Level", wall_tolerance=0.0, open_data=None):
    """
    Puts every loop and open chain in cutting order, ready to cut.

    "Level" cuts every loop at one height before stepping down, nearest loop
    first from where the previous one ended. "Wall" groups the loops into one
    stack per wall or island (stack_by_wall) and cuts each stack top to
    bottom, nearest stack first, so the tool does not jump between islands at
    every height.

    Each loop gets its seam at the point nearest to the tool, its first point
    repeated at the end, and is reversed for climb. An open chain (a loop
    trimmed by the boundary) keeps its loop's direction, reversed for climb,
    is entered at its start and never closed.

    Args:
        waterline_data (dict): z_height -> loops of (x, y, z), top to bottom.
        cut_climb (bool): Reverse the loops for climb cutting.
        order (str): "Level" or "Wall".
        wall_tolerance (float): "Wall" only: the largest shift of a loop's
            bounding box between heights that still counts as the same wall.
        open_data (dict, optional): z_height -> open chains of (x, y, z).

    Returns:
        list: Contours of (x, y, z), in cutting order.
    """
    ordered = []
    tool_xy = None
    open_data = open_data or {}
    open_ids = set()

    def emit(loop):
        nonlocal tool_xy
        if id(loop) in open_ids:
            pts = list(loop)  # Already oriented
        else:
            # Seam next to the tool, closed, reversed for climb
            pts = list(_reorient_loop_start(loop, tool_xy) if tool_xy else loop)
            if math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) > 1e-5:
                pts.append(pts[0])
            if cut_climb:
                pts.reverse()
        ordered.append(pts)
        tool_xy = (pts[-1][0], pts[-1][1])

    # Heights top to bottom; open chains join the loops of their height
    heights = list(waterline_data)
    if open_data:
        heights = sorted(set(heights) | set(open_data), reverse=True)
    levels = []
    for z in heights:
        level = list(waterline_data.get(z, []))
        for chain in open_data.get(z, []):
            chain = list(reversed(chain)) if cut_climb else list(chain)
            open_ids.add(id(chain))
            level.append(chain)
        levels.append(level)

    if order == "Wall":
        # The nearest stack's top contour first, then the stack top to bottom.
        stacks = stack_by_wall(levels, wall_tolerance)
        while stacks:
            stack = _pop_nearest_stack(stacks, tool_xy, open_ids)
            for loop in stack:
                emit(loop)
        return ordered

    for remaining in levels:
        while remaining:
            emit(_pop_nearest_loop(remaining, tool_xy, open_ids))
    return ordered


def _extend_overlap(pts, overlap):
    """
    Continues a closed loop past its seam, so the seam leaves no witness mark.

    The loop is followed again from its start for ``overlap`` mm (XY length);
    the last added point is interpolated (X, Y and Z) on the segment where that
    length is reached.

    Args:
        pts (list): (x, y, z) tuples of a closed loop whose first point is
            repeated at the end (pts[0] == pts[-1]).
        overlap (float): Distance to run past the seam, in mm.

    Returns:
        list: pts followed by the overlap points. pts unchanged (same object)
            when overlap <= 0 or the loop has fewer than three points. When the
            loop is shorter than overlap, it is run once more in full.
    """
    if overlap <= 0.0 or len(pts) < 3:
        return pts
    out, walked = list(pts), 0.0
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg <= 1e-9:
            continue
        if walked + seg >= overlap:
            t = (overlap - walked) / seg
            out.append(tuple(a[k] + (b[k] - a[k]) * t for k in range(3)))
            return out
        out.append(b)
        walked += seg
    return out


def _make_lead_attempt(leads):
    """
    Builds the lead-arc function for the Smart Lead-In/Lead-Out settings.

    The contours carry the Depth Offset already (waterline_stack), but the
    leads must be probed in the model frame, against the safe STL. The
    returned function takes the offset out of the points, hands it to
    surface_postprocess._attempt_lead_arc (which adds it back to the moves it
    emits) and puts it back on the returned end point.

    Args:
        leads (dict): Lead settings (see waterline_to_gcode), or None.

    Returns:
        callable or None: f(points, is_lead_in) -> (commands, point), where
            point is the lead's far end (the start of a lead-in, the end of a
            lead-out) or None when no arc fits. None when leads is falsy.
    """
    if not leads:
        return None

    from .surface_postprocess import _attempt_lead_arc

    lead_dz = leads.get("depth_offset", 0.0)

    def attempt(pts, is_lead_in):
        base = [(p[0], p[1], p[2] - lead_dz) for p in pts]
        cmds, point = _attempt_lead_arc(
            base,
            leads["safe_prober"],
            leads["cutter"],
            leads["lead_feed"],
            leads["lift_lead_z"],
            is_lead_in=is_lead_in,
            depth_offset=lead_dz,
        )
        if point is not None:
            point = (point[0], point[1], point[2] + lead_dz)
        return cmds, point

    return attempt


def waterline_to_gcode(
    waterline_data,
    horiz_feed,
    vert_feed,
    horiz_rapid,
    vert_rapid,
    safe_z,
    clearance_z,
    cut_climb=False,
    order="Level",
    wall_tolerance=0.0,
    open_data=None,
    leads=None,
):
    """Convert waterline contour data to ``Path.Command`` list.

    Handles single-pass and multi-pass layer modes, climb/conventional
    cut direction, and features a TSP optimizer to sort loops and align
    start seams.

    Includes Smart Retraction logic: Tool will stay engaged in the material
    between loops if the next starting coordinate is microscopic or vertical.

    Args:
        waterline_data: Ordered dict from :func:`waterline_stack` or
                        :func:`slice_waterline`.  Maps z_height -> list
                        of loops, where each loop is a list of
                        ``(x, y, z)`` tuples.
        horiz_feed: Horizontal feed rate (mm/min).
        vert_rapid: Vertical rapid feed rate (mm/min).
        horiz_rapid: Horizontal rapid feed rate (mm/min).
        safe_z: Safe height for travel moves.
        clearance_z: Clearance height.
        cut_climb: If True, reverse loop direction for climb cutting.
        order: "Level" (all loops at one height first) or "Wall" (each wall or
            island top to bottom first), see _order_loops.
        wall_tolerance: "Wall" only, see _order_loops.
        open_data: Optional z_height -> open chains (loops trimmed by a
            boundary), cut from end to end, see _order_loops.
        leads: Optional Smart Lead-In/Lead-Out settings (see
            surface_postprocess._attempt_lead_arc): ``safe_prober``,
            ``cutter``, ``lead_feed``, ``lift_lead_z``, ``overlap`` and
            ``depth_offset``. Every contour the tool reaches or leaves is
            entered and left on a tangent arc when the safe mesh allows it
            (straight plunge / retreat otherwise); none between stacked loops
            the tool stays down for. A closed loop the tool leaves runs
            ``overlap`` mm past its seam first, so the seam leaves no mark.

    Returns:
        List of ``Path.Command``.
    """
    commands = []
    commands.append(Path.Command("G0", {"Z": clearance_z, "F": vert_rapid}))

    current_tool_pos = None
    is_retracted = True  # Tracks if the tool is currently safely above the material

    # Tolerance (mm) to determine if the next loop starts at the exact same location
    STAY_DOWN_TOLERANCE = 0.01

    contours = _order_loops(waterline_data, cut_climb, order, wall_tolerance, open_data)
    attempt_lead = _make_lead_attempt(leads)

    # Each loop in cutting order: travel to it (or stay down), then cut it.
    for idx, pts in enumerate(contours):
        first = pts[0]

        # Smart retraction and transit
        if current_tool_pos:
            dist = math.hypot(first[0] - current_tool_pos[0], first[1] - current_tool_pos[1])
        else:
            dist = float("inf")
        stays_down = dist <= STAY_DOWN_TOLERANCE

        # The tool leaves this loop (lead-out, retract) unless the next one
        # starts right where it ends
        leaving = True
        if idx + 1 < len(contours):
            nxt = contours[idx + 1][0]
            leaving = math.hypot(nxt[0] - pts[-1][0], nxt[1] - pts[-1][1]) > STAY_DOWN_TOLERANCE

        # Lead-in arc, unless the tool stays down from the previous loop
        lead_in_cmds, lead_start = [], None
        if attempt_lead and not stays_down:
            lead_in_cmds, lead_start = attempt_lead(pts, True)
        entry = lead_start or first

        # Only retract and rapid if the tool is moving to a new XY location
        if not stays_down:
            if not is_retracted:
                commands.append(Path.Command("G0", {"Z": safe_z, "F": vert_rapid}))
                is_retracted = True

            commands.append(Path.Command("G0", {"X": entry[0], "Y": entry[1], "F": horiz_rapid}))

        cut_pts = pts
        if lead_start:
            # Down to the arc's start, then along the arc onto the loop
            commands.append(
                Path.Command(
                    "G1",
                    {"X": entry[0], "Y": entry[1], "Z": entry[2], "F": vert_feed},
                )
            )
            commands.extend(lead_in_cmds)
            cut_pts = pts[1:]

        # A closed loop the tool leaves runs past its seam
        closed = len(pts) > 2 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-9
        if attempt_lead and closed and leaving:
            extended = _extend_overlap(pts, leads["overlap"])
            cut_pts = cut_pts + extended[len(pts) :]
            pts = extended

        # Cut the loop
        for i, pt in enumerate(cut_pts):
            # If we stayed down, this first command acts as a vertical G1 plunge to the new Z-depth
            feed = vert_feed if i == 0 and not lead_start else horiz_feed
            commands.append(
                Path.Command(
                    "G1",
                    {"X": pt[0], "Y": pt[1], "Z": pt[2], "F": feed},
                )
            )

        # Where the tool is now
        current_tool_pos = (pts[-1][0], pts[-1][1])
        is_retracted = False  # The tool is now down in the material

        # Lead-out arc, unless the next loop starts right here
        if attempt_lead and leaving:
            lead_out_cmds, lead_end = attempt_lead(pts, False)
            if lead_end:
                commands.extend(lead_out_cmds)
                current_tool_pos = (lead_end[0], lead_end[1])

    # Final retract
    if not is_retracted:
        commands.append(Path.Command("G0", {"Z": safe_z, "F": vert_rapid}))

    return commands
