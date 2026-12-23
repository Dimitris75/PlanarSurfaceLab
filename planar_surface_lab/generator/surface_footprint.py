# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2026 Dimitrios Pana <dimitriospana75@gmail.com>
# SPDX-FileNotice: Derived from the FreeCAD project.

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


"""Flat footprints of faces for the Planar Surface strategies.

A face's footprint is the area it covers seen from above, laid flat at
Z = 0. It is built from the face's own B-rep data, not by Path.Area's
projection (hidden-line removal) and wire joining, which fail on seam
blends, multi-face selections and self-overlapping faces:

- A face whose normal never crosses horizontal (tops, floors, fillets,
  domes, cones, most B-splines) projects one-to-one: its boundary loops,
  laid flat, bound the footprint exactly. Seam and degenerated edges are
  left out, and each loop is chained into one polygon.
- A vertical face covers no area.
- A face that folds over (a lying round bar, a ball, a helix) is
  tessellated, split into its up- and down-facing patches, and each patch
  reduced to its boundary loops, which may cross each other seen from
  above (a helix's coils).

The loops are unioned with Clipper (libarea's area module), whose fill
rules settle holes and crossing loops. Path.Area only offsets the result
and fits its arcs.

Pure geometry: no FreeCAD document access.
"""

import math

import area
import numpy as np

import FreeCAD
import Part
import Path

__title__ = "Surface Footprint Generator"
__url__ = "https://www.freecad.org"

if False:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())

V = FreeCAD.Vector

# A normal whose Z is below this counts as horizontal (a vertical face).
NORMAL_Z_TOLERANCE = 1e-6

# Flat points closer than this are one point.
MERGE_TOLERANCE = 1e-4

# Loop ends this close are joined when chaining a face's edges.
CHAIN_TOLERANCE = 1e-3


# ---------------------------------------------------------------------------
# Face classification
# ---------------------------------------------------------------------------


def facing(face, samples=6):
    """
    How a face covers the XY plane: "vertical" (no area), "monotone" (its
    normal never crosses horizontal, so it projects one-to-one) or "fold".

    Normals are sampled on a grid over the trimmed face and along its edges
    (face.normalAt, which follows the face's orientation).
    """
    surface = face.Surface
    if isinstance(surface, Part.Plane):
        u0, u1, v0, v1 = face.ParameterRange
        nz = face.normalAt((u0 + u1) / 2.0, (v0 + v1) / 2.0).z
        return "vertical" if abs(nz) < NORMAL_Z_TOLERANCE else "monotone"

    nzs = []
    u0, u1, v0, v1 = face.ParameterRange
    for i in range(samples):
        u = u0 + (u1 - u0) * (i + 0.5) / samples
        for j in range(samples):
            v = v0 + (v1 - v0) * (j + 0.5) / samples
            try:
                if face.isPartOfDomain(u, v):
                    nzs.append(face.normalAt(u, v).z)
            except Part.OCCError:
                pass
    for edge in face.Edges:
        if edge.Degenerated:
            continue
        # Points along the edge, read from its curve on the face (pcurve),
        # which is far cheaper than projecting 3D points onto the surface.
        try:
            curve, first, last = face.curveOnSurface(edge)
            uvs = [curve.value(first + (last - first) * k / 4.0) for k in range(5)]
            nzs.extend(face.normalAt(uv.x, uv.y).z for uv in uvs)
        except (Part.OCCError, TypeError):
            for point in edge.discretize(5):
                try:
                    nzs.append(face.normalAt(*surface.parameter(point)).z)
                except Part.OCCError:
                    pass
    if not nzs:
        return "fold"
    lo, hi = min(nzs), max(nzs)
    if abs(lo) < NORMAL_Z_TOLERANCE and abs(hi) < NORMAL_Z_TOLERANCE:
        return "vertical"
    if lo >= -NORMAL_Z_TOLERANCE or hi <= NORMAL_Z_TOLERANCE:
        return "monotone"
    return "fold"


# ---------------------------------------------------------------------------
# Flat polygons
# ---------------------------------------------------------------------------


def _near(a, b, tolerance):
    return abs(a[0] - b[0]) <= tolerance and abs(a[1] - b[1]) <= tolerance


def _flat_points(edge, deflection):
    """An edge's points laid flat, (x, y), within deflection."""
    try:
        points = edge.discretize(Deflection=deflection)
    except Part.OCCError:
        points = edge.discretize(50)
    return [(p.x, p.y) for p in points]


def _chain_loops(pieces):
    """
    Chains flat point lists end to end (reversing them as needed) into closed
    loops. Returns (loops, closed): closed is False when a chain stays open.
    """
    pieces = [p for p in pieces if len(p) >= 2]
    loops = []
    while pieces:
        chain = list(pieces.pop(0))
        grown = True
        while grown and not _near(chain[0], chain[-1], CHAIN_TOLERANCE):
            grown = False
            for k, piece in enumerate(pieces):
                if _near(chain[-1], piece[0], CHAIN_TOLERANCE):
                    chain.extend(piece[1:])
                elif _near(chain[-1], piece[-1], CHAIN_TOLERANCE):
                    chain.extend(reversed(piece[:-1]))
                else:
                    continue
                pieces.pop(k)
                grown = True
                break
        if not _near(chain[0], chain[-1], CHAIN_TOLERANCE):
            return loops, False
        loops.append(chain[:-1])
    return loops, True


def _clipper_loop(points):
    """A closed Clipper curve through flat points [(x, y), ...]."""
    curve = area.Curve()
    for x, y in points + points[:1]:
        curve.append(area.Point(x, y))
    return curve


def _union_loops(loops, fill):
    """
    The region covered by flat loops (Clipper), as an area.Area.

    fill decides which areas count as covered: EvenOdd makes nested loops
    holes whatever their direction; NonZero covers wherever the loops wind,
    so counter-clockwise loops add up even where they cross.
    """
    loose = area.Area()
    for loop in loops:
        if len(loop) >= 3:
            loose.append(_clipper_loop(loop))
    region = area.Area()
    region.Union(loose, fill)
    return region


def _flat_faces(region):
    """A Clipper region as flat Part faces at Z = 0, nested loops becoming holes."""
    wires = []
    for curve in region.getCurves():
        points = [V(v.p.x, v.p.y, 0.0) for v in curve.getVertices()]
        if len(points) < 3:
            continue
        if (points[0] - points[-1]).Length > MERGE_TOLERANCE:
            points.append(points[0])
        wires.append(Part.makePolygon(points))
    if not wires:
        return []
    try:
        return Part.makeFace(wires, "Part::FaceMakerBullseye").Faces
    except Part.OCCError as e:
        Path.Log.debug(f"surface_footprint: no face from {len(wires)} loop(s) ({e}).")
        return []


# ---------------------------------------------------------------------------
# Footprints
# ---------------------------------------------------------------------------


def _flat_edge(edge):
    """
    The edge laid flat at Z = 0, exactly: a line stays a line, a circle in a
    horizontal plane stays a circle, and any other curve becomes a B-spline
    whose control points are laid flat (projecting a NURBS curve onto a plane
    is exact). None when nothing is left in XY (a vertical edge).
    """
    curve = edge.Curve
    first, last = edge.FirstParameter, edge.LastParameter
    if isinstance(curve, Part.Line):
        a, b = edge.Vertexes[0].Point, edge.Vertexes[-1].Point
        if math.hypot(b.x - a.x, b.y - a.y) <= MERGE_TOLERANCE:
            return None
        return Part.makeLine(V(a.x, a.y, 0.0), V(b.x, b.y, 0.0))
    if isinstance(curve, Part.Circle) and abs(abs(curve.Axis.z) - 1.0) < 1e-9:
        flat = edge.copy()
        flat.translate(V(0.0, 0.0, -curve.Center.z))
        return flat
    spline = curve.toBSpline(first, last)
    for i, pole in enumerate(spline.getPoles(), start=1):
        spline.setPole(i, V(pole.x, pole.y, 0.0), spline.getWeight(i))
    flat = spline.toShape()
    if flat.BoundBox.XLength <= MERGE_TOLERANCE and flat.BoundBox.YLength <= MERGE_TOLERANCE:
        return None
    return flat


def _end_points(edge):
    a, b = edge.Vertexes[0].Point, edge.Vertexes[-1].Point
    return (a.x, a.y), (b.x, b.y)


def _chain_edges(edges):
    """
    Chains flat edges end to end within CHAIN_TOLERANCE into closed loops of
    (edge, reversed) pairs. None when a chain stays open.
    """
    pieces = [(e, *_end_points(e)) for e in edges]
    loops = []
    while pieces:
        edge, start, end = pieces.pop(0)
        if edge.isClosed():
            loops.append([(edge, False)])
            continue
        loop, head = [(edge, False)], end
        while not _near(head, start, CHAIN_TOLERANCE):
            for k, (e, a, b) in enumerate(pieces):
                if _near(head, a, CHAIN_TOLERANCE):
                    loop.append((e, False))
                    head = b
                elif _near(head, b, CHAIN_TOLERANCE):
                    loop.append((e, True))
                    head = a
                else:
                    continue
                pieces.pop(k)
                break
            else:
                return None
        loops.append(loop)
    return loops


def _snapped(edge, start, end):
    """The flat edge redrawn to run exactly from start to end (each within
    CHAIN_TOLERANCE of its own ends): lines and arcs keep their type."""
    p, q = V(start[0], start[1], 0.0), V(end[0], end[1], 0.0)
    curve = edge.Curve
    if isinstance(curve, Part.Line):
        return Part.makeLine(p, q)
    mid = edge.valueAt((edge.FirstParameter + edge.LastParameter) / 2.0)
    if isinstance(curve, Part.Circle):
        return Part.Arc(p, V(mid.x, mid.y, 0.0), q).toShape()
    spline = curve.toBSpline(edge.FirstParameter, edge.LastParameter)
    count = spline.NbPoles
    a, b = _end_points(edge)
    if _near(a, start, CHAIN_TOLERANCE) and _near(b, end, CHAIN_TOLERANCE):
        spline.setPole(1, p, spline.getWeight(1))
        spline.setPole(count, q, spline.getWeight(count))
    else:
        spline.setPole(1, q, spline.getWeight(1))
        spline.setPole(count, p, spline.getWeight(count))
    return spline.toShape()


def _loop_footprint(face, deflection):
    """
    A monotone face's footprint: its boundary loops laid flat. Seam and
    degenerated edges are left out; vertical edges collapse to a point and
    drop out of the chain. None when the loops do not close.

    Returns:
        list | None: Flat loops [(x, y), ...].
    """
    pieces = []
    for edge in face.Edges:
        if edge.Degenerated or edge.isSeam(face):
            continue
        points = _flat_points(edge, deflection)
        if all(_near(points[0], p, MERGE_TOLERANCE) for p in points):
            continue  # Vertical edge
        pieces.append(points)
    loops, closed = _chain_loops(pieces)
    return loops if closed else None


def _patch_loops(triangles, points):
    """
    The boundary loops of consistently oriented triangles: the directed
    edges whose reverse is not in the set, chained head to tail, laid flat.
    """
    directed = set()
    for a, b, c in triangles:
        directed.update(((a, b), (b, c), (c, a)))
    following = {}
    for a, b in directed:
        if (b, a) not in directed:
            following.setdefault(a, []).append(b)
    loops = []
    while following:
        start = next(iter(following))
        loop, k = [start], start
        while True:
            outs = following.get(k)
            if not outs:
                break
            n = outs.pop()
            if not outs:
                del following[k]
            if n == start:
                break
            loop.append(n)
            k = n
        if len(loop) >= 3:
            loops.append([(points[i].x, points[i].y) for i in loop])
    return loops


def _fold_loops(face, deflection):
    """
    A folding face's footprint as loops: the boundary loops of its up- and
    down-facing patches, each turned counter-clockwise like its triangles
    seen from above, for a NonZero union (see the module notes).
    """
    points, triangles = face.tessellate(deflection)
    up, down = [], []
    for t in triangles:
        p, q, r = points[t[0]], points[t[1]], points[t[2]]
        nz = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)
        if nz > 1e-12:
            up.append(t)
        elif nz < -1e-12:
            down.append(t)
    # A down-facing patch runs clockwise seen from above: its loops are reversed.
    return _patch_loops(up, points) + [l[::-1] for l in _patch_loops(down, points)]


def _face_region(face, kind, deflection):
    """The footprint of a face of the given facing() kind, as a Clipper
    region; None for a vertical face."""
    if kind == "vertical":
        return None
    if kind == "monotone":
        loops = _loop_footprint(face, deflection)
        if loops is not None:
            return _union_loops(loops, area.FillRule.EvenOdd)
        Path.Log.debug("surface_footprint: boundary loops did not close; tessellating.")
    return _union_loops(_fold_loops(face, deflection), area.FillRule.NonZero)


def face_footprint(face, deflection=0.01):
    """
    The face's footprint as flat faces at Z = 0 (empty for a vertical face).

    Args:
        face (Part.Face): The face.
        deflection (float): Largest deviation of the flat polygons from the
            face's curved edges (mm); points lie on the curves.

    Returns:
        list: Part.Face objects at Z = 0.
    """
    region = _face_region(face, facing(face), deflection)
    return _flat_faces(region) if region is not None else []


def grown_footprint(groups, deflection=0.01):
    """
    The union of faces' footprints, each group grown by its own offset
    (shrunk when negative), as flat faces at Z = 0, holes kept; [] when
    nothing is left.

    Unions and offsets run in Clipper, so round corners are real arcs.

    Args:
        groups (list): (faces, offset) pairs: Part.Face objects and their
            growth in mm.
        deflection (float): See face_footprint().

    Returns:
        list: Part.Face objects at Z = 0.
    """
    total = area.Area()
    for faces, offset in groups:
        loops = []
        for face in faces:
            region = _face_region(face, facing(face), deflection)
            if region is not None:
                loops.extend([(v.p.x, v.p.y) for v in c.getVertices()] for c in region.getCurves())
        if not loops:
            continue
        grown = _union_loops(loops, area.FillRule.NonZero)
        if offset:
            grown.Offset(offset)
        # Clipper's results are oriented (holes clockwise), so NonZero unions them
        for curve in grown.getCurves():
            total.append(curve)
    if total.num_curves() == 0:
        return []
    union = area.Area()
    union.Union(total, area.FillRule.NonZero)
    return _flat_faces(union)


def shadows_above(faces, heights, offset, deflection=0.01, tolerance=0.001):
    """
    For each height, the footprint of the faces reaching above it, grown by
    offset: what blocks a tool coming down from above to that height.

    Each face's footprint is built once and reused for every height.

    Args:
        faces (list): Part.Face objects (the whole model).
        heights (iterable): Z heights, in mm.
        offset (float): Growth, in mm (the tool radius).
        deflection (float): See face_footprint().
        tolerance (float): A face reaches above a height when its top is more
            than this above it.

    Returns:
        dict: height -> list of Part.Face objects at Z = 0 ([] when clear).
    """
    regions = []
    for face in faces:
        region = _face_region(face, facing(face), deflection)
        if region is not None:
            loops = [[(v.p.x, v.p.y) for v in c.getVertices()] for c in region.getCurves()]
            regions.append((face.BoundBox.ZMax, loops))

    shadows = {}
    for z in heights:
        loops = [loop for top, face_loops in regions if top > z + tolerance for loop in face_loops]
        if not loops:
            shadows[z] = []
            continue
        # Each face's loops come out of Clipper oriented, so NonZero unions them
        shadow = _union_loops(loops, area.FillRule.NonZero)
        if offset:
            shadow.Offset(offset)
        shadows[z] = _flat_faces(shadow)
    return shadows


def _flat_face_edges(face):
    """A monotone face's boundary edges laid flat exactly (see _flat_edge)."""
    edges = []
    for edge in face.Edges:
        if edge.Degenerated or edge.isSeam(face):
            continue
        flat = _flat_edge(edge)
        if flat is not None:
            edges.append(flat)
    return edges


def _near_polyline(points, qs, tolerance):
    """True when every point of qs (an m x 2 array) is within tolerance of the
    polyline through points (an n x 2 array)."""
    a, ab = points[:-1], points[1:] - points[:-1]
    # For each point (rows) and segment (columns): the nearest spot on the segment.
    t = ((qs[:, None, :] - a) * ab).sum(2) / np.maximum((ab**2).sum(1), 1e-18)
    nearest = a + np.clip(t, 0.0, 1.0)[:, :, None] * ab
    distance = np.sqrt(((nearest - qs[:, None, :]) ** 2).sum(2)).min(1)
    return bool((distance <= tolerance).all())


def _exact_loop(wire, flat_edges, tolerance):
    """
    The polygon loop rebuilt from the exact flat edges lying along it, or
    None when they do not close it.

    Edges of different faces can lie on the same curve seen from above (an
    upper and a lower face along one wall): only the longest of them is kept.
    """
    loop = [(v.Point.x, v.Point.y) for v in wire.OrderedVertexes]
    polygon = np.asarray(loop + loop[:1], float)
    along, kept, kept_low, kept_high = [], [], [], []
    for edge in sorted(flat_edges, key=lambda e: -e.Length):
        samples = np.asarray([(q.x, q.y) for q in edge.discretize(7)])
        if not _near_polyline(polygon, samples, tolerance):
            continue
        # Coincides with a longer edge already kept? Only one whose box,
        # grown by the tolerance, holds every sample can.
        if kept:
            low, high = samples.min(0) + tolerance, samples.max(0) - tolerance
            boxed = (np.asarray(kept_low) <= low).all(1) & (high <= np.asarray(kept_high)).all(1)
            if any(_near_polyline(kept[i], samples, tolerance) for i in np.flatnonzero(boxed)):
                continue
        along.append(edge)
        points = np.asarray([(q.x, q.y) for q in edge.discretize(Deflection=tolerance / 4.0)])
        kept.append(points)
        kept_low.append(points.min(0))
        kept_high.append(points.max(0))
    chains = _chain_edges(along) if along else None
    if not chains or len(chains) != 1:
        return None
    chain = chains[0]
    if len(chain) == 1 and chain[0][0].isClosed():
        exact = Part.Wire(chain[0][0])
    else:
        # Junction k joins the end of edge k-1 to the start of edge k
        ends = [_end_points(e)[::-1] if rev else _end_points(e) for e, rev in chain]
        junctions = [
            ((ends[k - 1][1][0] + ends[k][0][0]) / 2.0, (ends[k - 1][1][1] + ends[k][0][1]) / 2.0)
            for k in range(len(chain))
        ]
        exact = Part.Wire(
            [
                _snapped(e, junctions[k], junctions[(k + 1) % len(chain)])
                for k, (e, _r) in enumerate(chain)
            ]
        )
    if not exact.isClosed() or abs(exact.Length - wire.Length) > 0.01 * wire.Length:
        return None
    return exact


def _exact_regions(union, flat_edges, outline, tolerance):
    """
    The union's faces with each loop rebuilt from the exact flat edges along
    it (_exact_loop); a loop that cannot be rebuilt stays a polygon. Holes are
    dropped when outline.
    """
    faces = []
    for face in union.Faces:
        wires = [face.OuterWire] if outline else face.Wires
        rebuilt = [
            (_exact_loop(w, flat_edges, tolerance) if flat_edges else None) or w for w in wires
        ]
        try:
            faces.extend(Part.makeFace(rebuilt, "Part::FaceMakerBullseye").Faces)
        except Part.OCCError:
            faces.extend(Part.makeFace(wires, "Part::FaceMakerBullseye").Faces)
    return faces


def _offset_with_arcs(regions, offset):
    """
    The union of flat regions offset by offset, with arcs fitted (Path.Area);
    None when empty.

    A polygon boundary would carry thousands of short edges into every pocket,
    offset and G-code made from it. If arc fitting fails, it is retried
    without arcs.
    """

    def run(fit):
        engine = Path.Area()
        engine.setPlane(Part.makeCircle(2))
        for region in regions:
            engine.add(region)
        engine.setParams(Offset=offset, Fill=2, Coplanar=0, FitArcs=fit)
        return engine.getShape()

    try:
        shape = run(True)
    except Exception as e:
        Path.Log.debug(f"surface_footprint: arc fitting failed ({e}); plain polygons.")
        shape = run(False)
    return shape if shape and not shape.isNull() and shape.Faces else None


def footprint_boundary(faces, offset=0.0, outline=True, deflection=0.01):
    """
    The union of the faces' footprints, offset by offset.

    Args:
        faces (list): Part.Face objects.
        offset (float): Offset of the result (negative shrinks).
        outline (bool): Keep only the outer envelope (holes dropped).
        deflection (float): See face_footprint.

    The footprints are unioned as polygons (Clipper), then each loop of the
    union is rebuilt from the faces' edges laid flat exactly (lines, arcs,
    B-splines) that lie along it, and the offset is applied in one
    arc-fitting pass. Path.Area thus gets real curves, as it did from the
    projection, and the boundary carries arcs instead of thousands of short
    segments into every pocket, offset and G-code made from it.

    Returns:
        Part.Shape: Flat faces at Z = 0, or None when the faces cover no
            area (only vertical faces) or Path.Area fails (logged).
    """
    try:
        loops, flat_edges = [], []
        for face in faces:
            kind = facing(face)
            region = _face_region(face, kind, deflection)
            if region is None:
                continue
            # Each face's region comes out of Clipper oriented (holes
            # clockwise), so NonZero unions them all at once.
            loops.extend([(v.p.x, v.p.y) for v in c.getVertices()] for c in region.getCurves())
            if kind == "monotone":
                flat_edges.extend(_flat_face_edges(face))
        union = _flat_faces(_union_loops(loops, area.FillRule.NonZero))
        if not union:
            return None
        exact = _exact_regions(Part.makeCompound(union), flat_edges, outline, 2.0 * deflection)
        return _offset_with_arcs(exact, offset)
    except Exception as e:
        Path.Log.debug(f"footprint_boundary: failed ({e}).")
        return None
