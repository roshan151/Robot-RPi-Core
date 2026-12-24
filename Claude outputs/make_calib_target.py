#!/usr/bin/env python3
"""Camera + ToF calibration target, later the back of the charging dock: an AprilTag plate printed in black and
white filament, and the L-shaped stand it screws onto.

    pip install trimesh manifold3d lxml opencv-contrib-python
    python3 make_calib_target.py            # writes the files next to this script

Files
  apriltag36h11_id0_plate.3mf      the plate as two bodies in one file: "tag_white" and "tag_black" (assign a
                                   filament to each in Bambu Studio / Orca / PrusaSlicer); printed face up
  apriltag36h11_id0_white.stl      the same two bodies as separate STLs
  apriltag36h11_id0_black.stl
  calib_stand.stl                  the L stand, laid face down: the face on the bed (matte with a textured plate)

The tag: tag36h11, id 0, black square TAG_MM across (12.5 mm cells); the calibration code needs tag size = TAG_MM.
Everything below is in millimetres; change the numbers and run again.
"""
from pathlib import Path

import numpy as np

# ---- the tag plate
TAG_ID = 0
TAG_MM = 100.0            # the black square's edge (8 cells: black border + 6x6 data)
PLATE_MM = 150.0          # square plate: leaves a white quiet zone of 25 mm (2 cells) round the black square
PLATE_T = 3.0             # plate thickness
INLAY_T = 1.0             # black inlay depth, flush with the face (5 layers at 0.2 mm: fully opaque)
HOLE_D = 4.0              # screw holes (a printed 4.0 mm hole comes out ~3.8: M3 / #6 bolts; use 4.4 for M4)
HOLE_AT = 66.0            # hole centres at (+-HOLE_AT, +-HOLE_AT) from the plate centre: outside the quiet zone
# ---- the stand
FACE_W, FACE_H, FACE_T = 180.0, 200.0, 5.0
FOOT_D, FOOT_T = 100.0, 5.0
RIB_T, RIB_LEN = 6.0, 90.0          # two triangular ribs behind the face, at the sides
TAG_CENTRE_Z = 115.0      # plate centre above the floor (the plate spans 40-190 mm on the 200 mm face)
BASE_HOLES = [(-50.0, 70.0), (50.0, 70.0)]   # (x, y behind the face) in the foot: to fix it to the dock later
SEG = 48


def tag_bits(tag_id: int) -> np.ndarray:
    """8x8 cells of tag36h11 `tag_id`, 1 = black, row 0 the top (OpenCV's dictionary, the one the code detects)."""
    import cv2
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    return (cv2.aruco.generateImageMarker(d, tag_id, 8, borderBits=1) < 128).astype(int)


def build():
    from manifold3d import CrossSection, Manifold
    box = lambda x0, y0, z0, x1, y1, z1: Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])   # noqa: E731
    cyl = lambda x, y, z0, h, d: Manifold.cylinder(h, d / 2.0, d / 2.0, SEG).translate([x, y, z0])          # noqa: E731

    # ---- plate: centred on the origin, face up (z = PLATE_T is the face), x right, y up as seen by the camera
    bits, cell, half = tag_bits(TAG_ID), TAG_MM / 8.0, TAG_MM / 2.0
    black = Manifold()
    for r in range(8):
        for c in range(8):
            if bits[r, c]:
                x0, y1 = -half + c * cell, half - r * cell
                black += box(x0, y1 - cell, PLATE_T - INLAY_T, x0 + cell, y1, PLATE_T)
    # Where two black cells touch only at a corner (a checkerboard 2x2), the bodies would share one edge (not a
    # clean solid for the slicer): a 0.4 mm black square on that corner joins them; the tag still reads the same.
    e = 0.2
    for r in range(7):
        for c in range(7):
            q = bits[r:r + 2, c:c + 2]
            if (q[0, 0] and q[1, 1] and not q[0, 1] and not q[1, 0]) or (q[0, 1] and q[1, 0] and not q[0, 0] and not q[1, 1]):
                cx, cy = -half + (c + 1) * cell, half - (r + 1) * cell
                black += box(cx - e, cy - e, PLATE_T - INLAY_T, cx + e, cy + e, PLATE_T)
    holes = Manifold()
    for sx in (-1, 1):
        for sy in (-1, 1):
            holes += cyl(sx * HOLE_AT, sy * HOLE_AT, -1.0, PLATE_T + 2.0, HOLE_D)
    p = PLATE_MM / 2.0
    white = box(-p, -p, 0.0, p, p, PLATE_T) - black - holes

    # ---- stand, as used: floor z = 0, face front y = 0 (the robot looks at it along +y), foot behind (y > 0)
    w = FACE_W / 2.0
    stand = box(-w, 0.0, 0.0, w, FACE_T, FACE_H) + box(-w, 0.0, 0.0, w, FOOT_D, FOOT_T)
    tri = CrossSection([[(FACE_T, FOOT_T), (FACE_T + RIB_LEN, FOOT_T), (FACE_T, FOOT_T + RIB_LEN)]])   # in (y, z)
    for x0 in (-w + 4.0, w - 4.0 - RIB_T):
        stand += _place_rib(tri, x0, RIB_T)
    for sx in (-1, 1):                                             # the plate's holes, through the face (along y)
        for sz in (-1, 1):
            stand -= Manifold.cylinder(FACE_T + 2.0, HOLE_D / 2.0, HOLE_D / 2.0, SEG) \
                .rotate([-90.0, 0.0, 0.0]).translate([sx * HOLE_AT, -1.0, TAG_CENTRE_Z + sz * HOLE_AT])
    for x, y in BASE_HOLES:
        stand -= cyl(x, y, -1.0, FOOT_T + 2.0, HOLE_D)
    return white, black, stand, bits


def _place_rib(tri, x0, t):
    """A triangle given in (y, z) extruded RIB_T along x, starting at x0."""
    m = tri.extrude(t)                       # points (y, z, e) with e in [0, t]
    # map (u=y, v=z, e) -> (x = x0 + e, y = u, z = v)
    return m.warp(lambda v: (x0 + v[2], v[0], v[1]))


def to_trimesh(m, name):
    import trimesh
    mesh = m.to_mesh()
    tm = trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts),
                         process=True)
    tm.metadata["name"] = name
    return tm


def main():
    import trimesh
    out = Path(__file__).resolve().parent
    white, black, stand, bits = build()
    tw, tb = to_trimesh(white, "tag_white"), to_trimesh(black, "tag_black")
    ts = to_trimesh(stand, "calib_stand")
    ts.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))   # face down on the bed
    ts.apply_translation([0, 0, -ts.bounds[0][2]])
    tw.visual.face_colors, tb.visual.face_colors = [245, 245, 245, 255], [20, 20, 20, 255]
    scene = trimesh.Scene()
    scene.add_geometry(tw, node_name="tag_white", geom_name="tag_white")
    scene.add_geometry(tb, node_name="tag_black", geom_name="tag_black")
    stem = f"apriltag36h11_id{TAG_ID}"
    scene.export(out / f"{stem}_plate.3mf")
    tw.export(out / f"{stem}_white.stl")
    tb.export(out / f"{stem}_black.stl")
    ts.export(out / "calib_stand.stl")
    for n, t in (("white", tw), ("black", tb), ("stand", ts)):
        print(f"{n:6s} watertight={t.is_watertight}  volume={t.volume / 1000:.1f} cm3  size={np.round(t.extents, 1)}")


if __name__ == "__main__":
    main()
