"""Build 2-print/custom/fit_check_plate.stl: the small first print for a build with parts
bought elsewhere. It tests each bought part against the printed part that holds it, before
the long prints.

Every piece but the horn gauge is cut straight out of the real STL, and all but the servo
frame (laid flat to print fast) keep the pose they print in on the full plate.

    uv run --no-project --python 3.12 --with trimesh --with numpy --with manifold3d \
        --with mapbox-earcut --with shapely --with scipy --with networkx --with rtree python tools/print_art/make_fit_check.py
"""
import numpy as np
import trimesh
from shapely.geometry import MultiPoint, Point, box
from shapely.ops import unary_union
from trimesh.creation import extrude_polygon

from make_plates import BED, PARTS, ROOT, posed

OUT = ROOT / "2-print" / "custom" / "fit_check_plate.stl"

# the MG90S single-arm horn, as in cad/src/head_drive.py
HUB_R, TIP_R, ARM_LEN, RECESS, SCREW_ACCESS_R = 3.9, 2.3, 16.0, 2.0, 2.5
GAUGE_CLEARANCES = (0.15, 0.25, 0.35, 0.45)  # one dot to four; the design uses 0.25


def drop(mesh):
    """Lowest point at z = 0, centred on x, y = 0."""
    lo, hi = mesh.bounds
    mesh.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    return mesh


def raw(name):
    return trimesh.load(PARTS / f"ours/{name}.stl", force="mesh")


def cut(mesh, outline, z0, z1):
    """The part of a mesh inside a flat outline, between two heights."""
    tool = extrude_polygon(outline, z1 - z0)
    tool.apply_translation([0, 0, z0])
    return drop(trimesh.boolean.intersection([mesh, tool], engine="manifold"))


def ring(r):
    return Point(0, 0).buffer(r, quad_segs=64)


def sector(r0, r1, a0, a1):
    arc = [(200 * np.cos(np.radians(a)), 200 * np.sin(np.radians(a))) for a in np.linspace(a0, a1, 40)]
    return (ring(r1) - ring(r0)) & MultiPoint([(0, 0)] + arc).convex_hull


def horn_outline(c):
    hub = Point(0, 0).buffer(HUB_R + c, quad_segs=32)
    return unary_union([hub, Point(ARM_LEN, 0).buffer(TIP_R + c, quad_segs=32)]).convex_hull


def horn_gauge():
    """The stock horn's recess at four clearances, open side up like the crank arm's."""
    pitch, floor = 12.0, 1.0
    n = len(GAUGE_CLEARANCES)
    plate = box(-6, -6, 29, pitch * (n - 1) + 6)
    pockets, access, dots = [], [], []
    for i, c in enumerate(GAUGE_CLEARANCES):
        y = i * pitch
        pockets.append(trimesh.transformations.translation_matrix([0, y, floor]))
        access.append(Point(0, y).buffer(SCREW_ACCESS_R))
        dots += [Point(21.5 + 2.2 * k, y).buffer(0.7) for k in range(i + 1)]
    body = extrude_polygon(plate - unary_union(access), floor + RECESS)
    tools = []
    for c, place in zip(GAUGE_CLEARANCES, pockets):
        tool = extrude_polygon(horn_outline(c), RECESS + 1)
        tool.apply_transform(place)
        tools.append(tool)
    body = trimesh.boolean.difference([body, *tools], engine="manifold")
    marks = [extrude_polygon(d, 1.2) for d in dots]
    for m in marks:
        m.apply_translation([0, 0, floor + RECESS - 0.4])
    return drop(trimesh.boolean.union([body, *marks], engine="manifold"))


def servo_frame(deck):
    """One servo's window and ear holes from the deck's wall, 3 mm thick and laid flat."""
    wall = trimesh.boolean.intersection([deck, trimesh.creation.box(bounds=[[-61, -23.2, 45], [-58, 3.7, 94.6]])], engine="manifold")
    wall.apply_transform(trimesh.transformations.rotation_matrix(np.radians(90), [0, 1, 0]))
    return drop(wall)


def pieces():
    foot, deck, adapter = raw("foot"), raw("stewart_plate"), raw("bearing_adapter")
    return {
        "horn_gauge": horn_gauge(),
        "crank_arm": posed("ours/crank_arm_x6"),
        "antenna_interface": posed("ours/antenna_interface_x2"),
        "yaw_coupler": cut(posed("ours/yaw_coupler_a"), box(-30, -30, 30, 30), -1, 4),
        "foot_panel": cut(foot, sector(43, 70, 150, 246), -1, 30),
        "sleeve_ring": cut(foot, ring(30.5) - ring(24), 20, 22),
        "adapter_ring": cut(adapter, ring(60), 3, 5),
        "servo_frame": servo_frame(deck),
    }


# where each piece's centre goes, from the middle of the plate; the rings nest
LAYOUT = {
    "adapter_ring": (0, 0), "sleeve_ring": (0, 0), "yaw_coupler": (0, 0),
    "foot_panel": (81, 0),
    "horn_gauge": (-31, -84), "crank_arm": (22, -72), "antenna_interface": (4, -94), "servo_frame": (42, -96),
}


def main():
    placed = []
    for name, mesh in pieces().items():
        if not mesh.is_watertight or len(mesh.split()) != 1:
            raise SystemExit(f"{name} is not one closed solid")
        print(f"{name}: {mesh.extents.round(1)} mm, {mesh.volume / 1000:.1f} cm3")
        mesh.apply_translation([*LAYOUT[name], 0])
        placed.append(mesh)
    shapes = [trimesh.path.polygons.projected(m, [0, 0, 1]) for m in placed]
    for i, a in enumerate(shapes):
        for b in shapes[:i]:
            if a.distance(b) < 3:
                raise SystemExit(f"two pieces are only {a.distance(b):.1f} mm apart")
    plate = trimesh.util.concatenate(placed)
    lo, hi = plate.bounds
    plate.apply_translation([BED / 2 - (lo[0] + hi[0]) / 2, BED / 2 - (lo[1] + hi[1]) / 2, 0])
    OUT.parent.mkdir(exist_ok=True)
    plate.export(OUT)
    print(f"{OUT.relative_to(ROOT)}: {plate.extents.round(0)} mm")


if __name__ == "__main__":
    main()
