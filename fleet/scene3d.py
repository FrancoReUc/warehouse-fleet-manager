"""MJCF snippets for the warehouse and the AGVs, shared by the 3D renders."""
import random

from .layout import COLS, ROWS, SPACING

RGB = [(.25, .39, .52), (.56, .45, .25), (.31, .48, .41), (.52, .38, .48)]


def box(x, y, z, sx, sy, sz, rgba, name="", solid=False):
    label = f'name="{name}" ' if name else ""
    contact = "" if solid else ' contype="0" conaffinity="0"'
    return (f'<geom {label}type="box" pos="{x} {y} {z}" size="{sx} {sy} {sz}" '
            f'rgba="{rgba}"{contact}/>')


def warehouse(layout, solid_racks=False):
    """Aisle lines, racks in the cells, pick and drop pads, and the hidden barrier."""
    geoms = []
    for a, outs in layout.adj.items():
        for b in outs:
            (x1, y1), (x2, y2) = layout.pos[a], layout.pos[b]
            hx, hy = max(abs(x2 - x1) / 2, .06), max(abs(y2 - y1) / 2, .06)
            geoms.append(box((x1 + x2) / 2, (y1 + y2) / 2, .002, hx, hy, .001, ".86 .87 .88 1"))
    rng, count = random.Random(1), 0
    for c in range(COLS - 1):
        for r in range(ROWS - 1):
            cx, cy = (c + .5) * SPACING, (r + .5) * SPACING
            for z in (.05, .5):
                geoms.append(box(cx, cy, z, .8, .8, .03, ".35 .38 .42 1",
                                 f"rack{count}", solid_racks))
                count += 1
            for dx in (-.77, .77):
                for dy in (-.77, .77):
                    geoms.append(box(cx + dx, cy + dy, .45, .04, .04, .45, ".25 .27 .3 1",
                                     f"rack{count}", solid_racks))
                    count += 1
            for z in (.25, .70):
                for dx in (-.38, .38):
                    if rng.random() < .75:
                        geoms.append(box(cx + dx, cy, z, .3, .5, .17, ".62 .55 .46 1"))
    for names, rgba in ((layout.sources, ".35 .35 .35 .9"), (layout.sinks, ".62 .66 .70 1")):
        for n in names:
            geoms.append(box(*layout.pos[n], .004, .6, .6, .002, rgba))
    (x1, y1), (x2, _) = layout.pos["N12"], layout.pos["N22"]
    geoms.append(box((x1 + x2) / 2, y1, -5, .35, .9, .5, ".84 .37 0 1", "barrier"))
    return "".join(geoms)


def agv(i):
    r, g, b = RGB[i]
    wheels = "".join(box(dx, dy, .12, .12, .05, .12, ".1 .1 .1 1")
                     for dx in (-.32, .32) for dy in (-.38, .38))
    return (f'<body name="agv_{i}" mocap="true">{wheels}'
            + box(0, 0, .25, .55, .36, .11, f"{r} {g} {b} 1", f"hull_{i}")
            + box(.45, 0, .38, .06, .25, .03, ".1 .1 .1 1")
            + box(-.05, 0, .53, .28, .28, .17, ".72 .66 .56 0", f"load_{i}")
            + "</body>")
