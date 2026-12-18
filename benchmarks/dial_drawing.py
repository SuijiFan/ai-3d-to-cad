"""Local section and stem-end views of the three panel_rebuild dials."""

import math

import ezdxf
from ezdxf.enums import TextEntityAlignment


def draw_dials(params, path) -> None:
    """Create a true-size mm review sheet for the finished controller knobs."""
    cfg = params["construction"]
    stem = cfg["stem_radius_mm"]
    length = cfg["wall_mm"] + 2
    shoulder = length + cfg["under_knob_mm"]
    blind = length + 2.5
    doc = ezdxf.new("R2010", units=ezdxf.units.MM, setup=True)
    m = doc.modelspace()
    for layer, weight in [("PROFILE", 35), ("AXIS", 13), ("SECTION", 9), ("SHEET", 18), ("DIMS", 18)]:
        doc.layers.add(layer, lineweight=weight)
    doc.linetypes.add("CENTER_MM", pattern=[9, 5, -1, 2, -1])
    doc.layers.get("AXIS").dxf.linetype = "CENTER_MM"

    def line(a, b, layer="SHEET"):
        m.add_line(a, b, dxfattribs={"layer": layer})

    def label(x, y, content, height=2.45):
        m.add_text(content, height=height, dxfattribs={"layer": "SHEET"}).set_placement(
            (x, y), align=TextEntityAlignment.MIDDLE_CENTER)

    def dimension(p, q, base, vertical=False):
        style = dict(dimlfac=1., dimtxt=2.5, dimdec=3, dimasz=1.4, dimexe=1.2, dimexo=.7,
                     dimgap=.65, dimblk="", dimpost="<>" if vertical else "%%c<>")
        m.add_linear_dim(base, p, q, angle=90 if vertical else 0, override=style,
                         dxfattribs={"layer": "DIMS"}).render()

    m.add_lwpolyline([(0, 0), (286, 0), (286, 190), (0, 190)], close=True, dxfattribs={"layer": "SHEET"})
    for y in (177, 49, 25):
        line((0, y), (286, y))
    for x in (95.5, 190.5):
        line((x, 25), (x, 177))
    label(56, 183.5, "DAC   /   ROTARY KNOBS", 4.4)
    label(142, 183.5, "1:1   /   mm", 3)
    label(224, 183.5, "FOR DFM REVIEW ONLY   /   NO RELEASE", 3)
    profile = {"layer": "PROFILE"}
    for x, key in zip((48, 143, 238), ("knob_left", "knob_mid", "knob_main")):
        dial = params["controls"][key]
        r, h, bevel = (dial[k] for k in ("radius_mm", "height_mm", "bevel_mm"))
        if not 2 < stem < r-.25 or not 0 < bevel < h-cfg["under_knob_mm"]-.25 or h <= 2.5:
            raise ValueError("Invalid dial cross-section")
        if r > 28 or h+length > 24:
            raise ValueError("Dial exceeds 1:1 sheet area")
        label(x, 170, key + "    /    1 per kit", 3.3)
        label(x, 162, "AXIAL SECTION     Y = 0")
        top = 143
        bottom = top - h - length
        seat = bottom + shoulder
        section = [(x-2, bottom), (x-2, bottom+blind), (x+1.6, bottom+blind),
                   (x+1.6, bottom), (x+stem, bottom), (x+stem, seat),
                   (x+r-.25, seat), (x+r, seat+.25), (x+r, top-bevel),
                   (x+r-bevel, top), (x-r+bevel, top), (x-r, top-bevel),
                   (x-r, seat+.25), (x-r+.25, seat), (x-stem, seat), (x-stem, bottom)]
        m.add_lwpolyline(section, close=True, dxfattribs=profile)
        hatch = m.add_hatch(color=8, dxfattribs={"layer": "SECTION"})
        hatch.set_pattern_fill("ANSI31", color=8, scale=.5)
        hatch.paths.add_polyline_path(section, is_closed=True)
        line((x, bottom-2), (x, top+2), "AXIS")
        dimension((x-r, top-bevel), (x+r, top-bevel), (x, 151))
        dimension((x+stem, bottom), (x+r-bevel, top), (x+34, bottom), vertical=True)

        label(x, 114, "STEM END     +X RIGHT")
        y = 81
        for radius in (r, r-.25, stem):
            m.add_circle((x, y), radius, dxfattribs=profile)
        theta = math.degrees(math.acos(1.6/2))
        m.add_arc((x, y), 2, theta, 360-theta, dxfattribs=profile)
        line((x+1.6, y-1.2), (x+1.6, y+1.2), "PROFILE")
        line((x-r-3, y), (x+r+3, y), "AXIS")
        line((x, y-r-3), (x, y+r+3), "AXIS")
        label(x, 44, f"HEAD    DIA {2*r:.3f}    /    HEIGHT {h-cfg['under_knob_mm']:.3f}")
        label(x, 37, f"TOP CHAMFER    {bevel:.3f} x 45 DEG")
        label(x, 30, f"CAP ABOVE SOCKET    {h-2.5:.3f}")

    label(143, 20, f"ALL PARTS    /    STEM DIA {2*stem:.3f}    /    STEM END TO SHOULDER {shoulder:.3f}"
                   "    /    HEAD LOWER EDGE 0.25 x 45 DEG")
    label(143, 12.5, f"BLIND D SOCKET    /    DIA 4.00 CLIPPED AT X = +1.60 FROM AXIS"
                     f"    /    FLAT TO ARC 3.60    /    DEPTH {blind:.3f} FROM STEM END")
    label(143, 5, "NOMINAL GEOMETRY ONLY    /    TOLERANCES AND MATING INTERFACE PENDING")
    doc.set_modelspace_vport(height=204, center=(143, 95))
    doc.saveas(path)
