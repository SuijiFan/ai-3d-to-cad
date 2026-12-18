"""True-size local views of the removable panel's stepped corner lug."""

import math

import ezdxf
from ezdxf.enums import TextEntityAlignment


def draw_lug(draft, path) -> None:
    """Draw the +X lug with an outward sloped face at X = -draft * Z."""
    if not 0 < draft < 2.8/15:
        raise ValueError("Lug face must slope inward and remain outside the foot")
    doc = ezdxf.new("R2010", units=ezdxf.units.MM, setup=True)
    m = doc.modelspace()
    for layer, weight in [("PROFILE", 35), ("AXIS", 13), ("HIDDEN", 18), ("SHEET", 18), ("DIMS", 18)]:
        doc.layers.add(layer, lineweight=weight)
    doc.linetypes.add("CENTER_MM", pattern=[4, 2.4, -.6, .4, -.6])
    doc.linetypes.add("DASH_MM", pattern=[1.8, 1.2, -.6])
    doc.layers.get("AXIS").dxf.linetype = "CENTER_MM"
    doc.layers.get("HIDDEN").dxf.linetype = "DASH_MM"

    def line(a, b, layer="SHEET"):
        m.add_line(a, b, dxfattribs={"layer": layer})

    def label(x, y, content, height=1.85):
        m.add_text(content, height=height, dxfattribs={"layer": "SHEET"}).set_placement(
            (x, y), align=TextEntityAlignment.MIDDLE_LEFT)

    def dimension(a, b, base, vertical=False, location=None):
        style = dict(dimlfac=1., dimtxt=1.55, dimdec=3, dimasz=.8, dimexe=.7,
                     dimexo=.45, dimgap=.4, dimblk="")
        m.add_linear_dim(base, a, b, location=location, angle=90 if vertical else 0, override=style,
                         dxfattribs={"layer": "DIMS"}).render()

    def view(x, y, points):
        m.add_lwpolyline([(x+u, y+v) for u, v in points], close=True, dxfattribs={"layer": "PROFILE"})

    m.add_lwpolyline([(0, 0), (202, 0), (202, 132), (0, 132)], close=True, dxfattribs={"layer": "SHEET"})
    for y in (12, 119):
        line((0, y), (202, y))
    line((95, 12), (95, 119))
    label(5, 125, "CNC    /    UNIVERSAL LUG", 3.5)
    label(78, 125, "4 PER KIT    /    1:1    /    mm", 2.4)
    label(139, 125, "DFM ONLY    /    NO RELEASE", 2.4)

    # XZ view. Both thread envelopes appear as hidden edges. The side
    # thread runs along the inward face normal (-1, 0, -draft).
    label(9, 110, "FRONT    /    XZ", 2.3)
    x, z = 33, 77
    view(x, z, [(-14, 0), (-2.8, 0), (-2.8, 2.8), (-2.8*draft, 2.8), (-15*draft, 15), (-14, 15)])
    c = 1/math.hypot(1, draft)
    for offset in (-1.5, 1.5):
        line((x-9+offset, z), (x-9+offset, z+15), "HIDDEN")
        entry = 10+offset*c
        line((x-draft*entry, z+entry), (x-14, z+entry+draft*(draft*entry-14)), "HIDDEN")
    line((x-9, z-1), (x-9, z+16), "AXIS")
    line((x-15, z+10+draft*(10*draft-15)), (x+1, z+10+draft*(10*draft+1)), "AXIS")
    dimension((x-14, z), (x-14, z+15), (12, z), True)
    dimension((x-14, z), (x-2.8, z), (x, z-7))
    dimension((x-2.8, z), (x-2.8*draft, z+2.8), (x+7, z), True, (x+5.6, z+6.4))
    line((x+7, z+2.8), (x+7, z+8.0), "DIMS")
    dimension((x-14, z+15), (x-15*draft, z+15), (x, z+22))

    # From +X the circular entry projects to an ellipse on YZ.
    label(54, 110, "RIGHT    /    YZ", 2.3)
    y = 69
    view(y, z, [(-8, 0), (8, 0), (8, 15), (-8, 15)])
    line((y-8, z+2.8), (y+8, z+2.8), "PROFILE")
    m.add_ellipse((y+3, z+10), major_axis=(1.5, 0), ratio=c, dxfattribs={"layer": "PROFILE"})
    for offset in (-1.5, 1.5):
        line((y-3+offset, z), (y-3+offset, z+15), "HIDDEN")
    line((y-3, z-1), (y-3, z+16), "AXIS")
    line((y+3, z+7), (y+3, z+13), "AXIS")
    line((y, z+10), (y+6, z+10), "AXIS")
    dimension((y-8, z), (y+8, z), (y, z-7))
    dimension((y+3, z+10), (y+8, z+15), (y, z+22))
    dimension((y+8, z), (y+3, z+10), (y+15, z), True)

    # From -Z, local -Y points upward.
    label(9, 56, "BOTTOM    /    X, -Y", 2.3)
    y = 31
    view(x, y, [(-14, 8), (-14, -8), (-2.8*draft, -8), (-2.8*draft, 8)])
    line((x-2.8, y-8), (x-2.8, y+8), "PROFILE")
    m.add_circle((x-9, y+3), 1.5, dxfattribs={"layer": "PROFILE"})
    for offset in (-1.5, 1.5):
        line((x-14, y-3+offset), (x-10*draft, y-3+offset), "HIDDEN")
    line((x-15, y-3), (x+1, y-3), "AXIS")
    line((x-9, y), (x-9, y+6), "AXIS")
    line((x-12, y+3), (x-6, y+3), "AXIS")
    dimension((x-14, y+8), (x-9, y+3), (x, y+15))
    dimension((x-14, y+8), (x-9, y+3), (12, y), True)

    label(49, 47, "THIRD ANGLE", 2.3)
    label(49, 39, "+X outward at right wall")
    label(49, 33, "+Z up in front view")
    label(49, 27, "Rotate 180 deg about Z")
    label(49, 21, "for opposite wall")
    label(100, 110, "01    /    LOCAL REFERENCES", 2.5)
    label(100, 102, "A   base Z = 0       B   back X = -14       C   end Y = -8")
    label(100, 95, "Origin at extended slope on A, midway between ends.")
    label(100, 88, f"Face X = -{draft:.8f} Z      /      {math.degrees(math.atan(draft)):.3f} deg from Z")
    label(100, 81, "Virtual width at A = 14.  Top width shown for reference.")
    line((95, 75), (202, 75))
    label(100, 68, "02    /    2 x M3 x 0.5 THRU", 2.5)
    label(100, 60, "Bottom entry (-9, -3, 0) along +Z.")
    label(100, 53, f"Side entry ({-10*draft:.5f}, +3, 10) normal to sloped face.")
    label(100, 46, "CAD shows nominal major diameter.  Do not drill 3 mm.")
    line((95, 40), (202, 40))
    label(100, 33, "03    /    SHOP REVIEW", 2.5)
    label(100, 25, "Confirm stock allowance and tool relief at inside step.")
    label(100, 18, "Check thread gauge, seating faces and lip clearance.")
    label(5, 6, "6061-T6 CANDIDATE    /    TOLERANCES, CORNER RADII AND FINISH PENDING APPROVAL", 2.2)
    doc.set_modelspace_vport(height=142, center=(101, 66))
    doc.saveas(path)
