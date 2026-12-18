"""True-size post-molding mount-hole maps for the removable cover."""

import math

import ezdxf
from ezdxf.enums import TextEntityAlignment

from tripo_prod.service_joint import BORE, COUNTER, DEPTH


def draw_mounts(p, joints, path):
    """Draw the base from below and each side square to its drafted wall."""
    width, depth = p["width_mm"], p["depth_mm"]
    seam, draft = p["construction"]["base_mm"], p["side_draft"]
    scale = math.hypot(1, draft)
    order = [f"{role}_{i}" for role in ("bottom", "side") for i in range(1, 5)]
    if set(joints) != set(order) or width > 184 or depth > 132:
        raise ValueError("Expected eight mount axes within the 1:1 review sheet")
    doc = ezdxf.new("R2010", units=ezdxf.units.MM, setup=True)
    m = doc.modelspace()
    for layer, weight in [("BORES", 35), ("REFERENCE", 13), ("SHEET", 18), ("DIMS", 18)]:
        doc.layers.add(layer, lineweight=weight)
    doc.linetypes.add("DASH_MM", pattern=[4,3,-1])
    doc.layers.get("REFERENCE").dxf.linetype = "DASH_MM"

    def line(a,b,layer="SHEET"):
        m.add_line(a, b, dxfattribs={"layer":layer})

    def label(x,y,s,height=2.75):
        m.add_text(s, height=height, dxfattribs={"layer":"SHEET"}).set_placement(
            (x,y), align=TextEntityAlignment.MIDDLE_LEFT)

    def dim(a,b,offset,vertical=False,location=None):
        m.add_linear_dim(offset, a, b, angle=90 if vertical else 0, location=location,
                         override=dict(dimlfac=1., dimtxt=2.7, dimdec=3, dimasz=1.5, dimexo=4.5,
                                       dimexe=1., dimgap=.6, dimblk=""),
                         dxfattribs={"layer":"DIMS"}).render()

    m.add_lwpolyline([(0,0),(400,0),(400,268),(0,268)],close=True,dxfattribs={"layer":"SHEET"})
    line((0,248),(400,248))
    line((0,15),(400,15))
    line((219,15),(219,248))
    label(7,258,"C   /   MOUNTING HOLES",5.2)
    label(137,258,"ONLY THESE 8 HOLES    /    1:1    /    mm",3.5)
    label(295,258,"DFM ONLY   /   NOT RELEASED",3.5)

    label(7,236,"BASE   /   VIEW FROM BELOW",4)
    label(7,226,"+X right, -Y up.  Dashed frame shows nominal envelope only.")
    label(7,218,"Origin at centre of envelope on underside Z = 0.")
    w,h = width/2, depth/2
    m.add_lwpolyline([(110-w,128-h),(110+w,128-h),(110+w,128+h),(110-w,128+h)],
                     close=True,dxfattribs={"layer":"REFERENCE"})
    line((110,128-h),(110,128+h),"REFERENCE")
    line((110-w,128),(110+w,128),"REFERENCE")
    label(113,133,"O")
    for sign, level, name in [(1,194,"RIGHT    /    +Y right"),(-1,143,"LEFT    /    -Y right")]:
        label(227,level+44,"UPPER   /   "+name,3.5)
        line((313-h,level),(313+h,level),"REFERENCE")
        line((313,level),(313,level+20),"REFERENCE")
        label(227,level+1,f"Z = {seam:.2f}",2.45)
    label(227,134,"Side views normal to each face.  Distances up from seam run along slope.",2.45)
    label(227,127,f"Wall tilt {math.degrees(math.atan(draft)):.3f} deg from Z.  Side outlines omitted.",2.45)
    label(7,41,f"8 x   DIA {2*BORE:g} THRU    /    C'BORE DIA {2*COUNTER:g} x {DEPTH:g} DEEP",3.65)
    label(7,31,"Machine after molding.  Counterbores on outside faces, depths along hole axes.")
    label(7,23,"B1-B4 on base and S1-S4 on upper.  Match indices at each lug.")
    label(7,7.5,"REFER TO STEP     /     Axes in assembly coordinates per axes.csv.     Tolerances and fixture datums pending approval.",3)

    line((219,120),(400,120))
    label(227,111,"ENTRIES    /    ASSEMBLY FRAME",3.5)
    columns=(227,269,307,342)
    for x,s in zip(columns,("ID","X","Y","Z")):
        label(x,101,s)
    line((225,96),(394,96))
    centers={}
    for row,key in enumerate(order):
        site=joints[key]
        x,y,z=site["origin_mm"]
        bottom=key.startswith("bottom")
        index=("B" if bottom else "S")+key[-1]
        sign=1 if x>0 else -1
        axis=(0,0,1) if bottom else (-sign/scale,0,-draft/scale)
        surface=z if bottom else abs(x)+draft*z-w
        if not (abs(surface)<1e-6 and math.dist(axis,site["axis"])<1e-7):
            raise ValueError(f"Off-face or oblique mounting axis {key}")
        for u,s in zip(columns,(index+"   "+key, f"{x:.4f}", f"{y:.4f}", f"{z:.4f}")):
            label(u,90-row*9.4,s)
        if bottom:
            a,b=110+x,128-y
        else:
            a,b=313+sign*y,(194 if sign>0 else 143)+(z-seam)*scale
        centers[index]=(a,b)
        for radius in (BORE,COUNTER):
            m.add_circle((a,b),radius,dxfattribs={"layer":"BORES"})
        line((a-5,b),(a+5,b))
        line((a,b-5),(a,b+5))
        mid=110 if bottom else 313
        label(a+(7 if a<mid else -13),b,index)
    for a,b,offset,v in [("B4","B2",(110,205),False),("B3","B1",(110,52),False),
                         ("B1","B2",(206,128),True),("B3","B4",(13,128),True),
                         ("S2","S1",(313,223),False),("S3","S4",(313,172),False)]:
        dim(centers[a],centers[b],offset,v)
    for key,level in [("S1",194),("S4",143)]:
        x,y=centers[key]
        dim((x,level),(x,y),(389,level),True,(386,y+8))
        line((389,y),(389,y+14),"DIMS")
    doc.set_modelspace_vport(height=284,center=(200,134))
    doc.saveas(path)
