"""Antenna mast for the drone: same mast as on the beacons (16 x 3, back rib, recess for the 35x12 FPC sticker,
cable groove), 150 mm tall, on a foot plate with 4 zip-tie slots. Printed lying on its side."""
import cadquery as cq, os
MAST_H, MAST_W, MAST_T = 150.0, 16.0, 3.0
FPC_L, FPC_W = 35.0, 12.0
FOOT_L, FOOT_W, FOOT_T = 44.0, 24.0, 3.0         # foot plate (X across the mast width, Y front-back)
SLOT_L, SLOT_W = 5.2, 2.4                        # zip ties up to ~5 mm wide, ~1.5 mm thick
REC_Z1 = MAST_H - 6.0; REC_Z0 = REC_Z1 - FPC_L - 2.0
def box(x0,x1,y0,y1,z0,z1):
    return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def make():
    fy0, fy1 = MAST_T/2-FOOT_W, MAST_T/2                 # foot flush with the mast front -> prints lying, front face down
    foot = box(-FOOT_L/2, FOOT_L/2, fy0, fy1, 0, FOOT_T).edges("|Z").fillet(3)
    for sx in (-1,1):
        for sy in (-1,1):
            x, y = sx*(FOOT_L/2-7), (fy0+fy1)/2 + sy*(FOOT_W/2-4)
            foot = foot.cut(box(x-SLOT_L/2, x+SLOT_L/2, y-SLOT_W/2, y+SLOT_W/2, -1, FOOT_T+1).edges("|Z").fillet(0.8))
    m = box(-MAST_W/2, MAST_W/2, -MAST_T/2, MAST_T/2, 0, FOOT_T+MAST_H).edges("|Y and >Z").fillet(2)
    rib = (cq.Workplane("YZ").polyline([(-MAST_T/2+0.1,FOOT_T),(-MAST_T/2-8,FOOT_T),(-MAST_T/2-3,FOOT_T+25),
                                         (-MAST_T/2-3,FOOT_T+MAST_H*0.8),(-MAST_T/2+0.1,FOOT_T+MAST_H*0.85)])
           .close().extrude(3).translate((-1.5,0,0)))
    side = [(cq.Workplane("XZ").polyline([(s*MAST_W/2-s*0.1,FOOT_T),(s*(MAST_W/2+9),FOOT_T),(s*MAST_W/2-s*0.1,FOOT_T+18)])
             .close().extrude(2.0).translate((0,MAST_T/2,0))) for s in (1,-1)]   # side gussets, flush with the front
    p = foot.union(m).union(rib).union(side[0]).union(side[1])
    z0 = FOOT_T
    p = p.cut(box(-FPC_W/2-0.5, FPC_W/2+0.5, MAST_T/2-0.4, MAST_T/2+1, z0+REC_Z0, z0+REC_Z1))   # sticker recess
    p = p.cut(box(-0.8, 0.8, MAST_T/2-1.0, MAST_T/2+1, z0, z0+REC_Z0+0.1))                       # cable groove
    return p
if __name__ == "__main__":
    os.makedirs("out", exist_ok=True)
    p = make(); print("valid", p.val().isValid())
    cq.exporters.export(p, "out/drone_mast.step")
    lying = p.rotate((0,0,0),(1,0,0),-90)         # front face (sticker side) down on the bed
    bb = lying.val().BoundingBox(); lying = lying.translate((-(bb.xmin+bb.xmax)/2, -(bb.ymin+bb.ymax)/2, -bb.zmin))
    cq.exporters.export(p, "out/drone_mast_upright.stl", tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(lying, "out/drone_mast_print.stl", tolerance=0.02, angularTolerance=0.1)
    print("sticker centre above foot bottom:", FOOT_T + (REC_Z0+REC_Z1)/2)
