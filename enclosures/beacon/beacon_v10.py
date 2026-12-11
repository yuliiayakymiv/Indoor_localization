"""
Beacon v10 (sizes in mm). Changes vs v9: mast 200, XIAO raised 12 mm (pin headers stay soldered), end wall opposite USB moved +10 mm, body taller (straight walls above the trapezoid).
Beacon v9 (sizes in mm). Printed: tub (trapezoid base), drawer, lid, mast (x4, identical).
Drawer: finger recess, stop ridge + groove, click bump, 5 mm wire channel above the holder.
"""
import cadquery as cq, os
# ---------------- data (given / product pages) ----------------
HOLD_L, HOLD_W, HOLD_H = 80.0, 21.0, 21.4          # BL18650-PC2
CELL_D, CELL_L = 18.6, 65.3
BTN, BTN_H, BTN_STEM = 12.0, 9.0, 2.5             # PBS-06-112-25
BTN_BODY_H = BTN_H - BTN_STEM
PCB_L, PCB_W, PCB_T = 21.0, 17.8, 1.2             # XIAO nRF54L15
FPC_L, FPC_W = 35.0, 12.0                  # antenna sticker 3.5 x 1.2 cm (measured)
MAST_H = 200.0
# ---------------- design (mine) ----------------
TOL, W_ = 0.25, 2.4
BASE_W = 50.0              # bottom width of the trapezoid body (top stays OUT_W)
TRAP_H = 50.0              # trapezoid part; above it the walls go straight up
PIN = 4.0                 # room under the holder for its pins + solder
DWALL, DFLOOR, DSIDE = 1.4, 2.8, 9.0
FRONT_T = 5.0             # drawer front plate (fills the wall opening + finger recess)
RIDGE, BUMP = 1.5, 0.9
CH = 5.0                  # wire channel above the holder
XIAO_PINS = 15.0           # free space under the XIAO for its soldered pin headers (legs ~1-1.5 cm incl. plastic)
F2_T, RAIL, LID_T, PLUG = 2.0, XIAO_PINS, 3.0, 3.0
UP = 12.0 + (XIAO_PINS - 3.0)   # 2nd-floor height grows by the same amount the XIAO went up
END_GAP = 8.0              # room between the XIAO and the stop wall opposite the USB-C (0.8 cm)
DIN_L, DIN_W = HOLD_L + 0.6, HOLD_W + 0.6
DW = DIN_W + 2*DWALL
DL = DWALL + DIN_L + FRONT_T              # drawer length incl. front plate
IN_L = DL - W_ + 1.0                       # front plate outer face flush with the case, 1 mm free at the rear
IN_W = max(DW + 2*TOL + 0.6, PCB_W + 2*1.4 + 2*TOL + 2)
OUT_L, OUT_W = IN_L + 2*W_, IN_W + 2*W_
Z0 = W_
BAY = 0.4 + DFLOOR + PIN + HOLD_H + CH
Z1 = Z0 + BAY; ZF = Z1 + F2_T
Z_PCB = ZF + RAIL; Z_USB = Z_PCB + PCB_T + 1.65
TUB_H = ZF + UP
XIAO_X0 = -IN_L/2 + 0.6
BTN_X = 24.0
MAST_X, MAST_W, MAST_T = 4.0, FPC_W + 4.0, 3.0
TEN_W, TEN_T, TEN_L = MAST_W - 2.0, MAST_T, 9.0      # mast tenon that goes into the lid
REC_Z1 = MAST_H - 6.0; REC_Z0 = REC_Z1 - FPC_L - 2.0      # in mast coords (0 = lid top)
DX_CLOSED = OUT_L/2 - DL                  # drawer x origin when closed
RIDGE_X = IN_L/2 - 1.0                     # stop ridge (across the slide direction)
GROOVE_W = 12.0
TRAVEL = RIDGE_X - 3.0 - DX_CLOSED        # groove rear end hits the ridge
BUMP_X, BUMP_Y = IN_L/2 - 14.0, 8.5

def box(x0,x1,y0,y1,z0,z1):
    return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))

def make_tub():
    prof = [(-BASE_W/2,0),(BASE_W/2,0),(OUT_W/2,TRAP_H),(OUT_W/2,TUB_H),(-OUT_W/2,TUB_H),(-OUT_W/2,TRAP_H)]
    t = cq.Workplane("YZ").polyline(prof).close().extrude(OUT_L).translate((-OUT_L/2,0,0))
    t = t.edges("|X").fillet(1.5)
    t = t.cut(box(-IN_L/2, IN_L/2, -IN_W/2, IN_W/2, Z0, TUB_H+1))
    t = t.cut(box(IN_L/2-1, OUT_L/2+1, -DW/2-TOL, DW/2+TOL, Z0, Z1))                 # drawer opening
    t = t.union(box(-IN_L/2, IN_L/2, -IN_W/2, IN_W/2, Z1, ZF))                         # 2nd floor
    t = t.cut(box(IN_L/2-17, IN_L/2-5, -5, 5, Z1-1, ZF+1))                            # wire slot
    # stop ridge + click bump on the bay floor
    t = t.union(box(RIDGE_X, RIDGE_X+2.5, -GROOVE_W/2+1, GROOVE_W/2-1, Z0, Z0+RIDGE).edges("|Y and >Z").chamfer(0.5))
    t = t.union(cq.Workplane("XY").circle(1.6).extrude(BUMP).faces(">Z").edges().chamfer(0.6).translate((BUMP_X,BUMP_Y,Z0)))
    # side guides for the drawer
    for s in (1,-1):
        g = s*(DW/2+TOL); y0,y1 = sorted((g, g+s*1.0)); t = t.union(box(-IN_L/2, IN_L/2-8, y0, y1, Z0, Z0+3))
    # only one stop wall for the XIAO, opposite the USB-C (+END_GAP); the board stands on its own pin headers
    x0 = XIAO_X0; top = Z_PCB + PCB_T + 0.6
    t = t.union(box(x0+PCB_L+TOL+END_GAP, x0+PCB_L+TOL+END_GAP+2.0, -PCB_W/2-TOL-1.2, PCB_W/2+TOL+1.2, ZF, top))
    # USB-C opening (-X)
    t = t.cut(cq.Workplane("YZ").center(0,Z_USB).rect(9.6,4.2).extrude(-6).edges("|X").fillet(1.2).translate((-IN_L/2+1,0,0)))
    t = t.cut(cq.Workplane("YZ").center(0,Z_USB).rect(13,8).extrude(-6).edges("|X").fillet(2.5).translate((-OUT_L/2+0.8,0,0)))
    for s in (1,-1):
        g0,g1 = sorted((s*(IN_W/2-0.01), s*(IN_W/2+0.5))); t = t.cut(box(-12, 12, g0, g1, TUB_H-2.6, TUB_H-1.2))
    return t

def make_drawer():
    d = box(0, DL-FRONT_T, -DW/2, DW/2, 0, DSIDE)
    d = d.cut(box(DWALL, DWALL+DIN_L, -DIN_W/2, DIN_W/2, DFLOOR, DSIDE+1))
    # supports under the middle of the holder (pins at the ends stay free)
    for x in (DWALL+20, DWALL+DIN_L-26): d = d.union(box(x, x+6, -DIN_W/2, DIN_W/2, DFLOOR, DFLOOR+PIN))
    # rear wall raised as a wire guide, with a notch for the wires
    d = d.union(box(0, DWALL, -DW/2, DW/2, 0, DFLOOR+PIN+HOLD_H)).cut(box(-1, DWALL+1, -3, 3, DFLOOR+PIN+HOLD_H-6, 99))
    # front plate with finger recess
    fp = box(DL-FRONT_T, DL, -DW/2, DW/2, 0, BAY-0.8).edges("|X").fillet(1.0)
    d = d.union(fp)
    rec = (cq.Workplane("YZ").center(0, (BAY-0.8)*0.55).ellipse(8.0, 5.0).extrude(3.2)
           .edges().fillet(1.0).translate((DL-3.2,0,0)))
    d = d.cut(rec)
    # groove under the floor for the stop ridge (closed 3 mm before the rear; drawer is lifted ~2 mm to pass the ridge)
    d = d.cut(box(3.0, DL+1.0, -GROOVE_W/2, GROOVE_W/2, -1, RIDGE+0.3))
    # dimple for the click bump (when closed)
    bx = BUMP_X - DX_CLOSED
    d = d.cut(cq.Workplane("XY").circle(2.0).extrude(BUMP+0.3).faces(">Z").edges().chamfer(0.6).translate((bx, BUMP_Y, -0.01)))
    return d

def make_lid():
    l = cq.Workplane("XY").rect(OUT_L,OUT_W).extrude(LID_T).edges("|Z").fillet(1.5).edges(">Z").fillet(0.8)
    ring = (cq.Workplane("XY").rect(IN_L-2*TOL,IN_W-2*TOL).extrude(PLUG)
            .cut(cq.Workplane("XY").rect(IN_L-2*TOL-3.2,IN_W-2*TOL-3.2).extrude(PLUG)))
    l = l.union(ring.translate((0,0,-PLUG)))
    for s in (1,-1):
        y0,y1 = sorted((s*(IN_W/2-TOL-0.2), s*(IN_W/2-TOL+0.4))); l = l.union(box(-11, 11, y0, y1, -2.4, -1.4))
    z_led = LID_T - BTN_BODY_H - 1.2
    l = l.union(box(BTN_X-BTN/2-1.8, BTN_X+BTN/2+1.8, -BTN/2-1.8, BTN/2+1.8, z_led, LID_T))
    l = l.cut(box(BTN_X-BTN/2-0.15, BTN_X+BTN/2+0.15, -BTN/2-0.15, BTN/2+0.15, LID_T-BTN_BODY_H, LID_T+1))
    l = l.cut(box(BTN_X-BTN/2+1.5, BTN_X+BTN/2-1.5, -BTN/2+1.5, BTN/2-1.5, z_led-1, LID_T))
    # mast socket: pocket through the lid into a boss under it (lid top stays flat -> print upside down)
    SOCK_D = 10.0
    l = l.union(box(MAST_X-MAST_W/2-2, MAST_X+MAST_W/2+2, -MAST_T/2-2, MAST_T/2+2, LID_T-SOCK_D, LID_T))
    l = l.cut(box(MAST_X-TEN_W/2-TOL, MAST_X+TEN_W/2+TOL, -TEN_T/2-TOL, TEN_T/2+TOL, LID_T-SOCK_D+1.0, LID_T+1))
    # antenna cable hole right in front of the mast
    l = l.cut(cq.Workplane("XY").circle(2.0).extrude(LID_T+4).translate((MAST_X, MAST_T/2+4.0, -2)))
    return l

def make_mast():
    """Printed lying flat (front face down). z=0 is the lid top; tenon goes down into the lid."""
    m = box(-MAST_W/2, MAST_W/2, -MAST_T/2, MAST_T/2, 0, MAST_H).edges("|Y and >Z").fillet(2)
    m = m.union(box(-TEN_W/2, TEN_W/2, -TEN_T/2, TEN_T/2, -TEN_L, 0.1))
    rib = (cq.Workplane("YZ").polyline([(-MAST_T/2+0.1,0),(-MAST_T/2-3,0),(-MAST_T/2-3,MAST_H*0.8),(-MAST_T/2+0.1,MAST_H*0.85)])
           .close().extrude(3).translate((-1.5,0,0)))
    m = m.union(rib)
    m = m.cut(box(-FPC_W/2-0.5, FPC_W/2+0.5, MAST_T/2-0.4, MAST_T/2+1, REC_Z0, REC_Z1))      # sticker recess
    m = m.cut(box(-0.8, 0.8, MAST_T/2-1.0, MAST_T/2+1, 0, REC_Z0+0.1))                      # cable groove
    return m

def holder():
    h = box(-HOLD_L/2, HOLD_L/2, -HOLD_W/2, HOLD_W/2, 0, HOLD_H)
    h = h.cut(box(-HOLD_L/2+2, HOLD_L/2-2, -HOLD_W/2+1, HOLD_W/2-1, 1.2, HOLD_H+1))
    for x in (-HOLD_L/2+3, HOLD_L/2-3): h = h.union(box(x-0.6, x+0.6, -0.6, 0.6, -3.0, 0))
    return h
def cell(): return cq.Workplane("YZ").circle(CELL_D/2).extrude(CELL_L).translate((-CELL_L/2, 0, 1.2+CELL_D/2))
def xiao():
    x = box(0, PCB_L, -PCB_W/2, PCB_W/2, 0, PCB_T)
    return x.union(box(-0.6, 6.8, -4.5, 4.5, PCB_T, PCB_T+3.2)).union(box(8.5, 19.0, -6.5, 6.5, PCB_T, PCB_T+2))
def button():
    b = box(-BTN/2, BTN/2, -BTN/2, BTN/2, 0, BTN_BODY_H)
    return b.union(cq.Workplane("XY").circle(3.5).extrude(BTN_STEM).translate((0,0,BTN_BODY_H)))
def fpc(): return box(MAST_X-FPC_W/2, MAST_X+FPC_W/2, MAST_T/2-0.4, MAST_T/2-0.2, TUB_H+LID_T+REC_Z0+1, TUB_H+LID_T+REC_Z1-1)

def placed(out=0.0):
    dx = DX_CLOSED + out; zd = Z0 + 0.4
    hx = dx + DWALL + 0.3 + HOLD_L/2; hz = zd + DFLOOR + PIN
    return dict(tub=make_tub(), drawer=make_drawer().translate((dx,0,zd)), lid=make_lid().translate((0,0,TUB_H)), mast=make_mast().translate((MAST_X,0,TUB_H+LID_T)),
                holder=holder().translate((hx,0,hz)), cell=cell().translate((hx,0,hz)),
                xiao=xiao().translate((XIAO_X0,0,Z_PCB)), button=button().translate((BTN_X,0,TUB_H+LID_T-BTN_BODY_H)), fpc=fpc())

if __name__ == "__main__":
    print("box", round(OUT_L,1), round(OUT_W,1), round(TUB_H+LID_T,1), "travel", round(TRAVEL,1))
