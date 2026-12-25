"""TP-Link CPE710 envelope model. Units mm. Local frame: X width, Y boresight (+Y = beam), Z up,
origin at the centre of the reflecting surface. Overall unit 366 x 280 x 207; pole bracket is extra."""
import cadquery as cq, math
W, H, D = 366.0, 280.0, 207.0
Y_FRONT = 160.0; Y_BACK = Y_FRONT - D      # cap front / back of rear cover
F = 150.0                                  # paraboloid focal length (estimated from the photo)
T = 2.0                                    # panel thickness
XC = 68.0                                  # joint between centre and side panels
POLE_Y, POLE_D = -85.0, 32.0               # pole seat used by the tracker cradle
WHITE, GREY, STEEL = (.93,.94,.95), (.78,.80,.82), (.62,.64,.67)

def prism(w, h, r, y0, y1):
    return cq.Workplane("XZ", origin=(0, y0, 0)).rect(w, h).extrude(-(y1-y0)).edges("|Y").fillet(r)

def parab(dy):
    """solid in front of the surface y = r^2/4F + dy"""
    R = 260
    pts = [(r, r*r/(4*F)+dy) for r in range(0, R+1, 20)]
    return (cq.Workplane("XY").moveTo(*pts[0]).spline(pts[1:], includeCurrent=True,
             tangents=[(1,0),(1,R/(2*F))]).lineTo(R, 400).lineTo(0, 400).close()
             .revolve(360, (0,0,0), (0,1,0)).rotate((0,0,0),(0,1,0),80))   # keeps the seam out of the perforated panels

def ybox(x, z, w, h, y0, y1):
    return cq.Workplane("XY").box(w, y1-y0, h).translate((x, (y0+y1)/2, z))

def ycyl(x, z, r, y0, y1):
    return cq.Workplane("XZ", origin=(x, y0, z)).circle(r).extrude(-(y1-y0))

def opening(g):      # arched cut-out with a stepped foot, as in the centre panel of the photo
    a = ycyl(0, 4, 28+g, -60, 60).union(ybox(0, -9, 56+2*g, 26+2*g, -60, 60))
    return a.union(ybox(0, -27, 40+2*g, 18+2*g, -60, 60))

def build(perforate=True):
    P = []
    p0, pT, pL = parab(0), parab(-T), parab(-10)
    outer, inner = prism(W, H, 28, -40, 130), prism(W-2*T, H-2*T, 26, -60, 140)
    slab = lambda x0, x1, h=400: cq.Workplane("XY").box(x1-x0, 170, h).translate(((x0+x1)/2, 45, 0))
    skin = lambda x0, x1: outer.intersect(slab(x0, x1)).intersect(pT).cut(p0)
    lip = lambda x0, x1: outer.cut(inner).intersect(slab(x0, x1)).intersect(pL).cut(p0)
    flange = lambda x0, x1: slab(x0, x1, H-24).intersect(pL).cut(p0)       # joint flanges behind the edges
    centre = skin(-XC+.1, XC-.1).cut(opening(0.6))
    for z in (43, -43): centre = centre.cut(ybox(0, z, 14, 5, -60, 60))
    centre = centre.union(lip(-XC+.1, XC-.1)).union(flange(XC-2.1, XC-.1)).union(flange(-XC+.1, -XC+2.1))
    side = skin(XC+.1, W/2+1)
    if perforate:
        pts, p, j, z = [], 7.0, 0, -H/2+9
        while z < H/2-8:
            x = XC+8+(p/2 if j % 2 else 0)
            while x < W/2-7:
                cx, cz = max(0, x-(W/2-28)), max(0, abs(z)-(H/2-28))
                if math.hypot(cx, cz) < 21: pts.append((x, z))
                x += p
            z += p*math.sqrt(3)/2; j += 1
        holes = [cq.Solid.makeCylinder(1.6, 140, cq.Vector(x, -20, z), cq.Vector(0,1,0)) for x, z in pts]
        side = cq.Workplane(obj=side.val().cut(*holes))
        print("holes per side panel", len(pts))
    side = side.union(lip(XC+.1, W/2+1)).union(flange(XC+.1, XC+2.1))
    P.append(("Reflector_centre_panel", centre, WHITE, .200))
    P.append(("Reflector_right_panel", side, WHITE, .150))
    P.append(("Reflector_left_panel", side.mirror("YZ"), WHITE, .150))
    # feed / radio body
    prof = (cq.Workplane("XY").moveTo(0, 6).lineTo(22, 6).lineTo(22, 78).spline([(24.5,104),(28,130)],
            tangents=[(0,1),(0,1)], includeCurrent=True).lineTo(28, 157).threePointArc((27.1,159.1),(25,160)).lineTo(0,160).close()
            .revolve(360,(0,0,0),(0,1,0)))
    prof = prof.cut(ycyl(0,0,40,132,132.8).cut(ycyl(0,0,27.3,131,134)))         # cap seam
    for s in (1, -1):                                                             # side flutes
        fl = (cq.Workplane("YZ", origin=(s*20.2,0,0)).center(56,0).slot2D(76, 22).extrude(s*10))
        prof = prof.cut(fl)
    collar = ycyl(0,0,40,10.5,14).edges(">Y").fillet(1.5).union(ycyl(0,0,24,6,11))
    tail = opening(-0.8).intersect(ybox(0,0,100,100,-38,8))
    P.append(("Feed_and_radio_body", prof.union(collar).union(tail), WHITE, .310))
    # rear cover: cross-shaped carrier + housing + cable spout
    cross = (cq.Workplane("XZ", origin=(0,-14,0)).polyline([(-24,64),(24,64),(33,32),(65,24),(65,-24),(33,-32),
             (24,-64),(-24,-64),(-33,-32),(-65,-24),(-65,24),(-33,32)]).close().extrude(-40).edges("|Y").fillet(5))
    cross = cross.cut(parab(-T-.2))
    hous = prism(60, 72, 16, Y_BACK, -5).edges("<Y").fillet(4)
    spout = prism(44, 50, 8, -44, -14).translate((0,0,-52)).intersect(ybox(0,-50,60,60,-60,0))
    rear = cross.union(hous).union(spout).cut(opening(0).intersect(ybox(0,0,200,200,-40,60)))
    rear = rear.cut(cq.Workplane("XY").box(30, 24, 30).translate((0,-29,-66)))   # RJ45 bay
    rear = rear.cut(cq.Workplane("YZ", origin=(-50,0,0)).center(-43.3,0).circle(3.2).extrude(100))
    P.append(("Rear_cover", rear, GREY, .160))
    # stock pole bracket (outside the 207 mm depth): pivots on the M6 cross bolt, elevation slot, V saddle
    PV = -43.3
    br = None
    for s in (1,-1):
        pl = (cq.Workplane("YZ", origin=(s*30.6,0,0)).polyline([(PV+10,12),(PV-12,25),(-74,25),(-74,-25),(PV-12,-25),(PV+10,-12)])
              .close().extrude(s*4).edges("|X").fillet(3))
        pl = pl.cut(cq.Workplane("YZ", origin=(-50,0,0)).center(PV,0).circle(3.3).extrude(100))
        a = math.radians(38); r0, r1 = 14.5, 19.5
        pt = lambda r, t: (PV-r*math.cos(t), r*math.sin(t))
        slot = (cq.Workplane("YZ", origin=(-50,0,0)).moveTo(*pt(r0,a)).threePointArc(pt(r0,0),pt(r0,-a)).lineTo(*pt(r1,-a))
                .threePointArc(pt(r1,0),pt(r1,a)).close().extrude(100))
        pl = pl.cut(slot); br = pl if br is None else br.union(pl)
    br = br.union(ybox(0,0,62,50,-82,-65))
    br = br.cut(cq.Workplane("XY").box(100,100,18).translate((0,-85,0)).intersect(
         cq.Workplane("XY",origin=(0,POLE_Y,-9)).circle(POLE_D/2+1.6).extrude(18)))
    br = br.cut(cq.Workplane("XY",origin=(0,POLE_Y,-60)).circle(POLE_D/2).extrude(120))
    P.append(("Pole_bracket", br, GREY, .080))
    bolt = (cq.Workplane("YZ", origin=(-39.5,0,0)).center(PV,0).circle(3).extrude(79)
            .union(cq.Workplane("YZ", origin=(-43.5,0,0)).center(PV,0).polygon(6,11).extrude(4))
            .union(cq.Workplane("YZ", origin=(34.7,0,0)).center(PV,0).polygon(6,11).extrude(5)))
    P.append(("M6x79_hinge_bolt", bolt, STEEL, .025))
    ring = cq.Workplane("XY",origin=(0,POLE_Y,-6)).circle(POLE_D/2+1.2).circle(POLE_D/2).extrude(12)
    ring = ring.union(cq.Workplane("XY").box(14,9,12).translate((0,POLE_Y-POLE_D/2-5.2,0)))
    P.append(("Pole_strap", ring, STEEL, .025))
    return P
