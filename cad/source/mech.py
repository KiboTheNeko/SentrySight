"""Two-axis pan/tilt drive for the CPE710. Units mm. World frame: origin where pan and tilt axes cross,
X = tilt axis, Y = boresight at tilt 0, Z = pan axis (up)."""
import cadquery as cq, math
from gears import gear, geom, M
AL, ST, DK, PCB, BLK, OR = (.80,.81,.84),(.60,.62,.65),(.25,.26,.28),(.05,.30,.55),(.12,.12,.13),(.90,.55,.12)
CLR, PETG = (.85,.88,.85,.30), (.20,.45,.85)
RHO = dict(al=2.70e-6, st=7.85e-6, petg=1.27e-6, pcb=1.9e-6, abs=1.1e-6)
Y_AXIS = 20.0                    # tilt axis position in the antenna frame (ahead of the dish vertex)
XI, XM = 68.25, 33.75            # stage-2 and stage-1 centre distances
PHI = math.radians(130)
O, I = (0.,0.), (XI,0.)
Mo = (XI+XM*math.cos(PHI), XM*math.sin(PHI))
POSTS = [(-46.7,46.7),(-46.7,-46.7),(90,-40),(92,41)]
# clearances for FDM-printed PETG/ASA parts (radius, mm)
RB12, RB8 = 14.075, 8.075        # 6001 and 688 bearing seats (28.15 / 16.15 dia)
LIP12, LIP8 = 12.3, 6.8          # seat lips, touch the outer race only
COVER_SCREWS = [((-56.7,-25),-1), ((-56.7,25),-1), ((100.5,-20),1), ((101.5,20),1)]   # M3 into plate B edge
ZB = 60.0                        # outer face of gearbox plate B
BASE_TOP, BASE_T = -200.0, 8.0
ZP = -306.0                      # pan module z=0 in world
XT = 284.0                       # tilt module: world x = XT - local z

wp = lambda z: cq.Workplane("XY", origin=(0,0,z))
def cyl(c, r, z0, z1): return cq.Workplane("XY", origin=(c[0],c[1],z0)).circle(r).extrude(z1-z0)
def ringc(c, ro, ri, z0, z1): return cq.Workplane("XY", origin=(c[0],c[1],z0)).circle(ro).circle(ri).extrude(z1-z0)
def box(x0,x1,y0,y1,z0,z1): return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0).translate(((x0+x1)/2,(y0+y1)/2,(z0+z1)/2))
def hull(z0, z1, r=10):
    """convex outline around the four posts"""
    pts = POSTS; cx=sum(p[0] for p in pts)/4; cy=sum(p[1] for p in pts)/4
    pts = sorted(pts, key=lambda p: math.atan2(p[1]-cy,p[0]-cx)); out=[]
    for i,p in enumerate(pts):
        a,b = pts[i-1], pts[(i+1)%4]
        def nrm(u,v): L=math.hypot(v[0]-u[0],v[1]-u[1]); return ((v[1]-u[1])/L,-(v[0]-u[0])/L)
        n0,n1 = nrm(a,p), nrm(p,b); m=(n0[0]+n1[0],n0[1]+n1[1]); L=math.hypot(*m)
        out.append(((p[0]+r*n0[0],p[1]+r*n0[1]),(p[0]+r*m[0]/L,p[1]+r*m[1]/L),(p[0]+r*n1[0],p[1]+r*n1[1])))
    w = wp(z0).moveTo(*out[0][0]).threePointArc(out[0][1],out[0][2])
    for a,b,c in out[1:]: w = w.lineTo(*a).threePointArc(b,c)
    return w.close().extrude(z1-z0)
def shcs(c, d, z_seat, L, up=True):
    """cap screw, head above z_seat (up) or below it"""
    s = 1 if up else -1
    a = cyl(c, d/2, min(z_seat, z_seat-s*L), max(z_seat, z_seat-s*L))
    return a.union(cyl(c, d*.8, min(z_seat, z_seat+s*d), max(z_seat, z_seat+s*d)))
def motor_sq(w, z0, z1, ch):
    return (cq.Workplane("XY",origin=(0,0,z0)).rect(w,w).extrude(z1-z0).edges("|Z").chamfer(ch)
            .rotate((0,0,0),(0,0,1),math.degrees(PHI)).translate((Mo[0],Mo[1],0)))
MB = [(Mo[0]+21.92*math.cos(PHI+math.radians(45+90*k)), Mo[1]+21.92*math.sin(PHI+math.radians(45+90*k))) for k in range(4)]
def key(c, w, h0, h1, z0, z1): return box(c[0]+h0,c[0]+h1,c[1]-w/2,c[1]+w/2,z0,z1)
def bearing(c, do, di, z0, z1):
    t=(do-di)/2
    b = ringc(c, do/2, di/2, z0, z1)
    return b.cut(ringc(c, do/2-.28*t, di/2+.28*t, z0, z0+.4)).cut(ringc(c, do/2-.28*t, di/2+.28*t, z1-.4, z1))

def gearbox(tag, shaft_top, vernier):
    """identical for both axes. returns {part: (solid, colour, mass kg, moves_with_output)}"""
    P = {}
    def add(n, s, col, rho=None, mass=None, out=False):
        P[f"{tag}_{n}"] = (s, col, mass if mass else s.val().Volume()*RHO[rho], out)
    A = hull(0,8).cut(cyl(O,RB12,2,9)).cut(cyl(O,LIP12,-1,3)).cut(cyl(I,RB8,3,9)).cut(cyl(I,LIP8,-1,4))
    A = A.cut(motor_sq(42.7,-1,3,3.5)).cut(cyl(Mo,11.3,-1,9))
    for b in MB: A = A.cut(cyl(b,1.7,-1,9)).cut(cyl(b,3.1,6.5,9))
    B = hull(52,60).cut(cyl(O,RB12,51,58)).cut(cyl(O,LIP12,51,61)).cut(cyl(I,RB8,51,57)).cut(cyl(I,LIP8,51,61))
    for (x,y),s in COVER_SCREWS: B = B.cut(cq.Workplane('YZ',origin=(x-s*7,y,56)).circle(2.0).extrude(s*10))    # 4.0 mm for M3 heat-set inserts
    for c in [O]+([I] if vernier else []):
        for q in enc_holes(c): A = A.cut(cyl(q,1.7,-1,9))
    for p in POSTS: A = A.cut(cyl(p,2.75,-1,9)); B = B.cut(cyl(p,2.75,51,61))
    for c in ((38,-26),(-28,0),(38,30)): B = B.cut(cyl(c,11,51,61))
    A = A.cut(cyl((33,-28),11,-1,9)).cut(cyl((-30,0),10,-1,9))
    add("gearbox_plate_A", A, OR, "petg"); add("gearbox_plate_B", B, OR, "petg")
    sp=None
    for p in POSTS:
        t = ringc(p,7,2.75,8,52); sp = t if sp is None else sp.union(t)
    add("gearbox_spacers_x4", sp, OR, "petg")
    # motor
    m = motor_sq(42.3,-45,3,4).union(cyl(Mo,11,3,5)).union(cyl(Mo,2.5,5,27))
    m = m.cut(box(Mo[0]+2,Mo[0]+4,Mo[1]-4,Mo[1]+4,9,28))
    add("motor_17HS8401", m, DK, mass=.36)
    ms=None
    for b in MB: t=shcs(b,3,6.5,8); ms = t if ms is None else ms.union(t)
    add("motor_screws_M3_x4", ms, ST, "st")
    # meshing phase: wheel tooth gap on the pinion side
    a1 = math.atan2(Mo[1]-I[1], Mo[0]-I[0])
    bore5 = cyl(O,2.55,-1,40).cut(box(2.05,5,-5,5,-1,40))
    p15 = gear(15,.12,12,rot=0).translate((0,0,15)).union(cyl(O,8.5,9.5,15)).cut(bore5).cut(
          cq.Workplane("YZ",origin=(0,0,12.2)).circle(1.25).extrude(12))
    add("pinion_15T", p15.translate((Mo[0],Mo[1],0)), ST, "st")
    # tooth 0 of the pinion is on +X; find pinion phase along the centre line and set the 30T gap there
    def mate(z1, z2, a_pin):              # a_pin: direction from pinion centre to wheel centre
        ph = (0-a_pin) % (2*math.pi/z1)   # tooth position relative to centre line
        return a_pin+math.pi - ph*z1/z2*1.0 + math.pi/z2
    r30 = mate(15,30,a1+math.pi)
    k8 = key(O,3,2.2,5.4,14.9,46.6)
    g30 = gear(30,-.12,12,rot=r30).translate((0,0,15)).union(cyl(O,11,27,31))
    g30 = g30.cut(cyl(O,4,10,50)).cut(k8)
    add("gear_30T", g30.translate((XI,0,0)), ST, "st")
    g16 = gear(16,.12,15,rot=0).translate((0,0,31.5)).cut(cyl(O,4,10,50)).cut(k8)
    add("pinion_16T", g16.translate((XI,0,0)), ST, "st")
    r75 = mate(16,75,math.pi)
    g75 = gear(75,-.12,15,rot=r75).translate((0,0,31.5)).union(cyl(O,8.5,46.5,50))
    for z0,z1 in ((30,35.5),(42.5,46.5)): g75 = g75.cut(ringc(O,48,15,z0,z1))
    for k in range(6): g75 = g75.cut(cyl((31.5*math.cos(k*math.pi/3+.5),31.5*math.sin(k*math.pi/3+.5)),11,30,47))
    k12 = key(O,4,3.5,7.8,32,46)
    g75 = g75.cut(cyl(O,6,29,51)).cut(key(O,4,3.5,7.8,29,51))
    add("gear_75T", g75, ST, "st", out=True)
    # shafts
    s8 = cyl(I,4,-1,57).cut(k8.translate((XI,0,0)))
    add("layshaft_8mm", s8, ST, "st"); add("layshaft_key_3x3", key(I,3,2.2,5.4,15,46.4), ST, "st")
    add("layshaft_spacers", ringc(I,5.25,4.1,8,15).union(ringc(I,5.25,4.1,46.5,52)), OR, "petg")
    s12 = cyl(O,6,-1,shaft_top).cut(k12).cut(key(O,4,3.5,7.8,ZB+16,ZB+29))
    add("output_shaft_12mm", s12, ST, "st", out=True)
    add("output_key_4x4", k12, ST, "st", out=True); add("output_spacer", ringc(O,8.5,6.1,10,31.5), OR, "petg", out=True)
    add("bearings_6001-2RS_x2", bearing(O,28,12,2,10).union(bearing(O,28,12,50,58)), DK, mass=.044)
    add("bearings_688Z_x2", bearing(I,16,8,3,8).union(bearing(I,16,8,52,57)), DK, mass=.008)
    # AS5048A encoders under plate A: magnet on the shaft end, 1.2 mm air gap
    def encoder(c, r, name, out):
        add(name+"_magnet_cap", magnet_cap(c,r), OR, "petg", out=out)
        add(name+"_magnet_6x2.5", cyl(c,3,-6,-3.5), BLK, "st", out=out)
        pcb = box(-9.5,9.5,-20,8,-10,-8.4).union(box(-2.5,2.5,-3.2,3.2,-8.4,-7.2))
        add(name+"_AS5048A", at_enc(pcb,c), PCB, mass=.004); add(name+"_holder", at_enc(encoder_holder(),c), OR, "petg")
    encoder(O,6,"encoder",True)
    if vernier: encoder(I,4,"encoder_vernier",False)
    return P

def at_enc(s, c):
    """place an encoder part under shaft c; the layshaft one is turned so it points away from the motor"""
    return (s if c==O else s.rotate((0,0,0),(0,0,1),math.degrees(PHI)-90)).translate((c[0],c[1],0))
def enc_holes(c):
    a = 0 if c==O else PHI-math.pi/2
    return [(c[0]+x*math.cos(a)+26*math.sin(a), c[1]+x*math.sin(a)-26*math.cos(a)) for x in (-7.5,7.5)]
def encoder_holder():
    """tray for a board up to 19.6 x 28.4 mm, chip 1.2 mm below the magnet; two M3 bolts to plate A"""
    h = box(-11.8,11.8,-30.5,10,-12.5,-6.8).union(box(-11.8,11.8,-30.5,-21.5,-12.5,0))
    h = h.cut(box(-9.8,9.8,-20.3,8.1,-10,1)).cut(box(-6,6,-17,5,-13,0)).cut(box(-6,6,-21.6,-20,-10,-5))
    for x in (-7.5,7.5): h = h.cut(cyl((x,-26),1.7,-13,1)).cut(cyl((x,-26),3.1,-13,-9.3))
    return h
def magnet_cap(c, r):
    """glued on the shaft end (z=-1); 6 x 2.5 mm diametric magnet in the lower pocket"""
    top = 1.3 if r > 5 else 2.3
    return cyl(c, 7.5 if r > 5 else 5.6, -6, top).cut(cyl(c, r+.05, -1, top+1)).cut(cyl(c,3.05,-7,-3.45))
def cover_shell(z0, z1, closed_top, rib0, rib1):
    """rain cover: 2.5 mm walls, one closed end, four ribs with M3 holes into plate B"""
    o = box(-63.5,107.5,-63.5,63.5,z0,z1).edges("|Z").fillet(14)
    i = box(-61,105,-61,61,z0-1 if closed_top else z0+2.5, z1-2.5 if closed_top else z1+1).edges("|Z").fillet(11.5)
    s = o.cut(i)
    for (x,y),d in COVER_SCREWS:
        s = s.union(box(-61.5,-57.1,y-5,y+5,rib0,rib1) if d<0 else box(102.2,105.5,y-5,y+5,rib0,rib1))
    for (x,y),d in COVER_SCREWS:
        s = s.cut(cq.Workplane("YZ",origin=(x-d*2,y,56)).circle(1.7).extrude(d*20))
    return s
def hub(z0):
    """flanged output hub: barrel z0..z0+20, flange up to z0+28; keyed to 12 mm shaft"""
    h = cyl(O,14,z0,z0+20).union(cyl(O,30,z0+20,z0+28)).cut(cyl(O,6,z0-1,z0+29)).cut(key(O,4,3.5,7.8,z0-1,z0+20))
    for k in range(4): h = h.cut(cyl((22*math.cos(math.pi/4+k*math.pi/2),22*math.sin(math.pi/4+k*math.pi/2)),2.1,z0+19,z0+29))
    return h
def tilt_xf(s):      # local x->-Z, y->-Y, z->-X
    pl = cq.Plane(origin=(XT,0,0), xDir=(0,0,-1), normal=(-1,0,0))
    return cq.Workplane(obj=s.val().moved(cq.Location(pl)))

def build():
    """list of (name, solid, colour, mass, group) ; group fixed / pan / tilt"""
    R = []
    add = lambda n,s,c,rho=None,mass=None,g="pan": R.append((n,s,c,mass if mass else s.val().Volume()*RHO[rho],g))
    # ---------------- pan drive (on the mast)
    dn = lambda s: s.translate((0,0,ZP))
    for n,(s,c,m,o) in gearbox("Pan", 98, True).items(): R.append((n,dn(s),c,m,"pan" if o else "fixed"))
    C = box(-63.5,107.5,-63.5,63.5,-70,-62).edges("|Z").fillet(14)
    for p in POSTS: C = C.cut(cyl(p,2.75,-71,-61))
    fl = [(27*math.cos(k*math.pi/2+math.pi/4)*1.25,27*math.sin(k*math.pi/2+math.pi/4)*1.25) for k in range(4)]
    for p in fl: C = C.cut(cyl(p,3.3,-71,-61))
    C = C.cut(cyl((60,-35),9,-71,-61))
    add("Pan_base_plate", dn(C), AL, "al", g="fixed")
    sp=None; bl=None
    for p in POSTS:
        t = ringc(p,7,2.75,-62,0); sp = t if sp is None else sp.union(t)
        b = shcs(p,5,ZB,138); bl = b if bl is None else bl.union(b)
    add("Pan_base_columns_x4", dn(sp), OR, "petg", g="fixed")
    add("Pan_through_bolts_M5_x4", dn(bl), ST, "st", g="fixed")
    sock = cyl(O,45,-78,-70).union(cyl(O,29,-148,-78)).cut(cyl(O,24.2,-149,-74))
    sock = sock.cut(box(-1,1,-40,0,-149,-82)).union(box(-9,-1,-41,-27,-140,-95)).union(box(1,9,-41,-27,-140,-95)).cut(cyl(O,24.2,-149,-74))
    for p in fl: sock = sock.cut(cyl(p,3.3,-79,-69))
    for z in (-108,-128): sock = sock.cut(cq.Workplane("YZ",origin=(-10,0,z)).center(-35,0).circle(3.3).extrude(20))
    add("Mast_socket_48mm", dn(sock), ST, "al", g="fixed")
    mb=None
    for p in fl:
        t = shcs(p,6,-62,24); mb = t if mb is None else mb.union(t)
    add("Mast_socket_bolts_M6_x4", dn(mb), ST, "st", g="fixed")
    add("Mast_tube_48mm_section", dn(ringc(O,24.1,21.2,-420,-74)), ST, "st", g="fixed")
    cv = cover_shell(-62, 69, True, 50, 67).cut(cyl(O,17,60,75))
    add("Pan_cover_PETG", dn(cv), CLR, "petg", g="fixed")
    # RTK GNSS arm
    arm = ringc(O,30,24.1,-230,-200).union(box(28,520,-10,10,-225,-205)).cut(box(20,519,-8,8,-223,-207)).cut(cyl(O,24.1,-231,-199))
    add("GNSS_arm_500mm", dn(arm), AL, "al", g="fixed")
    add("GNSS_antenna_LG290P", dn(cyl((500,0),6,-205,-165).union(cyl((500,0),31,-165,-143).edges(">Z").fillet(6))), (.95,.95,.95), mass=.12, g="fixed")
    # ---------------- yoke (turns with pan)
    add("Pan_output_hub", dn(hub(70)), ST, "al"); add("Pan_hub_key_4x4", dn(key(O,4,3.5,7.8,76,89)), ST, "st")
    zb0, zb1 = BASE_TOP-BASE_T, BASE_TOP
    base = box(-232,232,-50,50,zb0,zb1).edges("|Z").fillet(6)
    base = base.cut(cyl(O,6.2,zb0-1,zb1+1))
    for k in range(4): base = base.cut(cyl((22*math.cos(math.pi/4+k*math.pi/2),22*math.sin(math.pi/4+k*math.pi/2)),2.6,zb0-1,zb1+1))
    for s in (1,-1):
        for x in (75,130): base = base.cut(cyl((s*x,0),21,zb0-1,zb1+1))
    hs=None
    for k in range(4):
        t=shcs((22*math.cos(math.pi/4+k*math.pi/2),22*math.sin(math.pi/4+k*math.pi/2)),5,zb1,15) ; hs=t if hs is None else hs.union(t)
    add("Yoke_base_plate", base, AL, "al"); add("Yoke_hub_screws_M5_x4", hs, ST, "st")
    def side(s):
        prof = (cq.Workplane("YZ",origin=(218 if s>0 else -224,0,0)).polyline([(-50,zb1),(50,zb1),(58,-110),(58,20),(30,62),(-30,62),(-58,20),(-58,-110)]).close().extrude(6).edges("|X").fillet(8))
        prof = prof.cut(cq.Workplane("YZ",origin=(-300,0,0)).center(0,-152).slot2D(56,34).extrude(600))
        r = 15.2 if s>0 else 14
        prof = prof.cut(cq.Workplane("YZ",origin=(-300,0,0)).circle(r).extrude(600))
        return prof
    right = side(1); left = side(-1)
    pb=None
    for p in POSTS:
        right = right.cut(tilt_xf(cyl(p,2.75,55,70)))
        b = shcs(p,5,0,70,up=False); pb=b if pb is None else pb.union(b)
    for p in ((25,20),(-25,20),(25,-20),(-25,-20)):
        left = left.cut(cq.Workplane("YZ",origin=(-300,0,0)).center(*p).circle(2.1).extrude(200))
    add("Yoke_side_plate_right", right, AL, "al"); add("Yoke_side_plate_left", left, AL, "al")
    add("Tilt_through_bolts_M5_x4", tilt_xf(pb), ST, "st")
    ang=None
    for s in (1,-1):
        a = box(188,218,-42,42,zb1,zb1+4).union(box(214,218,-42,42,zb1,zb1+22)) if s>0 else box(-218,-188,-42,42,zb1,zb1+4).union(box(-218,-214,-42,42,zb1,zb1+22))
        ang = a if ang is None else ang.union(a)
    add("Yoke_corner_angles_x2", ang, ST, "al")
    # ---------------- tilt drive (on the right side plate)
    for n,(s,c,m,o) in gearbox("Tilt", 89.5, False).items(): R.append((n,tilt_xf(s),c,m,"tilt" if o else "pan"))
    cv = cover_shell(-54, 60, False, -52, 60).cut(cq.Workplane("YZ",origin=(100,-40,25)).circle(6.25).extrude(20))  # PG7 gland
    add("Tilt_cover_PETG", tilt_xf(cv), CLR, "petg")
    # hubs on both sides (same part family as the pan hub, shorter)
    def thub():
        h = cyl(O,12,ZB+8,ZB+19).union(cyl(O,24,ZB+19,ZB+24)).cut(cyl(O,6,ZB,ZB+30)).cut(key(O,4,3.5,7.8,ZB+5,ZB+30))
        for k in range(4): h = h.cut(cyl((18*math.cos(math.pi/4+k*math.pi/2),18*math.sin(math.pi/4+k*math.pi/2)),1.7,ZB,ZB+30))
        return h
    tk = key(O,4,3.5,7.8,ZB+16,ZB+24)
    hR = tilt_xf(thub()); kR = tilt_xf(tk)
    add("Tilt_hub_right", hR, ST, "al", g="tilt"); add("Tilt_hub_left", hR.mirror("YZ"), ST, "al", g="tilt")
    add("Tilt_hub_key_right", kR, ST, "st", g="tilt"); add("Tilt_hub_key_left", kR.mirror("YZ"), ST, "st", g="tilt")
    stub = tilt_xf(cyl(O,6,40,89.5).cut(key(O,4,3.5,7.8,ZB+16,ZB+29))).mirror("YZ")
    add("Tilt_stub_shaft_left", stub, ST, "st", g="tilt")
    bL = cq.Workplane("YZ",origin=(-234,0,0)).circle(14).circle(6).extrude(8)
    add("Tilt_bearing_left_6001-2RS", bL, DK, mass=.022)
    hs_ = cq.Workplane("YZ",origin=(-236,0,0)).rect(66,56).extrude(12).edges("|X").fillet(8).cut(cq.Workplane("YZ",origin=(-234,0,0)).circle(RB12).extrude(20)).cut(cq.Workplane("YZ",origin=(-240,0,0)).circle(LIP12).extrude(30))
    for p in ((25,20),(-25,20),(25,-20),(-25,-20)): hs_ = hs_.cut(cq.Workplane("YZ",origin=(-240,0,0)).center(*p).circle(2.1).extrude(30))
    add("Tilt_bearing_housing_left", hs_, OR, "petg")
    # ---------------- cradle (turns with tilt)
    yp = -85.0-Y_AXIS
    arm = (cq.Workplane("YZ",origin=(194,0,0)).polyline([(-24,30),(yp-13,76),(yp-13,-76),(-24,-30),(128,-15),(128,15)]).close().extrude(6).edges("|X").fillet(6))
    arm = arm.cut(cq.Workplane("YZ",origin=(190,0,0)).circle(6.2).extrude(12))
    arm = arm.cut(cq.Workplane("YZ",origin=(190,0,0)).polyline([(-44,20),(yp+16,46),(yp+16,-46),(-44,-20)]).close().extrude(12).edges("|X").fillet(6))
    for k in range(4): arm = arm.cut(cq.Workplane("YZ",origin=(190,0,0)).center(18*math.cos(math.pi/4+k*math.pi/2),18*math.sin(math.pi/4+k*math.pi/2)).circle(2.2).extrude(12))
    arm = arm.cut(cq.Workplane("YZ",origin=(190,0,0)).center(88,0).slot2D(64,6.4).extrude(12))
    for z in (62,-62): arm = arm.cut(cq.Workplane("YZ",origin=(190,0,0)).center(yp,z).circle(2.7).extrude(12))
    add("Cradle_arm_right", arm, AL, "al", g="tilt"); add("Cradle_arm_left", arm.mirror("YZ"), AL, "al", g="tilt")
    for z,n in ((62,"top"),(-62,"bottom")):
        b = box(-194,194,yp-10,yp+10,z-10,z+10).cut(box(-188,188,yp-8.5,yp+8.5,z-8.5,z+8.5))
        b = b.cut(cyl((0,yp),4.2,z-12,z+12)); 
        add(f"Cradle_crossbar_{n}", b, AL, "al", g="tilt")
        e=None
        for s in (1,-1):
            t=cq.Workplane("YZ",origin=(206,0,0)).center(yp,z).circle(2.5).extrude(-18).union(cq.Workplane("YZ",origin=(200,0,0)).center(yp,z).circle(4).extrude(5))
            t = t if s>0 else t.mirror("YZ"); e = t if e is None else e.union(t)
        add(f"Crossbar_screws_M5_{n}", e, ST, "st", g="tilt")
    add("Antenna_pole_stub_32mm", ringc((0,yp),16,4.2,-52,52).cut(ringc((0,yp),13.5,7,-46,46)), AL, "al", g="tilt")
    add("Pole_stub_rod_M8", cyl((0,yp),4,-80,80).union(cyl((0,yp),6.5,72,78.5)).union(cyl((0,yp),6.5,-78.5,-72)), ST, "st", g="tilt")
    TY, TL = TRIM
    for s,n in ((1,"right"),(-1,"left")):
        w = box(174,194,TY-TL/2,TY+TL/2,-20,20).edges("|X").fillet(3).cut(cq.Workplane("YZ",origin=(170,0,0)).center(TY,0).circle(3.2).extrude(40))
        sc = cq.Workplane("YZ",origin=(168,0,0)).center(TY,0).circle(3).extrude(36).union(cq.Workplane("YZ",origin=(170,0,0)).center(TY,0).circle(5).extrude(4)).union(cq.Workplane("YZ",origin=(200,0,0)).center(TY,0).polygon(6,11).extrude(5))
        add(f"Trim_weight_{n}", w if s>0 else w.mirror("YZ"), OR, "st", g="tilt")
        add(f"Trim_bolt_M6_{n}", sc if s>0 else sc.mirror("YZ"), ST, "st", g="tilt")
    add("IMU_ICM-42688-P_case", box(60,90,yp-9,yp+9,72,84), PETG, mass=.02, g="tilt")
    # ---------------- control box on the left side plate (balances the tilt motor)
    bx = box(-300,-238,-75,75,-190,-40).edges("|X").fillet(8)
    shell = bx.cut(box(-297,-241,-72,72,-187,-43).edges("|X").fillet(5))
    lid = shell.intersect(box(-301,-290,-80,80,-200,0)); shell = shell.cut(box(-301,-290,-80,80,-200,0))
    add("Control_box_body_IP65", shell, (.70,.72,.74), "abs"); add("Control_box_lid", lid, CLR, "abs")
    spc=None
    for y in (-35,35):
        for z in (-70,-175):
            t=cq.Workplane("YZ",origin=(-238,0,0)).center(y,z).circle(6).circle(2.2).extrude(14); spc=t if spc is None else spc.union(t)
    add("Control_box_standoffs_x4", spc, ST, "al")
    add("Control_backplate", box(-243.5,-241,-68,68,-183,-47), AL, "al")
    def brd(n,y,z,w,h,t,col=PCB,m=.01,tall=None):
        s = box(-250.1,-248.5,y,y+w,z,z+h)
        s = s.union(box(-248.5,-243.5,y+2,y+5,z+2,z+5)).union(box(-248.5,-243.5,y+w-5,y+w-2,z+h-5,z+h-2))
        s = s.union(box(-250.1-t,-250.1,y+w*.25,y+w*.75,z+h*.25,z+h*.75)); add(n,s,col,mass=m)
    brd("STM32F401_Black_Pill",-64,-100,53,21,2,BLK,.010)
    brd("TMC2209_pan_driver",-64,-128,20,16,12,(.45,.12,.12),.012); brd("TMC2209_tilt_driver",-36,-128,20,16,12,(.45,.12,.12),.012)
    brd("LM2596_buck_5V",-64,-170,43,21,11,(.10,.35,.15),.015); brd("W5500_ethernet",10,-108,28,55,13,PCB,.018)
    brd("LG290P_RTK_receiver",10,-172,50,42,4,PCB,.020)
    gl=None
    for y in (-45,-15,15,45):
        t=cyl((-268,y),9,-203,-190).cut(cyl((-268,y),4,-204,-180)); gl=t if gl is None else gl.union(t)
    add("Cable_glands_x4", gl, BLK, "abs")
    return R
TRIM = (95.0, 44.0)
