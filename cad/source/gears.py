"""Involute spur gears, module 1.5, 20 deg, with profile shift x (pinion +, wheel -) and thinned teeth."""
import cadquery as cq, math
M, PA = 1.5, math.radians(20)
inv = lambda a: math.tan(a)-a
def geom(z, x): 
    r = M*z/2
    return dict(r=r, ra=r+M*(1+x), rf=r-M*(1.25-x), rb=r*math.cos(PA))
def gear(z, x, face, thin=0.04, rot=0.0):
    """tooth 0 centred on +X, then rotated by rot (rad). thin = tooth thinning per gear at the pitch circle, mm"""
    g = geom(z, x); r, ra, rf, rb = g["r"], g["ra"], g["rf"], g["rb"]
    s = M*(math.pi/2+2*x*math.tan(PA))-thin
    half = lambda q: s/(2*r)+inv(PA)-inv(math.acos(min(1, rb/q)))
    r0 = max(rb, rf+.05); n = 7
    rs = [r0+(ra-r0)*(i/(n-1))**1.5 for i in range(n)]
    P = lambda q, a: (q*math.cos(a+rot), q*math.sin(a+rot))
    pit = 2*math.pi/z
    w = cq.Workplane("XY").moveTo(*P(rf, -half(r0)))
    for i in range(z):
        c = i*pit
        lo = [P(q, c-half(q)) for q in rs]; hi = [P(q, c+half(q)) for q in reversed(rs)]
        if i: w = w.threePointArc(P(rf, c-pit/2), P(rf, c-half(r0)))
        if r0 > rf+.06: w = w.lineTo(*lo[0])
        else: w = w.lineTo(*lo[0])
        w = w.spline(lo[1:], includeCurrent=True).threePointArc(P(ra, c), hi[0])
        w = w.spline(hi[1:], includeCurrent=True).lineTo(*P(rf, c+half(r0)))
    w = w.threePointArc(P(rf, -pit/2), P(rf, -half(r0)))
    return w.close().extrude(face)
