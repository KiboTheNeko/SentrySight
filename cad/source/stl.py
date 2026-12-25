"""Exports print-ready STL files (mm), each already lying on z=0 in its print orientation."""
import cadquery as cq, math, os, sys, trimesh, numpy as np, mech
from mech import *
from gears import gear
OUT=sys.argv[1]
def flip(s): return s.rotate((0,0,0),(1,0,0),180)
def side(s,ax,a): return s.rotate((0,0,0),ax,a)
G=mech.gearbox("P",98,True)
def g_print(z,x,face,bore,flat=None,keyw=None,keyr=None):
    s=gear(z,x,face,thin=.10).cut(cyl(O,bore,-1,60))
    return s
kw=lambda w,r,z: key(O,w+.15,0,r+.1,-1,z)
g15=gear(15,.12,12,thin=.10).translate((0,0,0)).union(cyl(O,8.5,12,17.5)).cut(cyl(O,2.6,-1,40).cut(box(2.1,5,-5,5,-1,40))).cut(cq.Workplane("YZ",origin=(0,0,14.8)).circle(1.3).extrude(12))
g30=gear(30,-.12,12,thin=.10).union(cyl(O,11,12,16)).cut(cyl(O,4.08,-1,40)).cut(kw(3,5.4,40))
g16=gear(16,.12,15,thin=.10).cut(cyl(O,4.08,-1,40)).cut(kw(3,5.4,40))
g75=gear(75,-.12,15,thin=.10).union(cyl(O,14,15,16.5)).union(cyl(O,8.5,15,18.5)).cut(cyl(O,6.08,-1,40)).cut(kw(4,7.8,40))
for k in range(6): g75=g75.cut(cyl((31.5*math.cos(k*math.pi/3+.5),31.5*math.sin(k*math.pi/3+.5)),11,-1,40))
cou=box(-50,50,-20,20,0,6).edges("|Z").fillet(4)
for i,(r,ri) in enumerate(((14.025,8.025),(14.075,8.075),(14.125,8.125))):
    cou=cou.cut(cyl((-32+32*i,3),r,1.5,7)).cut(cyl((-32+32*i,3),11,-1,3))
    for k in range(i+1): cou=cou.cut(cyl((-34+32*i+4*k,-15.8),1,4.5,7))
cou=cou.union(box(50,112,-20,20,0,6).edges("|Z").fillet(4)).union(box(44,56,-20,20,0,6))
for i,r in enumerate((8.025,8.075,8.125)):
    c=(62+19*i,6); cou=cou.cut(cyl(c,r,1.5,7)).cut(cyl(c,6,-1,3))
    for k in range(i+1): cou=cou.cut(cyl((c[0]-2+3*k,-5.5),.8,4.5,7))
cou=cou.cut(cyl((66,-14),2.0,-1,7)).cut(cyl((80,-14),6.1,-1,7)).cut(cyl((98,-14),1.7,-1,7))
R=dict()
tilt_h=[s for n,s,c,m,g in mech.build() if n=="Tilt_bearing_housing_left"][0]
A="1_print_these/"; B="2_optional_gears/"
pc=cover_shell(-62,69,True,50,67).cut(cyl(O,17,60,75))
tc=cover_shell(-54,60,False,-52,60).cut(cq.Workplane("YZ",origin=(100,-40,25)).circle(6.25).extrude(20))
R[A+"00_fit_test_x1"]=cou
R[A+"01_gearbox_plate_A_x2"]=None
R[A+"02_gearbox_plate_B_x2"]=flip(G["P_gearbox_plate_B"][0])
R[A+"03_gearbox_spacer_44mm_x8"]=ringc(O,7,2.75,0,44)
R[A+"04_pan_column_62mm_x4"]=ringc(O,7,2.75,0,62)
R[A+"05_output_shaft_spacer_x2"]=ringc(O,8.5,6.1,0,21.5)
R[A+"06_layshaft_spacer_7mm_x2"]=ringc(O,5.25,4.1,0,7)
R[A+"07_layshaft_spacer_5.5mm_x2"]=ringc(O,5.25,4.1,0,5.5)
R[A+"08_encoder_holder_x3"]=encoder_holder()
R[A+"09_magnet_cap_12mm_shaft_x2"]=magnet_cap(O,6)
R[A+"10_magnet_cap_8mm_shaft_x1"]=magnet_cap(O,4)
R[A+"11_tilt_bearing_housing_x1"]=side(tilt_h,(0,1,0),-90)
R[A+"12_pan_cover_x1"]=flip(pc)
R[A+"13_tilt_cover_x1"]=tc
R[A+"01_gearbox_plate_A_x2"]=flip(G["P_gearbox_plate_A"][0])
R[B+"gear_15T_motor_pinion_x2"]=g15; R[B+"gear_30T_x2"]=g30; R[B+"gear_16T_pinion_x2"]=g16; R[B+"gear_75T_output_x2"]=g75
for d in (A,B): os.makedirs(OUT+d,exist_ok=True)
for n,s in R.items():
    b=s.val().BoundingBox(); s=s.translate((-(b.xmin+b.xmax)/2,-(b.ymin+b.ymax)/2,0))
    cq.exporters.export(s,OUT+n+".stl",tolerance=.02,angularTolerance=.12)
    t=trimesh.load(OUT+n+".stl"); t.apply_translation([0,0,-t.bounds[0][2]]); t.export(OUT+n+".stl")
    t=trimesh.load(OUT+n+".stl"); e=t.extents; nz=t.face_normals[:,2]; zc=t.triangles[:,:,2].max(1)
    ov=t.area_faces[(nz<-.77)&(zc>.05)].sum(); bed=t.area_faces[(nz<-.99)&(zc<.05)].sum()
    print(f"{n:48s} {e.round(1)} wt {t.is_watertight} bodies {t.body_count} cad/mesh vol {s.val().Volume()/t.volume:.4f} bed {bed:.0f} overhang {ov:.0f}mm2 solid {t.volume*1.27e-3:.0f} g A1 {'ok' if max(e)<=250 else 'TOO BIG'}")
