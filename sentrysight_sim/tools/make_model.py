#!/usr/bin/env python3
"""Writes models/cpe710_tracker/model.sdf from the CAD's mass_properties.json.
    python3 make_model.py mass_properties.json ../models/cpe710_tracker/model.sdf
"""
import json
import math
import sys

MAST_HEIGHT = 1.84                                    # ground to the point where the axes cross, m
XI, XM, PHI = 0.06825, 0.03375, math.radians(130)     # gear centre distances, from cad/source/mech.py
MX, MY = XI + XM * math.cos(PHI), XM * math.sin(PHI)

mass = json.load(open(sys.argv[1]))


def inertial(key):
    b = mass[key]
    I, c = b["inertia_about_com_kgm2"], [v / 1000 for v in b["com_mm"]]
    return (f'<inertial><pose>{c[0]:.5f} {c[1]:.5f} {c[2]:.5f} 0 0 0</pose><mass>{b["mass_kg"]}</mass><inertia>'
            f'<ixx>{I[0][0]}</ixx><iyy>{I[1][1]}</iyy><izz>{I[2][2]}</izz>'
            f'<ixy>{I[0][1]}</ixy><ixz>{I[0][2]}</ixz><iyz>{I[1][2]}</iyz></inertia></inertial>')


def mesh(name):
    return (f'<visual name="{name}_mesh"><geometry><mesh><uri>model://cpe710_tracker/meshes/{name}.obj</uri></mesh></geometry></visual>')


def cover(name):
    return (f'\n      <visual name="{name}_cover"><cast_shadows>false</cast_shadows><transparency>0.75</transparency>'
            f'<geometry><mesh><uri>model://cpe710_tracker/meshes/{name}_cover.obj</uri></mesh></geometry></visual>')


def link(name, body, extra=""):
    return f'\n    <link name="{name}">\n      {body}\n      {mesh(name)}{extra}\n    </link>'


def small_gear(name):
    # The gears' real mass is already in the pan, tilt and mast bodies. These links only turn on screen.
    return link(name, '<inertial><mass>0.001</mass><inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>'
                      '<gravity>false</gravity>')


def joint(name, parent, child, at, axis, lim=None):
    l = f'<limit><lower>{lim[0]}</lower><upper>{lim[1]}</upper></limit>' if lim else ''
    return (f'\n    <joint name="{name}" type="revolute"><parent>{parent}</parent><child>{child}</child>'
            f'<pose relative_to="__model__">{at[0]:.6f} {at[1]:.6f} {at[2]:.6f} 0 0 0</pose>'
            f'<axis><xyz>{axis}</xyz>{l}<dynamics><damping>0</damping><friction>0</friction></dynamics></axis></joint>')


beam = '''
      <visual name="beam">
        <pose>0 0.15 0 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <transparency>0.8</transparency>
        <geometry><mesh><uri>model://cpe710_tracker/meshes/beam.obj</uri></mesh></geometry>
        <material><ambient>0.1 0.7 1 1</ambient><diffuse>0.1 0.7 1 1</diffuse></material>
      </visual>'''
mast_low = f'''
      <visual name="mast_tube">
        <pose>0 0 {-(MAST_HEIGHT + 0.70) / 2:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>0.0241</radius><length>{MAST_HEIGHT - 0.70:.4f}</length></cylinder></geometry>
        <material><ambient>.6 .6 .65 1</ambient><diffuse>.6 .62 .65 1</diffuse></material>
      </visual>
      <collision name="mast_collision"><pose>0 0 {-MAST_HEIGHT / 2 - .2:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.05</radius><length>{MAST_HEIGHT - .4:.3f}</length></cylinder></geometry></collision>'''

sdf = f'''<?xml version="1.0"?>
<!-- Written by tools/make_model.py. Masses and inertias come from cad/mass_properties.json.
     Model origin = the point where the pan and tilt axes cross. X = tilt axis, Y = beam at zero, Z = pan axis. -->
<sdf version="1.9">
  <model name="cpe710_tracker">
    <self_collide>false</self_collide>
    <joint name="mast_to_ground" type="fixed"><parent>world</parent><child>mast</child></joint>'''
sdf += link("mast", inertial("fixed_body"), cover("mast") + mast_low)
sdf += link("pan", inertial("pan_body_excl_tilt"), cover("pan"))
sdf += link("tilt", inertial("tilt_body_incl_antenna"), beam)
for n in ("pan_motor_gear", "pan_layshaft", "tilt_motor_gear", "tilt_layshaft"):
    sdf += small_gear(n)
sdf += joint("pan_joint", "mast", "pan", (0, 0, 0), "0 0 1", (-5.2, 5.2))
sdf += joint("tilt_joint", "pan", "tilt", (0, 0, 0), "1 0 0", (-1.2, 3.3))
sdf += joint("pan_motor_joint", "mast", "pan_motor_gear", (MX, MY, 0), "0 0 1")
sdf += joint("pan_layshaft_joint", "mast", "pan_layshaft", (XI, 0, 0), "0 0 1")
sdf += joint("tilt_motor_joint", "pan", "tilt_motor_gear", (0, -MY, -MX), "1 0 0")
sdf += joint("tilt_layshaft_joint", "pan", "tilt_layshaft", (0, 0, -XI), "1 0 0")
sdf += "\n  </model>\n</sdf>\n"
open(sys.argv[2], "w").write(sdf)

# The half-power beam as a cone, 60 m long: 7 deg across the 366 mm side, 9 deg across the 280 mm side.
# A mesh, because SDF cones cannot be elliptical.
L, n = 60.0, 48
a, b = L * math.tan(math.radians(3.5)), L * math.tan(math.radians(4.5))
with open(sys.argv[2].replace("model.sdf", "meshes/beam.obj"), "w") as o:
    o.write("o beam\nv 0 0 0\n")
    for i in range(n):
        t = 2 * math.pi * i / n
        o.write(f"v {a * math.cos(t):.4f} {L} {b * math.sin(t):.4f}\n")
    for i in range(n):
        t = 2 * math.pi * (i + .5) / n
        o.write(f"vn {math.cos(t):.4f} -0.07 {math.sin(t):.4f}\n")
    for i in range(n):
        p, q = i + 2, (i + 1) % n + 2
        o.write(f"f 1//{i + 1} {q}//{i + 1} {p}//{i + 1}\n")
