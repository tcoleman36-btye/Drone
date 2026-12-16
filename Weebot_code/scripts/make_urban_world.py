"""Generate worlds/urban_wind.wbt: a city grid for the Icarus urban wind demo.

    py -3.12 scripts\\make_urban_world.py          (run from the simulation folder)

Layout (metres, x = east, y = north, z = up):
  * Street centre lines at x = -75 -45 -15 15 45 75 and y = -60 -30 0 30 60.
    Streets are 7 m of asphalt; each block is a 23 x 23 m sidewalk slab, 0.12 m high,
    with a 19 x 19 m building lot in the middle.
  * Depot (takeoff) in the open lot at (-60, -15). Park plaza with the red pad at (30, 15).
  * A glass skybridge crosses the street y = 0 at x = 0, 8.4-11.4 m up: it blocks the
    direct street at cruise height, so the planned route has to go around a block.
  * Every building, the skybridge and the plaza trees live in DEF OBSTACLES. The controller
    (urban_flight) reads their footprints and heights for route planning and for the wind
    model (sheltering in building wakes, flow pushed along walls).
Building heights and wall styles come from a fixed seed, so the world is the same every run.
"""
import math
import os
import random

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "worlds", "urban_wind.wbt")

R = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"
PROTOS = [
    "objects/backgrounds/protos/TexturedBackground.proto",
    "objects/backgrounds/protos/TexturedBackgroundLight.proto",
    "objects/floors/protos/Floor.proto",
    "appearances/protos/Asphalt.proto",
    "appearances/protos/Pavement.proto",
    "appearances/protos/Grass.proto",
    "appearances/protos/RoughConcrete.proto",
    "objects/buildings/protos/SimpleBuilding.proto",
    "objects/traffic/protos/StreetLight.proto",
    "objects/trees/protos/Oak.proto",
    "objects/street_furniture/protos/StoneFountain.proto",
    "objects/street_furniture/protos/SimpleBench.proto",
    "objects/street_furniture/protos/PublicBin.proto",
    "objects/factory/containers/protos/CardboardBox.proto",
    "objects/factory/pallet/protos/WoodenPalletStack.proto",
    "humans/pedestrian/protos/Pedestrian.proto",
    "vehicles/protos/tesla/TeslaModel3Simple.proto",
    "vehicles/protos/toyota/ToyotaPriusSimple.proto",
    "vehicles/protos/bmw/BmwX5Simple.proto",
    "vehicles/protos/citroen/CitroenCZeroSimple.proto",
    "vehicles/protos/lincoln/LincolnMKZSimple.proto",
    "robots/dji/mavic/protos/Mavic2Pro.proto",
]

XS = [-75, -45, -15, 15, 45, 75]       # north-south streets (constant x)
YS = [-60, -30, 0, 30, 60]             # east-west streets (constant y)
BX = [-60, -30, 0, 30, 60]             # block centres between them
BY = [-45, -15, 15, 45]
OUTER_BX = [-90, 90]                   # ring of blocks outside the outer streets
OUTER_BY = [-75, 75]
ROAD_HALF = 3.5
SLAB_HALF = 15 - ROAD_HALF             # 11.5
LOT_HALF = 9.5
SLAB_H = 0.12
DEPOT = (-60.0, -15.0)
PLAZA = (30.0, 15.0)

# No red walls: the down camera finds the pad by its red colour.
WALLS = ["glass building", "classic building", "gray glass building", "blue glass building",
         "transparent highrise", "windowed building", "glass highrise", "highrise",
         "residential building", "old office building", "office building", "concrete building"]

rng = random.Random(2026)
out = []


def w(s=""):
    out.append(s)


def f(v):
    return f"{v:.3f}".rstrip("0").rstrip(".") if isinstance(v, float) else str(v)


def building(name, x0, y0, x1, y1, floors, wall, group):
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    hx, hy = (x1 - x0) / 2, (y1 - y0) / 2
    group.append(
        f"""    SimpleBuilding {{
      translation {f(cx)} {f(cy)} {SLAB_H}
      name "{name}"
      corners [ {f(hx)} {f(hy)}, {f(hx)} {f(-hy)}, {f(-hx)} {f(-hy)}, {f(-hx)} {f(hy)} ]
      wallType "{wall}"
      floorHeight 3
      floorNumber {floors}
      roofType "gravel"
      roofShape "flat roof"
    }}""")


def slab(name, cx, cy, appearance, half=SLAB_HALF):
    w(f"""Solid {{
  translation {f(cx)} {f(cy)} {SLAB_H / 2}
  children [
    Shape {{
      appearance {appearance}
      geometry Box {{
        size {f(2 * half)} {f(2 * half)} {SLAB_H}
      }}
    }}
  ]
  name "{name}"
  boundingObject Box {{
    size {f(2 * half)} {f(2 * half)} {SLAB_H}
  }}
  locked TRUE
}}""")


SIDEWALK = 'Pavement { type "tiles" textureTransform TextureTransform { scale 12 12 } }'
PLAZA_PAVING = 'Pavement { type "slate" textureTransform TextureTransform { scale 10 10 } }'
DEPOT_PAVING = 'RoughConcrete { textureTransform TextureTransform { scale 6 6 } }'


def quads_shape(quads, color, z):
    """One IndexedFaceSet with many flat quads (road markings): cheap to render."""
    pts, idx = [], []
    for (x0, y0, x1, y1) in quads:
        k = len(pts)
        pts += [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        idx.append(f"{k} {k + 1} {k + 2} {k + 3} -1")
    w(f"""Pose {{
  translation 0 0 {z}
  children [
    Shape {{
      castShadows FALSE
      appearance PBRAppearance {{
        baseColor {color}
        roughness 0.9
        metalness 0
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [ {", ".join(f"{f(float(x))} {f(float(y))} 0" for x, y in pts)} ]
        }}
        coordIndex [ {" ".join(idx)} ]
      }}
    }}
  ]
}}""")


# ------------------------------------------------------------------ header
w("#VRML_SIM R2025a utf8")
w()
w("# Icarus urban wind demo: a delivery flight through a city grid in gusty wind.")
w("# Generated by scripts/make_urban_world.py (edit that, not this file).")
w("# DEF OBSTACLES: buildings, skybridge and plaza trees (route planning + wind model).")
w("# DEF TARGET: red pad. DEF DEPOT: takeoff. DEF SOCK_*: windsocks the controller turns.")
w()
for p in PROTOS:
    w(f'EXTERNPROTO "{R}{p}"')
w()
w("""WorldInfo {
  info [
    "Icarus: urban delivery in wind (simulation)."
  ]
  title "Icarus urban wind demo"
  basicTimeStep 8
  physicsDisableTime 100000
  defaultDamping Damping {
    linear 0.5
    angular 0.5
  }
}
DEF VIEW Viewpoint {
  orientation -0.1 0.2 0.97 0.8
  position -68 -24 4
  near 0.1
  far 600
}
DEF SKY TexturedBackground {
  texture "noon_building_overcast"
  luminosity 1
}
DEF SUN TexturedBackgroundLight {
  texture "noon_building_overcast"
  luminosity 1.2
}
Floor {
  size 320 320
  tileSize 6 6
  appearance Asphalt {
  }
}""")

# ------------------------------------------------------------------ road markings
dash, crossings = [], []
x_min, x_max = min(XS) - 15, max(XS) + 15
y_min, y_max = min(YS) - 15, max(YS) + 15
for X in XS:  # dashed centre line along north-south streets, skipping intersections
    y = y_min
    while y < y_max - 3:
        if all(abs(y + 1.5 - Y) > ROAD_HALF + 2.5 for Y in YS):
            dash.append((X - 0.08, y, X + 0.08, y + 3))
        y += 6
for Y in YS:
    x = x_min
    while x < x_max - 3:
        if all(abs(x + 1.5 - X) > ROAD_HALF + 2.5 for X in XS):
            dash.append((x, Y - 0.08, x + 3, Y + 0.08))
        x += 6
for X in XS:  # zebra crossings on the four sides of every intersection
    for Y in YS:
        for s in (-1, 1):
            yc = Y + s * (ROAD_HALF + 1.6)
            for k in range(6):
                x0 = X - ROAD_HALF + 0.3 + k * 1.15
                crossings.append((x0, yc - 1.2, x0 + 0.55, yc + 1.2))
            xc = X + s * (ROAD_HALF + 1.6)
            for k in range(6):
                y0 = Y - ROAD_HALF + 0.3 + k * 1.15
                crossings.append((xc - 1.2, y0, xc + 1.2, y0 + 0.55))
quads_shape(dash, "0.92 0.9 0.8", 0.004)
quads_shape(crossings, "0.93 0.93 0.93", 0.004)

# ------------------------------------------------------------------ blocks + buildings
obstacles = []
all_blocks = [(x, y) for x in BX for y in BY]
all_blocks += [(x, y) for x in OUTER_BX for y in BY + OUTER_BY]
all_blocks += [(x, y) for x in BX for y in OUTER_BY]
n_bld = 0
for (cx, cy) in all_blocks:
    if (cx, cy) == DEPOT:
        slab(f"block {cx} {cy}", cx, cy, DEPOT_PAVING)
        continue
    if (cx, cy) == PLAZA:
        slab(f"block {cx} {cy}", cx, cy, PLAZA_PAVING)
        continue
    slab(f"block {cx} {cy}", cx, cy, SIDEWALK)
    centre = 1.0 - min(1.0, math.hypot(cx, cy) / 95.0)  # taller towards the centre
    base = 5 + int(round(8 * centre))
    L = LOT_HALF
    bridge_block = cx == 0 and cy in (-15, 15)
    plaza_side = abs(cx - PLAZA[0]) + abs(cy - PLAZA[1]) <= 30  # keep the plaza edges clear of tall glass
    pattern = "single" if bridge_block else rng.choice(["single", "split_x", "split_y", "split_x"])
    def floors():
        return max(5, base + rng.randint(-2, 4))
    def wall():
        return rng.choice(WALLS[:8] if not plaza_side else ["classic building", "windowed building",
                                                            "office building", "concrete building"])
    if pattern == "single":
        n_bld += 1
        building(f"building {n_bld}", cx - L, cy - L, cx + L, cy + L,
                 max(12, floors()) if bridge_block else floors(), wall(), obstacles)
    elif pattern == "split_x":
        g = rng.uniform(-3, 3)
        n_bld += 1
        building(f"building {n_bld}", cx - L, cy - L, cx + g - 1.5, cy + L, floors(), wall(), obstacles)
        n_bld += 1
        building(f"building {n_bld}", cx + g + 1.5, cy - L, cx + L, cy + L, floors(), wall(), obstacles)
    else:
        g = rng.uniform(-3, 3)
        n_bld += 1
        building(f"building {n_bld}", cx - L, cy - L, cx + L, cy + g - 1.5, floors(), wall(), obstacles)
        n_bld += 1
        building(f"building {n_bld}", cx - L, cy + g + 1.5, cx + L, cy + L, floors(), wall(), obstacles)

# skybridge over the street y = 0 at x = 0 (between the two towers)
obstacles.append("""    Solid {
      translation 0 0 9.9
      children [
        Shape {
          appearance PBRAppearance {
            baseColor 0.55 0.75 0.85
            transparency 0.25
            roughness 0.1
            metalness 0.3
          }
          geometry Box {
            size 4 11 3
          }
        }
        Pose {
          translation 0 0 -1.55
          children [
            Shape {
              appearance PBRAppearance {
                baseColor 0.3 0.32 0.35
                roughness 0.6
                metalness 0.5
              }
              geometry Box {
                size 4.2 11 0.2
              }
            }
          ]
        }
      ]
      name "skybridge"
      boundingObject Box {
        size 4 11 3
      }
      locked TRUE
    }""")

# plaza trees (tall enough to matter at cruise height)
for i, (dx, dy) in enumerate([(-6.5, -6.5), (6.5, -6.5), (-6.5, 6.5), (6.5, 6.5)]):
    obstacles.append(f"""    Oak {{
      translation {f(PLAZA[0] + dx)} {f(PLAZA[1] + dy)} {SLAB_H}
      rotation 0 0 1 {f(rng.uniform(0, 6.28))}
      name "plaza oak {i + 1}"
    }}""")

w("DEF OBSTACLES Group {\n  children [")
w("\n".join(obstacles))
w("  ]\n}")

# skyline: distant towers outside the city (scenery only)
for i, (x, y, fl) in enumerate([(-135, 70, 28), (-125, -95, 22), (130, -60, 30), (140, 55, 24),
                                 (20, 125, 26), (-40, -130, 20), (75, -125, 25), (-70, 125, 21)]):
    w(f"""SimpleBuilding {{
  translation {x} {y} 0
  name "skyline tower {i + 1}"
  corners [ 9 9, 9 -9, -9 -9, -9 9 ]
  wallType "{["glass highrise", "transparent highrise", "gray glass building", "highrise"][i % 4]}"
  floorHeight 3
  floorNumber {fl}
  roofType "gravel"
  roofShape "flat roof"
  enableBoundingObject FALSE
}}""")

# ------------------------------------------------------------------ street furniture
n = 0
for X in XS:
    for by in BY:
        for side in (-1, 1):
            if rng.random() < 0.5:
                continue
            n += 1
            rot = 0 if side < 0 else math.pi
            w(f"StreetLight {{\n  translation {f(X + side * (ROAD_HALF + 0.45))} {f(by + rng.uniform(-6, 6))} {SLAB_H}\n"
              f"  rotation 0 0 1 {f(rot)}\n  name \"street light {n}\"\n  on FALSE\n}}")
for Y in YS:
    for bx in BX:
        for side in (-1, 1):
            if rng.random() < 0.5:
                continue
            n += 1
            rot = math.pi / 2 if side < 0 else -math.pi / 2
            w(f"StreetLight {{\n  translation {f(bx + rng.uniform(-6, 6))} {f(Y + side * (ROAD_HALF + 0.45))} {SLAB_H}\n"
              f"  rotation 0 0 1 {f(rot)}\n  name \"street light {n}\"\n  on FALSE\n}}")

cars = ["TeslaModel3Simple", "ToyotaPriusSimple", "BmwX5Simple", "CitroenCZeroSimple", "LincolnMKZSimple"]
colors = ["0.1 0.25 0.6", "0.85 0.85 0.85", "0.08 0.08 0.09", "0.3 0.45 0.35", "0.55 0.57 0.6", "0.9 0.75 0.2"]
for i in range(14):
    if rng.random() < 0.5:  # parked along a north-south street
        X = rng.choice(XS)
        y = rng.choice(BY) + rng.uniform(-7, 7)
        x = X + rng.choice([-1, 1]) * 2.4
        rot = math.pi / 2 if x > X else -math.pi / 2
    else:
        Y = rng.choice(YS)
        x = rng.choice(BX) + rng.uniform(-7, 7)
        y = Y + rng.choice([-1, 1]) * 2.4
        rot = 0 if y < Y else math.pi
    w(f"{rng.choice(cars)} {{\n  translation {f(x)} {f(y)} 0.4\n  rotation 0 0 1 {f(rot)}\n"
      f"  color {rng.choice(colors)}\n  name \"parked car {i + 1}\"\n}}")

# ------------------------------------------------------------------ depot
dx, dy = DEPOT
w(f"""DEF DEPOT Pose {{
  translation {dx} {dy} {SLAB_H + 0.002}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.95 0.8 0.1
        roughness 0.8
        metalness 0
      }}
      geometry Box {{
        size 1.8 1.8 0.002
      }}
    }}
    Pose {{
      translation 0 0 0.0015
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColor 0.1 0.35 0.85
            roughness 0.8
            metalness 0
          }}
          geometry Box {{
            size 1.4 1.4 0.002
          }}
        }}
      ]
    }}
  ]
}}""")
w(f"""SimpleBuilding {{
  translation -65.75 -7.75 {SLAB_H}
  name "depot office"
  corners [ 3.75 2.25, 3.75 -2.25, -3.75 -2.25, -3.75 2.25 ]
  wallType "office building"
  floorHeight 3
  floorNumber 2
  roofType "sheet metal"
  roofShape "flat roof"
}}""")
w(f"""CardboardBox {{
  translation {dx - 1.6} {dy + 2.6} {SLAB_H + 0.3}
  name "parcel 1"
}}
CardboardBox {{
  translation {dx - 2.5} {dy + 2.4} {SLAB_H + 0.2}
  rotation 0 0 1 0.4
  name "parcel 2"
  size 0.4 0.4 0.4
}}
WoodenPalletStack {{
  translation {dx - 3} {dy + 3.8} {SLAB_H}
  rotation 0 0 1 0.3
  palletNumber 6
}}""")


def windsock(defname, x, y, pole=4.0):
    w(f"""Pose {{
  translation {f(x)} {f(y)} {SLAB_H}
  children [
    Pose {{
      translation 0 0 {pole / 2}
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColor 0.75 0.75 0.75
            roughness 0.4
            metalness 0.8
          }}
          geometry Cylinder {{
            height {pole}
            radius 0.04
          }}
        }}
      ]
    }}
  ]
}}
DEF {defname} Pose {{
  translation {f(x)} {f(y)} {f(SLAB_H + pole - 0.15)}
  children [
    Pose {{
      translation 0.55 0 0
      rotation 0 1 0 1.5708
      children [
        Shape {{
          castShadows FALSE
          appearance PBRAppearance {{
            baseColor 1 0.45 0.05
            roughness 0.7
            metalness 0
          }}
          geometry Cone {{
            bottomRadius 0.2
            height 1.1
          }}
        }}
      ]
    }}
  ]
}}""")


windsock("SOCK_DEPOT", dx + 4.5, dy - 4.5)

# ------------------------------------------------------------------ plaza + pad
px, py = PLAZA
for i, (ddx, ddy) in enumerate([(-6.5, -6.5), (6.5, -6.5), (-6.5, 6.5), (6.5, 6.5)]):
    w(f"""Pose {{
  translation {f(px + ddx)} {f(py + ddy)} {SLAB_H + 0.01}
  children [
    Shape {{
      appearance Grass {{
        type "maintained"
      }}
      geometry Box {{
        size 6 6 0.02
      }}
    }}
  ]
}}""")
w(f"""StoneFountain {{
  translation {px} {py + 8.2} {SLAB_H}
}}
SimpleBench {{
  translation {px - 7.5} {py} {SLAB_H}
  rotation 0 0 1 0
}}
SimpleBench {{
  translation {px + 7.5} {py} {SLAB_H}
  rotation 0 0 1 3.14159
  name "simple bench(1)"
}}
PublicBin {{
  translation {px - 7.5} {py + 1.6} {SLAB_H}
}}
Pedestrian {{
  translation {px - 7.2} {py - 3.5} {SLAB_H + 1.27}
  rotation 0 0 1 0.6
  controller "<none>"
  shirtColor 0.2 0.35 0.6
}}
Pedestrian {{
  translation {px + 4.5} {py + 8.5} {SLAB_H + 1.27}
  rotation 0 0 1 -2.2
  name "pedestrian(1)"
  controller "<none>"
  shirtColor 0.85 0.8 0.3
}}
Pedestrian {{
  translation {-15 - 4.4} {-8} {SLAB_H + 1.27}
  rotation 0 0 1 1.57
  name "pedestrian(2)"
  controller "<none>"
  shirtColor 0.3 0.55 0.35
}}""")
windsock("SOCK_PLAZA", px + 4.2, py - 4.2)
w(f"""Pose {{
  translation {px} {py} {SLAB_H + 0.001}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.85 0.85 0.82
        roughness 0.9
        metalness 0
      }}
      geometry Cylinder {{
        height 0.002
        radius 1.14
      }}
    }}
  ]
}}
Pose {{
  translation {px} {py} {SLAB_H + 0.0015}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.13 0.14 0.15
        roughness 0.95
        metalness 0
      }}
      geometry Cylinder {{
        height 0.003
        radius 1.04
      }}
    }}
  ]
}}
DEF TARGET Solid {{
  translation {px} {py} {SLAB_H + 0.005}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.9 0.04 0.04
        roughness 0.9
        metalness 0
      }}
      geometry Box {{
        size 0.3 0.3 0.01
      }}
    }}
    Pose {{
      translation 0 0 -0.002
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColor 0.05 0.05 0.05
            roughness 1
            metalness 0
          }}
          geometry Box {{
            size 0.36 0.36 0.006
          }}
        }}
      ]
    }}
  ]
  name "target"
  boundingObject Box {{
    size 0.3 0.3 0.01
  }}
}}""")

# ------------------------------------------------------------------ drone
w(f"""Mavic2Pro {{
  translation {dx} {dy} {SLAB_H + 0.065}
  rotation 0 0 1 0
  controller "urban_flight"
  supervisor TRUE
  bodySlot [
    Pose {{
      translation 0 0 -0.05
      rotation 0 1 0 1.5708
      children [
        Camera {{
          name "downcam"
          fieldOfView 2.0
          width 640
          height 480
          near 0.02
        }}
      ]
    }}
    Pose {{
      translation 0.14 0 0.015
      children [
        Camera {{
          name "frontcam"
          fieldOfView 1.3
          width 320
          height 240
          near 0.05
          far 80
        }}
        RangeFinder {{
          name "frontdepth"
          fieldOfView 1.3
          width 160
          height 120
          near 0.05
          minRange 0.1
          maxRange 12
        }}
      ]
    }}
    Display {{
      name "hud"
      width 320
      height 240
    }}
  ]
}}""")

with open(OUT, "w", newline="\n") as fh:
    fh.write("\n".join(out) + "\n")
print(f"Wrote {OUT}: {n_bld} city buildings, {n} street lights.")
