#!/usr/bin/env python3
"""Procedural Blender 5.2 3D scene builder & Gazebo Classic 11 exporter for FusionLynx.

Builds two rich, architecturally distinct 3D indoor robotics scenes:
  1. warehouse_lab  : 20m x 16m industrial robotics lab / warehouse bay
                      (steel racks, pallet stacks, columns, workbenches, glass control office, overhead lights)
  2. corridor_atrium: 22m x 14m multi-room research corridor & central atrium
                      (perimeter walls, courtyard pillars, planters, reception island, loop corridors)

For each scene, saves:
  - <out_dir>/<scene_name>.blend
  - <out_dir>/meshes/<scene_name>_<bucket>.obj (+ .mtl)
  - <out_dir>/meshes/<scene_name>_collision.stl
  - <out_dir>/<scene_name>.world  (Gazebo Classic 11 SDF 1.6 with 1ms ODE physics)

Usage:
  blender -b -P build_blender_scenes.py -- --out-dir /path/to/worlds --scenes warehouse_lab corridor_atrium
"""

import argparse
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector


MATERIAL_BUCKETS = {
    "floor_concrete": {
        "keywords": ("floor", "concrete", "asphalt"),
        "base": (0.34, 0.36, 0.39, 1.0),
        "roughness": 0.72,
        "metallic": 0.0,
        "ambient": "0.32 0.34 0.37 1",
        "diffuse": "0.46 0.48 0.52 1",
        "specular": "0.18 0.20 0.22 1",
        "emissive": "0.0 0.0 0.0 1",
    },
    "wall_plaster": {
        "keywords": ("wall", "plaster", "partition"),
        "base": (0.76, 0.78, 0.80, 1.0),
        "roughness": 0.82,
        "metallic": 0.0,
        "ambient": "0.52 0.54 0.56 1",
        "diffuse": "0.74 0.76 0.78 1",
        "specular": "0.08 0.08 0.08 1",
        "emissive": "0.0 0.0 0.0 1",
    },
    "steel_dark": {
        "keywords": ("steel", "rack", "column", "metal", "frame"),
        "base": (0.16, 0.20, 0.25, 1.0),
        "roughness": 0.38,
        "metallic": 0.82,
        "ambient": "0.14 0.18 0.22 1",
        "diffuse": "0.24 0.30 0.36 1",
        "specular": "0.65 0.70 0.76 1",
        "emissive": "0.0 0.0 0.0 1",
    },
    "safety_orange": {
        "keywords": ("orange", "safety", "beam", "accent"),
        "base": (0.86, 0.36, 0.06, 1.0),
        "roughness": 0.42,
        "metallic": 0.15,
        "ambient": "0.46 0.20 0.04 1",
        "diffuse": "0.86 0.38 0.08 1",
        "specular": "0.35 0.25 0.15 1",
        "emissive": "0.06 0.02 0.0 1",
    },
    "wood_crate": {
        "keywords": ("wood", "crate", "pallet", "desk", "bench"),
        "base": (0.58, 0.42, 0.24, 1.0),
        "roughness": 0.68,
        "metallic": 0.0,
        "ambient": "0.34 0.25 0.14 1",
        "diffuse": "0.62 0.46 0.28 1",
        "specular": "0.14 0.12 0.10 1",
        "emissive": "0.0 0.0 0.0 1",
    },
    "teal_panel": {
        "keywords": ("teal", "blue", "glass", "office", "planter"),
        "base": (0.14, 0.44, 0.56, 1.0),
        "roughness": 0.25,
        "metallic": 0.25,
        "ambient": "0.12 0.32 0.42 1",
        "diffuse": "0.18 0.50 0.62 1",
        "specular": "0.55 0.65 0.72 1",
        "emissive": "0.02 0.06 0.08 1",
    },
    "foliage_green": {
        "keywords": ("green", "foliage", "plant"),
        "base": (0.18, 0.48, 0.22, 1.0),
        "roughness": 0.75,
        "metallic": 0.0,
        "ambient": "0.14 0.34 0.16 1",
        "diffuse": "0.22 0.54 0.26 1",
        "specular": "0.08 0.12 0.08 1",
        "emissive": "0.0 0.0 0.0 1",
    },
    "light_emissive": {
        "keywords": ("lamp", "light_panel", "emissive", "strip"),
        "base": (0.98, 0.94, 0.84, 1.0),
        "roughness": 0.2,
        "metallic": 0.0,
        "ambient": "0.95 0.92 0.84 1",
        "diffuse": "1.0 0.96 0.88 1",
        "specular": "0.4 0.4 0.4 1",
        "emissive": "0.92 0.88 0.78 1",
    },
}


def parse_args():
    argv = sys.argv
    argv = argv[argv.index("--") + 1:] if "--" in argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--out-dir", required=True)
    p.add_argument("--scenes", nargs="+", default=["warehouse_lab", "corridor_atrium"])
    return p.parse_args(argv)


def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def make_materials():
    mats = {}
    for name, spec in MATERIAL_BUCKETS.items():
        mat = bpy.data.materials.new(name=name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = spec["base"]
            bsdf.inputs["Roughness"].default_value = spec["roughness"]
            bsdf.inputs["Metallic"].default_value = spec["metallic"]
            if name == "light_emissive":
                if "Emission Color" in bsdf.inputs:
                    bsdf.inputs["Emission Color"].default_value = (1.0, 0.96, 0.86, 1.0)
                if "Emission Strength" in bsdf.inputs:
                    bsdf.inputs["Emission Strength"].default_value = 6.0
        mats[name] = mat
    return mats


def add_box(name, center, size, mat, rot_z=0.0):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=center, rotation=(0.0, 0.0, rot_z))
    obj = bpy.context.active_object
    obj.name = name
    obj.scale = (size[0], size[1], size[2])
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    obj.data.materials.append(mat)
    return obj


def add_cylinder(name, center, radius, depth, mat, vertices=24):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=depth, location=center)
    obj = bpy.context.active_object
    obj.name = name
    obj.data.materials.append(mat)
    return obj


def add_shelving_rack(prefix, cx, cy, length, depth, height, yaw, mats):
    """Build a multi-tier industrial shelving rack with steel uprights, orange beams, and wooden crates."""
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    def world_pt(lx, ly, lz):
        return (cx + lx * cos_y - ly * sin_y, cy + lx * sin_y + ly * cos_y, lz)

    # 4 corner steel uprights
    for sx in (-length / 2 + 0.05, length / 2 - 0.05):
        for sy in (-depth / 2 + 0.05, depth / 2 - 0.05):
            add_box(f"{prefix}_post_{sx:.1f}_{sy:.1f}", world_pt(sx, sy, height / 2), (0.09, 0.09, height), mats["steel_dark"], yaw)

    # 3 shelf tiers (safety orange beams + deck)
    for tier_idx, z in enumerate((0.45, 1.25, 2.05)):
        if z < height:
            add_box(f"{prefix}_shelf_{tier_idx}", world_pt(0.0, 0.0, z), (length, depth, 0.08), mats["safety_orange"], yaw)

    # Pallet crates sitting on lower & middle tiers for rich 3D LiDAR texture
    add_box(f"{prefix}_crate_a", world_pt(-length * 0.25, 0.0, 0.80), (length * 0.36, depth * 0.82, 0.60), mats["wood_crate"], yaw)
    add_box(f"{prefix}_crate_b", world_pt(length * 0.22, 0.0, 0.72), (length * 0.32, depth * 0.78, 0.45), mats["teal_panel"], yaw)
    add_box(f"{prefix}_crate_c", world_pt(0.0, 0.0, 1.62), (length * 0.48, depth * 0.80, 0.62), mats["wood_crate"], yaw)


def add_studio_lighting(span_x, span_y, height):
    """Add Blender Cycles area lights + world sky for high-craft shaded renders."""
    world = bpy.data.worlds.new("LabWorld")
    bpy.context.scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.16, 0.19, 0.24, 1.0)
        bg.inputs["Strength"].default_value = 0.65

    for idx, (lx, ly) in enumerate([(-span_x * 0.28, -span_y * 0.22), (span_x * 0.28, -span_y * 0.22),
                                    (-span_x * 0.28, span_y * 0.22), (span_x * 0.28, span_y * 0.22),
                                    (0.0, 0.0)]):
        light_data = bpy.data.lights.new(name=f"OverheadArea_{idx}", type="AREA")
        light_data.energy = 850.0
        light_data.size = 3.2
        light_data.color = (1.0, 0.96, 0.90)
        light_obj = bpy.data.objects.new(name=f"OverheadArea_{idx}", object_data=light_data)
        light_obj.location = (lx, ly, height - 0.15)
        bpy.context.collection.objects.link(light_obj)


def build_warehouse_lab(mats):
    """20m x 16m industrial robotics lab & warehouse bay with wide >=2.4m navigable aisles.
    Robot spawns cleanly at (0, 0, 0.10) facing +X.
    """
    L, W, H = 20.0, 16.0, 3.6

    # Floor (excluded from STL collision; Gazebo ground_plane handles flat wheel contact)
    add_box("floor_slab", (0.0, 0.0, -0.05), (L + 0.4, W + 0.4, 0.10), mats["floor_concrete"])

    # Perimeter walls
    add_box("wall_north", (0.0, W / 2, H / 2), (L + 0.3, 0.25, H), mats["wall_plaster"])
    add_box("wall_south", (0.0, -W / 2, H / 2), (L + 0.3, 0.25, H), mats["wall_plaster"])
    add_box("wall_east", (L / 2, 0.0, H / 2), (0.25, W, H), mats["wall_plaster"])
    add_box("wall_west", (-L / 2, 0.0, H / 2), (0.25, W, H), mats["wall_plaster"])

    # High-bay industrial shelving racks forming clear navigable corridors
    # North-East and North-West racks (y = +4.6)
    add_shelving_rack("rack_ne", 4.5, 4.6, 4.2, 1.1, 2.5, 0.0, mats)
    add_shelving_rack("rack_nw", -4.5, 4.6, 4.2, 1.1, 2.5, 0.0, mats)

    # South-East and South-West racks (y = -4.6)
    add_shelving_rack("rack_se", 4.5, -4.6, 4.2, 1.1, 2.5, 0.0, mats)
    add_shelving_rack("rack_sw", -4.5, -4.6, 4.2, 1.1, 2.5, 0.0, mats)

    # Center-East and Center-West aisle dividers (leaving wide central cross-aisle around (0, 0)!)
    add_box("divider_east_island", (4.5, 0.0, 0.75), (2.2, 1.6, 1.5), mats["teal_panel"], rot_z=0.0)
    add_box("divider_east_cap", (4.5, 0.0, 1.58), (2.3, 1.7, 0.12), mats["safety_orange"], rot_z=0.0)

    add_box("workbench_west", (-4.8, 0.0, 0.55), (1.8, 2.4, 1.1), mats["wood_crate"], rot_z=0.0)
    add_box("workbench_west_monitor", (-4.8, 0.0, 1.40), (0.25, 1.2, 0.60), mats["steel_dark"], rot_z=0.0)

    # Cylindrical structural columns (strong LiDAR scan-matching features)
    for idx, (cx, cy) in enumerate([(-7.8, 4.8), (7.8, 4.8), (-7.8, -4.8), (7.8, -4.8), (0.0, 6.2), (0.0, -6.2)]):
        add_cylinder(f"steel_column_{idx}", (cx, cy, H / 2), 0.30, H, mats["steel_dark"])
        add_cylinder(f"column_safety_band_{idx}", (cx, cy, 0.65), 0.32, 0.25, mats["safety_orange"])

    # Asymmetric pallet stacks near corners
    add_box("pallet_stack_ne", (8.2, 1.8, 0.60), (1.2, 1.2, 1.2), mats["wood_crate"], rot_z=0.22)
    add_box("pallet_stack_sw", (-8.0, -1.8, 0.50), (1.3, 1.0, 1.0), mats["wood_crate"], rot_z=-0.30)

    # Overhead luminous light panels (excluded from collision)
    for idx, (lx, ly) in enumerate([(-5.0, -2.5), (0.0, -2.5), (5.0, -2.5), (-5.0, 2.5), (0.0, 2.5), (5.0, 2.5)]):
        add_box(f"lamp_panel_{idx}", (lx, ly, H - 0.12), (2.2, 0.45, 0.08), mats["light_emissive"])

    add_studio_lighting(L, W, H)


def build_corridor_atrium(mats):
    """22m x 14m multi-room research corridor & central atrium with loop-closure courtyard."""
    L, W, H = 22.0, 14.0, 3.4

    add_box("floor_slab", (0.0, 0.0, -0.05), (L + 0.4, W + 0.4, 0.10), mats["floor_concrete"])

    # Perimeter walls
    add_box("wall_north", (0.0, W / 2, H / 2), (L + 0.3, 0.25, H), mats["wall_plaster"])
    add_box("wall_south", (0.0, -W / 2, H / 2), (L + 0.3, 0.25, H), mats["wall_plaster"])
    add_box("wall_east", (L / 2, 0.0, H / 2), (0.25, W, H), mats["wall_plaster"])
    add_box("wall_west", (-L / 2, 0.0, H / 2), (0.25, W, H), mats["wall_plaster"])

    # Corridor partition walls with wide 2.8m doorways creating multi-loop topology
    add_box("partition_nw", (-4.5, 3.6, H / 2), (5.5, 0.22, H), mats["wall_plaster"])
    add_box("partition_ne", (4.8, 3.6, H / 2), (5.2, 0.22, H), mats["wall_plaster"])
    add_box("partition_sw", (-4.5, -3.6, H / 2), (5.5, 0.22, H), mats["wall_plaster"])
    add_box("partition_se", (4.8, -3.6, H / 2), (5.2, 0.22, H), mats["wall_plaster"])

    # Central atrium planters & columns (clear around (0, 0) spawn!)
    for idx, (px, py) in enumerate([(-2.8, 1.4), (2.8, 1.4), (-2.8, -1.4), (2.8, -1.4)]):
        add_cylinder(f"atrium_column_{idx}", (px, py, H / 2), 0.28, H, mats["steel_dark"])

    # Sculptural reception desk & planters in east/west wings
    add_box("reception_island_east", (6.5, 0.0, 0.55), (1.6, 2.8, 1.1), mats["teal_panel"], rot_z=0.15)
    add_box("planter_west_box", (-6.8, 0.0, 0.45), (1.4, 2.2, 0.90), mats["wood_crate"])
    add_cylinder("planter_west_foliage", (-6.8, 0.0, 1.35), 0.65, 1.0, mats["foliage_green"], vertices=16)

    # Accent benches in north & south corridors
    add_box("bench_north", (0.0, 5.4, 0.35), (2.4, 0.65, 0.70), mats["wood_crate"])
    add_box("bench_south", (0.0, -5.4, 0.35), (2.4, 0.65, 0.70), mats["wood_crate"])

    for idx, (lx, ly) in enumerate([(-6.0, 0.0), (0.0, 0.0), (6.0, 0.0), (0.0, 5.2), (0.0, -5.2)]):
        add_box(f"lamp_panel_{idx}", (lx, ly, H - 0.12), (2.6, 0.45, 0.08), mats["light_emissive"])

    add_studio_lighting(L, W, H)


def select_only(objs):
    bpy.ops.object.select_all(action="DESELECT")
    for o in objs:
        o.select_set(True)
    if objs:
        bpy.context.view_layer.objects.active = objs[0]


def export_gazebo_world(scene_name: str, out_dir: Path):
    meshes_dir = out_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    all_meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    buckets = {k: [] for k in MATERIAL_BUCKETS}
    for obj in all_meshes:
        mat_name = obj.data.materials[0].name if obj.data.materials else "wall_plaster"
        buckets[mat_name if mat_name in buckets else "wall_plaster"].append(obj)

    visuals = []
    for bname, objs in buckets.items():
        if not objs:
            continue
        obj_path = meshes_dir / f"{scene_name}_{bname}.obj"
        select_only(objs)
        bpy.ops.wm.obj_export(
            filepath=str(obj_path),
            export_selected_objects=True,
            export_materials=True,
            export_uv=False,
            export_normals=True,
            export_triangulated_mesh=True,
            forward_axis="Y",
            up_axis="Z",
        )
        visuals.append((bname, obj_path, MATERIAL_BUCKETS[bname]))

    # Exclude floor_slab & overhead lamp_panels from 3D LiDAR collision mesh
    col_objs = [o for o in all_meshes if not o.name.startswith(("floor_", "lamp_"))]
    col_stl = meshes_dir / f"{scene_name}_collision.stl"
    select_only(col_objs)
    bpy.ops.wm.stl_export(
        filepath=str(col_stl),
        export_selected_objects=True,
        forward_axis="Y",
        up_axis="Z",
        ascii_format=False,
    )

    vis_xml = "\n".join(
        f"""        <visual name="vis_{bname}">
          <cast_shadows>{"false" if bname in ("floor_concrete", "light_emissive") else "true"}</cast_shadows>
          <geometry><mesh><uri>model://fusionlynx_gazebo/worlds/meshes/{path.name}</uri><scale>1 1 1</scale></mesh></geometry>
          <material>
            <ambient>{spec['ambient']}</ambient>
            <diffuse>{spec['diffuse']}</diffuse>
            <specular>{spec['specular']}</specular>
            <emissive>{spec['emissive']}</emissive>
          </material>
        </visual>"""
        for bname, path, spec in visuals
    )

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="{scene_name}">
    <physics name="default_physics" default="true" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <scene>
      <ambient>0.42 0.44 0.48 1.0</ambient>
      <background>0.68 0.74 0.80 1.0</background>
      <shadows>true</shadows>
    </scene>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>-9.5 -8.5 8.2 0 0.68 0.72</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>

    <light name="sun_main" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.82 0.82 0.80 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.35 0.22 -0.90</direction>
    </light>

    <light name="fill_light" type="point">
      <pose>0 0 3.2 0 0 0</pose>
      <diffuse>0.55 0.58 0.62 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <attenuation>
        <range>28</range>
        <constant>0.4</constant>
        <linear>0.02</linear>
        <quadratic>0.002</quadratic>
      </attenuation>
      <cast_shadows>false</cast_shadows>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>

    <model name="{scene_name}_env">
      <static>true</static>
      <link name="env_link">
        <collision name="lidar_collision">
          <geometry><mesh><uri>model://fusionlynx_gazebo/worlds/meshes/{col_stl.name}</uri><scale>1 1 1</scale></mesh></geometry>
        </collision>
{vis_xml}
      </link>
    </model>
  </world>
</sdf>
"""
    world_path = out_dir / f"{scene_name}.world"
    world_path.write_text(sdf, encoding="utf-8")
    blend_path = out_dir / f"{scene_name}.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
    print(f"[Done] Built & exported {scene_name}: {world_path} ({len(visuals)} visual buckets, {len(col_objs)} collision objs)")


def main():
    args = parse_args()
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    builders = {
        "warehouse_lab": build_warehouse_lab,
        "corridor_atrium": build_corridor_atrium,
    }
    for sname in args.scenes:
        if sname not in builders:
            raise ValueError(f"Unknown scene: {sname}")
        clear_scene()
        mats = make_materials()
        builders[sname](mats)
        export_gazebo_world(sname, out_dir)


if __name__ == "__main__":
    main()
