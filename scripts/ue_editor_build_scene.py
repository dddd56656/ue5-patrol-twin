"""UE5 Editor Python script building the PatrolTwinUE5 level from data/scene_layout.json.

Run INSIDE Unreal Engine 5.4/5.5 Editor (Tools -> Execute Python Script, or headless):
    UnrealEditor-Cmd.exe PatrolTwinUE5.uproject ^
        -ExecutePythonScript=scripts/ue_editor_build_scene.py -unattended -nop4 -nosplash

Can also be syntax-checked outside UE5 with standard Python 3.11/3.12:
    python -m py_compile scripts/ue_editor_build_scene.py
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def ros_pos_to_ue_cm(x_m: float, y_m: float, z_m: float) -> tuple[float, float, float]:
    """Exact REP-103 (m, RH, Z-up) -> UE5 (cm, LH, Z-up) transform matching CoordinateBridge."""
    return (x_m * 100.0, -y_m * 100.0, z_m * 100.0)


def ros_yaw_rad_to_ue_deg(yaw_rad: float) -> float:
    import math

    return -math.degrees(yaw_rad)


def load_scene_layout(json_path: Path | None = None) -> dict[str, Any]:
    if json_path is None:
        json_path = Path(__file__).resolve().parent.parent / "data" / "scene_layout.json"
    with json_path.open("r", encoding="utf-8") as fh:
        return json.load(fh)


def _defect_color_linear(defect: dict[str, Any]) -> tuple[float, float, float, float]:
    state = str(defect.get("state", "")).upper()
    dtype = str(defect.get("defect_type", "crack")).lower()
    if state == "REPAIRED":
        return (0.15, 0.78, 0.36, 1.0)
    if state == "CRITICAL" or dtype == "rebar_exposed":
        return (0.92, 0.14, 0.14, 1.0)
    return {
        "crack": (0.96, 0.56, 0.08, 1.0),
        "spalling": (0.95, 0.80, 0.12, 1.0),
        "corrosion": (0.72, 0.32, 0.12, 1.0),
        "seepage": (0.12, 0.62, 0.94, 1.0),
    }.get(dtype, (0.92, 0.14, 0.14, 1.0))


def build_scene_in_ue5(layout_path: str | None = None, map_asset_path: str = "/Game/Maps/L_PatrolOfficeBridgeTwin") -> None:
    """Spawn walls, obstacles, beacons, bridge piers, waypoints, geo-fence posts, and defect markers."""
    import unreal  # Imported lazily so py_compile works outside UE5 Editor.

    layout = load_scene_layout(Path(layout_path) if layout_path else None)
    actor_subsys = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    level_subsys = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    asset_lib = unreal.EditorAssetLibrary

    if not asset_lib.does_directory_exist("/Game/Maps"):
        asset_lib.make_directory("/Game/Maps")
    level_subsys.new_level(map_asset_path)

    cube_mesh = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Cube")
    cyl_mesh = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Cylinder")
    sphere_mesh = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Sphere")
    plane_mesh = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Plane")

    # Lighting baseline
    sun = actor_subsys.spawn_actor_from_class(unreal.DirectionalLight, unreal.Vector(0, 0, 800))
    sun.set_actor_label("SunLight")
    sun.set_actor_rotation(unreal.Rotator(-45.0, -30.0, 0.0), False)

    # Ground slab (24m x 20m centered slightly east to include bridge piers)
    ground = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(200.0, 0.0, 0.0))
    ground.set_actor_label("GroundPlane")
    ground.static_mesh_component.set_static_mesh(plane_mesh)
    ground.set_actor_scale3D(unreal.Vector(24.0, 20.0, 1.0))

    # Boxes (walls, partitions, obstacles, bridge deck slab)
    for box in layout.get("boxes", []):
        loc = unreal.Vector(*ros_pos_to_ue_cm(box["cx"], box["cy"], box["cz"]))
        actor = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, loc)
        actor.set_actor_label(box["name"])
        actor.set_folder_path("WorldGeometry/Boxes")
        actor.static_mesh_component.set_static_mesh(cube_mesh)
        # Engine BasicShapes/Cube is 100x100x100 cm == 1m x 1m x 1m
        actor.set_actor_scale3D(unreal.Vector(box["sx"], box["sy"], box["sz"]))

    # Cylinders (pillars, colored beacons, exterior bridge piers)
    for cyl in layout.get("cylinders", []):
        loc = unreal.Vector(*ros_pos_to_ue_cm(cyl["cx"], cyl["cy"], cyl["cz"]))
        actor = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, loc)
        actor.set_actor_label(cyl["name"])
        folder = "WorldGeometry/BridgePiers" if cyl.get("kind") == "bridge_pier" else "WorldGeometry/Cylinders"
        actor.set_folder_path(folder)
        actor.static_mesh_component.set_static_mesh(cyl_mesh)
        # Engine BasicShapes/Cylinder is diameter=100cm (r=0.5m), height=100cm (1.0m)
        diam_m = cyl["radius"] * 2.0
        actor.set_actor_scale3D(unreal.Vector(diam_m, diam_m, cyl["height"]))

    # Floor guide lines
    for line in layout.get("floor_lines", []):
        cx = 0.5 * (line["x_start"] + line["x_end"])
        length = abs(line["x_end"] - line["x_start"])
        loc = unreal.Vector(*ros_pos_to_ue_cm(cx, line["y"], 0.004))
        actor = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, loc)
        actor.set_actor_label(line["name"])
        actor.set_folder_path("WorldGeometry/Markings")
        actor.static_mesh_component.set_static_mesh(cube_mesh)
        actor.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
        actor.set_actor_scale3D(unreal.Vector(length, line["width"], 0.004))

    # Waypoint markers
    for wp in layout.get("waypoints", []):
        loc = unreal.Vector(*ros_pos_to_ue_cm(wp["x"], wp["y"], 0.06))
        yaw_deg = ros_yaw_rad_to_ue_deg(wp["yaw_rad"])
        actor = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, loc, unreal.Rotator(0.0, yaw_deg, 0.0))
        actor.set_actor_label(f"WP_{wp['name']}")
        actor.set_folder_path("Mission/Waypoints")
        actor.static_mesh_component.set_static_mesh(sphere_mesh)
        actor.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
        actor.set_actor_scale3D(unreal.Vector(0.18, 0.18, 0.18))

    # Geo-fence corner posts for visual boundary inspection
    for zone in layout.get("geofence_zones", []):
        z_id = zone["zone_id"]
        for idx, (px, py) in enumerate(zone.get("polygon", [])):
            loc = unreal.Vector(*ros_pos_to_ue_cm(px, py, 0.25))
            post = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, loc)
            post.set_actor_label(f"GeoFence_{z_id}_{idx}")
            post.set_folder_path(f"Safety/GeoFence/{z_id}")
            post.static_mesh_component.set_static_mesh(cyl_mesh)
            post.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
            post.set_actor_scale3D(unreal.Vector(0.06, 0.06, 0.50))

    # Seeded defect markers (civil-twin-inspector EDUCATIONAL_MOCK_* demo overlay)
    for defect in layout.get("defects", []):
        loc = unreal.Vector(*ros_pos_to_ue_cm(defect["x"], defect["y"], defect["z"]))
        marker = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, loc)
        marker.set_actor_label(f"Defect_{defect['defect_key']}_{defect['state']}")
        marker.set_folder_path("CivilTwin/Defects")
        marker.static_mesh_component.set_static_mesh(sphere_mesh)
        marker.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
        scale = 0.34 if defect.get("state") == "CRITICAL" else 0.24
        marker.set_actor_scale3D(unreal.Vector(scale, scale, scale))
        rgba = _defect_color_linear(defect)
        unreal.log(f"[PatrolTwinUE5] Defect {defect['defect_key']} ({defect['defect_type']}/{defect['state']}) rgba={rgba}")

    # Spawn PatrolBot twin placeholder actor at home_pose
    home = layout.get("home_pose", {"x": -3.5, "y": -2.5, "z": 0.0, "yaw_rad": 0.0})
    home_loc = unreal.Vector(*ros_pos_to_ue_cm(home["x"], home["y"], home["z"] + 0.06))
    home_rot = unreal.Rotator(0.0, ros_yaw_rad_to_ue_deg(home.get("yaw_rad", 0.0)), 0.0)
    bot_actor = actor_subsys.spawn_actor_from_class(unreal.StaticMeshActor, home_loc, home_rot)
    bot_actor.set_actor_label("PatrolBot_Twin")
    bot_actor.set_folder_path("Robots")
    bot_actor.static_mesh_component.set_static_mesh(cube_mesh)
    bot_actor.set_actor_scale3D(unreal.Vector(0.145, 0.088, 0.070))

    # Optional BridgeDefectOverlayActor if PatrolTwinBridge module is compiled
    overlay_cls = getattr(unreal, "BridgeDefectOverlayActor", None)
    if overlay_cls is not None:
        overlay = actor_subsys.spawn_actor_from_class(overlay_cls, unreal.Vector(0.0, 0.0, 0.0))
        overlay.set_actor_label("BridgeDefectOverlay")
        overlay.set_folder_path("CivilTwin")

    level_subsys.save_current_level()
    unreal.log(f"[PatrolTwinUE5] Saved level {map_asset_path} successfully.")


if __name__ == "__main__":
    build_scene_in_ue5()
