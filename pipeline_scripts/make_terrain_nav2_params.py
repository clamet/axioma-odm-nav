#!/usr/bin/env python3
"""Axioma 기본 nav2_params.yaml -> 산악 지형용(라이다·AMCL 없음, 경사 비용 맵) 파라미터 생성.

사용 예:
  python3 make_terrain_nav2_params.py \
     ~/ros2/axioma_ws/src/Axioma_robot/src/axioma_navigation/config/nav2_params.yaml \
     ~/datasets/sample_terrain/terrain/axioma_nav2_terrain.yaml --resolution 0.1
"""
import argparse
from pathlib import Path

import yaml

ap = argparse.ArgumentParser()
ap.add_argument("src"); ap.add_argument("dst")
ap.add_argument("--resolution", type=float, default=0.1, help="비용 맵 해상도와 같게")
a = ap.parse_args()

p = yaml.safe_load(Path(a.src).expanduser().read_text())
p.pop("amcl", None)

static = {"plugin": "nav2_costmap_2d::StaticLayer",
          "map_subscribe_transient_local": True,
          "trinary_costmap": False}          # 0~99 경사 비용을 그대로 사용
infl = {"plugin": "nav2_costmap_2d::InflationLayer",
        "cost_scaling_factor": 5.0, "inflation_radius": 0.25}

g = p["global_costmap"]["global_costmap"]["ros__parameters"]
g.pop("obstacle_layer", None)
g.update({"plugins": ["static_layer", "inflation_layer"], "static_layer": static,
          "inflation_layer": infl, "resolution": a.resolution, "track_unknown_space": False,
          "lethal_cost_threshold": 100})

l = p["local_costmap"]["local_costmap"]["ros__parameters"]
l.pop("obstacle_layer", None)
l.update({"plugins": ["static_layer", "inflation_layer"], "static_layer": dict(static),
          "inflation_layer": dict(infl), "resolution": a.resolution, "width": 8, "height": 8})

# 경사 비용을 강하게 반영하는 플래너 (완만한 길로 돌아가도록)
p["planner_server"]["ros__parameters"]["GridBased"] = {
    "plugin": "nav2_smac_planner/SmacPlanner2D",
    "tolerance": 0.25, "downsample_costmap": False, "downsampling_factor": 1,
    "allow_unknown": False, "max_iterations": 1000000, "max_on_approach_iterations": 1000,
    "max_planning_time": 5.0, "cost_travel_multiplier": 3.0,
    "use_final_approach_orientation": False,
    "smoother": {"max_iterations": 1000, "w_smooth": 0.3, "w_data": 0.2, "tolerance": 1.0e-10}}

Path(a.dst).expanduser().write_text(yaml.safe_dump(p, sort_keys=False, allow_unicode=True))
print(f"저장: {a.dst}")
