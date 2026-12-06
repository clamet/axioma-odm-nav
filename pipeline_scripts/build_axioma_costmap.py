#!/usr/bin/env python3
"""ODM DEM -> Axioma용 경사 비용 맵 (Nav2 map_server, mode: scale).

- 경사(slope)를 로봇 크기 정도로 평활화한 DEM에서 계산
- comfort 이하 = 비용 0, comfort~max 사이 = 비용이 점점 커짐, max 초과 = 통행 불가(lethal)
- Gazebo 월드 좌표와 맞도록 맵 원점을 계산 (build_world.py 와 같은 메시 중심 기준)

사용 예:
  python3 scripts/build_axioma_costmap.py --dataset ~/datasets/sample_terrain \
      --comfort-slope 4 --max-slope 10 --resolution 0.1
출력: <dataset>/terrain/axioma_costmap.{pgm,yaml}, axioma_costmap_preview.png
"""
import argparse
import json
from pathlib import Path

import numpy as np
import tifffile
from PIL import Image
from scipy import ndimage as ndi

Image.MAX_IMAGE_PIXELS = None

OBJ_CANDIDATES = [
    "odm_texturing_25d/odm_textured_model_geo.obj",
    "odm_texturing_25d/odm_textured_model.obj",
    "odm_texturing/odm_textured_model_geo.obj",
    "odm_texturing/odm_textured_model.obj",
]


def read_dem(path):
    with tifffile.TiffFile(path) as tf:
        page = tf.pages[0]
        arr = page.asarray().astype(np.float64)
        if arr.ndim == 3:
            arr = arr[..., 0]
        sx, sy = [abs(float(v)) for v in page.tags["ModelPixelScaleTag"].value[:2]]
        tp = page.tags.get("ModelTiepointTag")
        tie = None
        if tp is not None:
            v = tp.value  # (i, j, k, X, Y, Z)
            tie = (float(v[3]) - float(v[0]) * sx, float(v[4]) + float(v[1]) * sy)
        nodata = None
        nd = page.tags.get("GDAL_NODATA")
        if nd is not None:
            raw = nd.value.decode() if isinstance(nd.value, bytes) else str(nd.value)
            try:
                nodata = float(raw.strip().strip("\x00"))
            except ValueError:
                pass
    valid = np.isfinite(arr)
    if nodata is not None:
        valid &= arr != nodata
    valid &= arr > -1e4
    return arr, sx, sy, tie, valid


def mesh_center(dataset):
    obj = next((dataset / c for c in OBJ_CANDIDATES if (dataset / c).exists()), None)
    if obj is None:
        return None, None
    mn = np.array([np.inf, np.inf]); mx = -mn
    with obj.open("r", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                x, y = float(p[1]), float(p[2])
                mn = np.minimum(mn, (x, y)); mx = np.maximum(mx, (x, y))
    return obj, 0.5 * (mn + mx)


def geo_offset(dataset):
    p = dataset / "odm_georeferencing" / "coords.txt"
    if not p.exists():
        return None
    lines = [l.split() for l in p.read_text().splitlines() if l.strip()]
    for l in lines[1:2]:
        try:
            return np.array([float(l[0]), float(l[1])])
        except (ValueError, IndexError):
            pass
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--source", choices=["dsm", "dtm"], default="dsm",
                    help="dsm: 바위·나무까지 포함(작은 로봇에 권장), dtm: 맨땅만")
    ap.add_argument("--comfort-slope", type=float, default=4.0, help="이 경사(도) 이하는 비용 0")
    ap.add_argument("--max-slope", type=float, default=10.0, help="이 경사(도) 초과는 통행 불가")
    ap.add_argument("--smooth-m", type=float, default=0.15, help="경사 계산 전 평활화 반경(m), 로봇 크기 정도")
    ap.add_argument("--resolution", type=float, default=0.1, help="출력 맵 해상도(m/px)")
    ap.add_argument("--mesh-x-offset", type=float, default=0.0, help="Makeconfig MESH_X_OFFSET 과 같게")
    ap.add_argument("--mesh-y-offset", type=float, default=0.0, help="Makeconfig MESH_Y_OFFSET 과 같게")
    args = ap.parse_args()

    ds = Path(args.dataset).expanduser().resolve()
    out_dir = ds / "terrain"; out_dir.mkdir(exist_ok=True)
    dem, sx, sy, tie, valid = read_dem(ds / "odm_dem" / f"{args.source}.tif")
    H, W = dem.shape
    print(f"DEM: {W}x{H}px, 해상도 {sx:.3f}x{sy:.3f} m, 크기 {W*sx:.1f}x{H*sy:.1f} m")

    # nodata 채우기 + 평활화
    if not valid.all():
        idx = ndi.distance_transform_edt(~valid, return_distances=False, return_indices=True)
        dem = dem[tuple(idx)]
    sigma = max(args.smooth_m / sx, 0.5)
    dem_s = ndi.gaussian_filter(dem, sigma)

    # 출력 해상도로 리샘플
    zoom = (sy / args.resolution, sx / args.resolution)
    dem_r = ndi.zoom(dem_s, zoom, order=1)
    valid_r = ndi.zoom(valid.astype(np.uint8), zoom, order=0).astype(bool)
    res = args.resolution
    gy, gx = np.gradient(dem_r, res, res)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))

    # 비용 0~99 (Nav2 scale 모드), lethal = 100
    t = np.clip((slope - args.comfort_slope) / max(args.max_slope - args.comfort_slope, 1e-6), 0, 1)
    cost = np.round(t * 98).astype(np.int32)
    cost[slope > args.max_slope] = 100
    cost[~valid_r] = 100

    # Nav2 scale 모드 변환: p = (255 - pix)/255, free_thresh=0, occupied_thresh=0.99
    #   비용 c(0..98) -> p = c/99*0.99,  lethal -> p = 1
    p = np.where(cost >= 100, 1.0, cost / 99.0 * 0.99)
    pix = np.round(255 * (1 - p)).astype(np.uint8)
    Image.fromarray(pix, mode="L").save(out_dir / "axioma_costmap.pgm")

    # ---- Gazebo 좌표 정렬 ----
    Hr, Wr = pix.shape
    obj, mc = mesh_center(ds)
    off = geo_offset(ds)
    mode = ""
    if tie is not None and off is not None and mc is not None:
        x0 = tie[0] - off[0] - mc[0] + args.mesh_x_offset
        ytop = tie[1] - off[1] - mc[1] + args.mesh_y_offset
        origin = (x0, ytop - Hr * res)
        mode = "georef (coords.txt 오프셋 + 메시 중심)"
    else:
        origin = (-0.5 * Wr * res + args.mesh_x_offset, -0.5 * Hr * res + args.mesh_y_offset)
        mode = "DEM 중심 = 월드 원점 가정 (georef 정보 부족, 정렬 확인 필요)"
    yaml = (f"image: axioma_costmap.pgm\nmode: scale\nresolution: {res:.4f}\n"
            f"origin: [{origin[0]:.4f}, {origin[1]:.4f}, 0.0]\nnegate: 0\n"
            f"occupied_thresh: 0.99\nfree_thresh: 0.0\n")
    (out_dir / "axioma_costmap.yaml").write_text(yaml)

    # 미리보기: 초록=평탄, 노랑~주황=비용, 빨강=통행불가
    rgb = np.zeros((Hr, Wr, 3), np.uint8)
    tt = cost.clip(0, 98) / 98.0
    rgb[..., 0] = (255 * np.clip(2 * tt, 0, 1)).astype(np.uint8)
    rgb[..., 1] = (200 * np.clip(2 - 2 * tt, 0, 1)).astype(np.uint8)
    rgb[cost >= 100] = (180, 0, 0)
    rgb[~valid_r] = (40, 40, 40)
    Image.fromarray(rgb).save(out_dir / "axioma_costmap_preview.png")

    free = float((cost == 0).mean() * 100); lethal = float((cost >= 100).mean() * 100)
    info = {"mode": mode, "origin": origin, "size_px": [Wr, Hr], "resolution": res,
            "map_extent_x": [origin[0], origin[0] + Wr * res],
            "map_extent_y": [origin[1], origin[1] + Hr * res],
            "free_pct": round(free, 1), "lethal_pct": round(lethal, 1),
            "slope_p50_deg": round(float(np.median(slope)), 1),
            "slope_p90_deg": round(float(np.percentile(slope, 90)), 1),
            "mesh_obj": str(obj), "mesh_center_local": None if mc is None else mc.tolist(),
            "geo_offset": None if off is None else off.tolist(), "dem_tiepoint": tie}
    (out_dir / "axioma_costmap_info.json").write_text(json.dumps(info, indent=2, ensure_ascii=False))
    print(json.dumps(info, indent=2, ensure_ascii=False))
    print(f"\n저장: {out_dir}/axioma_costmap.yaml (+ .pgm, _preview.png)")


if __name__ == "__main__":
    main()
