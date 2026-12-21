# -*- coding: utf-8 -*-
"""离线赛道拟合：从原始点云/旧栅格数据拟合出干净的边界、中心线与几何量。

输入（二选一，自动发现）：
    <dir>/raw/run_NNN.jsonl + run_NNN.meta.json   map_live.py 保存的每帧原始点云
    <dir>/runs/run_NNN.json                       旧格式栅格数据（best-effort）

流程：
    1. 车体系点按位姿投到世界系；用行驶轨迹的累计弧长 s 给每个点定参数
    2. 世界系栅格去噪（同一格命中次数 < min-hits 的点丢弃）
    3. 按 s 分箱取中位数（抗离群）→ 小缺口线性插值 → 高斯平滑（曲线拟合）
    4. 左右边界同 s 取中点得中心线；计算宽度、曲率、长度、闭合误差
    5. 输出 track_fit.png / centerline.csv / track.json

用法：
    python tools/fit_track.py --list
    python tools/fit_track.py --all
    python tools/fit_track.py --run 6              # 整轮（raw 优先，否则旧格式）
    python tools/fit_track.py --run 6 --lap 1      # 指定一圈
    python tools/fit_track.py --merge run007:lap1 run008:lap1 --name merged1
"""

import argparse
import glob
import json
import math
import os
import re

import numpy as np
from PIL import Image, ImageDraw

try:
    from scipy.spatial import cKDTree
except Exception:  # pragma: no cover
    cKDTree = None


# ---------------------------------------------------------------- 数据读取

def list_raw_runs(raw_dir):
    out = {}
    for path in sorted(glob.glob(os.path.join(raw_dir, "run_*.jsonl"))):
        match = re.match(r"run_(\d+)\.jsonl$", os.path.basename(path))
        if match:
            out[int(match.group(1))] = path
    return out


def read_raw_frames(path):
    frames = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                frames.append(json.loads(line))
    return frames


def read_json(path):
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as handle:
        return json.load(handle)


def load_units(data_dir):
    """发现所有可拟合单元：raw 的整轮/每圈 + 旧格式 runs（不与 raw 重名）。"""
    units = {}
    raw_dir = os.path.join(data_dir, "raw")
    legacy_dir = os.path.join(data_dir, "runs")

    for run_id, path in list_raw_runs(raw_dir).items():
        frames = read_raw_frames(path)
        if not frames:
            continue
        meta = read_json(os.path.join(raw_dir, "run_%03d.meta.json" % run_id))
        uid = "run%03d" % run_id
        units[uid] = {
            "id": uid, "kind": "raw", "frames": frames,
            "source": os.path.relpath(path, data_dir), "meta": meta,
        }
        for lap in meta.get("laps", []):
            start = max(0, int(lap.get("start_frame", 0)))
            end = min(len(frames) - 1, int(lap.get("end_frame", len(frames) - 1)))
            if end >= start:
                lap_id = "run%03d:lap%d" % (run_id, int(lap.get("lap", 0)))
                units[lap_id] = {
                    "id": lap_id, "kind": "raw", "frames": frames[start:end + 1],
                    "source": os.path.relpath(path, data_dir), "meta": meta,
                }

    for path in sorted(glob.glob(os.path.join(legacy_dir, "run_*.json"))):
        match = re.match(r"run_(\d+)\.json$", os.path.basename(path))
        if not match:
            continue
        run_id = int(match.group(1))
        uid = "run%03d" % run_id
        if uid in units:
            continue
        data = read_json(path)
        if not data.get("trail"):
            continue
        units[uid] = {
            "id": uid, "kind": "legacy", "data": data,
            "source": os.path.relpath(path, data_dir),
        }
    return units


# ---------------------------------------------------------------- 点云提取

def cumulative_length(points):
    s = [0.0]
    for i in range(1, len(points)):
        s.append(s[-1] + math.hypot(points[i][0] - points[i - 1][0],
                                    points[i][1] - points[i - 1][1]))
    return s


def extract_raw_points(unit, max_range):
    frames = unit["frames"]
    poses = [(f["x"], f["y"]) for f in frames]
    s_frames = cumulative_length(poses)
    total = s_frames[-1] if s_frames else 0.0
    left = []
    right = []
    for frame, s_frame in zip(frames, s_frames):
        th = math.radians(frame["theta"])
        c = math.cos(th)
        s_ = math.sin(th)
        for key, bucket in (("left", left), ("right", right)):
            for forward_mm, left_mm in frame.get(key, []):
                f_m = forward_mm / 1000.0
                l_m = left_mm / 1000.0
                if f_m < -0.05 or f_m > max_range or abs(l_m) > max_range:
                    continue
                wx = frame["x"] + f_m * c - l_m * s_
                wy = frame["y"] + f_m * s_ + l_m * c
                sp = s_frame + f_m
                if sp < 0.0:
                    sp = 0.0
                if sp > total:
                    # 超过本圈末尾的前向点属于圈外，钳到边界会把整段压进同一个
                    # s 分箱里把尾部拉歪，直接丢掉。
                    continue
                bucket.append((sp, wx, wy, 1))
    return left, right, poses, total, []


def extract_legacy_points(unit, cell, max_range):
    """旧栅格数据：边界格点按行驶轨迹分左右，s 取最近轨迹点的弧长。"""
    data = unit["data"]
    trail = [(float(p[0]), float(p[1])) for p in data.get("trail", [])]
    if len(trail) < 2 or cKDTree is None:
        return [], [], trail, 0.0, []
    s_trail = cumulative_length(trail)
    total = s_trail[-1]
    tree = cKDTree(np.asarray(trail))
    headings = []
    n = len(trail)
    for i in range(n):
        a = max(0, i - 1)
        b = min(n - 1, i + 1)
        dx = trail[b][0] - trail[a][0]
        dy = trail[b][1] - trail[a][1]
        h = math.hypot(dx, dy)
        headings.append((dx / h, dy / h) if h > 1e-9 else (1.0, 0.0))

    left = []
    right = []
    for cx, cy, hits in data.get("boundary", []):
        px = cx * cell
        py = cy * cell
        dist, idx = tree.query((px, py))
        if dist > max_range:
            continue
        hx, hy = headings[idx]
        vx = px - trail[idx][0]
        vy = py - trail[idx][1]
        cross = hx * vy - hy * vx
        bucket = left if cross >= 0 else right
        bucket.append((s_trail[idx], px, py, int(hits)))
    center_pts = []
    for cx, cy, hits in data.get("center", []):
        px = cx * cell
        py = cy * cell
        dist, idx = tree.query((px, py))
        if dist > max_range:
            continue
        center_pts.append((s_trail[idx], px, py, int(hits)))
    return left, right, trail, total, center_pts


def denoise_raw(points, cell, min_hits):
    """栅格去噪：同一格里的原始点计数 < min_hits 的整格丢弃。"""
    if not points:
        return []
    counts = {}
    keys = []
    for p in points:
        key = (int(round(p[1] / cell)), int(round(p[2] / cell)))
        keys.append(key)
        counts[key] = counts.get(key, 0) + 1
    out = []
    for p, key in zip(points, keys):
        if counts[key] >= min_hits:
            out.append((p[0], p[1], p[2], counts[key]))
    return out


def extract_unit_points(unit, args):
    """返回一个统一的点云字典：left/right/trail/S/center_points。"""
    if unit["kind"] == "raw":
        left, right, trail, total, center_pts = extract_raw_points(unit, args.max_range)
        if args.min_hits > 1:
            left_d = denoise_raw(left, args.cell, args.min_hits)
            right_d = denoise_raw(right, args.cell, args.min_hits)
            if len(left_d) >= 10 and len(right_d) >= 10:
                left, right = left_d, right_d
            elif left_d or right_d:
                print("  [warn] 栅格去噪后点太少，退回不去噪 (min-hits=%d)" % args.min_hits)
    else:
        left, right, trail, total, center_pts = extract_legacy_points(
            unit, args.cell, args.max_range)
        if args.min_hits > 1:
            left_f = [p for p in left if p[3] >= args.min_hits]
            right_f = [p for p in right if p[3] >= args.min_hits]
            if len(left_f) >= 10 and len(right_f) >= 10:
                left, right = left_f, right_f
            center_f = [p for p in center_pts if p[3] >= args.min_hits]
            if len(center_f) >= 10:
                center_pts = center_f
    return {"left": left, "right": right, "trail": trail,
            "total": total, "center_points": center_pts}


# ---------------------------------------------------------------- 拟合算法

def interpolate_gaps(xs, ys, valid, ds, max_gap):
    """只在两端都有值的内部缺口上做线性插值，且缺口 <= max_gap。"""
    valid = valid.copy()
    idx = np.flatnonzero(valid)
    if len(idx) < 2:
        return xs, ys, valid
    first, last = idx[0], idx[-1]
    max_gap_bins = max(1, int(math.floor(max_gap / ds)))
    out_x = xs.copy()
    out_y = ys.copy()
    i = first
    while i <= last:
        if not valid[i]:
            j = i
            while j <= last and not valid[j]:
                j += 1
            start = i - 1
            end = j if j <= last else None
            if end is not None and (end - start - 1) <= max_gap_bins:
                for k in range(start + 1, end):
                    t = (k - start) / (end - start)
                    out_x[k] = xs[start] * (1 - t) + xs[end] * t
                    out_y[k] = ys[start] * (1 - t) + ys[end] * t
                    valid[k] = True
            i = j
        else:
            i += 1
    return out_x, out_y, valid


def smooth_series(xs, ys, valid, ds, smooth_win):
    """NaN 感知的高斯平滑（只用有效点加权，有效区间两端复制边缘避免端点内缩）。"""
    n = len(xs)
    if smooth_win <= 0 or n < 3:
        return xs, ys, valid
    idx = np.flatnonzero(valid)
    if len(idx) < 3:
        return xs, ys, valid
    first, last = idx[0], idx[-1]
    span = last - first + 1
    v_s = valid[first:last + 1]
    x_s = np.where(v_s, xs[first:last + 1], 0.0)
    y_s = np.where(v_s, ys[first:last + 1], 0.0)
    w_s = v_s.astype(float)

    sigma = max(0.5, (smooth_win / ds) / 2.5)
    radius = max(1, int(math.ceil(sigma * 3)))
    kernel = np.exp(-0.5 * (np.arange(-radius, radius + 1) / sigma) ** 2)
    kernel /= kernel.sum()
    conv_w = np.convolve(np.pad(w_s, radius, mode="edge"), kernel, mode="valid")
    conv_x = np.convolve(np.pad(x_s, radius, mode="edge"), kernel, mode="valid")
    conv_y = np.convolve(np.pad(y_s, radius, mode="edge"), kernel, mode="valid")
    ok = conv_w > 1e-6

    out_x = np.full(n, np.nan)
    out_y = np.full(n, np.nan)
    out_valid = np.zeros(n, dtype=bool)
    out_x[first:last + 1] = np.where(ok, conv_x / np.maximum(conv_w, 1e-9), np.nan)
    out_y[first:last + 1] = np.where(ok, conv_y / np.maximum(conv_w, 1e-9), np.nan)
    out_valid[first:last + 1] = v_s & ok
    return out_x, out_y, out_valid


def fit_side(points, ds, total, max_gap, smooth_win):
    """点列 (s,x,y,hits) -> 均匀 s 网格上的平滑边界折线。"""
    if len(points) < 3 or total <= 0:
        return None
    n = int(math.floor(total / ds)) + 1
    bins = [[] for _ in range(n)]
    for p in points:
        i = int(round(p[0] / ds))
        i = max(0, min(n - 1, i))
        bins[i].append((p[1], p[2]))
    xs = np.full(n, np.nan)
    ys = np.full(n, np.nan)
    valid = np.zeros(n, dtype=bool)
    for i, bucket in enumerate(bins):
        if bucket:
            arr = np.asarray(bucket)
            xs[i] = float(np.median(arr[:, 0]))
            ys[i] = float(np.median(arr[:, 1]))
            valid[i] = True
    if int(valid.sum()) < 3:
        return None
    # 只保留首末有效之间
    idx = np.flatnonzero(valid)
    first, last = idx[0], idx[-1]
    keep = np.zeros(n, dtype=bool)
    keep[first:last + 1] = True
    valid &= keep
    xs, ys, valid = interpolate_gaps(xs, ys, valid, ds, max_gap)
    xs, ys, valid = smooth_series(xs, ys, valid, ds, smooth_win)
    return {"s": np.arange(n) * ds, "x": xs, "y": ys, "valid": valid}


def fit_center_from_sides(left_fit, right_fit, ds, max_gap, smooth_win):
    if left_fit is None or right_fit is None:
        return None, None
    n = len(left_fit["s"])
    both = left_fit["valid"] & right_fit["valid"]
    if int(both.sum()) < 3:
        return None, None
    cx = np.full(n, np.nan)
    cy = np.full(n, np.nan)
    width = np.full(n, np.nan)
    for i in range(n):
        if both[i]:
            lx = left_fit["x"][i]
            ly = left_fit["y"][i]
            rx = right_fit["x"][i]
            ry = right_fit["y"][i]
            cx[i] = (lx + rx) / 2.0
            cy[i] = (ly + ry) / 2.0
            width[i] = math.hypot(lx - rx, ly - ry)
    idx = np.flatnonzero(both)
    first, last = idx[0], idx[-1]
    keep = np.zeros(n, dtype=bool)
    keep[first:last + 1] = True
    cx, cy, cvalid = interpolate_gaps(cx, cy, both.copy(), ds, max_gap)
    cvalid &= keep
    cx, cy, cvalid = smooth_series(cx, cy, cvalid, ds, smooth_win * 0.5)
    center = {"s": np.arange(n) * ds, "x": cx, "y": cy, "valid": cvalid}
    return center, width


def compute_curvature(cx, cy, ds):
    n = len(cx)
    valid = np.isfinite(cx) & np.isfinite(cy)
    kappa = np.zeros(n)
    if int(valid.sum()) < 5:
        return kappa
    idx = np.arange(n)
    fx = np.interp(idx, idx[valid], cx[valid])
    fy = np.interp(idx, idx[valid], cy[valid])
    dx = np.gradient(fx, ds)
    dy = np.gradient(fy, ds)
    ddx = np.gradient(dx, ds)
    ddy = np.gradient(dy, ds)
    speed = np.hypot(dx, dy)
    kappa = (dx * ddy - dy * ddx) / (np.maximum(speed, 0.1) ** 3)
    kappa[~valid] = 0.0
    if n >= 5:
        kappa = np.convolve(np.pad(kappa, 2, mode="edge"),
                            np.ones(5) / 5.0, mode="valid")
    return kappa


def fit_cloud(cloud, args, label="", source_ids=None):
    """点云字典 -> 拟合结果（内部结构，含绘图用数组）。失败返回 None。"""
    total = cloud["total"]
    if total <= 1.0:
        return None
    ds = args.ds
    left_fit = fit_side(cloud["left"], ds, total, args.max_gap, args.smooth_win)
    right_fit = fit_side(cloud["right"], ds, total, args.max_gap, args.smooth_win)
    center, width = fit_center_from_sides(left_fit, right_fit, ds,
                                          args.max_gap, args.smooth_win)
    center_source = "boundary_midpoint"
    if center is None and cloud.get("center_points"):
        center = fit_side(cloud["center_points"], ds, total,
                          args.max_gap, args.smooth_win)
        center_source = "center_points"
        if center is not None and width is None:
            width = np.full(len(center["s"]), np.nan)
    if center is None:
        return None

    n = len(center["s"])
    kappa = compute_curvature(center["x"], center["y"], ds)
    valid = center["valid"]
    idx = np.flatnonzero(valid)
    if len(idx) < 3:
        return None
    pts = []
    for i in idx:
        left_xy = None
        right_xy = None
        if left_fit is not None and left_fit["valid"][i]:
            left_xy = (float(left_fit["x"][i]), float(left_fit["y"][i]))
        if right_fit is not None and right_fit["valid"][i]:
            right_xy = (float(right_fit["x"][i]), float(right_fit["y"][i]))
        w = float(width[i]) if width is not None and math.isfinite(width[i]) else None
        pts.append({
            "i": int(i),
            "s": float(center["s"][i]),
            "x": float(center["x"][i]),
            "y": float(center["y"][i]),
            "left": left_xy,
            "right": right_xy,
            "width": w,
            "curvature": float(kappa[i]),
        })

    # 中心线长度 / 闭合
    center_len = 0.0
    for a, b in zip(pts, pts[1:]):
        if b["i"] == a["i"] + 1:
            center_len += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    closure = math.hypot(pts[0]["x"] - pts[-1]["x"], pts[0]["y"] - pts[-1]["y"])
    # 覆盖了整圈（首尾都在）、且首尾距离小于阈值，才算闭环
    span_bins = pts[-1]["i"] - pts[0]["i"]
    closed = ((closure <= args.close_gap)
              and (span_bins >= int(0.9 * (n - 1))))

    widths = [p["width"] for p in pts if p["width"] is not None]
    if widths:
        arr_w = np.asarray(widths)
        width_stats = {
            "median": float(np.median(arr_w)),
            "mean": float(np.mean(arr_w)),
            "min": float(np.min(arr_w)),
            "max": float(np.max(arr_w)),
            "samples": int(len(arr_w)),
        }
    else:
        width_stats = None
    kappas = np.asarray([p["curvature"] for p in pts])
    max_abs = float(np.max(np.abs(kappas))) if len(kappas) else 0.0
    geom = {
        "length_m": float(total),
        "centerline_length_m": float(center_len),
        "closed": bool(closed),
        "closure_error_m": float(closure),
        "width_m": width_stats,
        "curvature_1pm": {
            "max_abs": max_abs,
            "min_radius_m": (1.0 / max_abs) if max_abs > 1e-6 else None,
        },
    }
    left_poly = []
    right_poly = []
    for i in range(n):
        if left_fit is not None and left_fit["valid"][i]:
            left_poly.append((float(center["s"][i]),
                              float(left_fit["x"][i]), float(left_fit["y"][i])))
        if right_fit is not None and right_fit["valid"][i]:
            right_poly.append((float(center["s"][i]),
                               float(right_fit["x"][i]), float(right_fit["y"][i])))
    return {
        "unit": label,
        "source": list(source_ids or []),
        "params": {
            "cell": args.cell, "ds": ds, "min_hits": args.min_hits,
            "smooth_win_m": args.smooth_win, "max_gap_m": args.max_gap,
            "max_range_m": args.max_range, "close_gap_m": args.close_gap,
        },
        "center_source": center_source,
        "geometry": geom,
        "points": pts,
        "_left": left_poly,
        "_right": right_poly,
        "_center": [(p["s"], p["x"], p["y"]) for p in pts],
        "_trails": [cloud["trail"]],
        "_raw_left": [(p[1], p[2]) for p in cloud["left"]],
        "_raw_right": [(p[1], p[2]) for p in cloud["right"]],
    }


# ---------------------------------------------------------------- 合并对齐（ICP）

def rigid_transform_2d(src, dst):
    cs = src.mean(axis=0)
    cd = dst.mean(axis=0)
    a = src - cs
    b = dst - cd
    c = float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    s_ = float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]))
    ang = math.atan2(s_, c)
    rot = np.array([[math.cos(ang), -math.sin(ang)],
                    [math.sin(ang), math.cos(ang)]])
    trans = cd - rot @ cs
    T = np.eye(3)
    T[:2, :2] = rot
    T[:2, 2] = trans
    return T


def _icp_iterate(src, ref, tree, T, gate_start, gate_end, max_iter):
    T = T.copy()
    prev_rms = None
    for it in range(max_iter):
        p = (T[:2, :2] @ src.T).T + T[:2, 2]
        dist, idx = tree.query(p)
        gate = gate_start + (gate_end - gate_start) * it / max(1, max_iter - 1)
        mask = dist < gate
        if int(mask.sum()) < 10:
            break
        T_step = rigid_transform_2d(p[mask], ref[idx[mask]])
        T = T_step @ T
        rms = math.sqrt(float(np.mean(dist[mask] ** 2)))
        if prev_rms is not None and abs(prev_rms - rms) < 1e-4:
            break
        prev_rms = rms
    p = (T[:2, :2] @ src.T).T + T[:2, 2]
    dist, _ = tree.query(p)
    sel = dist < 0.3
    inlier = float(np.mean(sel))
    rms = math.sqrt(float(np.mean(dist[sel] ** 2))) if sel.any() else float("inf")
    return T, rms, inlier


def icp_align(src_pts, ref_pts, max_iter=40):
    """2D 点到点 ICP：多角度初值 + 质心对齐初始平移，取最终 RMS 最小者。"""
    if cKDTree is None:
        raise RuntimeError("需要 scipy 才能做 ICP 合并对齐")
    src = np.asarray(src_pts, dtype=float)
    ref = np.asarray(ref_pts, dtype=float)
    if len(src) < 10 or len(ref) < 10:
        return np.eye(3), float("inf"), 0.0
    if len(src) > 400:
        step = int(math.ceil(len(src) / 400.0))
        src = src[::step]
    tree = cKDTree(ref)
    ref_center = ref.mean(axis=0)
    src_center = src.mean(axis=0)
    best = None
    for deg in range(0, 360, 30):
        ang = math.radians(deg)
        c = math.cos(ang)
        s_ = math.sin(ang)
        rot = np.array([[c, -s_], [s_, c]])
        trans = ref_center - rot @ src_center
        T = np.eye(3)
        T[:2, :2] = rot
        T[:2, 2] = trans
        T, rms, inlier = _icp_iterate(src, ref, tree, T, 1.0, 0.3, max_iter)
        if best is None or (rms, -inlier) < (best[1], -best[2]):
            best = (T, rms, inlier)
    return best


def transform_cloud(cloud, T):
    if T is None:
        return cloud
    rot = T[:2, :2]
    trans = T[:2, 2]

    def tp(p):
        v = rot @ np.array([p[1], p[2]]) + trans
        return (p[0], float(v[0]), float(v[1])) + tuple(p[3:])

    return {
        "left": [tp(p) for p in cloud["left"]],
        "right": [tp(p) for p in cloud["right"]],
        "trail": [(float((rot @ np.array([x, y]) + trans)[0]),
                   float((rot @ np.array([x, y]) + trans)[1]))
                  for (x, y) in cloud["trail"]],
        "total": cloud["total"],
        "center_points": [tp(p) for p in cloud["center_points"]],
    }


def combine_clouds(clouds):
    return {
        "left": [p for c in clouds for p in c["left"]],
        "right": [p for c in clouds for p in c["right"]],
        "trail": [p for c in clouds for p in c["trail"]],
        "total": max(c["total"] for c in clouds) if clouds else 0.0,
        "center_points": [],
    }


# ---------------------------------------------------------------- 输出

def render_map(result, path, px_per_m=40):
    xs = []
    ys = []
    for p in result["_left"]:
        xs.append(p[1])
        ys.append(p[2])
    for p in result["_right"]:
        xs.append(p[1])
        ys.append(p[2])
    for p in result["_center"]:
        xs.append(p[1])
        ys.append(p[2])
    for trail in result["_trails"]:
        for t in trail:
            xs.append(t[0])
            ys.append(t[1])
    if not xs:
        return
    pad = 0.6
    x0 = min(xs) - pad
    x1 = max(xs) + pad
    y0 = min(ys) - pad
    y1 = max(ys) + pad
    width = max(2, int(round((x1 - x0) * px_per_m)))
    height = max(2, int(round((y1 - y0) * px_per_m)))
    if width < 300:
        width = 300
    if height < 140:
        height = 140
    image = Image.new("RGB", (width, height), (0, 0, 0))
    draw = ImageDraw.Draw(image)

    def to_px(x, y):
        return ((x - x0) * px_per_m, height - (y - y0) * px_per_m)

    # 0.5 m 网格
    step = 0.5
    gx = math.ceil(x0 / step) * step
    while gx <= x1:
        p = to_px(gx, y0)
        draw.line((p[0], 0, p[0], height), fill=(36, 36, 36), width=1)
        gx += step
    gy = math.ceil(y0 / step) * step
    while gy <= y1:
        p = to_px(x0, gy)
        draw.line((0, p[1], width, p[1]), fill=(36, 36, 36), width=1)
        gy += step

    # 原始点（暗灰）
    for x, y in result["_raw_left"]:
        draw.point(to_px(x, y), fill=(70, 70, 70))
    for x, y in result["_raw_right"]:
        draw.point(to_px(x, y), fill=(80, 70, 60))

    def draw_poly(poly, color, line_width=2):
        last = None
        last_s = None
        for s_, x, y in poly:
            px = to_px(x, y)
            if last is not None and last_s is not None and (s_ - last_s) <= 0.25:
                draw.line((last[0], last[1], px[0], px[1]),
                          fill=color, width=line_width)
            last = px
            last_s = s_

    draw_poly(result["_left"], (235, 235, 235), 2)
    draw_poly(result["_right"], (255, 170, 60), 2)
    draw_poly(result["_center"], (0, 220, 0), 2)

    if result["points"]:
        p0 = result["points"][0]
        px = to_px(p0["x"], p0["y"])
        draw.ellipse((px[0] - 4, px[1] - 4, px[0] + 4, px[1] + 4),
                     outline=(255, 60, 60), width=2)
        draw.text((px[0] + 6, px[1] - 6), "start", fill=(255, 90, 90))

    # 标尺与文字
    draw.line((10, height - 12, 10 + px_per_m, height - 12),
              fill=(220, 220, 220), width=3)
    draw.text((10, height - 26), "1 m", fill=(220, 220, 220))
    geom = result["geometry"]
    width_note = ("%.0fmm" % (geom["width_m"]["median"] * 1000.0)
                  if geom["width_m"] else "n/a")
    min_r = geom["curvature_1pm"]["min_radius_m"]
    r_note = ("%.2fm" % min_r) if min_r is not None else "n/a"
    draw.text((8, 6),
              "%s  len=%.1fm  w=%s  minR=%s  closed=%s"
              % (result["unit"], geom["length_m"], width_note, r_note,
                 "yes" if geom["closed"] else "no"),
              fill=(230, 230, 230))
    draw.text((8, 20),
              "gray=raw  white=L  orange=R  green=centre (y up)",
              fill=(170, 170, 170))
    image.save(path)


def write_outputs(result, out_dir, px_per_m=40):
    os.makedirs(out_dir, exist_ok=True)
    geom = result["geometry"]

    track = {
        "unit": result["unit"],
        "source": result["source"],
        "center_source": result["center_source"],
        "params": result["params"],
        "length_m": round(geom["length_m"], 3),
        "centerline_length_m": round(geom["centerline_length_m"], 3),
        "closed": geom["closed"],
        "closure_error_m": round(geom["closure_error_m"], 3),
        "width_m": ({k: round(v, 4) for k, v in geom["width_m"].items()}
                    if geom["width_m"] else None),
        "curvature_1pm": {
            "max_abs": round(geom["curvature_1pm"]["max_abs"], 4),
            "min_radius_m": (round(geom["curvature_1pm"]["min_radius_m"], 4)
                             if geom["curvature_1pm"]["min_radius_m"] is not None
                             else None),
        },
        "points": [],
    }
    if "alignment" in result:
        track["alignment"] = result["alignment"]

    for p in result["points"]:
        item = {
            "s": round(p["s"], 3),
            "x": round(p["x"], 4),
            "y": round(p["y"], 4),
            "left": ([round(p["left"][0], 4), round(p["left"][1], 4)]
                     if p["left"] else None),
            "right": ([round(p["right"][0], 4), round(p["right"][1], 4)]
                      if p["right"] else None),
            "width": round(p["width"], 4) if p["width"] is not None else None,
            "curvature": round(p["curvature"], 4),
        }
        track["points"].append(item)

    with open(os.path.join(out_dir, "track.json"), "w", encoding="utf-8") as handle:
        json.dump(track, handle, ensure_ascii=False, separators=(",", ":"))

    csv_path = os.path.join(out_dir, "centerline.csv")
    with open(csv_path, "w", encoding="utf-8") as handle:
        handle.write("s_m,x_m,y_m,left_x_m,left_y_m,right_x_m,right_y_m,"
                     "width_m,curvature_1pm\n")
        for p in result["points"]:
            lx = "%.4f" % p["left"][0] if p["left"] else ""
            ly = "%.4f" % p["left"][1] if p["left"] else ""
            rx = "%.4f" % p["right"][0] if p["right"] else ""
            ry = "%.4f" % p["right"][1] if p["right"] else ""
            w = "%.4f" % p["width"] if p["width"] is not None else ""
            handle.write("%.3f,%.4f,%.4f,%s,%s,%s,%s,%s,%.4f\n"
                         % (p["s"], p["x"], p["y"], lx, ly, rx, ry, w,
                            p["curvature"]))
    render_map(result, os.path.join(out_dir, "track_fit.png"), px_per_m)
    _ = geom


def print_summary(result, out_dir):
    geom = result["geometry"]
    width_note = ("%.0fmm" % (geom["width_m"]["median"] * 1000.0)
                  if geom["width_m"] else "n/a")
    min_r = geom["curvature_1pm"]["min_radius_m"]
    r_note = ("%.2fm" % min_r) if min_r is not None else "n/a"
    print("  %s: len=%.1fm centre_len=%.1fm closed=%s width=%s minR=%s points=%d -> %s"
          % (result["unit"], geom["length_m"], geom["centerline_length_m"],
             "yes" if geom["closed"] else "no", width_note, r_note,
             len(result["points"]), out_dir))


# ---------------------------------------------------------------- 入口

def _centerline_xy(result):
    return [(p["x"], p["y"]) for p in result["points"]]


def _boundary_xy(result):
    pts = [(p[1], p[2]) for p in result["_left"]] + \
          [(p[1], p[2]) for p in result["_right"]]
    return pts


def main():
    parser = argparse.ArgumentParser(description="离线赛道拟合")
    parser.add_argument("--dir", default="tools/frames",
                        help="数据目录（含 raw/ 与 runs/）")
    parser.add_argument("--out-dir", default=None,
                        help="输出目录，默认 <dir>/fit")
    parser.add_argument("--cell", type=float, default=0.05,
                        help="去噪栅格边长（米）")
    parser.add_argument("--min-hits", type=int, default=2,
                        help="栅格去噪最小命中次数（<=1 关闭去噪）")
    parser.add_argument("--ds", type=float, default=0.10,
                        help="沿弧长重采样步长（米）")
    parser.add_argument("--max-range", type=float, default=1.2,
                        help="车体系点最大有效距离（米）")
    parser.add_argument("--smooth-win", type=float, default=0.5,
                        help="高斯平滑窗口宽度（米），0 关闭平滑")
    parser.add_argument("--max-gap", type=float, default=0.6,
                        help="允许线性插值的最大缺口（米）")
    parser.add_argument("--close-gap", type=float, default=0.8,
                        help="首尾距离小于该值且覆盖整段时判为闭环（米）")
    parser.add_argument("--list", action="store_true", help="列出可用数据单元")
    parser.add_argument("--all", action="store_true", help="拟合所有可用单元")
    parser.add_argument("--run", type=int, default=None, help="指定轮次")
    parser.add_argument("--lap", type=int, default=None, help="指定圈号（配合 --run）")
    parser.add_argument("--merge", nargs="+", default=None,
                        help="合并拟合多个单元（自动 ICP 对齐），如 run007:lap1 run008:lap1")
    parser.add_argument("--name", default=None, help="合并输出的名字")
    args = parser.parse_args()

    out_dir = args.out_dir or os.path.join(args.dir, "fit")
    units = load_units(args.dir)

    if args.list or (not args.all and args.run is None and not args.merge):
        if not units:
            print("没有可用的数据单元（%s 下既没有 raw/run_*.jsonl 也没有 runs/run_*.json）"
                  % args.dir)
        else:
            print("可用单元：")
            for uid in sorted(units):
                unit = units[uid]
                if unit["kind"] == "raw":
                    frames = unit["frames"]
                    length = 0.0
                    for a, b in zip(frames, frames[1:]):
                        length += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                    print("  %-16s raw     %4d frames  ~%.1f m  (%s)"
                          % (uid, len(frames), length, unit["source"]))
                else:
                    data = unit["data"]
                    print("  %-16s legacy  %4d pts    (%s)"
                          % (uid, len(data.get("trail", [])), unit["source"]))
        if not args.list and not args.all and args.run is None and not args.merge:
            print("\n用法：--list / --all / --run N [--lap M] / --merge UNIT ... --name NAME")
        return

    os.makedirs(out_dir, exist_ok=True)

    if args.merge:
        ids = args.merge
        name = args.name or ("merged_" + "_".join(i.replace(":", "_") for i in ids))
        clouds = []
        results = []
        ok = True
        for uid in ids:
            unit = units.get(uid)
            if unit is None:
                print("未知单元:", uid)
                ok = False
                break
            print("loading", uid)
            cloud = extract_unit_points(unit, args)
            result = fit_cloud(cloud, args, label=uid, source_ids=[uid])
            if result is None or len(result["points"]) < 10:
                print("  [error] 拟合失败，无法合并:", uid)
                ok = False
                break
            clouds.append(cloud)
            results.append(result)
        if not ok:
            return

        # 自动 ICP 对齐：以第一个单元为参考
        ref_pts = _centerline_xy(results[0])
        if len(ref_pts) < 10:
            ref_pts = _boundary_xy(results[0])
        alignment = {}
        aligned_clouds = [clouds[0]]
        for i in range(1, len(results)):
            src_pts = _centerline_xy(results[i])
            if len(src_pts) < 10:
                src_pts = _boundary_xy(results[i])
            T, rms, inlier = icp_align(src_pts, ref_pts)
            ang = math.degrees(math.atan2(T[1, 0], T[0, 0]))
            alignment[ids[i]] = {
                "theta_deg": round(ang, 2),
                "tx_m": round(float(T[0, 2]), 4),
                "ty_m": round(float(T[1, 2]), 4),
                "rms_m": round(rms, 4) if math.isfinite(rms) else None,
                "inlier": round(inlier, 3),
            }
            print("  align %s -> %s: dtheta=%.1f deg  t=(%.3f, %.3f)  rms=%.3fm  inlier=%.0f%%"
                  % (ids[i], ids[0], ang, T[0, 2], T[1, 2], rms, inlier * 100.0))
            aligned_clouds.append(transform_cloud(clouds[i], T))

        merged = combine_clouds(aligned_clouds)
        result = fit_cloud(merged, args, label=name, source_ids=ids)
        if result is None:
            print("[error] 合并后拟合失败")
            return
        result["alignment"] = alignment
        target = os.path.join(out_dir, name)
        write_outputs(result, target)
        print_summary(result, target)
        return

    if args.all:
        ids = sorted(units)
    else:
        uid = "run%03d" % args.run
        if args.lap is not None:
            uid = "run%03d:lap%d" % (args.run, args.lap)
        ids = [uid]

    for uid in ids:
        unit = units.get(uid)
        if unit is None:
            print("未知单元:", uid)
            continue
        print("fitting", uid)
        cloud = extract_unit_points(unit, args)
        result = fit_cloud(cloud, args, label=uid, source_ids=[uid])
        if result is None or len(result["points"]) < 3:
            print("  [error] 拟合失败（数据太少或没有边界点）")
            continue
        target = os.path.join(out_dir, uid.replace(":", "_"))
        write_outputs(result, target)
        print_summary(result, target)


if __name__ == "__main__":
    main()
