"""实时接收板子发来的点云，保存每帧原始数据并画最小实时预览。

板子端协议（小端，见 code/app.c 的 app_map_send）：
    [0..1] 0xA5 0x5A   [2..3] seq   [4..5] x cm   [6..7] y cm
    [8..9] theta 0.01deg   [10..11] kappa 0.001/m   [12] 左边线点数
    [13] 右边线点数   [14] 中线点数   [15] diag   [16..17] gyro 0.1deg/s
    之后每点 4 字节 (前进 mm, 左偏 mm)，先左后右。

本脚本只做三件事：收包、保存原始数据、画最小实时预览。
    raw/run_NNN.jsonl        每帧一行 JSON（位姿 + 左右边线点，原始 mm）
    raw/run_NNN.meta.json    轮次信息与每圈帧范围
    map_live_poses.csv       位姿诊断日志
    map_live.png / ipm_view.png  实时预览
拟合由 tools/fit_track.py 离线完成。
"""

import argparse
import json
import math
import os
import re
import socket
import struct
import subprocess
import sys
import time

from PIL import Image, ImageDraw

HEADER = 18
MAGIC = b"\xa5\x5a"
POINT_STRUCT = struct.Struct("<hh")


def world_point(x_cm, y_cm, theta_rad, forward_mm, left_mm):
    """车体系 (前进, 左偏) -> 世界系米。"""
    f = forward_mm / 1000.0
    l = left_mm / 1000.0
    c = math.cos(theta_rad)
    s = math.sin(theta_rad)
    return (x_cm / 100.0 + f * c - l * s, y_cm / 100.0 + f * s + l * c)


def render(grid, cell, path, trails):
    if not grid:
        return
    # 去噪：不再删点（会把边线挖断），改成按命中次数分级显示。
    # 边线会被反复观测，命中次数高 -> 亮白；只落过一两次的是噪声 -> 压暗。
    xs = [k[0] for k in grid]
    ys = [k[1] for k in grid]
    x0, x1 = min(xs) - 5, max(xs) + 5
    y0, y1 = min(ys) - 5, max(ys) + 5
    width = max(2, x1 - x0)
    height = max(2, y1 - y0)
    image = Image.new("L", (width, height), 0)
    pixels = image.load()
    for (cx, cy), hits in grid.items():
        if hits >= 6:
            value = 255
        elif hits >= 3:
            value = 170
        elif hits >= 2:
            value = 90
        else:
            value = 40
        if 0 <= cx - x0 < width and 0 <= cy - y0 < height:
            pixels[cx - x0, cy - y0] = value
    image = image.resize((width * 2, height * 2), Image.NEAREST)
    draw = ImageDraw.Draw(image)
    # 每 10 格（0.5 m）画一条网格线，方便直接在图上数尺寸。
    step_px = int(round(0.5 / cell)) * 2
    for gx in range(0, width * 2, step_px):
        draw.line((gx, 0, gx, height * 2), fill=45, width=1)
    for gy in range(0, height * 2, step_px):
        draw.line((0, gy, width * 2, gy), fill=45, width=1)
    # 左下角画一段 1 m 标尺
    draw.line((6, height * 2 - 8, 6 + int(round(1.0 / cell)) * 2, height * 2 - 8),
              fill=200, width=3)
    draw.text((6, height * 2 - 22), "1 m", fill=200)
    for trail in trails:
        last = None
        for (tx, ty) in trail:
            px = (tx / cell - x0) * 2
            py = (ty / cell - y0) * 2
            if last is not None:
                draw.line((last, (px, py)), fill=90, width=1)
            last = (px, py)
    image.convert("RGB").save(path)


def next_run_id(raw_dir, legacy_dir):
    """??????????? + 1????????? run ?????"""
    max_id = 0
    for directory, pattern in ((raw_dir, r"^run_(\d+)\.(?:jsonl|meta\.json)$"),
                               (legacy_dir, r"^run_(\d+)\.json$")):
        if not os.path.isdir(directory):
            continue
        for name in os.listdir(directory):
            match = re.match(pattern, name)
            if match:
                max_id = max(max_id, int(match.group(1)))
    return max_id + 1


def write_json_atomic(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False)
    os.replace(tmp, path)


def build_meta(run_id, raw_path, frames, packets, points, laps,
               lap_start_frame, travelled, lap_start_travelled):
    return {
        "run": run_id,
        "source_file": os.path.basename(raw_path),
        "frames": frames,
        "packets": packets,
        "points": points,
        "laps": laps,
        "open_lap": ({"start_frame": lap_start_frame,
                      "end_frame": frames - 1,
                      "length_m": round(travelled - lap_start_travelled, 3)}
                     if frames > lap_start_frame else None),
    }


def run_fit(data_dir, run_id, lap_no):
    """跑一次 fit_track，输出到 <data_dir>/fit/runNNN_lapM/track_fit.png。"""
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "fit_track.py")
    cmd = [sys.executable, script, "--dir", data_dir,
           "--run", str(run_id), "--lap", str(lap_no)]
    print("fit:", " ".join(cmd))
    try:
        subprocess.run(cmd, check=False)
    except Exception as exc:                    # 拟合失败不影响继续收数据
        print("fit failed:", exc)


def render_body_view(frames, out_path, span_half=0.9, span_forward=1.8,
                     px_per_m=200):
    """把逆透视结果本身画出来：车体俯视图，车在底边中央。

    frames 是最近若干帧的 [(forward_m, left_m), ...] 左右点列表。
    这条图不依赖任何位姿，所以能直接判断 IPM 对不对：
    直道应该是车两侧一对平行线（间距 0.45 m），弯道应该是平滑弧。
    """
    width = int(span_half * 2 * px_per_m)
    height = int(span_forward * px_per_m) + 40
    image = Image.new("L", (width, height), 0)
    draw = ImageDraw.Draw(image)

    def to_px(forward_m, left_m):
        # 左为正、画在左侧，和车上"左"一致；前为向上。
        return ((span_half - left_m) * px_per_m,
                height - 40 - forward_m * px_per_m)

    # 0.5 m 网格
    step = int(0.5 * px_per_m)
    for gx in range(0, width, step):
        draw.line((gx, 0, gx, height - 40), fill=40, width=1)
    for gy in range(height - 40, -1, -step):
        draw.line((0, gy, width, gy), fill=40, width=1)
    # 1 m 标尺
    draw.line((6, height - 14, 6 + px_per_m, height - 14), fill=200, width=3)
    draw.text((6 + px_per_m + 6, height - 20), "1 m", fill=200)

    # 车体轮廓：后轮中心距 0.14 m，轴距 0.145 m
    cx, cy = to_px(0.0, 0.0)
    half_track = 0.07 * px_per_m
    wheelbase = 0.145 * px_per_m
    draw.rectangle((cx - half_track, cy - wheelbase,
                    cx + half_track, cy), outline=150, width=2)

    total = len(frames)
    for age, (left_pts, right_pts) in enumerate(frames):
        # 越旧的帧越暗：最新一帧是纯白，方便对比稳定性
        level = 255 if age == total - 1 else int(60 + 120 * age / max(1, total))
        for pts, channel in ((left_pts, 0), (right_pts, 1)):
            for forward_m, left_m in pts:
                x, y = to_px(forward_m, left_m)
                if channel == 0:
                    draw.point((x, y), fill=level)
                    draw.ellipse((x - 1, y - 1, x + 1, y + 1), fill=level)
                else:
                    # 右侧点用十字，黑白图上也能和左侧分开
                    draw.line((x - 2, y, x + 2, y), fill=level, width=1)
                    draw.line((x, y - 2, x, y + 2), fill=level, width=1)

    image.convert("RGB").save(out_path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=9086)
    parser.add_argument("--cell", type=float, default=0.05,
                        help="???????????")
    parser.add_argument("--out", default="tools/frames/map_live.png")
    parser.add_argument("--save-every", type=float, default=2.0)
    parser.add_argument("--lap-radius", type=float, default=0.8,
                        help="?????????????")
    parser.add_argument("--lap-min-dist", type=float, default=15.0,
                        help="????????????????????????")
    parser.add_argument("--raw-dir", default=None,
                        help="????????? <out ????>/raw")
    args = parser.parse_args()

    cell = args.cell
    out_dir = os.path.dirname(args.out) or "."
    raw_dir = args.raw_dir or os.path.join(out_dir, "raw")
    legacy_dir = os.path.join(out_dir, "runs")
    body_path = os.path.join(out_dir, "ipm_view.png")
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(raw_dir, exist_ok=True)

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", args.port))
    server.listen(1)
    print(f"listening on :{args.port}, cell={cell} m, raw -> {raw_dir}")
    print("????????? raw/run_NNN.jsonl???? python tools/fit_track.py")

    while True:
        try:
            connection, address = server.accept()
        except OSError:
            continue

        run_id = next_run_id(raw_dir, legacy_dir)
        raw_path = os.path.join(raw_dir, "run_%03d.jsonl" % run_id)
        meta_path = os.path.join(raw_dir, "run_%03d.meta.json" % run_id)
        raw_file = open(raw_path, "a", encoding="utf-8")

        log_path = args.out.replace(".png", "_poses.csv")
        log_new = (not os.path.exists(log_path)) or (os.path.getsize(log_path) == 0)
        log_file = open(log_path, "a", encoding="utf-8")
        if log_new:
            log_file.write("run,seq,x_m,y_m,theta_deg,unwrap_deg,track_mm,gyro_dps,imu\n")

        grid = {}
        trail = []
        widths = []
        body_frames = []
        frames = 0
        packets = 0
        points = 0
        laps = []
        lap_lines = []          # 当前圈的原始 JSON 行，用于每圈单独落盘
        lap_start_frame = 0
        travelled = 0.0
        lap_start_travelled = 0.0
        last_pose = None
        theta_unwrapped = 0.0
        theta_raw_prev = None
        kappa_valid = 0
        kappa_missing = 0
        kappa_sum = 0.0
        center_missing = 0
        imu_ok = None
        gyro_now = 0.0
        pose_x = 0.0
        pose_y = 0.0
        last_save = time.time()
        last_report = time.time()
        packets_at_report = 0

        cmd_reset_path = os.path.join(out_dir, "cmd_reset")
        cmd_lap_path = os.path.join(out_dir, "cmd_lap")

        def complete_lap():
            """记一圈：存该圈原始帧、立刻刷 meta、自动拟合。"""
            nonlocal lap_start_frame, lap_start_travelled, lap_lines

            if not lap_lines:
                print(f"run {run_id} manual lap end ignored: no frames")
                return

            lap_no = len(laps) + 1
            end_frame = frames - 1
            laps.append({
                "lap": lap_no,
                "start_frame": lap_start_frame,
                "end_frame": end_frame,
                "length_m": round(travelled - lap_start_travelled, 3),
            })
            print(f"run {run_id} lap {lap_no} done at "
                  f"{travelled:.1f} m (frames "
                  f"{lap_start_frame}..{end_frame})")

            lap_path = os.path.join(
                raw_dir, "run_%03d_lap%d.jsonl" % (run_id, lap_no))
            with open(lap_path, "w", encoding="utf-8") as lap_file:
                lap_file.writelines(lap_lines)
            lap_lines = []
            lap_start_frame = end_frame + 1
            lap_start_travelled = travelled
            # 不用等断开：立刻刷新 meta，fit_track 要靠它切圈
            raw_file.flush()
            write_json_atomic(meta_path, build_meta(
                run_id, raw_path, frames, packets, points, laps,
                lap_start_frame, travelled, lap_start_travelled))
            print(f"run {run_id} lap {lap_no} saved -> {lap_path}")

            # 每圈更新一次拟合图：fit/runNNN_lapM/track_fit.png
            run_fit(os.path.dirname(os.path.abspath(raw_dir)), run_id, lap_no)

        print(f"run {run_id} connected: {address[0]} -> {raw_path}")
        buffer = b""
        connection.settimeout(1.0)
        try:
            while True:
                closed = False
                try:
                    chunk = connection.recv(4096)
                except socket.timeout:
                    chunk = None
                except (ConnectionResetError, ConnectionAbortedError):
                    closed = True
                    chunk = None
                if chunk == b"":
                    closed = True
                elif chunk:
                    buffer += chunk
                if closed:
                    print(f"run {run_id} closed, waiting for next run")
                    break

                while True:
                    start = buffer.find(MAGIC)
                    if start < 0:
                        buffer = buffer[-1:]
                        break
                    if start > 0:
                        buffer = buffer[start:]
                    if len(buffer) < HEADER:
                        break
                    n_left = buffer[12]
                    n_right = buffer[13]
                    count = n_left + n_right
                    total = HEADER + count * 4
                    if len(buffer) < total:
                        break
                    seq, x_cm, y_cm, theta_c = struct.unpack("<hhhh", buffer[2:10])
                    theta = theta_c / 100.0 * math.pi / 180.0
                    kappa_m = struct.unpack("<h", buffer[10:12])[0]
                    center_count = buffer[14]
                    imu_ok = (buffer[15] & 0x01) != 0
                    gyro_now = struct.unpack("<h", buffer[16:18])[0] / 10.0
                    if kappa_m != 32767:
                        kappa_valid += 1
                        kappa_sum += kappa_m / 1000.0
                    else:
                        kappa_missing += 1
                    if center_count == 0:
                        center_missing += 1

                    left_raw = []
                    right_raw = []
                    left_ls = []
                    right_ls = []
                    body_left = []
                    body_right = []
                    for index in range(count):
                        forward_mm, left_mm = POINT_STRUCT.unpack(
                            buffer[HEADER + index * 4:HEADER + index * 4 + 4])
                        if index < n_left:
                            left_raw.append([forward_mm, left_mm])
                            left_ls.append(left_mm)
                        else:
                            right_raw.append([forward_mm, left_mm])
                            right_ls.append(left_mm)
                        # ?????????????
                        if 0 <= forward_mm <= 1800 and abs(left_mm) <= 900:
                            pt = (forward_mm / 1000.0, left_mm / 1000.0)
                            if index < n_left:
                                body_left.append(pt)
                            else:
                                body_right.append(pt)
                        # ???????????
                        if forward_mm > 1200 or abs(left_mm) > 1200:
                            continue
                        wx, wy = world_point(x_cm, y_cm, theta, forward_mm, left_mm)
                        key = (int(round(wx / cell)), int(round(wy / cell)))
                        grid[key] = grid.get(key, 0) + 1
                        points += 1

                    pose_x = x_cm / 100.0
                    pose_y = y_cm / 100.0
                    theta_deg = theta_c / 100.0
                    if last_pose is not None:
                        travelled += math.hypot(pose_x - last_pose[0],
                                                pose_y - last_pose[1])
                    if theta_raw_prev is not None:
                        delta = theta_deg - theta_raw_prev
                        while delta > 180.0:
                            delta -= 360.0
                        while delta < -180.0:
                            delta += 360.0
                        theta_unwrapped += delta
                    theta_raw_prev = theta_deg
                    last_pose = (pose_x, pose_y)

                    # ---- ???????????????????----
                    record = {
                        "seq": seq,
                        "x": round(pose_x, 4),
                        "y": round(pose_y, 4),
                        "theta": round(theta_deg, 3),
                        "kappa": (round(kappa_m / 1000.0, 4)
                                  if kappa_m != 32767 else None),
                        "gyro": round(gyro_now, 2),
                        "imu": 1 if imu_ok else 0,
                        "left": left_raw,
                        "right": right_raw,
                    }
                    raw_line = json.dumps(record, separators=(",", ":")) + "\n"
                    raw_file.write(raw_line)
                    lap_lines.append(raw_line)
                    frame_index = frames
                    frames += 1

                    if left_ls and right_ls:
                        widths.append(sum(left_ls) / len(left_ls)
                                       - sum(right_ls) / len(right_ls))
                        widths = widths[-500:]
                    packets += 1
                    body_frames.append((body_left, body_right))
                    if len(body_frames) > 8:
                        body_frames = body_frames[-8:]
                    log_file.write(f"{run_id},{seq},{pose_x:.3f},{pose_y:.3f},"
                                   f"{theta_deg:.2f},{theta_unwrapped:.2f},"
                                   f"{(widths[-1] if widths else 0)},"
                                   f"{gyro_now:.1f},{1 if imu_ok else 0}\n")
                    trail.append((pose_x, pose_y))
                    if len(trail) > 6000:
                        del trail[:-6000]

                    # ---- 一圈闭合：记圈 → 单独存一圈原始帧 → 刷 meta → 自动拟合 ----
                    if ((travelled - lap_start_travelled) >= args.lap_min_dist
                            and math.hypot(pose_x, pose_y) <= args.lap_radius):
                        complete_lap()

                    buffer = buffer[total:]

                # 可视化窗口的按钮：通过控制文件通知（Reset 清地图 / 一圈结束 手动记圈）
                if os.path.exists(cmd_reset_path):
                    try:
                        os.remove(cmd_reset_path)
                    except OSError:
                        pass
                    grid.clear()
                    trail.clear()
                    widths.clear()
                    body_frames.clear()
                    Image.new("RGB", (240, 240), (0, 0, 0)).save(args.out)
                    Image.new("RGB", (240, 240), (0, 0, 0)).save(body_path)
                    print(f"run {run_id} map cleared (viewer reset)")
                if os.path.exists(cmd_lap_path):
                    try:
                        os.remove(cmd_lap_path)
                    except OSError:
                        pass
                    print(f"run {run_id} manual lap end (viewer)")
                    complete_lap()

                now = time.time()
                if now - last_save >= args.save_every:
                    last_save = now
                    raw_file.flush()
                    log_file.flush()
                    render(grid, cell, args.out, [trail])
                    if body_frames:
                        render_body_view(body_frames, body_path)
                if (now - last_report >= 2.0) and (packets != packets_at_report):
                    rate = packets - packets_at_report
                    packets_at_report = packets
                    width_note = ""
                    if widths:
                        ordered = sorted(widths)
                        median = ordered[len(ordered) // 2]
                        width_note = f" track_width={median:.0f}mm (real 450)"
                    per_m = (theta_unwrapped / travelled) if travelled > 0.05 else 0.0
                    total_pk = kappa_valid + kappa_missing
                    valid_rate = (100.0 * kappa_valid / total_pk) if total_pk else 0.0
                    mean_kappa = (kappa_sum / kappa_valid) if kappa_valid else 0.0
                    imu_note = "FALLBACK(vision)" if imu_ok is False else "OK(gyro)"
                    print(f"packets={packets} (+{rate / (now - last_report):.1f}/s) "
                          f"cells={len(grid)} points={points}{width_note} "
                          f"path={travelled:.2f}m pose=({pose_x:+.2f},{pose_y:+.2f}) "
                          f"turn={theta_unwrapped:+.1f} deg/m={per_m:+.1f} "
                          f"imu={imu_note} gyro={gyro_now:+.1f} "
                          f"kappa_ok={valid_rate:.0f}% kappa={mean_kappa:+.2f} "
                          f"center0={center_missing}")
                    last_report = now
        except (ConnectionResetError, ConnectionAbortedError):
            print("link reset, waiting for reconnect")
        finally:
            try:
                raw_file.flush()
                raw_file.close()
                log_file.flush()
                log_file.close()
            except Exception:
                pass
            meta = build_meta(run_id, raw_path, frames, packets, points, laps,
                              lap_start_frame, travelled, lap_start_travelled)
            write_json_atomic(meta_path, meta)
            print(f"run {run_id} meta -> {meta_path}")


if __name__ == "__main__":
    main()
