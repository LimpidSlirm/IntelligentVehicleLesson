"""实时接收板子发来的中线点，按位姿叠成占据栅格，落盘 map_live.png。

板子端协议（小端，见 code/app.c 的 app_map_send）：
    [0..1] 0xA5 0x5A   [2..3] seq   [4..5] x cm   [6..7] y cm
    [8..9] theta 0.01deg   [10] 左边线点数  [11] 右边线点数
    之后每点 4 字节 (前进 mm, 左偏 mm)，先左后右。
"""

import argparse
import math
import os
import socket
import struct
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


def render(grid, cell, path, trail):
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
    last = None
    for (tx, ty) in trail:
        px = (tx / cell - x0) * 2
        py = (ty / cell - y0) * 2
        if last is not None:
            draw.line((last[0], last[1], px, py), fill=90, width=1)
        last = (px, py)
    image.convert("RGB").save(path)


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
    parser.add_argument("--cell", type=float, default=0.05, help="栅格边长（米）")
    parser.add_argument("--out", default="tools/frames/map_live.png")
    parser.add_argument("--save-every", type=float, default=2.0)
    args = parser.parse_args()

    cell = args.cell
    grid = {}
    trail = []
    widths = []
    # 位姿留档：PC 侧自己算诊断量，不再让车上的人读屏幕。
    log_path = args.out.replace(".png", "_poses.csv")
    log_file = open(log_path, "w", encoding="utf-8")
    log_file.write("seq,x_m,y_m,theta_deg,unwrap_deg,track_mm,gyro_dps,imu\n")
    travelled = 0.0
    last_pose = None
    theta_unwrapped = 0.0
    theta_raw_prev = None
    kappa_valid = 0
    kappa_missing = 0
    kappa_sum = 0.0
    center_missing = 0
    imu_ok = None
    gyro_now = 0.0
    body_frames = []
    body_path = os.path.join(os.path.dirname(args.out) or ".", "ipm_view.png")
    pose_x = 0.0
    pose_y = 0.0
    packets = 0
    points = 0
    last_save = time.time()
    last_report = time.time()
    packets_at_report = 0

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", args.port))
    server.listen(1)
    print(f"listening on :{args.port}, cell={cell} m, saving into {args.out}")

    buffer = b""
    while True:
        try:
            connection, address = server.accept()
        except OSError:
            continue
        print(f"connected: {address[0]}")
        connection.settimeout(1.0)
        try:
            while True:
                try:
                    chunk = connection.recv(4096)
                except socket.timeout:
                    chunk = b""
                if chunk:
                    buffer += chunk
                # 丢到下一个魔数之前的垃圾字节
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
                    # diag bit0=IMU 可用、bit1=视觉曲率有效；gyro 是车上实际
                    # 积分用的角速度（deg/s，左转为正）。判航向问题时只看这两项。
                    imu_ok = (buffer[15] & 0x01) != 0
                    gyro_now = struct.unpack("<h", buffer[16:18])[0] / 10.0
                    if kappa_m != 32767:
                        kappa_valid += 1
                        kappa_sum += kappa_m / 1000.0
                    else:
                        kappa_missing += 1
                    if center_count == 0:
                        center_missing += 1
                    left_ls = []
                    right_ls = []
                    body_left = []
                    body_right = []
                    for index in range(count):
                        forward_mm, left_mm = POINT_STRUCT.unpack(
                            buffer[HEADER + index * 4:HEADER + index * 4 + 4])
                        if index < n_left:
                            left_ls.append(left_mm)
                        else:
                            right_ls.append(left_mm)
                        # 车体系点照原样留一份给逆透视图（不做 ±1.2 m 裁剪，
                        # 那张图就是用来看看远处行到底歪成什么样的）。
                        if 0 <= forward_mm <= 1800 and abs(left_mm) <= 900:
                            pt = (forward_mm / 1000.0, left_mm / 1000.0)
                            if index < n_left:
                                body_left.append(pt)
                            else:
                                body_right.append(pt)
                        # 远处行的 IPM 横向误差被放大到几十厘米，直接丢：
                        # 地图只需要车周围 ~1.2 m，再远就是噪声。
                        if forward_mm > 1200 or abs(left_mm) > 1200:
                            continue
                        wx, wy = world_point(x_cm, y_cm, theta, forward_mm, left_mm)
                        key = (int(round(wx / cell)), int(round(wy / cell)))
                        grid[key] = min(grid.get(key, 0) + 1, 9)
                        points += 1
                    # 车体系里左右边线的横向差 = 赛道宽度（不依赖航向）
                    if left_ls and right_ls:
                        widths.append(sum(left_ls) / len(left_ls)
                                       - sum(right_ls) / len(right_ls))
                        widths = widths[-500:]
                    packets += 1
                    # 逆透视图只留最近 8 帧：够看出稳定性和形状，又不会糊成一片。
                    body_frames.append((body_left, body_right))
                    if len(body_frames) > 8:
                        body_frames = body_frames[-8:]
                    # ---- 位姿诊断：路程、累计转角、每米转角（不依赖人工读数）----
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
                    log_file.write(f"{seq},{pose_x:.3f},{pose_y:.3f},"
                                   f"{theta_deg:.2f},{theta_unwrapped:.2f},"
                                   f"{(widths[-1] if widths else 0)},"
                                   f"{gyro_now:.1f},{1 if imu_ok else 0}\n")
                    # 进程随时可能被 Ctrl-C / 被杀，不 flush 的话整轮数据全丢。
                    log_file.flush()
                    trail.append((x_cm / 100.0, y_cm / 100.0))
                    if len(trail) > 6000:
                        trail = trail[-6000:]
                    buffer = buffer[total:]
                now = time.time()
                if now - last_save >= args.save_every:
                    last_save = now
                    render(grid, cell, args.out, trail)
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
            buffer = b""


if __name__ == "__main__":
    main()
