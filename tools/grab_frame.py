# -*- coding: utf-8 -*-
"""
grab_frame.py —— 抓取逐飞助手协议的一帧图像（PC 当 TCP 服务端）

为什么需要它
------------
    车上固件是 TCP **客户端**（wifi_socket_connect 到 APP_TARGET_IP:9086），
    逐飞助手是服务端。所以要"拦图"，就让本脚本顶替助手监听 9086，
    车连上来后按逐飞协议解析，把图像存成 PNG。

协议（单片机 -> 上位机，共 12 字节头 + 像素数据，无帧尾）
--------------------------------------------------------
    偏移  内容
    0     0xAA                       帧头
    1     checksum = (0xAA + sum(bytes[2..11])) & 0xFF
    2     0x01                       cmd = CAMERA
    3     camera_type                0x01=二值 0x02=灰度 0x03=RGB565
    4-5   width   低字节在前
    6-7   height  低字节在前
    8     data_type                0x00=无图像数据 0x01=有
    9-11  reserve
    随后紧跟像素数据：灰度 w*h，RGB565 w*h*2，二值 w*h/8

用法
----
    python tools/grab_frame.py --count 3 --out frames

    1. 先关掉逐飞助手（同一端口 9086，不能同时占用）
    2. 运行脚本，它会等车连上来
    3. 给车上电或按复位；车握手成功后自动开始收帧
    4. 收满 --count 帧后退出，图片在 --out 目录

注意
----
    * 防火墙首次可能弹窗，必须允许 python 的**入站**连接
    * 车只在启动时 connect 一次；脚本中途断开需要重启板子
    * 抓灰度图做标定时，先在车上按 KEY_4 切到 MODE:GRY
"""

import argparse
import os
import socket
import sys
import time

from PIL import Image

HEAD = 0xAA
CMD_CAMERA = 0x02          # CCD 命令是 0x01，CAMERA 命令是 0x02
HEADER_LEN = 12

CAM_BINARY = 0x01
CAM_GRAY = 0x02
CAM_RGB565 = 0x03


def payload_len(camera_type, data_type, w, h):
    """按协议推算一帧的像素字节数；data_type=0 表示不带图像数据。"""
    if data_type == 0:
        return 0
    if camera_type == CAM_BINARY:
        return (w * h) // 8
    if camera_type == CAM_RGB565:
        return w * h * 2
    return w * h


def decode_pixels(camera_type, w, h, data):
    """把像素字节转成 PIL 图像。二值图按位展开成 0/255 灰度。"""
    if camera_type == CAM_BINARY:
        out = bytearray(w * h)
        for i in range(w * h):
            bit = (data[i >> 3] >> (7 - (i & 7))) & 1
            out[i] = 255 if bit else 0
        return Image.frombytes("L", (w, h), bytes(out))

    if camera_type == CAM_RGB565:
        # RGB565 -> RGB888
        out = bytearray(w * h * 3)
        for i in range(w * h):
            v = data[i * 2] | (data[i * 2 + 1] << 8)
            out[i * 3 + 0] = ((v >> 11) & 0x1F) * 255 // 31
            out[i * 3 + 1] = ((v >> 5) & 0x3F) * 255 // 63
            out[i * 3 + 2] = (v & 0x1F) * 255 // 31
        return Image.frombytes("RGB", (w, h), bytes(out))

    return Image.frombytes("L", (w, h), data)


def grab(bind, port, count, out_dir, scale, timeout, verbose=True):
    """监听并保存 count 帧，返回保存的文件路径列表。"""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((bind, port))
    srv.listen(1)
    srv.settimeout(timeout)

    print("listening on %s:%d (close SeekFree assistant first)" % (bind, port))
    try:
        conn, addr = srv.accept()
    except socket.timeout:
        srv.close()
        raise RuntimeError("等待连接超时（%ds）" % timeout)

    print("connected:", addr)
    conn.settimeout(timeout)
    os.makedirs(out_dir, exist_ok=True)

    buf = bytearray()
    saved = []
    bad_headers = 0

    try:
        while len(saved) < count:
            try:
                chunk = conn.recv(65536)
            except OSError as exc:
                # 板子复位/重连会强制断开，重新等待下一次连接，而不是直接退出。
                print("connection lost (%s), waiting for reconnect" % exc)
                conn.close()
                buf = bytearray()
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    raise RuntimeError("等待连接超时（%ds）" % timeout)
                print("connected:", addr)
                conn.settimeout(timeout)
                continue
            if not chunk:
                print("connection closed by peer")
                break
            buf += chunk

            pos = 0
            while len(saved) < count:
                pos = buf.find(bytes([HEAD]), pos)
                if pos < 0:
                    pos = len(buf)
                    break
                if len(buf) - pos < HEADER_LEN:
                    break

                hdr = buf[pos:pos + HEADER_LEN]
                cam, dtype = hdr[3], hdr[8]
                checksum = (HEAD + sum(hdr[2:12])) & 0xFF
                if hdr[2] != CMD_CAMERA or hdr[1] != checksum:
                    bad_headers += 1
                    pos += 1
                    continue

                w = hdr[4] | (hdr[5] << 8)
                h = hdr[6] | (hdr[7] << 8)
                total = HEADER_LEN + payload_len(cam, dtype, w, h)
                if len(buf) - pos < total:
                    break                       # 等更多数据

                payload = bytes(buf[pos + HEADER_LEN:pos + total])
                pos += total

                if dtype == 0:
                    continue

                img = decode_pixels(cam, w, h, payload)
                name = os.path.join(out_dir, "frame_%03d.png" % len(saved))
                img.save(name)
                saved.append(name)

                if verbose:
                    print("frame %d: %dx%d cam=0x%02X %s"
                          % (len(saved) - 1, w, h, cam, name))

                if scale > 1:
                    big = img.resize((w * scale, h * scale), Image.NEAREST)
                    big.save(os.path.join(out_dir, "frame_%03d_%dx.png"
                                          % (len(saved) - 1, scale)))

            del buf[:pos]
    finally:
        conn.close()
        srv.close()

    if bad_headers:
        print("skipped %d bad header candidate(s)" % bad_headers)
    return saved


def main():
    ap = argparse.ArgumentParser(description="抓取逐飞助手协议的一帧图像")
    ap.add_argument("--bind", default="0.0.0.0", help="监听地址，默认 0.0.0.0")
    ap.add_argument("--port", type=int, default=9086, help="监听端口，默认 9086")
    ap.add_argument("--count", type=int, default=1, help="抓取帧数，默认 1")
    ap.add_argument("--out", default="frames", help="输出目录，默认 ./frames")
    ap.add_argument("--scale", type=int, default=4,
                    help="额外保存 N 倍放大图（便于读卷尺刻度），0 关闭，默认 4")
    ap.add_argument("--timeout", type=float, default=30.0,
                    help="等待连接/收数据的超时秒数，默认 30")
    args = ap.parse_args()

    try:
        saved = grab(args.bind, args.port, args.count, args.out,
                     args.scale, args.timeout)
    except RuntimeError as exc:
        print("ERROR:", exc)
        return 1

    print("saved %d frame(s) -> %s" % (len(saved), args.out))
    return 0 if len(saved) == args.count else 1


if __name__ == "__main__":
    sys.exit(main())
