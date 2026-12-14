# -*- coding: utf-8 -*-
"""
vlib.py —— 图像读写与 PNG 编码

只做两件事：
    1. 把 tools/img/ 里的 BMP 读成 bytearray 灰度（给 C 模块用）
    2. 把 RGB 像素编成 PNG 字节（给 tkinter 显示用）

**本文件不含任何算法。** 算法在 code/vision.c。

为什么 PNG 要手写
    环境里没有 PIL。PNG 的灰度和 RGB 两种常见格式用 zlib 三十行就能生成，
    比起装依赖更可靠 —— 而且图形界面只要能在内存里造出图，不需要落盘。
"""

import os
import struct
import zlib

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# 图库位置：按顺序找第一个存在的。
#
# 为什么要有候选列表：
#   这个文件夹要能整体拷给别人（比如学生）单独使用，
#   而完整图库 tools/img（1207 张、10 MB）放在工程里、不在本目录下。
#   直接把 10 MB 塞进来太重，所以本目录带一个小示例图库（img/），
#   完整图库还在工程里时优先用它 —— 这样开发时看到的是全量数据，
#   拷走之后也不至于"一张图都没有"。
#
# 顺序：工程全量图库  ->  本地示例图库
_IMG_CANDIDATES = [
    os.path.normpath(os.path.join(BASE_DIR, "..", "img")),   # 工程全量
    os.path.normpath(os.path.join(BASE_DIR, "img")),         # 本地示例
]


def _pick_img_dir():
    for d in _IMG_CANDIDATES:
        if os.path.isdir(d) and any(f.lower().endswith(".bmp")
                                    for f in os.listdir(d)):
            return d
    return _IMG_CANDIDATES[0]        # 都没有时返回第一个，报错信息里显示它


IMG_DIR = _pick_img_dir()


# =========================================================
# 图库
# =========================================================
def list_frames():
    """返回图库里全部 bmp 文件名（已排序）。"""
    if not os.path.isdir(IMG_DIR):
        return []
    # 提示用：调用方可以打印 img_candidates() 看看找过哪些路径
    names = [f for f in os.listdir(IMG_DIR) if f.lower().endswith(".bmp")]
    names.sort()
    return names


def img_candidates():
    """返回找过的图库路径（用于报错时告诉用户该放哪里）。"""
    return list(_IMG_CANDIDATES)


def load_bmp(path):
    """
    读 8 位灰度 BMP（带调色板）或 24 位 BMP，返回 (w, h, bytearray)。

    两个容易读错的地方：
      ① BMP 头里 h > 0 表示 bottom-up，文件第一行是**图像最底行**，
         而数组第 0 行必须是图像最顶行，所以要翻转。
      ② 8 位 BMP 的像素值是调色板索引，不是灰度本身，必须查表。
    """
    with open(path, "rb") as f:
        d = f.read()

    if len(d) < 54 or d[:2] != b"BM":
        raise ValueError("不是 BMP: " + path)

    data_off = struct.unpack("<I", d[10:14])[0]
    w, h_raw = struct.unpack("<ii", d[18:26])
    # 偏移 26..27 是 biPlanes，28..29 才是 biBitCount。读错会得到 bpp=1
    bpp = struct.unpack("<H", d[28:30])[0]
    top_down = h_raw < 0
    h = abs(h_raw)
    if w <= 0 or h <= 0:
        raise ValueError("尺寸非法 %dx%d: %s" % (w, h, path))

    out = bytearray(w * h)

    if bpp == 8:
        pal = [d[54 + i * 4] for i in range(256)]
        row_size = ((w + 3) // 4) * 4
        for y in range(h):
            src = y if top_down else (h - 1 - y)
            base = data_off + src * row_size
            dst = y * w
            out[dst:dst + w] = bytes(pal[d[base + x]] for x in range(w))
    elif bpp == 24:
        row_size = ((w * 3 + 3) // 4) * 4
        for y in range(h):
            src = y if top_down else (h - 1 - y)
            base = data_off + src * row_size
            dst = y * w
            for x in range(w):
                p = base + x * 3
                # 加权亮度，与 C 端 (r*77+g*151+b*28)>>8 同量级
                out[dst + x] = (d[p + 2] * 77 + d[p + 1] * 151 + d[p] * 28) >> 8
    else:
        raise ValueError("暂只支持 8/24 位 BMP，当前 %d 位: %s" % (bpp, path))

    return w, h, out


def load_frame(index, names=None):
    """按序号取一帧，返回 (w, h, gray, 文件名)。"""
    if names is None:
        names = list_frames()
    if index < 0 or index >= len(names):
        raise IndexError("帧序号越界 %d（共 %d）" % (index, len(names)))
    name = names[index]
    w, h, g = load_bmp(os.path.join(IMG_DIR, name))
    return w, h, g, name


# =========================================================
# PNG 编码
# =========================================================
def _chunk(tag, data):
    body = tag + data
    return (struct.pack(">I", len(data)) + body +
            struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF))


def png_bytes(w, h, pixels, channels=3):
    """
    把像素编成 PNG 字节串。

    pixels: bytes/bytearray，长度 w*h*channels
    channels: 1 = 灰度（color type 0），3 = RGB（color type 2）

    行首过滤字节统一用 0（None）。这两类数据压缩率已经够，
    不必为了再小几百字节去实现 filter 1~4。
    """
    if len(pixels) != w * h * channels:
        raise ValueError("像素长度不符：期望 %d，实际 %d"
                         % (w * h * channels, len(pixels)))

    stride = w * channels
    raw = bytearray()
    for y in range(h):
        raw.append(0)
        raw += pixels[y * stride:(y + 1) * stride]

    color_type = 0 if channels == 1 else 2
    return (b"\x89PNG\r\n\x1a\n"
            + _chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, color_type, 0, 0, 0))
            + _chunk(b"IDAT", zlib.compress(bytes(raw), 6))
            + _chunk(b"IEND", b""))


def gray_to_rgb(gray, w, h, gain=1.0, tint=None):
    """
    灰度 -> RGB 字节串。

    gain  亮度系数（<1 变暗，用来当背景）
    tint  可选 (r,g,b) 染色，会把灰度按比例乘到该颜色上
    """
    out = bytearray(w * h * 3)
    if tint is None:
        for i in range(w * h):
            v = int(gray[i] * gain)
            if v < 0:
                v = 0
            elif v > 255:
                v = 255
            p = i * 3
            out[p] = v
            out[p + 1] = v
            out[p + 2] = v
    else:
        tr, tg, tb = tint
        for i in range(w * h):
            v = gray[i] * gain / 255.0
            p = i * 3
            out[p] = int(tr * v)
            out[p + 1] = int(tg * v)
            out[p + 2] = int(tb * v)
    return out
