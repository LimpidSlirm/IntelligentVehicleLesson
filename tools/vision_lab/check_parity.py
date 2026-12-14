# -*- coding: utf-8 -*-
"""
check_parity.py —— C 实现与 Python 参考实现对拍

为什么必须有这个脚本
    算法从 Python 搬到 C，唯一能证明"搬对了"的办法就是逐帧比对。
    人眼看几张图看不出 ±1 像素的偏差，而这种偏差在闭环里会被放大。

比什么
    left / right / center 三个数组逐行比对，以及 thr / valid / aim / ref / dev。
    全部要求**严格相等**。有差异就打印第一处并退出非零。

参考实现从哪来
    本文件里用纯 Python 重写一遍同样的算法。看起来重复，但这是有意的：
    参考实现和被验证实现**不共享代码**，才有交叉验证的意义。
    如果两边都调同一个函数，比对的只是"函数有没有被调用"。

用法
    python tools/vision_lab/check_parity.py              # 全部 1207 帧
    python tools/vision_lab/check_parity.py 100          # 只测前 100 帧
"""

import os
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)

import clib
import vlib


# =========================================================
# 参考实现（纯 Python，与被测的 C 代码不共享任何实现）
# =========================================================
def ref_otsu(gray):
    hist = [0] * 256
    for v in gray:
        hist[v] += 1
    total = len(gray)
    s = sum(i * hist[i] for i in range(256))
    sum_b = 0
    w_b = 0
    best = -1.0
    thr = 0
    for t in range(256):
        w_b += hist[t]
        if w_b == 0:
            continue
        w_f = total - w_b
        if w_f == 0:
            break
        sum_b += t * hist[t]
        m_b = sum_b / w_b
        m_f = (s - sum_b) / w_f
        d = m_b - m_f
        v = w_b * w_f * d * d
        if v > best:
            best = v
            thr = t
    return thr


def ref_binarize(gray, w, h, cfg):
    mode = cfg["bin_mode"]
    total = w * h
    out = bytearray(total)

    if mode == clib.BIN_FIXED:
        t = cfg["fixed_thr"]
        for i in range(total):
            out[i] = 1 if gray[i] > t else 0
        thr = t
    elif mode == clib.BIN_OTSU:
        thr = ref_otsu(gray)
        for i in range(total):
            out[i] = 1 if gray[i] > thr else 0
    elif mode == clib.BIN_ROW_MEAN:
        acc = 0
        for y in range(h):
            base = y * w
            t = (sum(gray[base:base + w]) // w) - cfg["row_offset"]
            acc += t
            for x in range(w):
                out[base + x] = 1 if gray[base + x] > t else 0
        thr = acc // h
    elif mode == clib.BIN_ROW_OTSU:
        acc = 0
        for y in range(h):
            base = y * w
            t = ref_otsu(gray[base:base + w])
            acc += t
            for x in range(w):
                out[base + x] = 1 if gray[base + x] > t else 0
        thr = acc // h
    else:
        raise ValueError("bad mode")

    if cfg["invert"]:
        for i in range(total):
            out[i] ^= 1

    return out, thr


def ref_runs(binary, base, w, min_seg):
    runs = []
    start = -1
    for x in range(w):
        if binary[base + x]:
            if start < 0:
                start = x
        elif start >= 0:
            if x - start >= min_seg:
                runs.append([start, x - 1])
            start = -1
    if start >= 0 and w - start >= min_seg:
        runs.append([start, w - 1])
    return runs


def ref_merge(runs, gap_max):
    if not runs:
        return []
    out = [runs[0][:]]
    for s, e in runs[1:]:
        if s - out[-1][1] - 1 <= gap_max:
            out[-1][1] = e
        else:
            out.append([s, e])
    return out


def ref_scan(binary, w, h, cfg):
    lefts = [-1] * h
    rights = [-1] * h
    centers = [-1] * h
    valid = 0
    prev_l = prev_r = -1

    for y in range(h - 1, -1, -1):
        base = y * w
        blocks = ref_merge(ref_runs(binary, base, w, cfg["min_seg"]), cfg["gap_max"])
        blocks = [b for b in blocks if (b[1] - b[0] + 1) >= cfg["min_width"]]

        if not blocks:
            prev_l = prev_r = -1
            continue

        if prev_l < 0:
            pick = max(blocks, key=lambda r: r[1] - r[0])
        else:
            pick = min(blocks, key=lambda r: max(abs(r[0] - prev_l),
                                                 abs(r[1] - prev_r)))
            if max(abs(pick[0] - prev_l), abs(pick[1] - prev_r)) > cfg["max_jump"]:
                prev_l = prev_r = -1
                continue

        lefts[y], rights[y] = pick[0], pick[1]
        centers[y] = (pick[0] + pick[1]) // 2
        prev_l, prev_r = pick[0], pick[1]
        valid += 1

    return lefts, rights, centers, valid


def ref_aim(centers, w, h, cfg):
    use_rows = max(1, min(cfg["use_rows"], h))
    y_start = max(0, h - use_rows)
    ref = int(round(w * cfg["ref_pct"] / 100.0))

    pts = [(y, centers[y]) for y in range(y_start, h) if centers[y] >= 0]
    if not pts:
        return -1, ref, 0, 0

    mode = cfg["ctr_mode"]
    if mode == clib.CTR_BOTTOM_MEAN:
        aim = sum(p[1] for p in pts) // len(pts)
    elif mode == clib.CTR_WEIGHTED:
        sw = 0
        sx = 0
        for k, p in enumerate(pts, start=1):
            sw += k
            sx += k * p[1]
        aim = sx // sw
    elif mode == clib.CTR_FIT:
        n = len(pts)
        if n < 3:
            return -1, ref, 0, n
        sy = sum(p[0] for p in pts)
        sx = sum(p[1] for p in pts)
        syy = sum(p[0] * p[0] for p in pts)
        sxy = sum(p[0] * p[1] for p in pts)
        den = n * syy - sy * sy
        if den == 0:
            return -1, ref, 0, n
        a = (n * sxy - sy * sx) / den
        b = (sx - a * sy) / n
        v = a * (h - 1) + b
        if v < 0 or v > w - 1:
            return -1, ref, 0, n
        aim = int(v + 0.5)
    else:
        raise ValueError("bad ctr")

    return aim, ref, aim - ref, len(pts)


# =========================================================
# 对拍
# =========================================================
def compare_one(lib, idx, cfg):
    w, h, gray, name = vlib.load_frame(idx)

    got = lib.process(gray, w, h, cfg)
    if got["ret"] != 0:
        return ("ret", clib.err_text(got["ret"]), None)

    rb, rthr = ref_binarize(gray, w, h, cfg)
    if bytes(got["bin"]) != bytes(rb):
        # 找出第一处不同
        gb = got["bin"]
        for i in range(len(rb)):
            if gb[i] != rb[i]:
                return ("bin", "第 %d 个像素 (y=%d,x=%d) C=%d 参考=%d"
                        % (i, i // w, i % w, gb[i], rb[i]), None)
        return ("bin", "长度不同", None)

    if got["thr"] != rthr:
        return ("thr", "C=%d 参考=%d" % (got["thr"], rthr), None)

    rl, rr, rc, rvalid = ref_scan(rb, w, h, cfg)
    if got["valid"] != rvalid:
        return ("valid", "C=%d 参考=%d" % (got["valid"], rvalid), None)

    for y in range(h):
        if got["left"][y] != rl[y]:
            return ("left[%d]" % y, "C=%d 参考=%d" % (got["left"][y], rl[y]), None)
        if got["right"][y] != rr[y]:
            return ("right[%d]" % y, "C=%d 参考=%d" % (got["right"][y], rr[y]), None)
        if got["center"][y] != rc[y]:
            return ("center[%d]" % y, "C=%d 参考=%d" % (got["center"][y], rc[y]), None)

    raim, rref, rdev, rpts = ref_aim(rc, w, h, cfg)
    if got["aim"] != raim:
        return ("aim", "C=%d 参考=%d" % (got["aim"], raim), None)
    if got["ref"] != rref:
        return ("ref", "C=%d 参考=%d" % (got["ref"], rref), None)
    if got["dev"] != rdev:
        return ("dev", "C=%d 参考=%d" % (got["dev"], rdev), None)
    if got["ctr_pts"] != rpts:
        return ("ctr_pts", "C=%d 参考=%d" % (got["ctr_pts"], rpts), None)

    # ---- 掩码 ----
    # 掩码是"给显示用"的派生数据，但它必须与坐标数组一致：
    # 若掩码和 left/right 不符，界面上看到的边线就不是控制用的那条。
    if got.get("edge") is None:
        return ("edge", "C 模块未编译掩码（VISION_ENABLE_MASKS=0）", None)

    ref_edge = bytearray(w * h)
    ref_cl = bytearray(w * h)
    for y in range(h):
        base = y * w
        if rl[y] >= 0:
            ref_edge[base + rl[y]] = clib.EDGE_LEFT
        if rr[y] >= 0:
            ref_edge[base + rr[y]] = clib.EDGE_RIGHT
        if rc[y] >= 0:
            ref_cl[base + rc[y]] = 1

    ge = got["edge"]
    for i in range(w * h):
        if ge[i] != ref_edge[i]:
            return ("edge[%d]" % i, "y=%d x=%d C=%d 参考=%d"
                    % (i // w, i % w, ge[i], ref_edge[i]), None)

    gc = got["centerline"]
    for i in range(w * h):
        if gc[i] != ref_cl[i]:
            return ("centerline[%d]" % i, "y=%d x=%d C=%d 参考=%d"
                    % (i // w, i % w, gc[i], ref_cl[i]), None)

    return None


def main():
    limit = len(vlib.list_frames())
    if len(sys.argv) > 1:
        limit = min(limit, int(sys.argv[1]))

    lib = clib.CLib()
    print("C 模块: %s" % lib.path)
    print("图库  : %d 帧（本次测 %d 帧）" % (len(vlib.list_frames()), limit))

    # 多组配置，覆盖不同分支
    base = clib.vision_config_default()
    configs = [
        ("默认 Otsu + 均值", dict(base)),
        ("固定阈值 100", dict(base, bin_mode=clib.BIN_FIXED, fixed_thr=100)),
        ("逐行均值 off=15", dict(base, bin_mode=clib.BIN_ROW_MEAN, row_offset=15)),
        ("逐行 Otsu", dict(base, bin_mode=clib.BIN_ROW_OTSU)),
        ("加权中线", dict(base, ctr_mode=clib.CTR_WEIGHTED)),
        ("最小二乘中线", dict(base, ctr_mode=clib.CTR_FIT)),
        ("窄窗 4 行", dict(base, use_rows=4)),
        ("反相", dict(base, invert=1)),
    ]

    total_cases = 0
    fails = 0

    for label, cfg in configs:
        bad = 0
        first = None
        for idx in range(limit):
            r = compare_one(lib, idx, cfg)
            total_cases += 1
            if r is not None:
                bad += 1
                if first is None:
                    first = (idx, r)
        status = "一致" if bad == 0 else "%d 帧不一致" % bad
        print("  %-20s %s" % (label, status))
        if first is not None:
            fails += bad
            print("      首例 帧 %d: %s -> %s" % (first[0], first[1][0], first[1][1]))

    print("-" * 58)
    if fails == 0:
        print("对拍通过：%d 组 × %d 帧 = %d 个用例，逐像素一致。"
              % (len(configs), limit, total_cases))
        return 0

    print("对拍失败：%d / %d 个用例不一致。" % (fails, total_cases))
    return 1


if __name__ == "__main__":
    sys.exit(main())
