# -*- coding: utf-8 -*-
"""
编译 C 图像处理模块为 DLL，供 Python(ctypes) 调用。

为什么要单独一个构建脚本
    固件用 TASKING 编 TriCore，桌面用 gcc 编 x86，两边编译器不同。
    脚本保证桌面这边开着严格告警编译（-Wall -Wextra -Werror），
    让"能编过"本身就说明代码干净 —— 而不是等到固件那边才发现问题。

用法
    python tools/vision_lab/build_clib.py
    python tools/vision_lab/build_clib.py --debug      # 带调试符号，便于 gdb

产物
    tools/vision_lab/libvision.dll
"""

import os
import shutil
import subprocess
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", ".."))

# vision 模块源码就在本目录的 vision/ 下，**不再引用工程里的 code/**。
#
# 这样整个 vision_lab 文件夹是自包含的：拷给别人（比如学生）时，
# 不需要工程其他部分也能编译运行。
#
# ⚠ vision/ 下的这份是**真源**。
#   改算法改这里，然后用 sync_to_firmware.py 同步到 code/ 给固件用。
#   反过来的顺序（改 code/ 再拷回来）不会被检查到，
#   所以启动时会做哈希比对并提示 —— 见 check_sync()。
SRC_CORE = os.path.join(BASE_DIR, "vision", "vision.c")
INC_DIR = os.path.join(BASE_DIR, "vision")
SRC_HOST = os.path.join(BASE_DIR, "host", "vision_host.c")
OUT_DLL = os.path.join(BASE_DIR, "libvision.dll")

# 固件用的那份（只用于比对提示，不参与编译）
FW_DIR = os.path.join(ROOT_DIR, "code")
FW_FILES = ("vision.c", "vision.h", "vision.uml.md")


def file_hash(path):
    import hashlib
    h = hashlib.md5()
    try:
        with open(path, "rb") as f:
            h.update(f.read())
        return h.hexdigest()
    except OSError:
        return None


def check_sync():
    """
    比对 vision/ 与 code/ 里的同一份源码。

    为什么要有这一步：
        两份文件（vision_lab/vision/ 和 code/）内容相同时一切正常，
        但一旦有人改了 code/ 那份，固件会用新代码、验证台还用旧代码 ——
        两边行为不一致，而且**不会有任何报错**。
        这种"静默分叉"最难查，所以每次编译都主动比一次。
    """
    drift = []
    for name in FW_FILES:
        a = os.path.join(BASE_DIR, "vision", name)
        b = os.path.join(FW_DIR, name)
        if not os.path.isfile(b):
            continue
        ha, hb = file_hash(a), file_hash(b)
        if ha and hb and ha != hb:
            drift.append(name)
    return drift


def find_gcc():
    for name in ("gcc", "x86_64-w64-mingw32-gcc"):
        p = shutil.which(name)
        if p:
            return p
    return None


def main():
    debug = "--debug" in sys.argv

    gcc = find_gcc()
    if not gcc:
        print("[!] 没找到 gcc。")
        print("    Windows 上装 MSYS2 或 MinGW-w64，把 gcc 加进 PATH。")
        return 2

    for f in (SRC_CORE, SRC_HOST):
        if not os.path.isfile(f):
            print("[!] 缺源文件: " + f)
            return 2

    drift = check_sync()
    if drift:
        print("[!] 警告：vision/ 与 code/ 下的源码不一致：")
        for name in drift:
            print("      %s" % name)
        print("    本验证台用 vision/ 下的版本编译；固件用 code/ 下的版本。")
        print("    若刚改了算法，请执行：python sync_to_firmware.py")
        print()

    cmd = [
        gcc,
        "-shared",
        "-I", INC_DIR,
        "-o", OUT_DLL,
        SRC_CORE,
        SRC_HOST,
        # 严格告警：把警告当错误。这样"编译通过"才有意义。
        # 固件那边不开 -Werror，但桌面这边必须先过。
        "-std=c99",
        "-Wall", "-Wextra", "-Werror",
        # 浮点比较（Otsu 和最小二乘）确实要和 0 比，显式允许
        "-Wno-float-equal",
    ]
    cmd += ["-g", "-O0"] if debug else ["-O2", "-fno-strict-aliasing"]

    print("编译中 …")
    print("  " + " ".join('"%s"' % c if " " in c else c for c in cmd))
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.stdout.strip():
        print(r.stdout)
    if r.returncode != 0:
        print("[!] 编译失败：")
        print(r.stderr)
        return 1
    if r.stderr.strip():
        print("[!] 有告警（按 -Werror 本不该出现）：")
        print(r.stderr)

    # 立刻验证 DLL 能加载、函数能调，避免"编出来了但 ctypes 打不开"
    print("验证 DLL …")
    sys.path.insert(0, BASE_DIR)
    try:
        from clib import CLib
    except ImportError as exc:
        print("[!] 无法导入 clib.py: %s" % exc)
        return 1

    try:
        lib = CLib(OUT_DLL)
    except Exception as exc:
        print("[!] DLL 加载失败: %s" % exc)
        return 1

    print("  DLL      : %s" % OUT_DLL)
    print("  图像尺寸 : %d x %d（%d 像素）" % (lib.width, lib.height, lib.pixels))
    print("  开放变量 : %d 个（vision %d + 界面 %d）" % (
        len(lib.variable_list()),
        len(lib.variable_list("vision")),
        len(lib.variable_list("ui"))))
    print("  开放函数 : %d 个" % len(lib.function_list()))
    print("  文件大小 : %.1f KB" % (os.path.getsize(OUT_DLL) / 1024.0))
    print("编译完成。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
