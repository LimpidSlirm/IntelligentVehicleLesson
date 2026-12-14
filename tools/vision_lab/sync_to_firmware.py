# -*- coding: utf-8 -*-
"""
sync_to_firmware.py —— 把 vision_lab/vision/ 的源码同步到工程的 code/ 下

为什么要这个脚本
    vision 模块现在有两处副本：
        tools/vision_lab/vision/   ← **真源**，改算法改这里
        code/                      ← 固件构建用，由本脚本覆盖

    两份内容不一致时，验证台和固件的行为会不同，而且**不会报错** ——
    这类"静默分叉"最难查，所以同步动作显式化，别靠手动复制。

方向是单向的
    只允许 vision_lab/vision/ → code/
    反向同步（改 code/ 再拷回来）会让"真源在哪"变得模糊，
    本脚本不提供这个方向，遇到 code/ 有更新的内容只会提示你。

用法
    python tools/vision_lab/sync_to_firmware.py           # 同步
    python tools/vision_lab/sync_to_firmware.py --check   # 只检查，不改文件
"""

import hashlib
import os
import shutil
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.join(BASE_DIR, "vision")
ROOT_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", ".."))
DST_DIR = os.path.join(ROOT_DIR, "code")

FILES = ("vision.c", "vision.h", "vision.uml.md")


def md5(path):
    h = hashlib.md5()
    try:
        with open(path, "rb") as f:
            h.update(f.read())
        return h.hexdigest()
    except OSError:
        return None


def main():
    check_only = "--check" in sys.argv

    if not os.path.isdir(SRC_DIR):
        print("[!] 找不到源目录: %s" % SRC_DIR)
        return 2
    if not os.path.isdir(DST_DIR):
        print("[!] 找不到目标目录: %s" % DST_DIR)
        return 2

    print("真源: %s" % SRC_DIR)
    print("目标: %s" % DST_DIR)
    print()

    same, diff, missing_src = [], [], []

    for name in FILES:
        a = os.path.join(SRC_DIR, name)
        b = os.path.join(DST_DIR, name)
        if not os.path.isfile(a):
            missing_src.append(name)
            continue
        if md5(a) == md5(b):
            same.append(name)
        else:
            diff.append(name)

    if missing_src:
        print("[!] 真源缺文件，没法同步：")
        for n in missing_src:
            print("      %s" % n)
        return 2

    for n in same:
        print("  = %s  已一致" % n)
    for n in diff:
        print("  ! %s  不一致，需要同步" % n)

    if not diff:
        print()
        print("全部一致，无需操作。")
        return 0

    if check_only:
        print()
        print("（--check 模式，未改动任何文件）")
        print("要同步请执行：python sync_to_firmware.py")
        return 1

    print()
    # 覆盖前先备份目标文件，避免同步错了没法回退
    for n in diff:
        b = os.path.join(DST_DIR, n)
        if os.path.isfile(b):
            bak = b + ".bak"
            shutil.copy2(b, bak)
            print("  备份 code/%s -> code/%s.bak" % (n, n))

    for n in diff:
        shutil.copy2(os.path.join(SRC_DIR, n), os.path.join(DST_DIR, n))
        print("  已同步 %s" % n)

    print()

    # 同步后再比一次，确认真的写进去了
    left = [n for n in FILES
            if md5(os.path.join(SRC_DIR, n)) != md5(os.path.join(DST_DIR, n))]
    if left:
        print("[!] 同步后仍不一致：%s" % ", ".join(left))
        return 1

    print("同步完成，vision/ 与 code/ 现在完全一致。")
    print()
    print("提醒：固件需要重新构建才会用上新代码。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
