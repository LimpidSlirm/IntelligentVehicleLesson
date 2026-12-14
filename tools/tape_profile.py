"""临时：沿卷尺中心列取灰度剖面，找出刻度线的行位置。"""
import sys

import numpy as np
from PIL import Image

src = sys.argv[1] if len(sys.argv) > 1 else "frames/raw_000.png"

img = np.asarray(Image.open(src).convert("L")).astype(np.float32)
h, w = img.shape

# 逐行取中轴附近若干列的最小值：刻度线是暗线，取 min 更容易突出
center = w // 2
cols = slice(center - 6, center + 7)
profile = img[:, cols].min(axis=1)

print("row  min")
for v in range(10, h):
    bar = "#" * int(profile[v] / 8)
    print("%3d %4.0f %s" % (v, profile[v], bar))
