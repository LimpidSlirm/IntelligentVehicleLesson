"""临时：从抓到的帧里裁出卷尺条带并放大，便于读取刻度。"""
import sys

from PIL import Image

src = sys.argv[1] if len(sys.argv) > 1 else "frames/raw_000.png"
dst = sys.argv[2] if len(sys.argv) > 2 else "frames/tape_crop.png"

img = Image.open(src).convert("L")
w, h = img.size

# 卷尺基本沿画面中轴，裁一条窄带再放大
left = max(0, w // 2 - 12)
right = min(w, w // 2 + 12)
crop = img.crop((left, 10, right, h - 1))
crop = crop.resize((crop.width * 14, crop.height * 8), Image.LANCZOS)
crop.save(dst)
print("saved", dst, crop.size)
