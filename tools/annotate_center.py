"""在图像正中心画十字，并叠加 10 像素网格，便于人工对位/读坐标。"""
import sys

from PIL import Image, ImageDraw

src = sys.argv[1] if len(sys.argv) > 1 else "frames/frame_000.png"
dst = sys.argv[2] if len(sys.argv) > 2 else "frames/center_cross.png"
scale = int(sys.argv[3]) if len(sys.argv) > 3 else 6

img = Image.open(src).convert("RGB")
w, h = img.size
big = img.resize((w * scale, h * scale), Image.NEAREST)
draw = ImageDraw.Draw(big)

cx, cy = w // 2, h // 2

# 10 像素一格的淡网格
for x in range(0, w, 10):
    draw.line([(x * scale, 0), (x * scale, big.height)], fill=(90, 40, 40))
for y in range(0, h, 10):
    draw.line([(0, y * scale), (big.width, y * scale)], fill=(90, 40, 40))

# 每 20 像素标注坐标
for x in range(0, w, 20):
    draw.text((x * scale + 2, 2), str(x), fill=(255, 220, 0))
for y in range(0, h, 20):
    draw.text((2, y * scale + 1), str(y), fill=(255, 220, 0))

# 正中心十字（贯穿整幅，方便透视对齐）
draw.line([(cx * scale, 0), (cx * scale, big.height)], fill=(255, 0, 0), width=2)
draw.line([(0, cy * scale), (big.width, cy * scale)], fill=(255, 0, 0), width=2)
draw.ellipse([(cx * scale - 6, cy * scale - 6), (cx * scale + 6, cy * scale + 6)], outline=(0, 255, 0), width=2)

big.save(dst)
print("saved", dst, "center =", (cx, cy), "size =", big.size)
