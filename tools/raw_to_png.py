"""把 capture_raw.py 抓到的原始流按帧拆成 PNG，方便离线查看/标定。"""
import os
import sys

from grab_frame import HEADER_LEN, decode_pixels

path = sys.argv[1] if len(sys.argv) > 1 else "tools/raw_stream.bin"
out_dir = sys.argv[2] if len(sys.argv) > 2 else "frames"
scale = int(sys.argv[3]) if len(sys.argv) > 3 else 4

data = open(path, "rb").read()
os.makedirs(out_dir, exist_ok=True)

pos = 0
index = 0
while pos + HEADER_LEN <= len(data):
    hdr = data[pos:pos + HEADER_LEN]
    if hdr[0] != 0xAA or hdr[2] != 0x02:
        pos += 1
        continue
    w = hdr[4] | (hdr[5] << 8)
    h = hdr[6] | (hdr[7] << 8)
    cam = hdr[3]
    total = HEADER_LEN + w * h
    if pos + total > len(data):
        break
    img = decode_pixels(cam, w, h, data[pos + HEADER_LEN:pos + total])
    name = os.path.join(out_dir, "raw_%03d.png" % index)
    img.save(name)
    if scale > 1:
        img.resize((w * scale, h * scale)).save(os.path.join(out_dir, "raw_%03d_x%d.png" % (index, scale)))
    print("frame %d @%d %dx%d cam=0x%02X -> %s" % (index, pos, w, h, cam, name))
    index += 1
    pos += total

print("frames:", index)
