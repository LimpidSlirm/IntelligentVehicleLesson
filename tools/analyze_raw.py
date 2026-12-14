"""临时诊断：分析 raw_stream.bin 的帧结构。"""
import sys

path = sys.argv[1] if len(sys.argv) > 1 else "tools/raw_stream.bin"
data = open(path, "rb").read()
print("total bytes:", len(data))

HEAD = 0xAA
for k in range(0, min(len(data) // 22572, 5)):
    base = k * 22572
    hdr = data[base:base + 12]
    ck = (HEAD + sum(hdr[2:12])) & 0xFF
    print("frame %d @%d: %s  head=%02X ck=%02X calc=%02X cmd=%02X cam=%02X w=%d h=%d dtype=%02X rsv=%s"
          % (k, base, hdr.hex(), hdr[0], hdr[1], ck,
             hdr[2], hdr[3], hdr[4] | (hdr[5] << 8), hdr[6] | (hdr[7] << 8),
             hdr[8], hdr[9:12].hex()))

pos = data.find(bytes([HEAD]))
print("first 0xAA at:", pos)
positions = [i for i, b in enumerate(data) if b == HEAD][:20]
print("first 20 0xAA offsets:", positions)
