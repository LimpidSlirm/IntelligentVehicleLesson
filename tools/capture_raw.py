"""临时诊断：把 9086 收到的原始字节流原样存成文件，供离线分析帧结构。"""
import socket
import sys

OUT = sys.argv[1] if len(sys.argv) > 1 else "tools/raw_stream.bin"

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 9086))
srv.listen(1)
srv.settimeout(1800)
print("listening 9086 -> %s" % OUT, flush=True)

conn, addr = srv.accept()
print("connected:", addr, flush=True)
conn.settimeout(60)

total = 0
with open(OUT, "wb", buffering=0) as f:
    try:
        while True:
            data = conn.recv(65536)
            if not data:
                print("peer closed", flush=True)
                break
            f.write(data)
            total += len(data)
    except socket.timeout:
        print("idle 60s, stop", flush=True)

print("done, total bytes:", total, flush=True)
