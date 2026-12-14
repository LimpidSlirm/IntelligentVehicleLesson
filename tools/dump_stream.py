"""临时诊断：监听 9086，打印收到的原始字节数与前 64 字节，判断车到底有没有发数据。"""
import socket
import sys

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 9086))
srv.listen(1)
srv.settimeout(1800)
print("listening 9086", flush=True)

conn, addr = srv.accept()
print("connected:", addr, flush=True)
conn.settimeout(600)

total = 0
first = None
try:
    while total < 300000:
        data = conn.recv(65536)
        if not data:
            print("peer closed", flush=True)
            break
        if first is None:
            first = data[:64]
            print("first chunk %d bytes: %s" % (len(data), first.hex()), flush=True)
        total += len(data)
        print("recv %d, total %d" % (len(data), total), flush=True)
except socket.timeout:
    print("idle timeout", flush=True)

print("done, total bytes:", total, flush=True)
