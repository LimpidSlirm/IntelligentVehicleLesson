# -*- coding: utf-8 -*-
"""三栏可视化窗口：实时点云 / 车体系视图 / 最新拟合图。

顶部状态行显示当前 run 和已完成的圈数；两个按钮通过控制文件通知 map_live.py：
    Reset    -> 写 tools/frames/cmd_reset，map_live 清空实时地图（不动原始数据文件）
    一圈结束 -> 写 tools/frames/cmd_lap，map_live 立刻记一圈：
                存 raw/run_NNN_lapM.jsonl + 刷 meta + 重新拟合（更新右栏 track_fit.png）

用法（先开 map_live.py）：
    python tools/map_viewer.py
"""

import glob
import json
import os
import re

import tkinter as tk
from PIL import Image, ImageTk

TOOLS = os.path.dirname(os.path.abspath(__file__))
FRAMES = os.path.join(TOOLS, "frames")
CMD_RESET = os.path.join(FRAMES, "cmd_reset")
CMD_LAP = os.path.join(FRAMES, "cmd_lap")


def latest_fit():
    files = glob.glob(os.path.join(FRAMES, "fit", "*", "track_fit.png"))
    if not files:
        return ""
    return max(files, key=os.path.getmtime)


def latest_run():
    files = [f for f in glob.glob(os.path.join(FRAMES, "raw", "run_*.jsonl"))
             if re.match(r"run_\d+\.jsonl$", os.path.basename(f))]
    if not files:
        return ""
    return max(files, key=os.path.getmtime)


def run_text():
    path = latest_run()
    if not path:
        return "等待数据..."
    match = re.match(r"run_(\d+)\.jsonl$", os.path.basename(path))
    run_no = match.group(1) if match else "?"
    meta_path = path[:-len(".jsonl")] + ".meta.json"
    laps = []
    if os.path.exists(meta_path):
        try:
            with open(meta_path, encoding="utf-8") as handle:
                laps = json.load(handle).get("laps", [])
        except Exception:
            laps = []
    if laps:
        last = laps[-1].get("length_m", 0.0)
        return "run %s | 已完成 %d 圈 | 上一圈 %.1f m" % (run_no, len(laps), last)
    return "run %s | 已完成 0 圈" % run_no


def send_cmd(path, name):
    try:
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(name)
    except Exception as exc:
        print("cmd failed:", exc)


root = tk.Tk()
root.title("TC264 map_live viewer")
root.configure(bg="#111111")

bar = tk.Frame(root, bg="#111111")
bar.pack(side=tk.TOP, fill=tk.X, padx=6, pady=(4, 0))

tk.Button(bar, text="Reset", width=8,
          command=lambda: send_cmd(CMD_RESET, "reset")).pack(side=tk.LEFT)
tk.Button(bar, text="一圈结束", width=10,
          command=lambda: send_cmd(CMD_LAP, "lap")).pack(side=tk.LEFT, padx=6)

status_var = tk.StringVar(value=run_text())
tk.Label(bar, textvariable=status_var, fg="#dddddd", bg="#111111",
         anchor="w").pack(side=tk.LEFT, padx=12)

body = tk.Frame(root, bg="#111111")
body.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

panels = []
titles = ("live map  map_live.png", "body IPM  ipm_view.png",
          "latest fit  fit/<unit>/track_fit.png")
for title in titles:
    frame = tk.Frame(body, bg="#111111")
    frame.pack(side=tk.LEFT, padx=6, pady=6, fill=tk.BOTH, expand=True)
    tk.Label(frame, text=title, fg="#dddddd", bg="#111111").pack()
    lbl = tk.Label(frame, bg="#000000", fg="#888888", text="等待数据...",
                   width=42, height=24)
    lbl.pack(fill=tk.BOTH, expand=True)
    panels.append(lbl)

cache = {}
status_cache = {"text": None}


def refresh():
    paths = [os.path.join(FRAMES, "map_live.png"),
             os.path.join(FRAMES, "ipm_view.png"),
             latest_fit() or os.path.join(FRAMES, "fit", "none", "track_fit.png")]
    for lbl, path in zip(panels, paths):
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            lbl.configure(text="等待数据...", image="")
            continue
        if cache.get(path) != mtime:
            try:
                img = Image.open(path).convert("RGB")
                img.thumbnail((440, 560), Image.NEAREST)
                photo = ImageTk.PhotoImage(img)
                lbl.configure(image=photo, text="")
                lbl.image = photo
                cache[path] = mtime
            except Exception as exc:
                lbl.configure(text="读取失败: %s" % exc)

    text = run_text()
    if text != status_cache["text"]:
        status_cache["text"] = text
        status_var.set(text)

    root.after(500, refresh)


refresh()
root.mainloop()
