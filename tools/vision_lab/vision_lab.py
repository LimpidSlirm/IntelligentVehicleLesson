# -*- coding: utf-8 -*-
"""
vision_lab.py —— 赛道图像算法验证台（桌面图形界面）

布局
    左栏上：**开放函数**。点一项选中，展开它每个参数的变量选择。
    左栏下：**分页显示开放变量**（按类型分页：图像 / 坐标 / 数值）。
    右侧：四格，每格**可多选**要显示哪些开放变量。

显示规则
--------
    图像数组  直接显示为图像（作为该格的底图）
    坐标数组  在 (x,y) 处用该变量约定的颜色打点
    数值变量  浮于该格左上角，叠在图像之上

    同一格可叠加：底图 + 若干坐标数组 + 若干数值。

设计原则
--------
① 算法全在 code/vision.c，本文件只做"选变量 → 调函数 → 显示变量"。

② 函数参数与变量的连接**先做类型检查**。类型不符时给出具体原因并拒绝，
   不让它跑起来 —— 跨语言传错类型的后果通常是崩溃，且崩溃点离出错点很远。

③ 变量分两类来源：vision 模块的（固件里也有）与界面的（仅验证台有）。
   界面上明确标注，避免误把界面缓冲当成固件里存在的东西。

启动
    双击 start.bat，或 python tools/vision_lab/vision_lab.py
"""

import base64
import os
import sys
import time
import tkinter as tk
from tkinter import ttk, messagebox

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)

import clib
import vlib

# ---------------------------------------------------------------- 配色
C_BG       = "#F1F5F9"
C_PANEL    = "#FFFFFF"
C_LINE     = "#E2E8F0"
C_INK      = "#0F172A"
C_INK2     = "#475569"
C_INK3     = "#94A3B8"
C_BRAND    = "#2563EB"
C_BRAND_BG = "#EFF6FF"
C_CELL_BG  = "#FAFBFC"
C_WARN     = "#F59E0B"
C_ERR      = "#DC2626"
C_OK       = "#059669"
C_CANVAS   = "#1E2530"          # 图像底衬，深色让亮色标记更清楚

FONT      = ("Microsoft YaHei UI", 9)
FONT_B    = ("Microsoft YaHei UI", 9, "bold")
FONT_S    = ("Microsoft YaHei UI", 8)
FONT_MONO = ("Consolas", 9)
FONT_NUM  = ("Consolas", 10, "bold")

W_LEFT = 320

# 四个格的编号标记。标题刷新时用它做固定前缀 —— 不要从现有标题里取字符。
CELL_MARKS = {0: "①", 1: "②", 2: "③", 3: "④"}


def enable_dpi_awareness():
    if sys.platform != "win32":
        return
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


# ================================================================
# 显示变量下拉面板
# ================================================================
class VarDropPanel(tk.Toplevel):
    """
    贴在按钮下方的多选面板。

    为什么不用 tk.Menu / tk.Menubutton
    ---------------------------------
    tk.Menu 的弹出依赖 Tk 内部的 grab 机制，实测在本机上
    "按钮点下去菜单弹不出来"，且弹出状态无法用 ismapped 可靠判断
    （Menu 是 override-redirect 窗口），既不可靠也不可测。

    改为普通 Toplevel：
      - 出现、关闭由我们自己的代码控制，行为确定
      - 每个勾选项都是真实控件，能程序化检查与触发
      - 可以做得比菜单更适合手指：行高更大，带类型与来源说明
    """

    def __init__(self, anchor, lib, cell_no, keys, on_change, on_close):
        tk.Toplevel.__init__(self, anchor.winfo_toplevel())
        self.lib = lib
        self.cell_no = cell_no
        self.on_change = on_change
        self.on_close = on_close
        self.vars = {}
        self._closing = False

        # 无边框 + 置顶，看起来就是个下拉面板
        self.overrideredirect(True)
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self.configure(bg=C_LINE)

        body = tk.Frame(self, bg=C_PANEL)
        body.pack(fill="both", expand=True, padx=1, pady=1)

        tk.Label(body, text="格 %d · 显示变量" % (cell_no + 1), bg=C_PANEL,
                 fg=C_INK, font=FONT_B).pack(anchor="w", padx=10, pady=(8, 2))
        tk.Label(body, text="可多选。图像作底图，坐标打点，数值浮于左上角。",
                 bg=C_PANEL, fg=C_INK3, font=FONT_S).pack(anchor="w", padx=10)

        groups = [
            ("图像数组（作底图，只能选一张）", clib.T_U8ARR),
            ("坐标点数组", clib.T_POINTARR),
            ("数值", clib.T_I16),
        ]
        for gtitle, gtype in groups:
            vs = [v for v in lib.variable_list() if v.vtype == gtype]
            if not vs:
                continue
            tk.Frame(body, bg=C_LINE, height=1).pack(fill="x", pady=(8, 0))
            tk.Label(body, text=gtitle, bg=C_PANEL, fg=C_INK2,
                     font=FONT_S).pack(anchor="w", padx=10, pady=(4, 1))
            for v in vs:
                var = tk.BooleanVar(value=v.key in keys)
                self.vars[v.key] = var
                row = tk.Frame(body, bg=C_PANEL)
                row.pack(fill="x", padx=6)
                cb = ttk.Checkbutton(row, text=v.title, variable=var,
                                     command=lambda k=v.key: self.on_change(k))
                cb.pack(side="left", padx=4)
                if v.origin != "vision":
                    tk.Label(row, text="仅验证台", bg="#FEF3C7", fg="#B45309",
                             font=("Microsoft YaHei UI", 7), padx=3).pack(
                        side="right", padx=6)

        tk.Frame(body, bg=C_LINE, height=1).pack(fill="x", pady=(8, 0))
        foot = tk.Frame(body, bg=C_PANEL)
        foot.pack(fill="x", padx=8, pady=7)
        tk.Button(foot, text="清空", command=self.clear_all,
                  bg=C_PANEL, fg=C_INK2, font=FONT_S, bd=1, relief="solid",
                  cursor="hand2", padx=10).pack(side="left")
        tk.Button(foot, text="关闭", command=self.close,
                  bg=C_BRAND, fg="#FFFFFF", font=FONT_S, bd=0,
                  cursor="hand2", padx=14).pack(side="right")

        # Esc 关闭。
        # 不能 self.bind("<Escape>")：overrideredirect 窗口拿不到键盘焦点，
        # 绑在面板自身永远不触发（实测无效）。改绑顶层窗口。
        self._esc_bind = self.master.bind("<Escape>", self._on_escape, add="+")

        # 先算好尺寸再定位，避免闪一下再跳
        self.update_idletasks()
        self._place_below(anchor)

        # 点面板以外的地方就收起。
        # 用 bind_all 而不是 grab_set：grab 会吞掉点击，反而"关不掉"。
        self._root_bind = anchor.winfo_toplevel().bind(
            "<Button-1>", self._on_any_click, add="+")

    # ---------------------------------------------------------------- 定位
    def _place_below(self, anchor):
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        ax = anchor.winfo_rootx()
        ay = anchor.winfo_rooty() + anchor.winfo_height() + 2
        sw = self.winfo_screenwidth()
        sh = self.winfo_screenheight()
        # 右/下越界就往回收，别让面板跑到屏幕外
        if ax + w > sw - 8:
            ax = max(8, sw - w - 8)
        if ay + h > sh - 8:
            ay = max(8, sh - h - 8)
        self.geometry("%dx%d+%d+%d" % (w, h, ax, ay))

    # ---------------------------------------------------------------- 交互
    def _on_any_click(self, event):
        """点面板外 → 关闭。"""
        if self._closing:
            return
        try:
            wid = event.widget
            while wid is not None:
                if wid is self:
                    return          # 点在面板内，不关
                wid = getattr(wid, "master", None)
        except Exception:
            pass
        self.close()

    def _on_escape(self, _e=None):
        self.close()

    def clear_all(self):
        for v in self.vars.values():
            v.set(False)
        self.on_change(None)

    def close(self):
        if self._closing:
            return
        self._closing = True
        try:
            top = self.master
            if self._root_bind:
                top.unbind("<Button-1>", self._root_bind)
            top.unbind("<Escape>", self._esc_bind)
        except Exception:
            pass
        self.on_close(self.cell_no)
        try:
            self.destroy()
        except Exception:
            pass


# ================================================================
# 变量详情面板
# ================================================================
class VarDetailPanel(tk.Toplevel):
    """
    点击左栏某个开放变量时弹出，显示它的**具体内容**。

    为什么用独立窗口而不是塞进左栏：
        左栏宽度只有 320px，放不下图像预览和点列表；
        而"点击查看详情"是临时动作，看完就关，不值得长期占版面。

    三类变量的展示方式：
        数值     直接显示数字（外加它在内存里的类型宽度）
        坐标数组 有效点个数 + 前 N 个 (x,y) 列表
        图像     尺寸/非零数/灰度范围 + 缩放预览 + 灰度直方图

    为什么图像也要"显示数值"：
        只看一张黑白图看不出它到底是 0/1 的二值图还是 0~255 的灰度图，
        也看不出有多少个非零点。把统计量摊出来，才不会误判。
    """

    MAX_POINTS = 400        # 点列表最多显示多少个（再多就滚不完）
    MAX_PIX_W = 420         # 预览图最大宽度
    MAX_PIX_H = 300

    def __init__(self, master, lib, v):
        tk.Toplevel.__init__(self, master)
        self.lib = lib
        self.v = v
        self._photos = []
        self.on_close = None        # 由外部注入的清理回调
        self._top_esc = None

        self.title(u"变量详情 · " + v.title)
        self.configure(bg=C_PANEL)
        self.transient(master)

        # ---------- 顶部：名字与类型 ----------
        head = tk.Frame(self, bg=C_PANEL)
        head.pack(fill="x", padx=14, pady=(12, 6))
        tk.Label(head, text=v.title, bg=C_PANEL, fg=C_INK,
                 font=(FONT_MONO[0], 11, "bold")).pack(side="left")
        tk.Label(head, text=v.type_title, bg=C_BRAND_BG, fg=C_BRAND,
                 font=FONT_S, padx=6).pack(side="left", padx=8)
        if v.origin != "vision":
            tk.Label(head, text="仅验证台", bg="#FEF3C7", fg="#B45309",
                     font=FONT_S, padx=6).pack(side="left")

        tk.Label(self, text=v.desc, bg=C_PANEL, fg=C_INK3, font=FONT_S,
                 anchor="w", justify="left", wraplength=560).pack(
            fill="x", padx=14)

        tk.Frame(self, bg=C_LINE, height=1).pack(fill="x", pady=(8, 0))

        # ---------- 内容区 ----------
        self.body = tk.Frame(self, bg=C_PANEL)
        self.body.pack(fill="both", expand=True, padx=14, pady=8)

        try:
            if v.vtype == clib.T_I16:
                self._show_scalar()
            elif v.vtype == clib.T_POINT:
                self._show_point()
            elif v.vtype == clib.T_POINTARR:
                self._show_points()
            elif v.vtype == clib.T_U8ARR:
                self._show_image()
            else:
                tk.Label(self.body, text=u"未知类型", bg=C_PANEL,
                         fg=C_ERR, font=FONT).pack()
        except Exception as exc:
            tk.Label(self.body, text=u"读取失败：%s" % exc, bg=C_PANEL,
                     fg=C_ERR, font=FONT).pack(anchor="w")

        # ---------- 底部 ----------
        tk.Frame(self, bg=C_LINE, height=1).pack(fill="x", side="bottom")
        foot = tk.Frame(self, bg=C_PANEL)
        foot.pack(fill="x", side="bottom", padx=14, pady=8)
        tk.Button(foot, text=u"刷新", command=self.refresh,
                  bg=C_PANEL, fg=C_INK2, font=FONT_S, bd=1, relief="solid",
                  cursor="hand2", padx=12).pack(side="left")
        tk.Button(foot, text=u"关闭", command=self.close,
                  bg=C_BRAND, fg="#FFFFFF", font=FONT_S, bd=0,
                  cursor="hand2", padx=16).pack(side="right")

        # Esc 关闭。
        # 绑在本窗口上依赖键盘焦点；详情面板有标题栏、能拿焦点，通常没问题，
        # 但为了稳，同时绑到顶层窗口 —— 无论焦点在哪按 Esc 都能关掉。
        self.bind("<Escape>", lambda e: self.close())
        try:
            self._top_esc = master.bind("<Escape>", lambda e: self.close(), add="+")
        except Exception:
            self._top_esc = None

        # 点窗口右上角 × 也走 close()，保证清理回调一定被调用
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.update_idletasks()
        self._center_on(master)

    # ---------------------------------------------------------------- 定位
    def _center_on(self, master):
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        px, py = master.winfo_rootx(), master.winfo_rooty()
        pw, ph = master.winfo_width(), master.winfo_height()
        self.geometry("%dx%d+%d+%d" % (
            max(w, 480), h,
            px + max(0, (pw - max(w, 480)) // 2),
            py + max(0, (ph - h) // 3)))

    # ---------------------------------------------------------------- 清空
    def _clear_body(self):
        for ch in self.body.winfo_children():
            ch.destroy()
        self._photos = []

    def close(self):
        """统一的关闭入口：先回调外部清理，再销毁自身。"""
        # 解绑顶层 Esc，避免关掉之后它对别的窗口继续生效
        try:
            if self._top_esc:
                self.master.unbind("<Escape>", self._top_esc)
                self._top_esc = None
        except Exception:
            pass

        cb = self.on_close
        self.on_close = None
        if cb is not None:
            try:
                cb()
            except Exception:
                pass
        try:
            self.destroy()
        except Exception:
            pass

    def refresh(self):
        self._clear_body()
        try:
            if self.v.vtype == clib.T_I16:
                self._show_scalar()
            elif self.v.vtype == clib.T_POINT:
                self._show_point()
            elif self.v.vtype == clib.T_POINTARR:
                self._show_points()
            elif self.v.vtype == clib.T_U8ARR:
                self._show_image()
        except Exception as exc:
            tk.Label(self.body, text=u"读取失败：%s" % exc, bg=C_PANEL,
                     fg=C_ERR, font=FONT).pack(anchor="w")

    # ---------------------------------------------------------------- 各类
    def _kv(self, parent, label, value, color=C_INK):
        row = tk.Frame(parent, bg=C_PANEL)
        row.pack(fill="x", pady=1)
        tk.Label(row, text=label, bg=C_PANEL, fg=C_INK3, font=FONT_S,
                 width=14, anchor="w").pack(side="left")
        tk.Label(row, text=str(value), bg=C_PANEL, fg=color,
                 font=FONT_MONO, anchor="w").pack(side="left")

    def _show_scalar(self):
        val = self.lib.read(self.v.key)
        big = tk.Frame(self.body, bg=C_PANEL)
        big.pack(fill="x", pady=(4, 8))
        tk.Label(big, text=str(val), bg=C_PANEL, fg=C_BRAND,
                 font=("Consolas", 28, "bold")).pack(side="left")
        tk.Label(big, text=u"  （int16 标量，占 2 字节）", bg=C_PANEL,
                 fg=C_INK3, font=FONT_S).pack(side="left", pady=(14, 0))

    def _show_point(self):
        x, y = self.lib.read(self.v.key)
        big = tk.Frame(self.body, bg=C_PANEL)
        big.pack(fill="x", pady=(4, 8))
        txt = u"(%d, %d)" % (x, y)
        valid = (x >= 0 and y >= 0)
        tk.Label(big, text=txt, bg=C_PANEL,
                 fg=(C_BRAND if valid else C_ERR),
                 font=("Consolas", 24, "bold")).pack(side="left")
        tk.Label(big, text=u"   x = %d   y = %d" % (x, y), bg=C_PANEL,
                 fg=C_INK3, font=FONT_S).pack(side="left", pady=(12, 0))
        if not valid:
            tk.Label(self.body, text=u"无效点（-1 表示尚未设定）",
                     bg=C_PANEL, fg=C_WARN, font=FONT_S).pack(anchor="w")

    def _show_points(self):
        pts = self.lib.read(self.v.key)
        valid = [(x, y) for (x, y) in pts if x >= 0 and y >= 0]
        cap = len(pts)

        stat = tk.Frame(self.body, bg=C_PANEL)
        stat.pack(fill="x")
        self._kv(stat, u"数组容量", u"%d 个点" % cap)
        self._kv(stat, u"有效点数", u"%d 个" % len(valid),
                 C_OK if valid else C_ERR)
        if valid:
            xs = [p[0] for p in valid]
            ys = [p[1] for p in valid]
            self._kv(stat, u"x 范围", u"%d ~ %d" % (min(xs), max(xs)))
            self._kv(stat, u"y 范围", u"%d ~ %d" % (min(ys), max(ys)))

        if not valid:
            tk.Label(self.body, text=u"没有有效点（全部为 -1）",
                     bg=C_PANEL, fg=C_INK3, font=FONT_S).pack(anchor="w", pady=8)
            return

        tk.Frame(self.body, bg=C_LINE, height=1).pack(fill="x", pady=(8, 4))
        tk.Label(self.body, text=u"点列表（最多显示前 %d 个）" % self.MAX_POINTS,
                 bg=C_PANEL, fg=C_INK2, font=FONT_S).pack(anchor="w")

        # 三列网格，读起来比单列紧凑
        grid = tk.Frame(self.body, bg=C_PANEL)
        grid.pack(fill="both", expand=True, pady=(4, 0))

        show = valid[:self.MAX_POINTS]
        COLS = 4
        for i, (x, y) in enumerate(show):
            r, c = divmod(i, COLS)
            tk.Label(grid, text=u"[%3d] (%3d,%3d)" % (i, x, y), bg=C_PANEL,
                     fg=C_INK, font=FONT_MONO, anchor="w").grid(
                row=r, column=c, sticky="w", padx=(0, 10), pady=0)
        if len(valid) > self.MAX_POINTS:
            tk.Label(self.body,
                     text=u"… 还有 %d 个点未显示" % (len(valid) - self.MAX_POINTS),
                     bg=C_PANEL, fg=C_INK3, font=FONT_S).pack(anchor="w", pady=(4, 0))

    def _show_image(self):
        data = self.lib.read(self.v.key)
        w, h = self.lib.get_image_size(self.v.key)
        n = w * h
        view = data[:n]

        nz = sum(1 for x in view if x)
        lo = min(view) if view else 0
        hi = max(view) if view else 0
        nzval = sorted(set(x for x in view if x))

        # 是否二值图，用"最大值 <= 1"判断。
        #
        # 不能用 "取值集合恰好是 [0,1]"：全 1 的图集合是 [1]，
        # 那样会被误判成灰度图，然后按原值画成 RGB(1,1,1) —— 全黑。
        # 这正是右窗格之前显示全黑的同一个根因。
        is_bin = (hi <= 1)

        stat = tk.Frame(self.body, bg=C_PANEL)
        stat.pack(fill="x")
        self._kv(stat, u"声明尺寸",
                 u"%d × %d（容量 %d 字节）" % (self.lib.width, self.lib.height,
                                               self.lib.pixels))
        self._kv(stat, u"当前内容尺寸", u"%d × %d = %d 像素" % (w, h, n),
                 C_WARN if (w, h) != (self.lib.width, self.lib.height) else C_INK)
        self._kv(stat, u"非零像素", u"%d / %d  (%.1f%%)"
                 % (nz, n, 100.0 * nz / n if n else 0.0))
        self._kv(stat, u"灰度范围", u"%d ~ %d" % (lo, hi))

        # 二值图（只含 0 和 1）单独点出来 —— 否则很容易把它的"非零数 1877"
        # 误当成灰度和
        if is_bin:
            self._kv(stat, u"判定", u"二值图（最大值 <= 1）", C_OK)
        elif len(nzval) <= 8 and nzval:
            self._kv(stat, u"不同取值", u"%d 种：%s"
                     % (len(nzval), ", ".join(str(v) for v in nzval)), C_INK)

        # ---- 预览 ----
        tk.Frame(self.body, bg=C_LINE, height=1).pack(fill="x", pady=(8, 6))
        tk.Label(self.body, text=u"预览（整数倍放大，不做插值）",
                 bg=C_PANEL, fg=C_INK2, font=FONT_S).pack(anchor="w")

        holder = tk.Frame(self.body, bg=C_CANVAS)
        holder.pack(pady=(6, 0))
        cv = tk.Canvas(holder, bg=C_CANVAS, highlightthickness=0, bd=0,
                       width=self.MAX_PIX_W, height=self.MAX_PIX_H)
        cv.pack()

        # 二值图按 0/1 映射成亮/暗；灰度图按原值（is_bin 已在上面算过）
        k = max(1, min(self.MAX_PIX_W // max(1, w),
                       self.MAX_PIX_H // max(1, h)))
        dw, dh = w * k, h * k
        ox = max(0, (self.MAX_PIX_W - dw) // 2)
        oy = max(0, (self.MAX_PIX_H - dh) // 2)

        rgb = bytearray(w * h * 3)
        for i in range(n):
            v = view[i]
            if is_bin:
                v = 235 if v else 25
            p = i * 3
            rgb[p] = rgb[p + 1] = rgb[p + 2] = v

        try:
            png = vlib.png_bytes(w, h, rgb, 3)
            b64 = base64.b64encode(png).decode("ascii")
            img = tk.PhotoImage(data=b64, format="png")
            if k > 1:
                img = img.zoom(k)
            self._photos.append(img)
            cv.create_image(ox, oy, image=img, anchor="nw")
            cv.create_rectangle(ox, oy, ox + dw, oy + dh, outline="#475569")
            cv.configure(width=self.MAX_PIX_W, height=self.MAX_PIX_H)
        except Exception as exc:
            cv.create_text(self.MAX_PIX_W // 2, self.MAX_PIX_H // 2,
                           text=u"预览失败：%s" % exc, fill="#94A3B8",
                           font=FONT_S)

        tk.Label(self.body, text=u"放大 %d×   %d × %d" % (k, w, h),
                 bg=C_PANEL, fg=C_INK3, font=FONT_S).pack(pady=(4, 0))


# ================================================================
# 一格
# ================================================================
class VarCell(tk.Frame):
    """
    显示一格：标题栏 + Canvas。

    Canvas 而不是 Label+PhotoImage，因为要叠三层：
        底图（PhotoImage）+ 坐标点（矩形）+ 数值文本
    """

    def __init__(self, master, no, title, num_color, lib, on_toggle):
        tk.Frame.__init__(self, master, bg=C_PANEL, highlightthickness=1,
                          highlightbackground=C_LINE)
        self.lib = lib
        self.no = no
        self.on_toggle = on_toggle
        self.keys = []              # 本格选中的变量
        self._photos = []           # 必须留存引用，否则被 GC 后图消失

        head = tk.Frame(self, bg=C_PANEL, height=30)
        head.pack(fill="x")
        head.pack_propagate(False)
        tk.Label(head, text=str(no), bg=num_color, fg="#FFFFFF",
                 font=("Microsoft YaHei UI", 8, "bold"), width=2).pack(
            side="left", padx=(9, 6), pady=5)
        self.title_lbl = tk.Label(head, text=title, bg=C_PANEL, fg=C_INK2,
                                  font=FONT_B)
        self.title_lbl.pack(side="left")

        # 显示变量下拉框。
        # 用 Menubutton + 勾选菜单实现"下拉多选" —— 普通 Combobox 只能单选，
        # 而一格里要能同时叠底图 + 若干坐标 + 若干数值。
        # 不用 tk.Menubutton + tk.Menu 了。
        #
        # 原因：实测这台机器上 Menubutton 点下去菜单弹不出来（winfo_ismapped 始终 0），
        # 而 Menu 的弹出/收起依赖内部 grab，既不可靠也没法程序化验证。
        # 改成普通按钮 + 自定义 Toplevel 面板：完全由我们的代码控制，
        # 出现/关闭/勾选都能确定性验证。
        self.mbtn = tk.Button(head, text="显示变量 ▾",
                              command=lambda: self.on_toggle(self.no),
                              bg=C_BRAND_BG, fg=C_BRAND, font=FONT_S,
                              bd=0, relief="flat", cursor="hand2",
                              padx=8, pady=1,
                              activebackground="#DBEAFE",
                              activeforeground=C_BRAND)
        self.mbtn.pack(side="right", padx=(0, 8))
        self.meta = tk.Label(head, text="—", bg=C_PANEL, fg=C_INK3, font=FONT_S)
        self.meta.pack(side="right", padx=(0, 4))

        tk.Frame(self, bg=C_LINE, height=1).pack(fill="x")

        holder = tk.Frame(self, bg=C_CELL_BG)
        holder.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(holder, bg=C_CANVAS, highlightthickness=0, bd=0)
        self.canvas.pack(fill="both", expand=True)

    def area_size(self):
        return max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())

    # ---------------------------------------------------------------- 绘制
    def render(self, w, h, k, layers):
        """
        重画本格。

        w, h  图像坐标系的尺寸
        k     放大倍数（整数）
        layers 变量数据列表，顺序即叠加顺序
        """
        c = self.canvas
        c.delete("all")
        self._photos = []

        if w <= 0 or h <= 0:
            return

        dw, dh = w * k, h * k
        aw, ah = self.area_size()
        ox = max(0, (aw - dw) // 2)
        oy = max(0, (ah - dh) // 2)

        # ---- 底图 ----
        base_drawn = False
        for kind, payload in layers:
            if kind != "image":
                continue
            data = payload

            # 必须先判断值域，再决定怎么映射成灰度。
            #
            # 二值图（1=白 0=黑）的值域是 {0,1}。若直接当灰度画，
            # "1" 会变成 RGB(1,1,1) —— 几乎就是纯黑，整格看起来全黑。
            # 这是二值图特有的坑：值"有"但数值太小，视觉上等于没有。
            #
            # 判断依据用"最大值 <= 1"，而不是"是否等于某个变量"：
            #   这样 ui_bin、vision_bin 以及任何后续新增的二值图都能自动适配，
            #   不必在这里维护一张名单。
            nmax = 0
            for i in range(w * h):
                if data[i] > nmax:
                    nmax = data[i]

            rgb = bytearray(w * h * 3)
            if nmax <= 1:
                # 二值图：1 -> 235（亮白）  0 -> 25（深灰）
                # 用 25 而不是 0：底衬本身是深色，纯黑会分不清"黑像素"和"没画图"。
                for i in range(w * h):
                    v = 235 if data[i] else 25
                    p = i * 3
                    rgb[p] = rgb[p + 1] = rgb[p + 2] = v
            else:
                for i in range(w * h):
                    v = data[i]
                    p = i * 3
                    rgb[p] = rgb[p + 1] = rgb[p + 2] = v

            img = self._photo(w, h, rgb, k)
            if img is not None:
                c.create_image(ox, oy, image=img, anchor="nw")
                base_drawn = True
            break               # 只取第一个图像变量作底

        if not base_drawn:
            c.create_rectangle(ox, oy, ox + dw, oy + dh,
                               outline="#334155", fill="#111820")

        # ---- 坐标点 ----
        dot = max(2, k)         # 放大后点也随之变大，否则 8 倍放大时看不见
        for kind, payload in layers:
            if kind != "points":
                continue
            pts, color = payload
            hexc = "#%02X%02X%02X" % color
            for (x, y) in pts:
                if x < 0 or y < 0 or x >= w or y >= h:
                    continue
                px, py = ox + x * k, oy + y * k
                c.create_rectangle(px, py, px + dot, py + dot,
                                   fill=hexc, outline="")

        # ---- 数值（浮于左上角）----
        sy = oy + 4
        for kind, payload in layers:
            if kind != "scalar":
                continue
            name, val = payload
            text = "%s = %s" % (name, val)
            tid = c.create_text(ox + 6, sy + 2, text=text, anchor="nw",
                                fill="#FFFFFF", font=FONT_NUM)
            bb = c.bbox(tid)
            if bb:
                rid = c.create_rectangle(bb[0] - 4, bb[1] - 2, bb[2] + 4, bb[3] + 2,
                                         fill="#0F172A", outline="#475569")
                c.tag_lower(rid, tid)
                sy = bb[3] + 4

        # ---- 空提示 ----
        if not layers:
            c.create_text(aw // 2, ah // 2, text="未选择变量\n点右上「显示变量…」",
                          fill="#64748B", font=FONT, justify="center")

        self.meta.configure(text="%d × %d · %d×" % (w, h, k))

    def _photo(self, w, h, rgb, k):
        try:
            png = vlib.png_bytes(w, h, rgb, 3)
            b64 = base64.b64encode(png).decode("ascii")
            img = tk.PhotoImage(data=b64, format="png")
            if k > 1:
                img = img.zoom(k)
            self._photos.append(img)
            return img
        except Exception:
            return None


# ================================================================
# 主窗口
# ================================================================
class VisionLab(tk.Tk):
    def __init__(self):
        tk.Tk.__init__(self)
        self.title("赛道图像算法验证台")
        self.configure(bg=C_BG)
        self.geometry("1540x920")
        self.minsize(1200, 760)

        self.names = vlib.list_frames()
        self.idx = 0
        self.w = 0
        self.h = 0
        self.gray = None
        self.fname = ""
        self.frame_cache = {}
        self.zoom_fit = True
        self.zoom_fixed = 8
        self._resize_job = None

        self.cur_func = None
        self.bindings = {}          # {func_key: {param: var_key 或 数值}}
        self.last_status = ""
        self.last_cost_ms = 0.0

        if not self.names:
            messagebox.showerror("没有图像",
                                 "图库为空：\n%s" % vlib.IMG_DIR)
            self.destroy()
            return

        try:
            self.lib = clib.CLib()
        except Exception as exc:
            messagebox.showerror("C 模块加载失败",
                                 "%s\n\n请先编译：\npython tools/vision_lab/build_clib.py" % exc)
            self.destroy()
            return

        # tk 变量必须先创建：_default_bindings() 会读 var_thr 的初值。
        # 之前把这两行放在 _default_bindings 之后，直接 AttributeError。
        self.var_zoom = tk.StringVar(value="适应")
        self.var_thr = tk.IntVar(value=119)

        # 每个函数的参数绑定：默认给"最合理"的初值
        self._auto_defaults = {}
        self._default_bindings()

        # 每格显示的变量（默认：格1 原图，格2 二值图）
        self.cell_vars = {
            0: ["vision_gray"],
            1: ["ui_bin"],
            2: [],
            3: [],
        }
        self.panels = {}            # {格号: VarDropPanel}

        self._build_ui()
        self._bind_keys()
        self.load_frame(0)

    # ---------------------------------------------------------------- 默认绑定
    def _default_bindings(self):
        for f in self.lib.function_list():
            b = {}
            for p in f.params:
                # 变量类参数：如果 ParamSpec 指定了 default（变量 key），优先用它。
                # 例如 find_jump / open_3x3 的 bin 应该默认接 vision_bin，
                # 而不是笼统地接 vision_gray。
                if p.direction in ("in", "out", "inout") and isinstance(p.default, str) \
                        and self.lib.variable(p.default) is not None:
                    b[p.name] = p.default
                    continue

                if p.direction == "in" and p.vtype == clib.T_U8ARR:
                    b[p.name] = "vision_gray"
                elif p.direction == "in" and p.vtype == clib.T_POINT:
                    # 点类型的输入默认接左起始点（大多数扫描从左开始）
                    b[p.name] = "vision_edge_left_start"
                elif p.direction == "out" and p.vtype == clib.T_U8ARR:
                    b[p.name] = "ui_bin"
                elif p.direction == "out" and p.vtype == clib.T_I16:
                    # 返回值默认接到专门的界面变量上，让用户一选函数就能看到数字。
                    # 默认不接的话，格子里什么都没有，看起来像"没输出"。
                    if "ui_otsu_thr" in [v.key for v in self.lib.variable_list()]:
                        b[p.name] = "ui_otsu_thr"
                elif p.direction == "out" and p.vtype == clib.T_POINT:
                    # 点类型的输出默认存进左起始点，这样 find_jump -> find_edge
                    # 能直接通过这个变量接起来。
                    b[p.name] = "vision_edge_left_start"
                elif p.direction == "value":
                    b[p.name] = self._default_value(p)
                    # 记下"这是自动算出来的"，换帧后才能判断要不要跟着更新
                    self._auto_defaults[(f.key, p.name)] = b[p.name]
            self.bindings[f.key] = b

    def _default_value(self, p):
        """
        数值参数的默认值。

        之前这里一律返回 self.var_thr.get()（阈值 119），导致
        y / is_left / thr 全是 119 —— find_jump 拿着 y=119 去扫 70 行的图，
        直接越界返回无效。函数本身没错，是默认值荒谬。

        现在按参数自己的声明取：
            default_rule = 'h-2' / 'h-1'  -> 依赖当前帧高度
            default                       -> 固定值
            都没写                         -> 0
        """
        if p.default_rule == "h-2":
            return max(0, self.h - 2)
        if p.default_rule == "h-1":
            return max(0, self.h - 1)
        if p.default is not None:
            return p.default
        return 0

    # ---------------------------------------------------------------- 界面
    def _build_ui(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TNotebook", background=C_PANEL, borderwidth=0)
        style.configure("TNotebook.Tab", font=FONT_S, padding=(8, 3))
        style.configure("TScale", background=C_PANEL)

        # ---------- 顶栏 ----------
        bar = tk.Frame(self, bg=C_PANEL, height=46)
        bar.pack(fill="x")
        bar.pack_propagate(False)
        tk.Frame(self, bg=C_LINE, height=1).pack(fill="x")

        tk.Label(bar, text="赛道图像算法验证台", bg=C_PANEL, fg=C_INK,
                 font=("Microsoft YaHei UI", 11, "bold")).pack(side="left", padx=(14, 4))
        tk.Label(bar, text="调用 code/vision.c", bg=C_PANEL, fg=C_INK3,
                 font=FONT_S).pack(side="left")

        nav = tk.Frame(bar, bg=C_PANEL)
        nav.pack(side="left", padx=(18, 0))
        mk = dict(bg=C_PANEL, fg=C_INK2, font=FONT, bd=1, relief="solid",
                  highlightthickness=0, cursor="hand2", padx=7, pady=2)
        tk.Button(nav, text="◀", command=lambda: self.step(-1), **mk).pack(side="left")
        self.ent_idx = tk.Entry(nav, width=5, font=FONT_MONO, justify="center",
                                bd=1, relief="solid", bg="#FFFFFF")
        self.ent_idx.pack(side="left", padx=3)
        self.ent_idx.bind("<Return>", self._on_jump)
        tk.Label(nav, text="/", bg=C_PANEL, fg=C_INK3, font=FONT_S).pack(side="left")
        tk.Label(nav, text=str(len(self.names)), bg=C_PANEL, fg=C_INK3,
                 font=FONT_MONO).pack(side="left", padx=(2, 3))
        tk.Button(nav, text="▶", command=lambda: self.step(1), **mk).pack(side="left")
        tk.Button(nav, text="随机", command=self.random_frame,
                  **mk).pack(side="left", padx=(6, 0))

        self.scale_nav = tk.Scale(bar, from_=0, to=len(self.names) - 1,
                                  orient="horizontal", showvalue=0, bg=C_PANEL,
                                  highlightthickness=0, bd=0, troughcolor="#E2E8F0",
                                  activebackground=C_BRAND, command=self._on_scale)
        self.scale_nav.pack(side="left", fill="x", expand=True, padx=14)

        tk.Label(bar, text="缩放", bg=C_PANEL, fg=C_INK3,
                 font=FONT_S).pack(side="right", padx=(6, 2))
        zb = ttk.Combobox(bar, textvariable=self.var_zoom, width=6,
                          state="readonly", font=FONT_S,
                          values=["适应", "4×", "6×", "8×", "10×", "12×"])
        zb.pack(side="right", padx=(0, 10))
        zb.bind("<<ComboboxSelected>>", self._on_zoom)

        self.lbl_frame = tk.Label(bar, text="", bg=C_PANEL, fg=C_INK3, font=FONT_MONO)
        self.lbl_frame.pack(side="right", padx=10)

        # ---------- 主体 ----------
        body = tk.Frame(self, bg=C_BG)
        body.pack(fill="both", expand=True, padx=8, pady=8)

        left = tk.Frame(body, bg=C_PANEL, width=W_LEFT,
                        highlightthickness=1, highlightbackground=C_LINE)
        left.pack(side="left", fill="y")
        left.pack_propagate(False)

        # 右上：四格
        right = tk.Frame(body, bg=C_BG)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))
        for r in (0, 1):
            right.rowconfigure(r, weight=1, uniform="cell")
        for c in (0, 1):
            right.columnconfigure(c, weight=1, uniform="cell")

        self.cells = {}
        specs = [(0, "①", "#64748B"), (1, "②", C_BRAND),
                 (2, "③", "#0891B2"), (3, "④", "#7C3AED")]
        for no, mark, color in specs:
            cell = VarCell(right, no, mark + " 未选择", color, self.lib,
                           self._toggle_cell_panel)
            r, c = divmod(no, 2)
            pad = (0 if c == 0 else 5, 0 if r == 0 else 5)
            cell.grid(row=r, column=c, sticky="nsew",
                      padx=(pad[0], 5 - pad[0]), pady=(pad[1], 5 - pad[1]))
            self.cells[no] = cell

        self._build_left(left)
        self.bind("<Configure>", self._on_resize)

    # ---------------------------------------------------------------- 左栏
    def _build_left(self, left):
        # 上下分栏：上=函数（约 60%），下=变量分页（约 40%）
        pw = tk.PanedWindow(left, orient="vertical", bg=C_LINE,
                            sashwidth=5, bd=0, sashrelief="flat")
        pw.pack(fill="both", expand=True)

        top = tk.Frame(pw, bg=C_PANEL)
        bottom = tk.Frame(pw, bg=C_PANEL)
        pw.add(top, minsize=180, stretch="always")
        pw.add(bottom, minsize=160, stretch="always")

        self._build_functions(top)
        self._build_variables(bottom)

    def _build_functions(self, parent):
        head = tk.Frame(parent, bg=C_PANEL)
        head.pack(fill="x", padx=10, pady=(9, 2))
        tk.Label(head, text="开放函数", bg=C_PANEL, fg=C_INK,
                 font=FONT_B).pack(side="left")
        tk.Label(head, text=str(len(self.lib.function_list())),
                 bg="#F1F5F9", fg=C_INK3, font=FONT_S).pack(side="left", padx=6)
        tk.Label(parent, text="点击函数 = 运行一次；参数里选择输入/输出变量",
                 bg=C_PANEL, fg=C_INK3, font=FONT_S).pack(anchor="w", padx=10)

        tk.Frame(parent, bg=C_LINE, height=1).pack(fill="x", pady=(5, 0))

        wrap = tk.Frame(parent, bg=C_PANEL)
        wrap.pack(fill="both", expand=True)

        self.fn_canvas = tk.Canvas(wrap, bg=C_PANEL, highlightthickness=0)
        vsb = ttk.Scrollbar(wrap, orient="vertical", command=self.fn_canvas.yview)
        self.fn_canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        self.fn_canvas.pack(side="left", fill="both", expand=True)

        inner = tk.Frame(self.fn_canvas, bg=C_PANEL)
        self.fn_canvas.create_window((0, 0), window=inner, anchor="nw",
                                     width=W_LEFT - 20)
        inner.bind("<Configure>", lambda e: self.fn_canvas.configure(
            scrollregion=self.fn_canvas.bbox("all")))
        self.fn_canvas.bind("<MouseWheel>", lambda e: self.fn_canvas.yview_scroll(
            int(-e.delta / 120), "units"))
        inner.bind("<MouseWheel>", lambda e: self.fn_canvas.yview_scroll(
            int(-e.delta / 120), "units"))

        self.fn_blocks = {}
        for i, f in enumerate(self.lib.function_list(), 1):
            self._make_func_block(inner, i, f)

        # 运行结果反馈条：放在函数区底部，滚动区之外，始终可见。
        # 没有它的话，"点了函数到底跑没跑"只能靠看变量值去猜。
        tk.Frame(parent, bg=C_LINE, height=1).pack(fill="x", side="bottom")
        self.lbl_func_status = tk.Label(parent, text=u"尚未运行任何函数",
                                        bg=C_PANEL, fg=C_INK3, font=FONT_S,
                                        anchor="w")
        self.lbl_func_status.pack(fill="x", side="bottom", padx=10, pady=4)

    def _make_func_block(self, parent, num, f):
        box = tk.Frame(parent, bg=C_PANEL)
        box.pack(fill="x", padx=7, pady=(5, 0))

        row = tk.Frame(box, bg=C_PANEL, cursor="hand2",
                       highlightthickness=1, highlightbackground=C_PANEL)
        row.pack(fill="x")
        badge = tk.Label(row, text=str(num), bg="#CBD5E1", fg="#FFFFFF",
                         font=("Microsoft YaHei UI", 7, "bold"), width=2)
        badge.pack(side="left", padx=(4, 6), pady=4)
        name = tk.Label(row, text=f.title, bg=C_PANEL, fg=C_INK2,
                        font=FONT_MONO, anchor="w")
        name.pack(side="left", fill="x", expand=True)

        pbox = tk.Frame(box, bg=C_PANEL)

        tk.Label(pbox, text=f.desc, bg=C_PANEL, fg=C_INK3, font=FONT_S,
                 anchor="w", justify="left",
                 wraplength=W_LEFT - 48).pack(fill="x", padx=(24, 6), pady=(3, 3))

        # 每个参数一个变量选择器
        rows = {}
        for p in f.params:
            if p.direction == "size":
                lbl = tk.Label(pbox, text="%s ← 由图像变量推导" % p.name,
                               bg=C_PANEL, fg=C_INK3, font=FONT_S, anchor="w")
                lbl.pack(fill="x", padx=(24, 6))
                rows[p.name] = ("label", lbl)
                continue

            r = tk.Frame(pbox, bg=C_PANEL)
            r.pack(fill="x", padx=(24, 6), pady=1)
            tk.Label(r, text=p.name, bg=C_PANEL, fg=C_INK2, font=FONT_S,
                     width=8, anchor="w").pack(side="left")
            # 方向徽章。inout 单独一种颜色/文字，别让它看起来像纯输出。
            DIR_STYLE = {
                "in":    (u"输入",       "#EFF6FF", "#1D4ED8"),
                "out":   (u"输出",       "#ECFDF5", "#047857"),
                "inout": (u"输入·就地改", "#F5F3FF", "#6D28D9"),
                "value": (u"数值",       "#FEF3C7", "#B45309"),
            }
            dtxt, dbg, dfg = DIR_STYLE.get(p.direction, (p.direction, C_PANEL, C_INK3))
            tk.Label(r, text=dtxt, bg=dbg, fg=dfg,
                     font=("Microsoft YaHei UI", 7), padx=3).pack(side="left", padx=(0, 4))

            if p.direction == "value":
                ent = tk.Entry(r, width=6, font=FONT_MONO, justify="center",
                               bd=1, relief="solid")
                ent.pack(side="right")
                ent.insert(0, str(self.bindings[f.key].get(p.name, 0)))
                ent.bind("<KeyRelease>", lambda e, k=f.key, pn=p.name, w=ent:
                         self._on_value_edit(k, pn, w))
                rows[p.name] = ("entry", ent)
            else:
                cb = ttk.Combobox(r, width=19, state="readonly", font=FONT_S,
                                  values=self._var_choices(p.vtype, p.direction))
                cb.pack(side="right")
                cur = self.bindings[f.key].get(p.name)
                self._set_combo(cb, p.vtype, cur, p.direction)
                cb.bind("<<ComboboxSelected>>",
                        lambda e, k=f.key, pn=p.name, c=cb: self._on_bind(k, pn, c))
                rows[p.name] = ("combo", cb)

        err_lbl = tk.Label(pbox, text="", bg=C_PANEL, fg=C_ERR, font=FONT_S,
                           anchor="w", justify="left", wraplength=W_LEFT - 48)
        err_lbl.pack(fill="x", padx=(24, 6), pady=(2, 4))

        self.fn_blocks[f.key] = {
            "spec": f, "row": row, "badge": badge, "name": name,
            "pbox": pbox, "ctrls": rows, "err": err_lbl, "open": False,
        }

        for w in (row, badge, name):
            w.bind("<Button-1>", lambda e, k=f.key: self.run_function(k))

    def _var_choices(self, vtype, direction=None):
        """
        某个类型下可选的变量。

        **自动排除类型不符的变量** —— 这是硬要求，不是可选优化：
        下拉框里出现错误类型，用户迟早会选到；而跨语言传错类型的后果
        通常是崩溃，且崩溃位置离出错点很远，极难查。

        两道筛选：
            ① vtype 必须完全相同（不做隐式转换）
            ② 方向为 out 时，排除不可写的变量

        类型名也标在选项后面，让"为什么这个变量在这里/不在这里"一眼可见。
        """
        out = ["（不使用）"]
        for v in self.lib.variable_list():
            if v.vtype != vtype:
                continue
            if direction in ("out", "inout") and not v.writable:
                continue
            mark = "" if v.origin == "vision" else "  〔仅验证台〕"
            out.append(v.title + mark)
        return out

    def _set_combo(self, cb, vtype, var_key, direction=None):
        if not var_key:
            cb.current(0)
            return
        v = self.lib.variable(var_key)
        if v is None:
            cb.current(0)
            return
        mark = "" if v.origin == "vision" else "  〔仅验证台〕"
        want = v.title + mark
        vals = list(cb["values"])
        cb.current(vals.index(want) if want in vals else 0)

    def _combo_to_key(self, cb, vtype, direction=None):
        """
        把下拉框的显示文字还原成变量 key。

        解析时用**和生成时相同的筛选条件**（vtype + direction），
        否则"列表里没有的变量"仍可能被解析出来，绕过类型检查。
        两边条件必须一致 —— 这种"生成与解析不对称"是很容易漏的 bug。
        """
        idx = cb.current()
        if idx <= 0:
            return None
        text = str(cb.get())
        for v in self.lib.variable_list():
            if v.vtype != vtype:
                continue
            if direction in ("out", "inout") and not v.writable:
                continue
            mark = "" if v.origin == "vision" else "  〔仅验证台〕"
            if v.title + mark == text:
                return v.key
        return None

    # ---------------------------------------------------------------- 变量分页
    def _build_variables(self, parent):
        head = tk.Frame(parent, bg=C_PANEL)
        head.pack(fill="x", padx=10, pady=(7, 2))
        tk.Label(head, text="开放变量", bg=C_PANEL, fg=C_INK,
                 font=FONT_B).pack(side="left")
        tk.Label(head, text=str(len(self.lib.variable_list())),
                 bg="#F1F5F9", fg=C_INK3, font=FONT_S).pack(side="left", padx=6)

        nb = ttk.Notebook(parent)
        nb.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        # 分页定义：(页名, 收录哪些类型)
        #
        # 用一个**类型集合**而不是单个类型，是因为"坐标"这一页要同时放
        #   坐标点数组（pointarr）  和   单个坐标点（point）
        # 最初只写了 pointarr，结果 vision_edge_left_start / right_start
        # （单个坐标点）**一页都进不去**，在左栏完全找不到 —— 而它们正是
        # find_jump 的输出、find_edge 的输入，缺了它们整条链路都摸不着。
        pages = [
            ("图像", (clib.T_U8ARR,)),
            ("坐标", (clib.T_POINTARR, clib.T_POINT)),
            ("数值", (clib.T_I16,)),
        ]
        for title, vtypes in pages:
            vs = [v for v in self.lib.variable_list() if v.vtype in vtypes]
            frame = tk.Frame(nb, bg=C_PANEL)
            nb.add(frame, text="%s %d" % (title, len(vs)))

            wrap = tk.Frame(frame, bg=C_PANEL)
            wrap.pack(fill="both", expand=True)

            cv = tk.Canvas(wrap, bg=C_PANEL, highlightthickness=0)
            sb = ttk.Scrollbar(wrap, orient="vertical", command=cv.yview)
            cv.configure(yscrollcommand=sb.set)
            sb.pack(side="right", fill="y")
            cv.pack(side="left", fill="both", expand=True)

            inner = tk.Frame(cv, bg=C_PANEL)
            cv.create_window((0, 0), window=inner, anchor="nw", width=W_LEFT - 46)
            inner.bind("<Configure>",
                       lambda e, c=cv: c.configure(scrollregion=c.bbox("all")))
            cv.bind("<MouseWheel>",
                    lambda e, c=cv: c.yview_scroll(int(-e.delta / 120), "units"))

            if not vs:
                tk.Label(inner, text=u"（无）", bg=C_PANEL, fg=C_INK3,
                         font=FONT_S).pack(anchor="w", padx=6, pady=6)
                continue

            for v in vs:
                self._make_var_row(inner, v)

    def _make_var_row(self, parent, v):
        row = tk.Frame(parent, bg=C_PANEL)
        row.pack(fill="x", padx=4, pady=1)

        title = tk.Label(row, text=v.title, bg=C_PANEL, fg=C_INK2,
                         font=FONT_MONO, anchor="w")
        title.pack(side="left")

        # 值显示
        val_lbl = tk.Label(row, text="—", bg=C_PANEL, fg=C_INK3, font=FONT_S,
                           anchor="e", width=12)
        val_lbl.pack(side="right")

        # 来源标记
        if v.origin != "vision":
            tk.Label(row, text="仅验证台", bg="#FEF3C7", fg="#B45309",
                     font=("Microsoft YaHei UI", 7), padx=3).pack(side="right", padx=4)

        # 点击变量行 = 打开**详情面板**，显示它的具体内容。
        #
        # 注意这里点击**不会**改动右侧四格的显示内容 ——
        # 那是之前踩过的坑（点左栏把变量塞进格①），已明确移除。
        # 详情用独立窗口，看完就关，不占左栏版面，也不干扰右侧。
        for w in (row, title, val_lbl):
            w.bind("<Button-1>", lambda e, vv=v: self.show_var_detail(vv))
            w.configure(cursor="hand2")

        # 悬停时给点视觉反馈，让人知道这行是可点的
        def on_enter(_e, ww=row):
            ww.configure(bg=C_BRAND_BG)

        def on_leave(_e, ww=row):
            ww.configure(bg=C_PANEL)

        for w in (row, title, val_lbl):
            w.bind("<Enter>", on_enter, add="+")
            w.bind("<Leave>", on_leave, add="+")

        self.var_rows = getattr(self, "var_rows", {})
        self.var_rows[v.key] = val_lbl

    def _refresh_rule_defaults(self):
        """
        换帧后重算"依赖当前帧尺寸"的默认值（如 y 默认 h-2）。

        为什么不能只在初始化时算一次：
            `_default_bindings()` 在 __init__ 里执行时还没载入任何帧，
            self.h 是 0，`h-2` 会算成 0 —— find_jump 拿 y=0 去扫，
            找到的是顶行，结果完全没有意义。实测就是这个现象。

        只更新**用户没动过**的项：
            如果当前绑定值仍等于上次自动算出的值，说明用户没改，可以安全更新；
            否则保留用户的手动输入，不能因为换了一张图就把人家填的数冲掉。
        """
        for f in self.lib.function_list():
            for p in f.params:
                if p.direction != "value" or not p.default_rule:
                    continue
                key = (f.key, p.name)
                old_auto = self._auto_defaults.get(key)
                cur = self.bindings[f.key].get(p.name)

                if old_auto is not None and cur != old_auto:
                    continue            # 用户改过，不动

                newv = self._default_value(p)
                self.bindings[f.key][p.name] = newv
                self._auto_defaults[key] = newv

                # 同步输入框显示
                blk = self.fn_blocks.get(f.key)
                if blk:
                    ctl = blk["ctrls"].get(p.name)
                    if ctl and ctl[0] == "entry":
                        ctl[1].delete(0, "end")
                        ctl[1].insert(0, str(newv))

    # ---------------------------------------------------------------- 变量详情
    def show_var_detail(self, v):
        """打开（或复用）某个变量的详情面板。"""
        if not hasattr(self, "detail_panels"):
            self.detail_panels = {}

        old = self.detail_panels.get(v.key)
        if old is not None:
            alive = False
            try:
                alive = bool(old.winfo_exists())
            except Exception:
                alive = False

            if alive:
                # 已经开着就刷新内容并提到前面，不重复开窗
                old.refresh()
                old.lift()
                old.focus_set()
                return

            # 字典里还留着，但窗口已经不存在了 —— 清掉，往下走新建。
            # 这种"字典与实际状态不一致"的情况在手工 destroy、异常销毁时会出现，
            # 这里做一次兜底，避免点变量完全没反应。
            self.detail_panels.pop(v.key, None)

        panel = VarDetailPanel(self, self.lib, v)
        self.detail_panels[v.key] = panel

        # 清理时机很关键。
        #
        # 不能用 bind("<Destroy>")：<Destroy> 在**每个子控件**销毁时都会触发，
        # 而且触发时控件可能已经无效。实测表现为"第二次点同一个变量时，
        # 刚建好的面板立刻被从字典里删掉"，于是复用逻辑失效（p2 变成 None）。
        #
        # 改成在面板自己的关闭入口里回调，时机确定、只触发一次。
        panel.on_close = lambda k=v.key: self.detail_panels.pop(k, None)

        # ---------------------------------------------------------------- 运行与参数交互
    def run_function(self, key):
        """
        点左侧函数 = **运行一次**这个函数。

        与"选中"的区别：
            选中只展开参数区，不产生任何效果；
            运行会真的调一次 C 函数，结果写进它绑定的变量，然后刷新四格。

        运行后参数区保持展开 —— 运行前改绑定、运行后再点一次，是常用节奏。
        """
        self.cur_func = key
        self._highlight_function(key)
        self.run_current()

        f = self.lib.function(key)
        blk = self.fn_blocks.get(key)
        if f and blk:
            if blk["err"].cget("text"):
                self.lbl_func_status.configure(
                    text=u"✗ %s 未运行（参数有问题）" % f.title, fg=C_ERR)
            else:
                msg = u"✓ 已运行 %s  %.2f ms" % (f.title, self.last_cost_ms)
                # 有些函数"跑成功了但没产出"，不能一律标绿勾，
                # 否则用户会以为拿到了结果。
                if f.key == "vision_find_jump" and (u"未找到" in self.last_status):
                    msg = u"⚠ %s 跑完了但没找到点  %.2f ms" % (f.title, self.last_cost_ms)

                # 无参版读的是**整幅** vision_gray（188x120），而图库帧只有 70x51，
                # 其余字节是 0。这会让阈值明显低于带参版。
                # 不解释清楚的话，用户会以为算法算错了。
                if key == "vision_otsu_threshold_default":
                    if self.w * self.h != self.lib.pixels:
                        msg += (u"   ⚠ 读整幅 %d×%d，当前帧仅 %d×%d，"
                                u"其余 %d 字节为 0，故与带参版不同"
                                % (self.lib.width, self.lib.height,
                                   self.w, self.h,
                                   self.lib.pixels - self.w * self.h))
                self.lbl_func_status.configure(text=msg, fg=C_OK)

    def select_function(self, key):
        """只展开参数区，不运行。保留此入口供加帧等场景使用。"""
        self.cur_func = key
        self._highlight_function(key)

    def _highlight_function(self, key):
        """视觉高亮 + 参数区展开/收起，不运行。"""
        for k, b in self.fn_blocks.items():
            on = (k == key)
            b["row"].configure(highlightbackground=C_BRAND if on else C_PANEL,
                               bg=C_BRAND_BG if on else C_PANEL)
            for w in (b["row"], b["badge"], b["name"]):
                w.configure(bg=C_BRAND_BG if on else C_PANEL)
            b["badge"].configure(bg=C_BRAND if on else "#CBD5E1")
            b["name"].configure(
                fg=C_INK if on else C_INK2,
                font=(FONT_MONO[0], FONT_MONO[1], "bold") if on else FONT_MONO)
            if on:
                b["pbox"].pack(fill="x", after=b["row"])
                b["open"] = True
            else:
                b["pbox"].pack_forget()
                b["open"] = False

    def _on_bind(self, func_key, pname, combo):
        """参数下拉框改变：做类型检查，通过则更新绑定。"""
        f = self.lib.function(func_key)
        p = next(x for x in f.params if x.name == pname)
        key = self._combo_to_key(combo, p.vtype, p.direction)

        if key is not None:
            ok, why = self.lib.check_assign(key, p)
            if not ok:
                self.fn_blocks[func_key]["err"].configure(text=u"✗ " + why)
                messagebox.showwarning(u"类型不匹配", why, parent=self)
                self._set_combo(combo, p.vtype,
                                self.bindings[func_key].get(pname), p.direction)
                return

        self.bindings[func_key][pname] = key
        self.fn_blocks[func_key]["err"].configure(text="")

    def _on_value_edit(self, func_key, pname, entry):
        """数值输入框改变：检查整数与 uint8 范围。"""
        txt = entry.get().strip()
        try:
            v = int(txt)
        except ValueError:
            self.fn_blocks[func_key]["err"].configure(text=u"✗ 必须是整数")
            return
        if not (0 <= v <= 255):
            self.fn_blocks[func_key]["err"].configure(
                text=u"✗ 超出 uint8 范围 0~255（当前 %d）" % v)
            return
        self.fn_blocks[func_key]["err"].configure(text="")
        self.bindings[func_key][pname] = v

    # ---------------------------------------------------------------- 格下拉面板
    def _toggle_cell_panel(self, no):
        """点某格的「显示变量」按钮：开/关该格的下拉面板。"""
        was_open = no in self.panels
        for k in list(self.panels.keys()):
            self._close_panel(k)
        if was_open:
            return
        panel = VarDropPanel(
            self.cells[no].mbtn, self.lib, no,
            self.cell_vars.get(no, []),
            self._on_panel_change,
            self._on_panel_closed)
        self.panels[no] = panel

    def _close_panel(self, no):
        p = self.panels.pop(no, None)
        if p is not None:
            p.close()

    def _on_panel_closed(self, no):
        self.panels.pop(no, None)

    def _on_panel_change(self, key):
        """
        面板里某个勾选项变化。

        从**面板的 BooleanVar** 收集选中集合（面板是唯一编辑入口），
        同步到 cell_vars，再重画该格。
        """
        no = None
        for n, p in self.panels.items():
            try:
                if p.winfo_exists():
                    no = n
                    break
            except Exception:
                continue
        if no is None:
            return
        panel = self.panels[no]

        keys = [k for k, var in panel.vars.items() if var.get()]

        # 一格只能一张图作底：保留最后勾的那张
        arrs = [k for k in keys
                if self.lib.variable(k) and
                self.lib.variable(k).vtype == clib.T_U8ARR]
        if len(arrs) > 1:
            keep = key if key in arrs else arrs[-1]
            for k in arrs:
                if k != keep:
                    panel.vars[k].set(False)
            keys = [k for k in keys if k not in arrs or k == keep]

        self.cell_vars[no] = keys
        self._update_cell_button(no)
        self.refresh_cells()

    def _update_cell_button(self, no):
        """按钮上显示当前选择摘要。"""
        cell = self.cells[no]
        keys = self.cell_vars.get(no, [])
        if not keys:
            cell.mbtn.configure(text=u"显示变量 ▾", fg=C_INK3, bg=C_PANEL)
            return
        names = [self.lib.variable(k).title for k in keys if self.lib.variable(k)]
        txt = names[0] if len(names) == 1 else u"%s +%d" % (names[0], len(names) - 1)
        cell.mbtn.configure(text=txt + u" ▾", fg=C_BRAND, bg=C_BRAND_BG)

    # ---------------------------------------------------------------- 执行
    def run_current(self):
        if self.cur_func is None or self.gray is None:
            return

        f = self.lib.function(self.cur_func)
        binds = dict(self.bindings[self.cur_func])

        # 数值参数用界面输入的最新值
        for p in f.params:
            if p.direction == "value":
                blk = self.fn_blocks[self.cur_func]
                ctl = blk["ctrls"].get(p.name)
                if ctl and ctl[0] == "entry":
                    try:
                        binds[p.name] = int(ctl[1].get())
                    except ValueError:
                        pass

        t0 = time.perf_counter()
        try:
            ret, extra = self.lib.call(self.cur_func, binds)
            err = None
        except clib.BindError as exc:
            ret, extra, err = None, None, str(exc)
        except Exception as exc:
            ret, extra, err = None, None, "%s: %s" % (type(exc).__name__, exc)
        self.last_cost_ms = (time.perf_counter() - t0) * 1000.0

        blk = self.fn_blocks[self.cur_func]
        if err:
            blk["err"].configure(text=u"✗ " + err)
            self.last_status = err
        else:
            blk["err"].configure(text="")
            if self.cur_func == "vision_init":
                self.last_status = u"vision_init 完成（点数组已复位）"
            elif self.cur_func == "vision_otsu_threshold":
                note = ""
                if ret == self.lib.THR_SAFE_DARK:
                    note = u"  ← 参数无效，返回安全值（全判黑）"
                self.last_status = u"vision_otsu_threshold 返回 %s%s" % (ret, note)
            elif self.cur_func == "vision_binarize":
                self.last_status = (u"vision_binarize 返回 %s" % ret
                                    if ret == self.lib.ERR_OK
                                    else u"vision_binarize 返回 %s（参数无效，未写入）" % ret)

            elif self.cur_func == "vision_open_3x3":
                # 没有这个分支时，last_status 会保留上一次的结果 ——
                # 实测点了 open_3x3，状态栏还显示"vision_binarize 返回 0"，
                # 看起来像是 binarize 又被跑了一遍。
                if ret == self.lib.ERR_OK:
                    self.last_status = u"vision_open_3x3 完成（就地修改了绑定变量）"
                else:
                    self.last_status = (u"vision_open_3x3 返回 %s（参数无效，未修改）"
                                        % ret)

            elif self.cur_func == "vision_find_jump":
                # 返回 (-1,-1) 不是"运行成功但没输出"，而是**真的没找到**。
                # 之前状态栏只显示"✓ 已运行"，用户完全看不出为什么没有坐标，
                # 这正是"操作成功但结果为空"的误导。
                if ret == (-1, -1):
                    self.last_status = (u"vision_find_jump 未找到边缘点 (-1,-1)。"
                                        u"常见原因：vision_bin 是空的（需先运行 vision_binarize），"
                                        u"或该行中间像素是黑")
                else:
                    self.last_status = u"vision_find_jump 找到边缘点 (%d, %d)" % ret

            elif self.cur_func == "vision_find_edge":
                if ret <= 1:
                    self.last_status = (u"vision_find_edge 只得到 %s 个点。"
                                        u"起始点周围没有二值图边缘，"
                                        u"检查 vision_bin 是否已生成、起始点是否在边界上" % ret)
                else:
                    self.last_status = u"vision_find_edge 走完 %s 个点" % ret

        self.refresh_cells()
        self.refresh_var_values()

    # ---------------------------------------------------------------- 刷新显示
    def _zoom(self):
        if not self.zoom_fit:
            return self.zoom_fixed
        aw, ah = self.cells[0].area_size()
        k = min((aw - 16) // max(1, self.w), (ah - 16) // max(1, self.h))
        return max(1, int(k))

    def refresh_cells(self):
        if self.gray is None:
            return
        k = self._zoom()
        for no, cell in self.cells.items():
            keys = self.cell_vars.get(no, [])
            layers = self._collect_layers(keys)
            cell.render(self.w, self.h, k, layers)

            # 标题：用固定的格号前缀，不要从当前标题里取字符
            mark = CELL_MARKS[no]
            if keys:
                names = [self.lib.variable(x).title for x in keys
                         if self.lib.variable(x)]
                cell.title_lbl.configure(text=mark + u" " + u" · ".join(names))
            else:
                cell.title_lbl.configure(text=mark + u" 未选择")

    def _collect_layers(self, keys):
        """把变量 key 列表转成绘制层。顺序：图像 -> 坐标 -> 数值。"""
        imgs, pts, scals = [], [], []

        for key in keys:
            v = self.lib.variable(key)
            if v is None:
                continue
            try:
                if v.vtype == clib.T_U8ARR:
                    imgs.append(("image", self.lib.read(key)))
                elif v.vtype == clib.T_POINTARR:
                    raw = self.lib.read(key)
                    valid = [(x, y) for (x, y) in raw if x >= 0 and y >= 0]
                    pts.append(("points", (valid, v.color or (255, 255, 255))))
                elif v.vtype == clib.T_I16:
                    scals.append(("scalar", (v.title, self.lib.read(key))))
            except Exception:
                continue

        return imgs + pts + scals

    def refresh_var_values(self):
        """刷新左侧变量列表里显示的值。"""
        for key, lbl in getattr(self, "var_rows", {}).items():
            v = self.lib.variable(key)
            if v is None:
                continue
            try:
                # 每种类型都要有明确分支。
                #
                # 原来只有 i16 / pointarr / 「其它按图像数组统计」三条，
                # 于是 T_POINT（单个坐标点）掉进了"其它"分支，
                # 被当作图像数组数非零个数 —— (4,49) 有两个非零分量，
                # 摘要就显示成"2 非零"，完全牛头不对马嘴。
                if v.vtype == clib.T_I16:
                    txt = str(self.lib.read(key))
                elif v.vtype == clib.T_POINT:
                    x, y = self.lib.read(key)
                    txt = u"(%d, %d)" % (x, y)
                elif v.vtype == clib.T_POINTARR:
                    raw = self.lib.read(key)
                    valid = sum(1 for (x, y) in raw if x >= 0 and y >= 0)
                    txt = u"%d 点" % valid
                elif v.vtype == clib.T_U8ARR:
                    data = self.lib.read(key)
                    nz = sum(1 for x in data[:self.w * self.h] if x)
                    txt = u"%d 非零" % nz
                else:
                    # 未知类型：如实说明，不要瞎猜一种统计方式
                    txt = u"?"
            except Exception:
                txt = u"—"
            lbl.configure(text=txt)

    # ---------------------------------------------------------------- 帧操作
    def _bind_keys(self):
        self.bind("<Left>", lambda e: self.step(-1))
        self.bind("<Right>", lambda e: self.step(1))
        self.bind("<r>", lambda e: self.random_frame())
        self.bind("<R>", lambda e: self.random_frame())
        self.bind("<Home>", lambda e: self.goto(0))
        self.bind("<End>", lambda e: self.goto(len(self.names) - 1))

    def _on_resize(self, event):
        if event.widget is not self:
            return
        if self._resize_job:
            self.after_cancel(self._resize_job)
        self._resize_job = self.after(120, lambda: self.refresh_cells())

    def _on_zoom(self, _e=None):
        v = self.var_zoom.get()
        if v == "适应":
            self.zoom_fit = True
        else:
            self.zoom_fit = False
            self.zoom_fixed = int(v.replace("×", ""))
        self.refresh_cells()

    def _on_jump(self, _e=None):
        try:
            n = int(self.ent_idx.get())
        except ValueError:
            return
        self.goto(n - 1)
        self.focus_set()

    def _on_scale(self, val):
        n = int(float(val))
        if n != self.idx:
            self.goto(n)

    def step(self, d):
        self.goto(self.idx + d)

    def random_frame(self):
        import random
        self.goto(random.randrange(len(self.names)))

    def goto(self, i):
        i = max(0, min(len(self.names) - 1, i))
        if i == self.idx and self.gray is not None:
            return
        self.load_frame(i)

    def load_frame(self, i):
        i = max(0, min(len(self.names) - 1, i))
        try:
            if i in self.frame_cache:
                w, h, gray, name = self.frame_cache[i]
            else:
                w, h, gray, name = vlib.load_frame(i, self.names)
                if len(self.frame_cache) > 300:
                    self.frame_cache.clear()
                self.frame_cache[i] = (w, h, gray, name)
        except Exception as exc:
            messagebox.showerror("读图失败", str(exc))
            return

        self.idx, self.w, self.h = i, w, h
        self.gray = gray
        self.fname = name

        self.ent_idx.delete(0, "end")
        self.ent_idx.insert(0, str(i + 1))
        self.scale_nav.set(i)
        self.lbl_frame.configure(text="#%d  %s" % (i + 1, name))

        # 把新图装进 vision_gray（并记录有效尺寸，用于推导 w/h）
        try:
            # 先调一次 vision_init，模拟固件上电初始化。
            #
            # 不调会怎样：点数组在 .bss，启动时被 C 库清零 -> 每点都是 (0,0)，
            # 而 (0,0) 是**合法坐标**，于是"没有边界"会被显示成
            # "128 个点全在图像左上角"。这正是 vision.h 里警告过的坑。
            if not getattr(self, "_inited_once", False):
                self.lib.call("vision_init", {})
                self._inited_once = True

            # 写入**完整**的 vision_gray，不足部分补 0。
            #
            # 为什么不能只写 w*h 字节：缓冲区尾部会残留上一次写进去的数据。
            # 现在图库都是 70x51 所以尾部一直是 0，看着没问题；
            # 但一旦将来加入 188x120 的图、再切回 70x51，
            # 尾部就会残留上一帧的真实像素 —— 无参版的阈值会莫名其妙地变。
            # 每帧多写 19 KB 的代价可以忽略，换来的是**结果只取决于当前帧**。
            padded = bytearray(self.lib.pixels)
            nframe = min(len(gray), self.lib.pixels)
            padded[:nframe] = gray[:nframe]
            self.lib.write("vision_gray", padded)

            # 把**所有**图像变量的"有效内容尺寸"统一设成本帧尺寸。
            #
            # 这里曾经只写了 vision_gray 和 ui_bin 两个，**漏了 vision_bin**。
            # 后果非常隐蔽：
            #   vision_binarize 用的是 gray 的尺寸来写，所以输出看起来完全正常；
            #   vision_open_3x3 用的却是 bin 变量自己的尺寸 ——
            #   vision_bin 还停在默认的 188x120，于是按 188 宽切行，
            #   而实际数据只有 70 宽，读到的是错位的行。
            #   结果：开运算后整幅图碎成几块（顶部碎片 + 底部金字塔形），
            #   白像素从 1877 掉到 400 多，看起来像算法彻底错了。
            #
            # 教训：**这类"每个变量各自记一份尺寸"的设计，一定要成对维护。**
            # 漏一个不会报错，只会静默算错。改成遍历所有图像变量，
            # 以后新增图像变量也不会再漏。
            for _v in self.lib.variable_list():
                if _v.vtype == clib.T_U8ARR:
                    self.lib.set_image_size(_v.key, w, h)

            # 把**派生**的图像变量清空。
            #
            # 为什么必须清：视觉算法是有先后依赖的 ——
            #   vision_gray（原始）-> vision_bin（二值化）-> 边缘点
            # 换帧时只有 vision_gray 被写入，vision_bin 还留着**上一帧**的结果。
            # 如果此时直接点 vision_find_jump，它会基于旧二值图找点，
            # 得到的是上一帧的坐标，而界面上看不出任何异常 ——
            # 这是最危险的一类错误：结果有值、看着正常、但是错的。
            #
            # 清空而不是"自动重新二值化"：自动重跑会隐藏依赖关系，
            # 使用者会以为自己没操作也能拿到正确结果。
            # 清空之后 find_jump 返回 (-1,-1)，状态栏会提示"需先运行 vision_binarize" ——
            # 让依赖关系显式暴露，比悄悄替他做完更诚实。
            blank = bytearray(self.lib.pixels)
            for _v in self.lib.variable_list():
                if _v.vtype == clib.T_U8ARR and _v.key != "vision_gray":
                    self.lib.write(_v.key, blank)
        except Exception as exc:
            messagebox.showerror("写入 vision_gray 失败", str(exc))
            return

        self._refresh_rule_defaults()

        self.refresh_cells()
        self.refresh_var_values()
        self.run_current()


def main():
    enable_dpi_awareness()
    app = VisionLab()
    if app.winfo_exists():
        app.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
