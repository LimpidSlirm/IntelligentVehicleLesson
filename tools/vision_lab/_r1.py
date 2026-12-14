# -*- coding: utf-8 -*-
import io

p = 'vision_lab.py'
s = io.open(p, encoding='utf-8').read()

# ---------- 1) find_jump / find_edge 的结果要有明确提示 ----------
old = '''            elif self.cur_func == "vision_binarize":
                self.last_status = (u"vision_binarize 返回 %s" % ret
                                    if ret == self.lib.ERR_OK
                                    else u"vision_binarize 返回 %s（参数无效，未写入）" % ret)'''

new = '''            elif self.cur_func == "vision_binarize":
                self.last_status = (u"vision_binarize 返回 %s" % ret
                                    if ret == self.lib.ERR_OK
                                    else u"vision_binarize 返回 %s（参数无效，未写入）" % ret)

            elif self.cur_func == "vision_find_jump":
                # 返回 (-1,-1) 不是"运行成功但没输出"，而是**真的没找到**。
                # 之前状态栏只显示"✓ 已运行"，用户完全看不出为什么没有坐标，
                # 这是典型的"操作成功但结果为空"误导。
                if ret == (-1, -1):
                    self.last_status = (u"vision_find_jump 未找到边缘点 (-1,-1)。"
                                        u"常见原因：vision_bin 是空的（先运行 vision_binarize），"
                                        u"或 y 行的中间像素是黑")
                else:
                    self.last_status = u"vision_find_jump 找到边缘点 (%d, %d)" % ret

            elif self.cur_func == "vision_find_edge":
                if ret <= 1:
                    self.last_status = (u"vision_find_edge 只得到 %s 个点。"
                                        u"起始点周围没有二值图边缘，"
                                        u"检查 vision_bin 是否已生成、起始点是否在边界上" % ret)
                else:
                    self.last_status = u"vision_find_edge 走完 %s 个点" % ret'''

assert old in s
s = s.replace(old, new)

# ---------- 2) run_function 的反馈条也要区分"成功"与"无结果" ----------
old2 = '''                else:
                    msg = u"\\u2713 已运行 %s  %.2f ms" % (f.title, self.last_cost_ms)'''

old2 = '''                    msg = u"✓ 已运行 %s  %.2f ms" % (f.title, self.last_cost_ms)'''
assert old2 in s

new2 = '''                    msg = u"✓ 已运行 %s  %.2f ms" % (f.title, self.last_cost_ms)
                    # 有些函数"跑成功了但没产出"，不能一律标绿勾，
                    # 否则用户会以为拿到了结果。
                    if f.key == "vision_find_jump" and self.last_status.find(u"未找到") >= 0:
                        msg = u"⚠ %s 跑完了但没找到点  %.2f ms" % (f.title, self.last_cost_ms)'''
s = s.replace(old2, new2)
io.open(p, 'w', encoding='utf-8').write(s)
print('状态栏提示已加')
