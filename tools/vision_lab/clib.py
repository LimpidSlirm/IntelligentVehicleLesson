# -*- coding: utf-8 -*-
"""
clib.py —— vision 模块的 Python 封装：变量池 + 函数注册表 + 类型检查

定位
    把 libvision.dll 包成两组东西：
      ① **变量池**：vision 模块开放的全局变量（图像 / 坐标数组 / 数值）
      ② **函数表**：vision 模块开放的函数，每个参数声明类型与方向

    界面靠这两张表自动生成控件，本文件不含任何算法。

类型系统
--------
每个变量和每个函数参数都归入下面四类之一，**同类才能互相赋值**：

    'u8arr'      uint8_t 数组（图像、二值图）
    'pointarr'   vision_point_struct 数组（每点 x,y）
    'i16'        int16_t 标量
    'u8'         uint8_t 标量（阈值、宽、高）

类型检查放在 assign 之前，不匹配**拒绝连接并说明原因**，
而不是让它跑起来算出乱数 —— 跨语言传错类型的后果通常是崩溃，
且崩溃位置离出错点很远，极难查。

变量来源
--------
'vision'  vision 模块的全局变量，读写都经 DLL
'ui'      界面自己的缓冲（如二值图输出）。**不在 vision 模块里**，
          界面上必须明确标注，避免误以为是固件里也有的东西。
"""

import ctypes
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DLL = os.path.join(BASE_DIR, "libvision.dll")

# ---------------------------------------------------------------- 类型
T_U8ARR = "u8arr"
T_POINTARR = "pointarr"
T_POINT = "point"          # 单个坐标点 (x, y)，用于起始点
T_I16 = "i16"
T_U8 = "u8"

TYPE_TITLE = {
    T_U8ARR: "uint8 数组",
    T_POINTARR: "坐标点数组",
    T_POINT: "单个坐标点",
    T_I16: "int16 标量",
    T_U8: "uint8 标量",
}


class VarSpec(object):
    """一个开放变量的描述。"""

    def __init__(self, key, title, vtype, origin, length, index=0,
                 writable=True, desc="", color=None):
        self.key = key
        self.title = title
        self.vtype = vtype
        self.origin = origin        # 'vision' | 'ui'
        self.length = length        # 元素个数（标量为 1）
        self.index = index          # 传入 DLL 的 which 编号
        self.writable = writable
        self.desc = desc
        self.color = color          # 坐标数组画点用的颜色 (r,g,b)

    @property
    def type_title(self):
        return TYPE_TITLE.get(self.vtype, self.vtype)


class ParamSpec(object):
    """
    一个函数参数的描述。

    dir:
        'in'    读该变量（函数不会改它）
        'out'   只写该变量（函数会填它，不读原值）
        'inout' 既读又改（就地修改，如开运算）
        'size'  该参数的数值由图像变量自动推导（w / h）
        'value' 由用户直接填数值

    'inout' 不是 'out' 的另一种叫法，而是语义上确实不同：
        把它标成 out，界面上就只有"输出"没有"输入"，
        使用者会以为这个函数不需要输入。
    """

    def __init__(self, name, vtype, direction, desc="", auto_from=None,
                 optional=False, default=None, default_rule=None):
        self.name = name
        self.vtype = vtype
        self.direction = direction
        self.desc = desc
        self.auto_from = auto_from      # 'w' 或 'h'，从输入图像推导
        # optional=True：允许不接。
        #   用于"函数返回值"这类参数 —— 只想看一眼、不想存起来的用法是合理的，
        #   强制必须接一个变量反而碍事。
        self.optional = optional
        # default      固定默认值
        # default_rule 依赖当前图像的默认值规则，目前支持 'h-1' / 'h-2'
        #
        # 为什么需要它：最初所有 value 参数都拿 var_thr（阈值）的值当默认，
        # 于是 y / is_left / thr 全是 119。find_jump 拿着 y=119 去扫 70 行的图，
        # 直接越界返回无效 —— 函数没错，是默认值荒谬。
        self.default = default
        self.default_rule = default_rule


class FuncSpec(object):
    """一个开放函数的描述。"""

    def __init__(self, key, title, desc, params, returns, image_input=None):
        self.key = key
        self.title = title
        self.desc = desc
        self.params = params
        self.returns = returns
        # 哪个参数是"主图像输入"，用于推导 w / h
        self.image_input = image_input


# ================================================================
# 变量池
# ================================================================
# vision 模块开放的 7 个变量 + 界面自己的 1 个输出缓冲。
#
# 界面缓冲放在最后并标注 origin='ui'：它不是固件里也有的东西，
# 但有它才能把 vision_binarize 的输出显示出来（vision 模块没有二值图数组）。
VISION_VARIABLES = [
    VarSpec("vision_gray", "vision_gray", T_U8ARR, "vision", 0,
            index=0, desc="灰度图，行优先，[0] 是顶行左端"),
    VarSpec("vision_edge_left", "vision_edge_left", T_POINTARR, "vision", 0,
            index=0, desc="左边界点列表 (x,y)",
            color=(255, 59, 48)),
    VarSpec("vision_edge_right", "vision_edge_right", T_POINTARR, "vision", 0,
            index=1, desc="右边界点列表 (x,y)",
            color=(52, 199, 89)),
    VarSpec("vision_center", "vision_center", T_POINTARR, "vision", 0,
            index=2, desc="中线点列表 (x,y)",
            color=(255, 214, 10)),
    VarSpec("vision_edge_left_count", "vision_edge_left_count", T_I16, "vision", 1,
            index=0, desc="左边界有效点数"),
    VarSpec("vision_edge_right_count", "vision_edge_right_count", T_I16, "vision", 1,
            index=1, desc="右边界有效点数"),
    VarSpec("vision_center_count", "vision_center_count", T_I16, "vision", 1,
            index=2, desc="中线有效点数"),

    # 二值图（开运算与八邻域查找的工作图）
    VarSpec("vision_bin", "vision_bin", T_U8ARR, "vision", 0,
            index=0, desc="二值图，1=白 0=黑。开运算与边缘查找都在这张图上做"),

    VarSpec("vision_edge_left_start", "vision_edge_left_start", T_POINT, "vision", 1,
            index=1, desc="左侧边缘起始点 (x, y)", color=(255, 59, 48)),
    VarSpec("vision_edge_right_start", "vision_edge_right_start", T_POINT, "vision", 1,
            index=0, desc="右侧边缘起始点 (x, y)", color=(52, 199, 89)),
]

UI_VARIABLES = [
    VarSpec("ui_bin", "ui_bin", T_U8ARR, "ui", 0,
            index=0, desc="二值图输出缓冲，仅存在于验证台，不在 vision 模块内",
            color=(230, 230, 230)),
    # 接收"函数返回值"的变量。
    #
    # 为什么需要它：vision_otsu_threshold 的阈值是**返回**出来的，不是写进某个
    # 全局变量。若不提供这样一个容器，界面上就没有地方安放这个返回值，
    # 也就无法把它参与后续叠加显示或再传给别的函数。
    VarSpec("ui_otsu_thr", "ui_otsu_thr", T_I16, "ui", 1,
            index=0, desc="vision_otsu_threshold 的返回值（阈值）"),
]


# ================================================================
# 函数表
# ================================================================
FUNCTIONS = [
    FuncSpec(
        key="vision_init",
        title="vision_init",
        desc="初始化模块内部状态（点数组置 -1、count 清零）",
        params=[],
        returns="无",
    ),
    FuncSpec(
        key="vision_otsu_threshold",
        title="vision_otsu_threshold",
        desc="大津法求全局二值化阈值。返回值为阈值本身，不是写入某个变量。",
        params=[
            ParamSpec("gray", T_U8ARR, "in", "输入灰度图"),
            ParamSpec("w", T_U8, "size", "图像宽度", auto_from="w"),
            ParamSpec("h", T_U8, "size", "图像高度", auto_from="h"),
            # 返回值本身也是一个输出，允许接到某个变量上。
            # 参数名用 ret_value 而不是 ret，避免与 Python 侧局部变量混淆。
            ParamSpec("ret_value", T_I16, "out",
                      "函数返回值（阈值）。可接到任意 int16 标量变量（可不接）",
                      optional=True),
        ],
        returns="阈值 0~255；参数无效时返回安全值 255（全判黑）",
        image_input="gray",
    ),
    FuncSpec(
        key="vision_otsu_threshold_default",
        title="vision_otsu_threshold_default",
        desc=("大津法求阈值（无参版）。直接读 vision_gray 与编译期尺寸，"
              "没有参数可传错 —— 固件主路径应该用这个。"),
        params=[
            # 只有一个输出：用来接阈值本身
            ParamSpec("ret_value", T_I16, "out",
                      "函数返回值（阈值）。可接到任意 int16 标量变量（可不接）",
                      optional=True),
        ],
        returns="阈值 0~255",
        # 没有图像参数，尺寸由 vision 模块自己决定
        image_input=None,
    ),
    FuncSpec(
        key="vision_binarize",
        title="vision_binarize",
        desc="按阈值逐像素二值化，输出 0=黑 1=白",
        params=[
            ParamSpec("gray", T_U8ARR, "in", "输入灰度图",
                      default="vision_gray"),
            ParamSpec("w", T_U8, "size", "图像宽度", auto_from="w"),
            ParamSpec("h", T_U8, "size", "图像高度", auto_from="h"),
            ParamSpec("thr", T_U8, "value", "二值化阈值 0~255", default=119),
            # 默认写 vision_bin，而不是 ui_bin。
            #
            # 因为 open_3x3 / find_jump 的默认输入都是 vision_bin。
            # 原来这里默认 ui_bin，链路就断了：
            #   点 binarize  -> 结果写进 ui_bin
            #   点 open_3x3  -> 读的却是 vision_bin（还是旧的/空的）
            # 使用者会以为"我明明二值化过"，实际开运算处理的是别的东西。
            # 默认值必须让常用的那几个函数能直接串起来。
            ParamSpec("bin_out", T_U8ARR, "out", "输出二值图。默认写 vision_bin",
                      default="vision_bin"),
        ],
        returns="VISION_OK(0) 成功；VISION_ERR_PARAM(-1) 参数无效",
        image_input="gray",
    ),
    FuncSpec(
        key="vision_open_3x3",
        title="vision_open_3x3",
        desc="对二值图做 3x3 开运算（先腐蚀后膨胀），去掉孤立小白点。就地修改。",
        params=[
            # 方向是 inout 而不是 out：
            # 开运算**要读这张图**（判断 3x3 邻域）再就地改写。
            # 之前标成 out，界面上只显示一个"输出"行、没有任何"输入"行，
            # 看起来就像"输入参数不见了"。
            ParamSpec("bin", T_U8ARR, "inout",
                      "二值图。读进来处理后就地写回",
                      default="vision_bin"),
            ParamSpec("w", T_U8, "size", "图像宽度", auto_from="w"),
            ParamSpec("h", T_U8, "size", "图像高度", auto_from="h"),
        ],
        returns="VISION_OK(0) 成功；VISION_ERR_PARAM(-1) 参数无效且未修改",
        image_input="bin",
    ),
    FuncSpec(
        key="vision_close_3x3",
        title="vision_close_3x3",
        desc=("对二值图做 3x3 闭运算（先膨胀后腐蚀），填掉白色赛道里的小黑孔。"
              "就地修改。实现上是反相 -> 开运算 -> 反相。"),
        params=[
            ParamSpec("bin", T_U8ARR, "inout",
                      "二值图。读进来处理后就地写回",
                      default="vision_bin"),
            ParamSpec("w", T_U8, "size", "图像宽度", auto_from="w"),
            ParamSpec("h", T_U8, "size", "图像高度", auto_from="h"),
        ],
        returns="VISION_OK(0) 成功；VISION_ERR_PARAM(-1) 参数无效且未修改",
        image_input="bin",
    ),
    FuncSpec(
        key="vision_find_jump",
        title="vision_find_jump",
        desc=("从某一行中间向左/右找赛道边缘跳变点，返回最后一个白点。"
              "专门用来产生起始点。"),
        params=[
            ParamSpec("bin", T_U8ARR, "in", "二值图。通常接 vision_bin",
                      default="vision_bin"),
            ParamSpec("w", T_U8, "size", "图像宽度", auto_from="w"),
            ParamSpec("h", T_U8, "size", "图像高度", auto_from="h"),
            ParamSpec("y", T_U8, "value", "扫描行号（0 = 顶行）",
                      default_rule="h-2"),
            ParamSpec("is_left", T_U8, "value", "1=向左找 0=向右找", default=1),
            # 找到的边缘点可以直接存进某个坐标点变量（如 vision_edge_left_start），
            # 之后交给 vision_find_edge 当起始点用。
            ParamSpec("ret_value", T_POINT, "out",
                      "结果点。可接到 vision_edge_*_start（可不接）",
                      optional=True),
        ],
        returns="返回边缘点 (x, y)；中间是黑或超出图像时返回 (-1, -1)",
        image_input="bin",
    ),
    FuncSpec(
        key="vision_find_edge",
        title="vision_find_edge",
        desc=("八邻域边缘查找。左侧从右下开始逆时针，右侧从左下开始顺时针。"
              "读全局 vision_bin。"),
        params=[
            # 起始点改成**从变量读**（point 类型）。
            #
            # 原来的两个数值框（start_x / start_y）能跑，但断了数据流：
            # vision_find_jump 算出的点没地方存，find_edge 又只能手输数字，
            # 等于每次都要人肉搬运坐标，很容易抄错。
            # 改成 point 变量绑定后：
            #     find_jump.ret_value -> vision_edge_left_start
            #     find_edge.start    -> vision_edge_left_start
            # 两个函数就通过变量接起来了。
            ParamSpec("start", T_POINT, "in", "起始点。接 vision_edge_*_start"),
            ParamSpec("is_left", T_U8, "value", "1=左侧边缘 0=右侧边缘", default=1),
        ],
        returns="实际写入的点数（0~128）；VISION_ERR_PARAM(-1) 参数无效",
        image_input=None,
    ),
    FuncSpec(
        key="vision_find_center",
        title="vision_find_center",
        desc=("由左右边线点计算中线：同行都有取中点，只有一侧时按最近有效行的"
              "赛道宽度外推，两侧都没有则跳过。写 vision_center / vision_center_count。"),
        params=[
            # 尺寸不单独暴露：函数读的是全局 vision_edge_*，w/h 直接取
            # 当前二值图（vision_bin）的实际内容尺寸。
            ParamSpec("row_count", T_U8, "value",
                      "从图像底行往上参与计算的行数，0 = 全部。默认 80（同固件）",
                      default=80),
        ],
        returns="写入的中线点数（0~128）；VISION_ERR_PARAM(-1) 参数无效",
        image_input=None,
    ),
]


class BindError(Exception):
    """参数与变量类型不匹配。"""


class CLib(object):
    """libvision.dll 的封装 + 变量池 + 绑定校验。"""

    def __init__(self, dll_path=None):
        path = dll_path or DEFAULT_DLL
        if not os.path.isfile(path):
            raise FileNotFoundError(
                "找不到 %s\n请先编译：python tools/vision_lab/build_clib.py" % path)

        # gcc 编的是 cdecl，必须用 CDLL。用 WinDLL 会报 "function not found"。
        self.lib = ctypes.CDLL(path)
        self.path = path
        self._bind_dll()

        # 变量池。图像类变量的 length 由 DLL 的像素数决定。
        self.variables = []
        for v in VISION_VARIABLES + UI_VARIABLES:
            if v.vtype == T_U8ARR:
                v.length = self.pixels
            elif v.vtype == T_POINTARR:
                v.length = self.points
            # T_POINT 与标量一样长 1，不需要特判
            self.variables.append(v)
        self._var_by_key = {v.key: v for v in self.variables}
        self._func_by_key = {f.key: f for f in FUNCTIONS}

        # 每个图像变量当前的"有效内容尺寸"。
        # 声明尺寸是 vision 模块的 188x120，但实际载入的图库帧只有 70x51，
        # 传 w/h 时必须用**实际内容尺寸**，否则会读越界。
        self.image_size = {}
        for v in self.variables:
            if v.vtype == T_U8ARR:
                self.image_size[v.key] = (self.width, self.height)

    # ---------------------------------------------------------------- 绑定
    def _bind_dll(self):
        L = self.lib
        i32, u8 = ctypes.c_int32, ctypes.c_uint8
        i16, i32p = ctypes.c_int16, ctypes.POINTER(ctypes.c_int32)
        u8p = ctypes.POINTER(ctypes.c_uint8)
        i16p = ctypes.POINTER(ctypes.c_int16)

        for name in ("vl_width", "vl_height", "vl_pixels", "vl_points",
                     "vl_err_ok", "vl_err_param", "vl_thr_safe_dark"):
            fn = getattr(L, name)
            fn.restype = i32
            fn.argtypes = []

        self.width = L.vl_width()
        self.height = L.vl_height()
        self.pixels = L.vl_pixels()
        self.points = L.vl_points()
        self.ERR_OK = L.vl_err_ok()
        self.ERR_PARAM = L.vl_err_param()
        self.THR_SAFE_DARK = L.vl_thr_safe_dark()

        L.vl_otsu_threshold.restype = i32
        L.vl_otsu_threshold.argtypes = [u8p, u8, u8]

        L.vl_binarize.restype = i32
        L.vl_binarize.argtypes = [u8p, u8, u8, u8, u8p]

        L.vl_otsu_threshold_default.restype = i32
        L.vl_otsu_threshold_default.argtypes = []

        L.vl_init.restype = None
        L.vl_init.argtypes = []

        L.vl_get_gray.restype = None
        L.vl_get_gray.argtypes = [u8p, i32]
        L.vl_set_gray.restype = None
        L.vl_set_gray.argtypes = [u8p, i32]

        L.vl_get_points.restype = i32
        L.vl_get_points.argtypes = [i32, i16p, i32]
        L.vl_set_points.restype = i32
        L.vl_set_points.argtypes = [i32, i16p, i32]

        L.vl_open_3x3.restype = i32
        L.vl_open_3x3.argtypes = [u8p, u8, u8]

        L.vl_close_3x3.restype = i32
        L.vl_close_3x3.argtypes = [u8p, u8, u8]

        L.vl_find_center.restype = i32
        L.vl_find_center.argtypes = [u8, u8, u8]

        L.vl_find_edge.restype = i32
        L.vl_find_edge.argtypes = [i32, i32, i32, i32, u8, u8]

        L.vl_find_jump.restype = i32
        L.vl_find_jump.argtypes = [u8p, u8, u8, u8, i32, i32p]

        L.vl_get_start.restype = i32
        L.vl_get_start.argtypes = [i32, i32p]
        L.vl_set_start.restype = i32
        L.vl_set_start.argtypes = [i32, i32, i32]

        L.vl_get_bin.restype = None
        L.vl_get_bin.argtypes = [u8p, i32]
        L.vl_set_bin.restype = None
        L.vl_set_bin.argtypes = [u8p, i32]

        L.vl_get_count.restype = i32
        L.vl_get_count.argtypes = [i32]
        L.vl_set_count.restype = i32
        L.vl_set_count.argtypes = [i32, i32]

        if self.pixels != self.width * self.height:
            raise RuntimeError(
                "DLL 自相矛盾：%dx%d 但像素数报 %d，可能损坏，请重编。"
                % (self.width, self.height, self.pixels))

    # ---------------------------------------------------------------- 表查询
    def variable_list(self, origin=None):
        if origin is None:
            return list(self.variables)
        return [v for v in self.variables if v.origin == origin]

    def variable(self, key):
        return self._var_by_key.get(key)

    def function_list(self):
        return list(FUNCTIONS)

    def function(self, key):
        return self._func_by_key.get(key)

    # ---------------------------------------------------------------- 类型检查
    def check_assign(self, var_key, param):
        """
        检查能否把变量 var_key 接到参数 param 上。

        通过返回 (True, "")；不通过返回 (False, 原因)。
        原因要能让人看懂，不能只说"类型不匹配"。
        """
        v = self._var_by_key.get(var_key)
        if v is None:
            return False, "变量不存在：%s" % var_key

        if v.vtype != param.vtype:
            return False, "类型不匹配：变量是 %s，参数 %s 需要 %s" % (
                v.type_title, param.name, TYPE_TITLE.get(param.vtype, param.vtype))

        # out 与 inout 都会写变量，所以都要求可写
        if param.direction in ("out", "inout") and not v.writable:
            return False, "变量 %s 是只读的，不能作为输出" % v.title

        return True, ""

    def check_bindings(self, func_key, bindings):
        """
        整体检查一个函数的所有绑定。

        bindings: {参数名: 变量 key 或 数值}
        返回 [(参数名, 错误说明), ...]，空列表表示全部通过。
        """
        f = self._func_by_key.get(func_key)
        if f is None:
            return [("", "函数不存在：%s" % func_key)]

        errs = []
        for p in f.params:
            if p.direction == "size":
                # 宽高由图像变量推导，不单独绑定
                if f.image_input and f.image_input not in bindings:
                    errs.append((p.name, "缺少图像输入，无法推导 %s" % p.name))
                continue

            if p.direction == "value":
                val = bindings.get(p.name)
                if val is None:
                    errs.append((p.name, "缺少数值"))
                elif not isinstance(val, int):
                    errs.append((p.name, "必须是整数，当前 %r" % (val,)))
                elif p.vtype == T_U8 and not (0 <= val <= 255):
                    errs.append((p.name, "超出 uint8 范围 0~255，当前 %d" % val))
                continue

            key = bindings.get(p.name)
            if key is None:
                if not p.optional:
                    errs.append((p.name, "未选择变量"))
                continue
            ok, why = self.check_assign(key, p)
            if not ok:
                errs.append((p.name, why))

        # 输入输出不能是同一个非数组变量（标量输出没意义，但也不拦）
        return errs

    # ---------------------------------------------------------------- 变量读写
    def read(self, key):
        """
        读一个变量。

        u8arr   -> bytearray
        pointarr-> [(x,y), ...]（含无效点，未过滤）
        i16     -> int
        """
        v = self._var_by_key.get(key)
        if v is None:
            raise KeyError(key)

        if v.vtype == T_U8ARR:
            if v.origin == "vision":
                buf = (ctypes.c_uint8 * self.pixels)()
                # vision_bin 和 vision_gray 是两个不同的全局数组，不能都走 vl_get_gray
                if key == "vision_bin":
                    self.lib.vl_get_bin(buf, self.pixels)
                else:
                    self.lib.vl_get_gray(buf, self.pixels)
                return bytearray(buf)
            # 界面缓冲由界面自己保管
            return getattr(self, "_ui_buf", {}).get(key, bytearray(v.length))

        if v.vtype == T_POINTARR:
            n = self.points
            buf = (ctypes.c_int16 * (n * 2))()
            self.lib.vl_get_points(v.index, buf, n)
            return [(buf[i * 2], buf[i * 2 + 1]) for i in range(n)]

        if v.vtype == T_POINT:
            xy = (ctypes.c_int32 * 2)()
            self.lib.vl_get_start(v.index, xy)
            return (xy[0], xy[1])

        if v.vtype == T_POINT:
            self.lib.vl_set_start(v.index, int(data[0]), int(data[1]))
            return

        if v.vtype == T_I16:
            if v.origin == "ui":
                return getattr(self, "_ui_scalar", {}).get(key, 0)
            return self.lib.vl_get_count(v.index)

        raise ValueError("未知变量类型 %s" % v.vtype)

    def write(self, key, data):
        """写一个变量。"""
        v = self._var_by_key.get(key)
        if v is None:
            raise KeyError(key)
        if not v.writable:
            raise BindError("%s 只读" % v.title)

        if v.vtype == T_U8ARR:
            n = min(len(data), self.pixels)
            if v.origin == "vision":
                buf = (ctypes.c_uint8 * n).from_buffer_copy(bytes(data[:n]))
                if key == "vision_bin":
                    self.lib.vl_set_bin(buf, n)
                else:
                    self.lib.vl_set_gray(buf, n)
            else:
                if not hasattr(self, "_ui_buf"):
                    self._ui_buf = {}
                b = bytearray(v.length)
                b[:n] = data[:n]
                self._ui_buf[key] = b
            return

        if v.vtype == T_POINTARR:
            n = min(len(data), self.points)
            flat = []
            for i in range(n):
                flat.append(int(data[i][0]))
                flat.append(int(data[i][1]))
            buf = (ctypes.c_int16 * (n * 2))(*flat)
            self.lib.vl_set_points(v.index, buf, n)
            return

        if v.vtype == T_POINT:
            self.lib.vl_set_start(v.index, int(data[0]), int(data[1]))
            return

        if v.vtype == T_I16:
            if v.origin == "ui":
                if not hasattr(self, "_ui_scalar"):
                    self._ui_scalar = {}
                self._ui_scalar[key] = int(data)
            else:
                self.lib.vl_set_count(v.index, int(data))
            return

        raise ValueError("未知变量类型 %s" % v.vtype)

    def set_image_size(self, key, w, h):
        """记录某个图像变量的有效内容尺寸（用于推导 w/h 参数）。"""
        v = self._var_by_key.get(key)
        if v is None or v.vtype != T_U8ARR:
            raise BindError("%s 不是图像变量" % key)
        if w * h > v.length:
            raise BindError(
                "%dx%d = %d 像素超出 %s 容量 %d"
                % (w, h, w * h, v.title, v.length))
        self.image_size[key] = (w, h)

    def get_image_size(self, key):
        return self.image_size.get(key, (self.width, self.height))

    # ---------------------------------------------------------------- 调用
    def call(self, func_key, bindings, log=None):
        """
        按绑定关系调用一个开放函数。

        bindings: {'gray': 'vision_gray', 'thr': 128, 'bin_out': 'ui_bin'}

        返回 (ret, extra)：
            vision_init             (None, None)
            vision_otsu_threshold   (阈值, None)
            vision_binarize         (ret, 写入的字节数)
        """
        f = self._func_by_key.get(func_key)
        if f is None:
            raise KeyError(func_key)

        errs = self.check_bindings(func_key, bindings)
        if errs:
            raise BindError("；".join("%s: %s" % (n, m) for n, m in errs))

        # ---- vision_init ----
        if func_key == "vision_init":
            self.lib.vl_init()
            return None, None

        # ---- 推导 w / h ----
        img_key = bindings.get(f.image_input) if f.image_input else None
        w = h = 0
        if img_key:
            w, h = self.get_image_size(img_key)

        # ---- vision_otsu_threshold ----
        if func_key == "vision_otsu_threshold":
            g = self.read(img_key)
            buf = (ctypes.c_uint8 * len(g)).from_buffer_copy(bytes(g))
            thr = self.lib.vl_otsu_threshold(buf, w, h)

            # 把返回值写进用户指定的变量。
            # 不指定（没接）就只返回给调用者，不报错 ——
            # "只想看一眼阈值"是完全合理的用法。
            dst = bindings.get("ret_value")
            if dst:
                self.write(dst, thr)

            return thr, None

        # ---- vision_otsu_threshold_default ----
        if func_key == "vision_otsu_threshold_default":
            thr = self.lib.vl_otsu_threshold_default()
            dst = bindings.get("ret_value")
            if dst:
                self.write(dst, thr)
            return thr, None

        # ---- vision_open_3x3 ----
        if func_key == "vision_open_3x3":
            key = bindings.get("bin")
            if not key:
                raise BindError("bin: 未选择变量")
            w, h = self.get_image_size(key)
            data = self.read(key)
            n = w * h
            buf = (ctypes.c_uint8 * n).from_buffer_copy(bytes(data[:n]))
            ret = self.lib.vl_open_3x3(buf, w, h)
            if ret == self.ERR_OK:
                # 就地修改：把结果写回同一个变量
                self.write(key, bytearray(buf))
            return ret, n

        # ---- vision_close_3x3 ----
        if func_key == "vision_close_3x3":
            key = bindings.get("bin")
            if not key:
                raise BindError("bin: 未选择变量")
            w, h = self.get_image_size(key)
            data = self.read(key)
            n = w * h
            buf = (ctypes.c_uint8 * n).from_buffer_copy(bytes(data[:n]))
            ret = self.lib.vl_close_3x3(buf, w, h)
            if ret == self.ERR_OK:
                # 就地修改：把结果写回同一个变量
                self.write(key, bytearray(buf))
            return ret, n

        # ---- vision_find_center ----
        if func_key == "vision_find_center":
            rc = bindings.get("row_count")
            if rc is None:
                raise BindError("row_count: 缺少数值")
            # 边线数组的尺寸与二值图一致，直接用它的实际内容尺寸
            w, h = self.get_image_size("vision_bin")
            n = self.lib.vl_find_center(w, h, int(rc) & 0xFF)
            return n, None

        # ---- vision_find_jump ----
        if func_key == "vision_find_jump":
            key = bindings.get("bin")
            if not key:
                raise BindError("bin: 未选择变量")
            w, h = self.get_image_size(key)
            data = self.read(key)
            n = w * h
            buf = (ctypes.c_uint8 * n).from_buffer_copy(bytes(data[:n]))

            yv = bindings.get("y")
            lv = bindings.get("is_left")
            if yv is None or lv is None:
                raise BindError("y / is_left 缺少数值")

            xy = (ctypes.c_int32 * 2)()
            self.lib.vl_find_jump(buf, w, h, int(yv), int(lv) & 1, xy)
            pt = (xy[0], xy[1])

            # 把结果点存进用户指定的变量（如 vision_edge_left_start）。
            # 不指定就只返回给调用者 —— "只想看一眼"是合理用法。
            dst = bindings.get("ret_value")
            if dst:
                self.write(dst, pt)

            return pt, None

        # ---- vision_find_edge ----
        if func_key == "vision_find_edge":
            start_key = bindings.get("start")
            is_left = bindings.get("is_left")
            if start_key is None:
                raise BindError("start: 未选择变量")
            if is_left is None:
                raise BindError("is_left: 缺少数值")

            sx, sy = self.read(start_key)

            # 尺寸取当前二值图的实际内容尺寸
            w, h = self.get_image_size("vision_bin")
            cap = self.points
            n = self.lib.vl_find_edge(int(sx), int(sy), cap,
                                      int(is_left) & 1, w, h)
            return n, None

        # ---- vision_binarize ----
        if func_key == "vision_binarize":
            g = self.read(img_key)
            n = w * h
            gbuf = (ctypes.c_uint8 * n).from_buffer_copy(bytes(g[:n]))

            out_key = bindings["bin_out"]
            outv = self._var_by_key[out_key]
            obuf = (ctypes.c_uint8 * n)()
            ret = self.lib.vl_binarize(gbuf, w, h, int(bindings["thr"]), obuf)

            if ret == self.ERR_OK:
                # 就地二值化时 out_key 可能与 img_key 相同，这里直接写回
                self.write(out_key, bytearray(obuf))
            return ret, n

        raise NotImplementedError("界面尚未适配 %s" % func_key)
