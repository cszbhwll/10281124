# -*- coding: utf-8 -*-
# ================================================================
#  工创赛·智能搬运  视觉终端 v9
#  适配：OpenMV4 H7 Plus / v5.0 固件（csi 模块）
#
#  串口：UART3   P4 = TX  →  STM32 PB11
#                P5 = RX  ←  STM32 PB10
#                115200 8N1，三线共地
#
#  ================ v9 相对 v8 的改动 ================
#   ① 新增 AUTO_FLOW 开关：打开后上电自动跑"读码→三色→圆环"全流程
#   ② 新增 parse_task()：解析任务码 "156+123+516+231"
#   ③ task_color / task_ring 会把最新结果存到全局变量，
#      供流程自测判断（也让主控调试时能读到最后一次的值）
# ================================================================

import csi          # 摄像头模块（v5 固件用 csi，老固件叫 sensor）
import time         # 时间：ticks_ms / sleep
import image        # 图像：Image() 加载模板、SEARCH_EX
from pyb import UART                    # 串口
from image import SEARCH_EX             # 模板匹配的"扩展搜索"模式

# ================================================================
#  第 0 节  配置区（现场只改这里）
# ================================================================

# ★ 全流程自测开关
#   True  = 上电后自动跑：读二维码 → 找三种颜色 → 找圆环，结果打印到终端
#   False = 正常模式：等着主控发 $MODE 命令（联调用这个）
AUTO_FLOW = False

MOUNT = "DOWN"       # 相机装法："DOWN"=朝下找物料/圆环  "GIMBAL"=前视找二维码
UART_ID = 3          # 用 UART3 → P4/P5
BAUD = 115200        # 波特率，必须和主控一致
ENABLE_QR = True     # 是否启用二维码识别

# ---- 像素→毫米标定（单位：mm/像素）----
#  【怎么标定】
#    1. 物料放夹爪正下方 → 读终端 RAW cx0 → 填进 GRIPPER_PX
#    2. 物料左移 100mm → 读 RAW cx1
#    3. kx = 100 / (cx0 - cx1)     （画面镜像时结果是负数，正常）
CAL = {
    "DOWN":   {"kx": 0.50, "ky": 0.50, "ox": 0, "oy": 0},   # 朝下
    "GIMBAL": {"kx": 0.35, "ky": 0.35, "ox": 0, "oy": 0},   # 前视
}

# ---- 夹爪在画面里的投影像素（所有偏差的零点）----
#  【原理】物料出现在这个像素时，它正好在夹爪正下方，dx=dy=0
#  【注意】这是占位值，必须实测后修改
GRIPPER_PX = {
    "DOWN":   (160, 120),
    "GIMBAL": (160, 120),
}

# ---- 物料颜色阈值（LAB）----
#  【原理】L=亮度 0~100，A=绿(-)~红(+)，B=蓝(-)~黄(+)
#          光照变强时 L 变，但 A/B 基本不变，所以阈值能跨光照复用
thresholds = [
    (32, 57, 24, 54, -3, 28),      # 1 红
    (75, 98, -16, 6, 22, 49),      # 2 黄
    (20, 45, 5, 37, -67, -38),     # 3 蓝
    (49, 75, -50, -24, 10, 37),    # 4 绿
    (0, 19, -15, 26, -8, 11),      # 5 黑
    (65, 90, -17, 10, -32, -14),   # 6 浅蓝
]

# 颜色编号 → 中文名（只用于打印，不影响协议）
COLOR_NAME = ["?", "红", "黄", "蓝", "绿", "黑", "浅蓝"]

# ---- 圆环里的数字识别 ----
DIGIT_ENABLE = True      # 关掉可把帧率从 ~12fps 提到 ~15fps
RING_VGA = False         # 认不出时改 True：切 640×480，数字大 2 倍（但慢 4 倍）

# 模板文件名：文件名里的数字就是类别编号
templates = [
    "1_small.pgm", "1_A_small.pgm",
    "2_small.pgm", "2_A_small.pgm",
    "3_small.pgm", "3_A_small.pgm",
]

# ★ 每个数字独立阈值
#  【为什么】"1" 只是一条竖线，纸面纹理、环的边线都能匹配到 0.7，
#            导致 num 永远是 1；提到 0.85 就压住了。
#            "3" 有两条曲线，低分辨率下糊成一团，必须放宽才有机会命中。
TPL_THRESHOLD = {
    1: 0.85,     # 1：最容易误命中 → 最严
    2: 0.55,     # 2：中等
    3: 0.45,     # 3：最难命中 → 最松
}

TPL_STEP = 4     # 模板搜索步长：4 比 2 快 4 倍；认不出可改回 2

# ---- 数字多帧投票 ----
NUM_VOTE_WIN = 5     # 看最近 5 帧
NUM_VOTE_NEED = 3    # 至少 3 票相同才输出

# ---- 颜色识别参数 ----
LOST_FRAMES = 3      # 连续几帧没目标才报 found=0（防抖）
WINDOW = 5           # 颜色：滑动平均窗口长度
STABLE_NEED = 5      # 颜色：连续几帧不跳算稳定
MIN_AREA = 100       # 色块最小面积（像素）
AREA_MAX = 20000     # 色块最大面积：超过说明是背景，丢掉
CENTER_BAND = 160    # 只认夹爪投影 ±160 像素内的色块

# ---- 圆环检测参数 ----
RING_THRESHOLD = 2500    # 霍夫投票门槛：票数 > 2500 才算圆心
RING_R_MIN = 15          # 半径搜索下限
RING_R_MAX = 60          # 半径搜索上限
RING_R_STEP = 4          # 半径步长：4 比 2 快一倍
RING_ROI = (60, 20, 200, 200)   # 只在画面中心 200×200 内搜
RING_CENTER_LIM = 60     # 圆心必须落在夹爪投影 ±60 内
RING_WIN = 5             # 圆环圆心多帧平滑窗口

# ---- 微调提示 ----
ALIGN_DEAD = 10          # 死区（像素）
ALIGN_MS = 200           # 同一方向最多每 200ms 发一次

# ---- 心跳 ----
HB_MS = 500              # 每 500ms 发一次 $HB

# ================================================================
#  第 1 节  工具函数
# ================================================================


def _v(obj, name):
    """取对象属性：是方法就调用，是值就直接返回（兼容不同固件）"""
    a = getattr(obj, name)           # 先拿到这个属性
    return a() if callable(a) else a  # 可调用就当方法用


_frame_no = 0    # 全局帧计数器（给 now_ms 兜底）


def now_ms():
    """返回毫秒时间戳；固件没有 ticks_ms 就用帧号粗略估算"""
    try:
        return time.ticks_ms()       # 正常路径
    except Exception:
        return _frame_no * 66        # 兜底：按 15fps 估算


def ms_diff(a, b):
    """返回 a-b 的毫秒差；兼容有/没有 ticks_diff 的固件"""
    try:
        return time.ticks_diff(a, b)  # 正常路径
    except Exception:
        return a - b                  # 兜底

# ================================================================
#  第 2 节  摄像头初始化
# ================================================================
#  【原理】自动白平衡会随画面变化，不锁死的话调好的颜色阈值
#          下一帧就失效。所以自动跑 20 帧后记下增益并锁定。


cam = csi.CSI()                  # 创建摄像头对象
cam.reset()                      # 复位
cam.pixformat(csi.RGB565)        # 彩色（颜色识别必须）
cam.framesize(csi.QVGA)          # 320×240

cam.vflip(True)                  # 垂直翻转（倒装时打开）
cam.hmirror(True)                # 水平镜像（左右反时打开）

for _ in range(30):              # 预热 30 帧，让曝光稳定
    cam.snapshot()               # 拍一张丢掉

cam.auto_gain(True)              # 打开自动增益
cam.auto_whitebal(True)          # 打开自动白平衡
for _ in range(20):              # 自动跑 20 帧
    cam.snapshot()

try:
    gains = cam.get_rgb_gain_db()               # 记下当前增益
    cam.auto_whitebal(False, rgb_gain_db=gains)  # 锁定白平衡
except Exception:
    cam.auto_whitebal(False)                    # 不支持就只关自动

try:
    cam.auto_gain(False)         # 锁定增益
except Exception:
    pass

uart = UART(UART_ID, BAUD)       # 打开串口

# ================================================================
#  第 3 节  模板预加载
# ================================================================
#  【原理】image.Image() 读 SD 卡约 30ms/张，放循环里每帧读 6 次
#          会把帧率打到 3fps。所以开机读一次缓存起来。

tpl_loaded = []                  # [(编号, 图像), ...]
if DIGIT_ENABLE:
    for t in templates:
        try:
            n = int("".join(c for c in t if c.isdigit()))   # 从文件名提数字
            tpl_loaded.append((n, image.Image(t)))          # 加载并缓存
            print("tpl OK", t)
        except Exception as e:
            print("tpl FAIL", t, e)   # 文件不存在等

# ================================================================
#  第 4 节  通信层
# ================================================================
#  【协议】
#    主控 → 视觉：$MODE,<0-3>  $TARGET,<0-6>  $ROI,x,y,w,h  $PING
#    视觉 → 主控：$ACK,<m>  $HB,<m>,<fps>  $QR,<码>
#                 $TT,<色>,<稳>,<dx>,<dy>  $RING,<f>,<dx>,<dy>
#                 $ALIGN,<方向>


def send(msg):
    """发一帧：统一补换行；失败也不让主循环崩"""
    try:
        uart.write(msg + "\n")
    except Exception:
        pass


rxbuf = bytearray()      # 串口接收缓冲

current_mode = 0         # 0空闲 1二维码 2颜色 3圆环
target_color = 0         # 0=任何颜色，1~6=只找这个
roi_rect = None          # 自定义搜索区域

# —— 颜色识别状态 ——
xs, ys = [], []          # 滑动窗口
stable_count = 0         # 连续稳定帧计数
last_ax, last_ay = -1, -1  # 上帧平均坐标

# —— 圆环识别状态 ——
ring_xs, ring_ys = [], []  # 圆心平滑缓冲
num_hist = []              # 数字投票历史

lost_cnt = 0             # 连续丢失计数

last_align_ms = 0        # 上次 $ALIGN 时刻
last_align_dir = ""      # 上次 $ALIGN 方向
last_hb_ms = 0           # 上次 $HB 时刻

# —— 供流程自测读取的"最新结果" ——
last_tt_color = 0        # 最近一次 $TT 的颜色
last_tt_stable = 0       # 最近一次 $TT 的稳定位
last_tt_dx = 0           # 最近一次 $TT 的 dx
last_tt_dy = 0           # 最近一次 $TT 的 dy

last_ring_found = 0      # 最近一次 $RING 的 found
last_ring_dx = 0         # 最近一次 $RING 的 dx
last_ring_dy = 0         # 最近一次 $RING 的 dy


def handle_cmd(line):
    """解析一行命令；任何异常都不能让主循环挂掉"""
    global current_mode, target_color, roi_rect
    global xs, ys, stable_count, last_ax, last_ay, lost_cnt

    if not line or line[0] != "$":   # 空行 / 非协议帧 → 丢
        return

    body = line.split("*")[0]        # 去掉 NMEA 校验
    p = body.split(",")              # 按逗号切
    cmd = p[0].upper()               # 命令名大写

    if cmd == "$MODE" and len(p) >= 2:            # 切模式
        try:
            m = int(p[1])
        except Exception:
            return
        if 0 <= m <= 3 and m != current_mode:
            set_mode(m)                           # 切（内含清状态）
            send("$ACK,%d" % m)                   # 回确认
            print("mode -> %d" % m)

    elif cmd == "$TARGET" and len(p) >= 2:        # 指定目标颜色
        try:
            target_color = int(p[1])
        except Exception:
            return
        print("target -> %d" % target_color)

    elif cmd == "$ROI" and len(p) >= 5:           # 指定搜索区域
        try:
            roi_rect = (int(p[1]), int(p[2]), int(p[3]), int(p[4]))
        except Exception:
            roi_rect = None
        print("roi ->", roi_rect)

    elif cmd == "$PING":                          # 保活
        send("$HB,%d,0" % current_mode)


def poll_cmd():
    """
    非阻塞读串口，按 \\n 切行。
    【坑】MicroPython 的 bytearray 不支持 del buf[a:b]，
          必须用切片重新赋值。
    """
    global rxbuf
    try:
        n = uart.any()
        if n:
            rxbuf.extend(uart.read(n))
    except Exception:
        rxbuf = bytearray()
        return

    if len(rxbuf) > 256:
        rxbuf = rxbuf[-128:]              # 防无限增长

    while True:
        i = rxbuf.find(b"\n")
        if i < 0:
            break
        line = bytes(rxbuf[:i]).decode("utf-8", "ignore").strip()
        rxbuf = rxbuf[i + 1:]             # ★ 不要用 del
        try:
            handle_cmd(line)
        except Exception:
            pass

# ================================================================
#  第 5 节  模式切换
# ================================================================
#  【原理】find_circles 只要亮度，彩色图每帧多传 2/3 数据。
#          圆环模式切灰度能快 30~40%。


def set_mode(m):
    global current_mode, xs, ys, stable_count, last_ax, last_ay
    global ring_xs, ring_ys, num_hist, lost_cnt

    current_mode = m                 # 记下模式

    xs, ys = [], []                  # 清颜色窗口
    stable_count = 0                 # 清稳定计数
    last_ax, last_ay = -1, -1        # 清上帧坐标
    ring_xs, ring_ys = [], []        # 清圆环平滑
    num_hist = []                    # 清投票
    lost_cnt = 0                     # 清丢失计数

    try:
        if m == 3:                          # 圆环模式
            cam.pixformat(csi.GRAYSCALE)    # 灰度
            if DIGIT_ENABLE and RING_VGA:
                cam.framesize(csi.VGA)      # 640×480
            else:
                cam.framesize(csi.QVGA)     # 320×240
        else:                               # 其他模式
            cam.pixformat(csi.RGB565)       # 彩色
            cam.framesize(csi.QVGA)

        cam.snapshot()               # 丢 3 帧等驱动稳定
        cam.snapshot()
        cam.snapshot()
    except Exception:
        pass

# ================================================================
#  第 6 节  坐标换算
# ================================================================
#  【原理】dx = (像素x - 夹爪x) × kx；用 round 而不是 int，
#          避免单向截断让误差系统性偏一边。


def to_mm(px, py):
    c = CAL[MOUNT]                       # 标定系数
    g = GRIPPER_PX[MOUNT]                # 夹爪投影点
    dx = (px - g[0]) * c["kx"] + c["ox"]  # 横向
    dy = (py - g[1]) * c["ky"] + c["oy"]  # 纵向
    return int(round(dx)), int(round(dy))  # 四舍五入成整数毫米

# ================================================================
#  第 7 节  微调提示 $ALIGN
# ================================================================
#  【原理】给主控一个粗略方向（只用来看/粗对准）。
#          基准统一用夹爪投影，和 $TT 保持一致。
#          每 200ms 最多发一次，方向不变不重复发。


def send_align(img, cx, cy):
    global last_align_ms, last_align_dir

    now = now_ms()
    if ms_diff(now, last_align_ms) < ALIGN_MS:
        return                           # 节流

    g = GRIPPER_PX[MOUNT]                # ★ 夹爪投影做基准
    dx = cx - g[0]
    dy = cy - g[1]

    if abs(dx) <= ALIGN_DEAD and abs(dy) <= ALIGN_DEAD:
        d = "OK"
    elif abs(dx) >= abs(dy):
        d = "RIGHT" if dx > 0 else "LEFT"
    else:
        d = "DOWN" if dy > 0 else "UP"

    if d == last_align_dir and d != "OK":
        return                           # 方向没变不发

    last_align_dir = d
    last_align_ms = now
    send("$ALIGN,%s" % d)

# ================================================================
#  第 8 节  模式 1：二维码
# ================================================================
#  【原理】find_qrcodes 内部：二值化 → 找定位角 → 透视校正 → 解码。
#  【注意】没看到也要发 $QR, 让主控知道"还在找"。


def task_qr(img):
    if not ENABLE_QR:
        return

    codes = img.find_qrcodes()           # 找所有二维码
    if not codes:
        send("$QR,")                     # 发空帧
        return

    q = max(codes, key=lambda c: _v(c, "w") * _v(c, "h"))   # 取最大的

    payload = _v(q, "payload")           # 解码内容
    if isinstance(payload, (bytes, bytearray)):
        payload = payload.decode("utf-8", "ignore")
    payload = (payload or "").strip()

    send("$QR,%s" % payload)
    print("QR:%s" % payload)

    cx = _v(q, "x") + _v(q, "w") // 2    # 中心 x
    cy = _v(q, "y") + _v(q, "h") // 2    # 中心 y
    send_align(img, cx, cy)

    img.draw_rectangle(_v(q, "rect"), color=(0, 255, 0))
    img.draw_cross((cx, cy), color=(255, 0, 0), size=6)

# ================================================================
#  第 9 节  模式 2：物料颜色
# ================================================================
#  【原理】① find_blobs 连通域标记 ② 选离夹爪最近的
#          ③ 滑动窗口去抖 + 连续帧判稳
#  【为什么 merge 分开】指定颜色时只有 1 组阈值可合并；
#          6 组阈值时必须 False，否则不同颜色会粘一起。


def task_color(img):
    global xs, ys, stable_count, last_ax, last_ay, lost_cnt
    global last_tt_color, last_tt_stable, last_tt_dx, last_tt_dy

    if 1 <= target_color <= 6:           # 指定了颜色
        ths = [thresholds[target_color - 1]]
        merge = True
    else:                                # 没指定
        ths = thresholds
        merge = False

    blobs = img.find_blobs(ths,
                           pixels_threshold=MIN_AREA,
                           area_threshold=MIN_AREA,
                           merge=merge,
                           roi=roi_rect)

    gx, gy = GRIPPER_PX[MOUNT]

    valid = []
    if blobs:
        for b in blobs:
            if _v(b, "area") > AREA_MAX:        # 太大 = 背景
                continue
            if abs(_v(b, "cx") - gx) < CENTER_BAND and \
               abs(_v(b, "cy") - gy) < CENTER_BAND:
                valid.append(b)

    if not valid:
        lost_cnt += 1
        if lost_cnt >= LOST_FRAMES:
            send("$TT,0,0,0,0")
            last_tt_color = 0                # 更新全局结果
            last_tt_stable = 0
            xs, ys = [], []
            stable_count = 0
            last_ax, last_ay = -1, -1
        return

    lost_cnt = 0

    def _dist2(b):                           # 到夹爪的平方距离
        ddx = _v(b, "cx") - gx
        ddy = _v(b, "cy") - gy
        return ddx * ddx + ddy * ddy

    t = min(valid, key=_dist2)               # ★ 选最近的

    if 1 <= target_color <= 6:
        color = target_color
    else:
        code = _v(t, "code")
        color = 0
        for i in range(len(thresholds)):
            if code & (1 << i):              # 位掩码逐位判断
                color = i + 1
                break
    if color == 0:
        return

    cx, cy = _v(t, "cx"), _v(t, "cy")

    xs.append(cx)                            # 滑动窗口
    ys.append(cy)
    if len(xs) > WINDOW:
        xs.pop(0)
        ys.pop(0)
    ax = sum(xs) // len(xs)
    ay = sum(ys) // len(ys)

    if last_ax >= 0 and abs(ax - last_ax) < 10 and abs(ay - last_ay) < 10:
        stable_count += 1
    else:
        stable_count = 0
    last_ax, last_ay = ax, ay

    stable = 1 if stable_count >= STABLE_NEED else 0

    dx, dy = to_mm(ax, ay)

    # ★ 更新全局结果（供流程自测和主控调试读）
    last_tt_color = color
    last_tt_stable = stable
    last_tt_dx = dx
    last_tt_dy = dy

    send("$TT,%d,%d,%d,%d" % (color, stable, dx, dy))

    if stable:
        print("TT color=%d(%s) dx=%d dy=%d" % (color, COLOR_NAME[color], dx, dy))

    send_align(img, ax, ay)
    img.draw_rectangle(_v(t, "rect"), color=(0, 255, 0))
    img.draw_cross((ax, ay), color=(255, 0, 0), size=6)

# ================================================================
#  第 10 节  模式 3：圆环 + 数字
# ================================================================
#  【圆环原理：霍夫圆变换】
#    ① 找边缘点
#    ② 每个边缘点沿垂直边缘方向投票（同一圆的票交于圆心）
#    ③ 票数 > threshold 的位置 = 圆心
#    ④ 边缘点到圆心的距离 = 半径
#
#  【为什么取最外圈】同心环中半径最大 = 区域外边界，ROI 用它才包得住。
#  【为什么圆心取平均】同心圆圆心是同一点；平均比"取最大半径那个"抗跳变。
#  【数字原理】模板匹配：ROI 裁剪 → 3 个模板滑动比对 → 相似度超阈值即命中。
#  【为什么每个数字不同阈值】"1" 太容易误命中；"3" 太容易漏。
#  【为什么多帧投票】单帧偶尔失败没关系，5 帧里 3 票相同才输出。


def task_ring(img):
    global lost_cnt, ring_xs, ring_ys, num_hist
    global last_ring_found, last_ring_dx, last_ring_dy

    circles = None
    try:
        circles = img.find_circles(threshold=RING_THRESHOLD,
                                   x_margin=10, y_margin=10, r_margin=10,
                                   r_min=RING_R_MIN, r_max=RING_R_MAX,
                                   r_step=RING_R_STEP,
                                   roi=RING_ROI)
    except Exception:
        circles = None

    gx, gy = GRIPPER_PX[MOUNT]
    valid = []
    if circles:
        for c in circles:
            if abs(_v(c, "x") - gx) < RING_CENTER_LIM and \
               abs(_v(c, "y") - gy) < RING_CENTER_LIM:
                valid.append(c)

    if not valid:
        lost_cnt += 1
        if lost_cnt >= LOST_FRAMES:
            ring_xs, ring_ys = [], []
            num_hist = []
            last_ring_found = 0                 # 更新全局结果
            send("$RING,0,0,0")
        return

    lost_cnt = 0

    # ---- 圆心取平均，半径取最大 ----
    sum_x = 0
    sum_y = 0
    r_max = 0
    for c in valid:
        sum_x += _v(c, "x")
        sum_y += _v(c, "y")
        rr = _v(c, "r")
        if rr > r_max:
            r_max = rr
    raw_x = sum_x // len(valid)
    raw_y = sum_y // len(valid)
    r = r_max

    # ---- 多帧平滑 ----
    ring_xs.append(raw_x)
    ring_ys.append(raw_y)
    if len(ring_xs) > RING_WIN:
        ring_xs.pop(0)
        ring_ys.pop(0)

    cx = sum(ring_xs) // len(ring_xs)
    cy = sum(ring_ys) // len(ring_ys)

    # ---- 数字识别 ----
    num_raw = 0
    if DIGIT_ENABLE and tpl_loaded:
        half = max(20, int(r * 0.9))
        rx = max(0, cx - half)
        ry = max(0, cy - half)
        rw = min(half * 2, img.width() - rx)
        rh = min(half * 2, img.height() - ry)

        if rw > 20 and rh > 20:
            roi = (rx, ry, rw, rh)
            for n, tpl in tpl_loaded:
                th = TPL_THRESHOLD.get(n, 0.55)
                try:
                    hit = img.find_template(tpl, th, roi=roi,
                                            step=TPL_STEP,
                                            search=SEARCH_EX)
                except Exception:
                    hit = None
                if hit:
                    num_raw = n
                    break

            print("RING num_raw=%d roi=%d,%d,%d,%d"
                  % (num_raw, rx, ry, rw, rh))

    # ---- 多帧投票 ----
    num_hist.append(num_raw)
    if len(num_hist) > NUM_VOTE_WIN:
        num_hist.pop(0)

    best_num = 0
    best_cnt = 0
    for v in set(num_hist):
        if v == 0:
            continue
        c_cnt = num_hist.count(v)
        if c_cnt > best_cnt:
            best_cnt = c_cnt
            best_num = v

    num = best_num if best_cnt >= NUM_VOTE_NEED else 0

    dx, dy = to_mm(cx, cy)

    # ★ 更新全局结果
    last_ring_found = 1
    last_ring_dx = dx
    last_ring_dy = dy

    send("$RING,1,%d,%d" % (dx, dy))
    print("RING dx=%d dy=%d r=%d raw=%d num=%d hist=%s"
          % (dx, dy, r, num_raw, num, num_hist))

    send_align(img, cx, cy)

    img.draw_circle((cx, cy, r), color=255)
    img.draw_cross((cx, cy), color=255, size=6)
    if num:
        img.draw_string((max(0, cx - 8), max(0, cy - 8)), str(num), color=255)

# ================================================================
#  第 11 节  任务码解析
# ================================================================
#  【格式】"156+123+516+231" 共 15 个字符
#    第 1 组 156 → 第一批颜色（1红 5黑 6浅蓝）
#    第 2 组 123 → 第一批放置位置（1号 2号 3号环）
#    第 3 组 516 → 第二批颜色
#    第 4 组 231 → 第二批在粗加工区的环号
#
#  【校验】4 组 × 3 位、颜色 1~6、位置 1~3，任何一项不合法就返回失败。


def parse_task(s):
    """解析任务码，成功返回 (颜色列表, 位置列表)，失败返回 (None, None)"""
    if len(s) != 15:                              # 长度必须是 15
        return None, None
    if s[3] != "+" or s[7] != "+" or s[11] != "+":  # 三个 + 号位置固定
        return None, None

    col = []          # 第一批颜色
    pos = []          # 第一批位置
    for i in range(3):                            # 逐位解析
        c = ord(s[i]) - ord("0")                  # 第 1 组第 i 位 = 颜色
        p = ord(s[4 + i]) - ord("0")              # 第 2 组第 i 位 = 位置
        if c < 1 or c > 6:                        # 颜色必须 1~6
            return None, None
        if p < 1 or p > 3:                        # 位置必须 1~3
            return None, None
        col.append(c)
        pos.append(p)

    return col, pos

# ================================================================
#  第 12 节  全流程自测
# ================================================================
#  【这段干什么】
#    上电后自动走一遍：读二维码 → 找三种颜色 → 找圆环，
#    全结果打印到终端。用来在没有主控的情况下验证整条链路。
#
#  【怎么用】
#    把顶部 AUTO_FLOW 改成 True，然后点运行。
#
#  【注意】
#    这只是"视觉侧"的流程演示，不做任何移动。
#    真正的比赛流程在主控 mission.c 里。


def run_flow():
    global target_color

    print("\n========== 全流程自测开始 ==========")

    # ---------- 阶段 1：读二维码 ----------
    print("[1/5] 读二维码（15 秒超时）...")
    set_mode(1)                                   # 切到二维码模式

    task = ""                                     # 存任务码
    t0 = now_ms()
    while ms_diff(now_ms(), t0) < 15000:          # 最多等 15 秒
        poll_cmd()
        img = cam.snapshot()
        if not ENABLE_QR:
            break
        codes = img.find_qrcodes()
        if codes:
            q = max(codes, key=lambda c: _v(c, "w") * _v(c, "h"))
            p = _v(q, "payload")
            if isinstance(p, (bytes, bytearray)):
                p = p.decode("utf-8", "ignore")
            p = (p or "").strip()
            if p:
                task = p
                break

    if not task:
        print("  ✗ 失败：15 秒内没读到二维码")
        return

    print("  ✓ 任务码 =", task)

    col, pos = parse_task(task)
    if not col:
        print("  ✗ 失败：任务码格式不合法")
        return
    print("  ✓ 第一批颜色 =", col, " 位置 =", pos)

    # ---------- 阶段 2~4：三个颜色 ----------
    for i in range(3):
        c = col[i]
        print("[%d/5] 找颜色 %d(%s)（8 秒超时）..." % (i + 2, c, COLOR_NAME[c]))

        target_color = c                          # 只找这个颜色
        set_mode(2)                               # 切颜色模式

        t0 = now_ms()
        ok = False
        while ms_diff(now_ms(), t0) < 8000:       # 最多等 8 秒
            poll_cmd()
            img = cam.snapshot()
            task_color(img)                       # 内部会更新全局结果
            if last_tt_stable and last_tt_color == c:
                ok = True
                break

        if ok:
            print("  ✓ 抓到 %s：dx=%d dy=%d"
                  % (COLOR_NAME[c], last_tt_dx, last_tt_dy))
        else:
            print("  ✗ 失败：8 秒内没等到 %s" % COLOR_NAME[c])

    # ---------- 阶段 5：圆环 ----------
    print("[5/5] 找圆环（8 秒超时）...")
    target_color = 0                              # 恢复"任何颜色"
    set_mode(3)                                   # 切圆环模式

    t0 = now_ms()
    ok = False
    while ms_diff(now_ms(), t0) < 8000:
        poll_cmd()
        img = cam.snapshot()
        task_ring(img)
        if last_ring_found:
            ok = True
            break

    if ok:
        print("  ✓ 圆环：dx=%d dy=%d" % (last_ring_dx, last_ring_dy))
    else:
        print("  ✗ 失败：8 秒内没找到圆环")

    print("========== 全流程自测结束 ==========\n")

# ================================================================
#  第 13 节  主循环
# ================================================================
#  【结构】收命令 → 拍一帧 → 按模式干活 → 心跳
#  【为什么心跳按时间】帧率低时"每 20 帧"会变成 6 秒一次，
#    主控 1.5 秒超时会误判断链。


print("vision v9 start, mount=%s, uart=%d@%d" % (MOUNT, UART_ID, BAUD))
print("digit=%s vga=%s tpl=%d auto_flow=%s"
      % (DIGIT_ENABLE, RING_VGA, len(tpl_loaded), AUTO_FLOW))

# ---- 全流程自测（如果开了）----
if AUTO_FLOW:
    run_flow()                                    # 跑一遍完整流程
    set_mode(0)                                   # 跑完回到空闲

last_hb_ms = now_ms()

while True:
    try:
        poll_cmd()                                # ① 收命令

        img = cam.snapshot()                      # ② 拍一帧

        if current_mode == 1:                     # ③ 按模式执行
            task_qr(img)
        elif current_mode == 2:
            task_color(img)
        elif current_mode == 3:
            task_ring(img)

        _frame_no += 1                            # 帧计数

        if ms_diff(now_ms(), last_hb_ms) >= HB_MS:   # ④ 心跳（按时间）
            last_hb_ms = now_ms()
            send("$HB,%d,%d" % (current_mode, 0))

    except Exception as e:
        try:
            print("ERR", e)
        except Exception:
            pass
        time.sleep(0.05)
