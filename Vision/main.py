# -*- coding: utf-8 -*-
# ================================================================
#  工创赛·智能搬运  视觉终端 v10.2（主控协议兼容版）
#  适配：OpenMV4 H7 Plus / v5.0 固件（csi 模块）
#
#  串口：UART3   P4 = TX  →  STM32 PB11
#                P5 = RX  ←  STM32 PB10
#                115200 8N1，三线共地
#
#  ============ v10.1 相对 v10.0 的改动 ============
#    ① stable 判定改为原始中心点窗口判断
#       —— 原版用滑动平均差分，慢转时容易误报停稳
#    ② TT / RING / STACK 零点、比例尺分开
#       —— 转盘 90mm、圆环 0mm、码垛 60mm 不能共用一套
#    ③ 增加画面轴 -> 车体轴的方向配置
#    ④ 修正曝光/白平衡锁定 API
#    ⑤ 增加可选模式 $MODE,5（码垛圆环）
#    ⑥ dx/dy 改为小数输出
#    ⑦ LED 启动灯提前到相机初始化之前
#
#  ============ 协议一览 ============
#    主控 → 视觉：$MODE,<0-5>   $TARGET,<0-6>   $ROI,x,y,w,h   $PING
#    视觉 → 主控：
#      $ACK,<m>                    模式切换确认
#      $HB,<m>,<fps>               心跳（每 500ms）
#      $QR,<任务码>                 二维码
#      $TT,<色>,<稳>,<dx>,<dy>      转盘物料
#      $RING,<found>,<dx>,<dy>[,<dth>[,<num>]]   圆环（dth/环号可选）
#      $CENTER,<found>,<dx>,<dy>    转盘盘心（主控暂不解析）
#      $VER,<版本>,<日期>           开机一次
# ================================================================

# ================================================================
#  身份证：每次复位先打印，用来确认跑的是哪一版
# ================================================================
import csi
import time
import image
from pyb import UART
from pyb import LED
from image import SEARCH_EX


VERSION = "v10.2"
BUILD = "2026-12-27"

print("")
print("==========================================")
print("  main.py = 视觉 %s   写入 %s" % (VERSION, BUILD))
print("  v10.1：v10 最小修复版")
print("==========================================")
print("")

# ================================================================
#  第 0 节  配置区（现场只改这里）
# ================================================================

# ---- 调试输出开关 ----
#  【True】每帧都打印（接 IDE 时看得清楚）
#  【False】只打关键信息（独立运行、没接电脑时建议 False）
PRINT_VERBOSE = False

# ---- 开机发一次 $VER（主控忽略，调试固件能看到）----
SEND_VER = True

MOUNT = "DOWN"       # 只用于启动日志；实际按 CAL["TT/RING/STACK"]
UART_ID = 3          # UART3 → P4/P5
BAUD = 115200        # 波特率，必须和主控一致
ENABLE_QR = True     # 是否启用二维码识别

# ---- 像素→毫米标定（单位：mm/像素）----
#  【为什么不再用一套 CAL】
#    TT    : 转盘物料，高度约 90mm，基准点约 (197,-45)
#    RING  : 地面圆环，高度 0mm，基准点约 (217,-45)
#    STACK : 码垛顶面，高度 60mm，基准点约 (217,-45)
#
#  高度不同，相机到目标的距离不同，mm/像素就不同。
#  零点和比例尺必须按这三种情况分别标定。
#
#  【每个字段】
#    zero : 目标正好在机械臂基准点 T 时的像素 (x,y)
#    kx   : 画面 x 方向每像素对应多少毫米
#    ky   : 画面 y 方向每像素对应多少毫米
#    ox/oy: 固定修正，先填 0
#
#  当前默认值只是占位，必须实车标定。
CAL = {
    "TT":    {"zero": (160, 120), "kx": 0.50, "ky": 0.50, "ox": 0, "oy": 0},
    "RING":  {"zero": (160, 120), "kx": 0.50, "ky": 0.50, "ox": 0, "oy": 0},
    "STACK": {"zero": (160, 120), "kx": 0.50, "ky": 0.50, "ox": 0, "oy": 0},
}

# 画面轴 -> 车体轴
# 目标前移 100mm 时 dx 应 +100，目标左移 100mm 时 dy 应 +100。
# 如果 x/y 互换，AXIS_SWAP=True；如果某一个方向反号，改 SIGN。
AXIS_SWAP = False
FWD_SIGN = 1
LEFT_SIGN = 1

# ---- 物料颜色阈值（LAB）----
#  【原理】L=亮度 0~100，A=绿(-)~红(+)，B=蓝(-)~黄(+)
#          光照变强时 L 变，A/B 基本不变，所以阈值能跨光照复用
#  【怎么调】OpenMV IDE → 工具 → 机器视野 → 阈值编辑器
thresholds = [
    (32, 57, 24, 54, -3, 28),      # 1 红
    (75, 98, -16, 6, 22, 49),      # 2 黄
    (20, 45, 5, 37, -67, -38),     # 3 蓝
    (49, 75, -50, -24, 10, 37),    # 4 绿
    (0, 19, -15, 26, -8, 11),      # 5 黑
    (65, 90, -17, 10, -32, -14),   # 6 浅蓝
]
COLOR_NAME = ["?", "红", "黄", "蓝", "绿", "黑", "浅蓝"]

# ---- 圆环里的数字识别 ----
DIGIT_ENABLE = False     # 当前主控不用数字，关闭更省时间
RING_VGA = False         # 保持 False；旧代码 VGA 没有同步缩放坐标

templates = [
    "1_small.pgm", "1_A_small.pgm",
    "2_small.pgm", "2_A_small.pgm",
    "3_small.pgm", "3_A_small.pgm",
]

# 每个数字独立阈值
TPL_THRESHOLD = {
    1: 0.85,
    2: 0.55,
    3: 0.45,
}

TPL_STEP = 4

# 数字多帧投票
NUM_VOTE_WIN = 5
NUM_VOTE_NEED = 3

# ---- 颜色识别参数 ----
LOST_FRAMES = 3      # 连续几帧没目标才报无目标
WINDOW = 5           # 输出坐标的滑动平均窗口
STABLE_NEED = 5      # 稳定判定至少需要的帧数
STABLE_WINDOW = 5    # 稳定判定窗口
STABLE_SPAN_PX = 3   # 窗口内最大-最小 <= 3 像素才算停稳

MIN_AREA = 100
AREA_MAX = 20000
CENTER_BAND = 160

# ---- 转盘物料跟踪 ----
# 转盘 6~10 秒一圈，物料每帧移动 5~10 像素。
# 记住上一帧位置，只在它周围 ±70 像素找，减少误检。
TRACK_HALF = 70
TRACK_MAX_LOST = 5

# ---- 转盘盘心检测 ----
PUCK_ENABLE = True
PUCK_R_MIN = 45
PUCK_R_MAX = 170
PUCK_THRESHOLD = 2000
PUCK_R_STEP = 5
PUCK_WARN_MM = 120

# ---- 圆环检测参数 ----
RING_THRESHOLD = 2500
RING_R_MIN = 15
RING_R_MAX = 60
RING_R_STEP = 4
RING_ROI = (60, 20, 200, 200)
RING_CENTER_LIM = 60
RING_WIN = 5

# ---- 朝向误差 dth ----
# 当前关闭：全画面最长直线容易受圆环/物料/地面纹理影响。
# 以后要验证时再改 True，并先单独确认 DTH_SIGN。
DTH_ENABLE = False
DTH_SIGN = 1.0
DTH_MAX_DEG = 20.0
DTH_MIN_LEN = 40

# ---- 心跳 ----
HB_MS = 500

# ================================================================
#  第 0.5 节  状态指示灯
# ================================================================
#  灯语：
#    蓝 ↔ 红    150ms   启动（连闪 3 轮）
#    绿 ↔ 灭    800ms   空闲  MODE 0
#    蓝 ↔ 绿    400ms   二维码 MODE 1
#    黄 ↔ 红    400ms   颜色  MODE 2
#    品红 ↔ 白  400ms   圆环  MODE 3
#    品红 ↔ 白  400ms   码垛  MODE 5
#    红 ↔ 灭    120ms   出错（持续 1.5 秒）

LED_R, LED_G, LED_B = 1, 2, 3


def led_set(r, g, b):
    """同时设置三个灯；1=亮 0=灭"""
    if r:
        LED(LED_R).on()
    else:
        LED(LED_R).off()
    if g:
        LED(LED_G).on()
    else:
        LED(LED_G).off()
    if b:
        LED(LED_B).on()
    else:
        LED(LED_B).off()


def led_off():
    """三个灯全灭"""
    led_set(0, 0, 0)


LED_PATTERN = {
    "ERR": ((1, 0, 0), (0, 0, 0), 120),   # 红   ↔ 灭     出错
    0:     ((0, 1, 0), (0, 0, 0), 800),   # 绿   ↔ 灭     空闲
    1:     ((0, 0, 1), (0, 1, 0), 400),   # 蓝   ↔ 绿     二维码
    2:     ((1, 1, 0), (1, 0, 0), 400),   # 黄   ↔ 红     颜色
    3:     ((1, 0, 1), (1, 1, 1), 400),   # 品红 ↔ 白     圆环
    5:     ((1, 0, 1), (1, 1, 1), 400),   # 品红 ↔ 白     码垛圆环
}

_led_last = 0
_led_phase = 0
_led_key = None
_led_err_until = 0


def led_boot():
    """启动提示：蓝红交替 3 轮，只执行一次，阻塞约 0.9 秒。"""
    for _ in range(3):
        led_set(0, 0, 1)      # 蓝
        time.sleep(0.15)
        led_set(1, 0, 0)      # 红
        time.sleep(0.15)
    led_off()


def led_error():
    """报错：接下来 1.5 秒红闪"""
    global _led_err_until
    _led_err_until = now_ms() + 1500


def led_tick(mode):
    """
    主循环每帧调用一次；非阻塞。
    用时间戳比较代替 sleep，所以不会拖慢拍照。
    """
    global _led_last, _led_phase, _led_key

    key = "ERR" if ms_diff(_led_err_until, now_ms()) > 0 else mode

    pat = LED_PATTERN.get(key)
    if pat is None:
        pat = LED_PATTERN[0]

    if key != _led_key:
        _led_key = key
        _led_phase = 0
        _led_last = now_ms()
        c = pat[0]
        led_set(c[0], c[1], c[2])
        return

    if ms_diff(now_ms(), _led_last) < pat[2]:
        return

    _led_last = now_ms()
    _led_phase = 1 - _led_phase
    c = pat[_led_phase]
    led_set(c[0], c[1], c[2])

# ================================================================
#  第 1 节  工具函数
# ================================================================


def _v(obj, name):
    """取对象属性：是方法就调用，是值就直接返回（兼容不同固件）"""
    a = getattr(obj, name)
    return a() if callable(a) else a


_frame_no = 0


def now_ms():
    """返回毫秒时间戳；固件没有 ticks_ms 就用帧号粗略估算"""
    try:
        return time.ticks_ms()
    except Exception:
        return _frame_no * 66


def ms_diff(a, b):
    """返回 a-b 的毫秒差；兼容有没有 ticks_diff 的固件"""
    try:
        return time.ticks_diff(a, b)
    except Exception:
        return a - b


def vprint(*args):
    """受 PRINT_VERBOSE 控制的打印"""
    if PRINT_VERBOSE:
        print(*args)


def _is_stable(pxs, pys):
    """
    用最近 STABLE_WINDOW 帧的原始中心点判断是否停稳。

    为什么不用滑动平均差分：
      匀速运动时，滑动平均每帧的增量等于真实速度；
      如果速度小于原阈值 10，连续多帧都会“看起来没变化”，
      从而误报停稳。
    """
    if len(pxs) < STABLE_NEED or len(pys) < STABLE_NEED:
        return 0
    if (max(pxs) - min(pxs)) <= STABLE_SPAN_PX and \
       (max(pys) - min(pys)) <= STABLE_SPAN_PX:
        return 1
    return 0

# ================================================================
#  第 2 节  摄像头初始化
# ================================================================

# 先闪启动灯：放在相机初始化之前，
# 这样即使相机初始化失败也能先看到程序有没有起来。


led_boot()

cam = csi.CSI()                  # 创建摄像头对象
cam.reset()                      # 复位
cam.pixformat(csi.RGB565)        # 彩色
cam.framesize(csi.QVGA)          # 320×240

cam.vflip(True)                  # 垂直翻转
cam.hmirror(True)                # 水平镜像

for _ in range(30):              # 预热 30 帧让曝光稳定
    cam.snapshot()

cam.auto_gain(True)              # 打开自动增益
cam.auto_whitebal(True)          # 打开自动白平衡
try:
    cam.auto_exposure(True)      # 打开自动曝光
except Exception:
    pass

for _ in range(20):              # 自动跑 20 帧
    cam.snapshot()

# 锁曝光
try:
    exp = cam.exposure_us()
    cam.auto_exposure(False, exposure_us=exp)
except Exception as e:
    print("exposure lock failed:", e)

# 锁增益
try:
    gain = cam.gain_db()
    cam.auto_gain(False, gain_db=gain)
except Exception as e:
    print("gain lock failed:", e)
    try:
        cam.auto_gain(False)
    except Exception:
        pass

# 锁白平衡
try:
    gains = cam.rgb_gain_db()
    cam.auto_whitebal(False, rgb_gain_db=gains)
except Exception as e:
    print("whitebal lock failed:", e)
    try:
        cam.auto_whitebal(False)
    except Exception:
        pass

uart = UART(UART_ID, BAUD)

# ================================================================
#  第 3 节  模板预加载
# ================================================================
# image.Image() 读 SD 卡约 30ms/张，所以开机读一次缓存。
# 当前 DIGIT_ENABLE=False，不会加载，也不会影响主流程。
tpl_loaded = []
if DIGIT_ENABLE:
    for t in templates:
        try:
            n = int("".join(c for c in t if c.isdigit()))
            tpl_loaded.append((n, image.Image(t)))
            print("tpl OK", t)
        except Exception as e:
            print("tpl FAIL", t, e)

# ================================================================
#  第 4 节  通信层
# ================================================================
# $HB 保持每 500ms 一次；当前主控虽不消费，但保留无副作用。


def send(msg):
    """发一帧：统一补换行；失败也不让主循环崩"""
    try:
        uart.write(msg + "\n")
    except Exception:
        pass


rxbuf = bytearray()

current_mode = 0         # 0空闲 1二维码 2颜色 3圆环 5码垛圆环
target_color = 0         # 0=任何颜色，1~6=只找这个
roi_rect = None          # 自定义搜索区域

# —— 颜色识别状态 ——
xs, ys = [], []
raw_xs, raw_ys = [], []
_last_color = -1

# —— 圆环识别状态 ——
ring_xs, ring_ys = [], []
num_hist = []

# —— 转盘物料跟踪状态 ——
_track_cx = -1
_track_cy = -1
_track_lost = 0

# —— 盘心检测节流 ——
_puck_last_ms = 0

lost_cnt = 0
last_hb_ms = 0


# F407 live view: send exactly one frame per idle-mode request.
# ASCII chunks cannot introduce a command or a fake detection in the line parser.
import binascii
preview_request = None

def preview_send(img, token):
    try:
        small = img.copy(x_scale=0.5, y_scale=0.5)
        if small.width() != 160 or small.height() != 120:
            raise ValueError("preview size")
        jpg = small.compress(quality=35)
        data = memoryview(jpg)
        n = len(data)
        if n > 12288 or n < 4:
            raise ValueError("preview length")
        for offset in range(0, n, 48):
            chunk = binascii.b2a_base64(data[offset:offset+48]).strip()
            send("$V,%d,%d,%s" % (token, offset, chunk.decode()))
        send("$VE,%d,%d,%d" % (token, n, sum(data) & 65535))
    except Exception as exc:
        print("Preview:", exc)
        send("$VE,%d,0,0" % token)

def handle_cmd(line):
    """解析一行命令；任何异常都不能让主循环挂掉"""
    global current_mode, target_color, roi_rect, preview_request
    global xs, ys, raw_xs, raw_ys, _last_color, lost_cnt

    if not line or line[0] != "$":
        return

    body = line.split("*")[0]        # 去掉 NMEA 校验
    p = body.split(",")
    cmd = p[0].upper()

    # ---------- $MODE,<0-5> 切模式 ----------
    if cmd == "$VIEW" and len(p) == 2 and current_mode == 0:
        try:
            token = int(p[1])
            if 0 < token <= 65535:
                preview_request = token
        except ValueError:
            pass
    elif cmd == "$MODE" and len(p) >= 2:
        preview_request = None
        try:
            m = int(p[1])
        except Exception:
            return
        if 0 <= m <= 5 and m != current_mode:
            set_mode(m)
            send("$ACK,%d" % m)
            print("mode -> %d" % m)

    # ---------- $TARGET,<0-6> 指定颜色 ----------
    elif cmd == "$TARGET" and len(p) >= 2:
        try:
            target_color = int(p[1])
        except Exception:
            return
        print("target -> %d" % target_color)

    # ---------- $ROI,x,y,w,h ----------
    elif cmd == "$ROI" and len(p) >= 5:
        try:
            roi_rect = (int(p[1]), int(p[2]), int(p[3]), int(p[4]))
        except Exception:
            roi_rect = None
        print("roi ->", roi_rect)

    # ---------- $PING ----------
    elif cmd == "$PING":
        send("$HB,%d,0" % current_mode)


def poll_cmd():
    """
    非阻塞读串口，按换行切行。
    MicroPython 的 bytearray 不支持 del buf[a:b]，用切片重赋。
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
        rxbuf = rxbuf[-128:]

    while True:
        i = rxbuf.find(b"\n")
        if i < 0:
            break
        line = bytes(rxbuf[:i]).decode("utf-8", "ignore").strip()
        rxbuf = rxbuf[i + 1:]
        try:
            handle_cmd(line)
        except Exception:
            pass

# ================================================================
#  第 5 节  模式切换
# ================================================================


def set_mode(m):
    global current_mode, xs, ys, raw_xs, raw_ys, _last_color
    global ring_xs, ring_ys, num_hist, lost_cnt
    global _track_cx, _track_cy, _track_lost, _led_key

    current_mode = m

    xs, ys = [], []
    raw_xs, raw_ys = [], []
    _last_color = -1

    ring_xs, ring_ys = [], []
    num_hist = []
    lost_cnt = 0

    _track_cx = -1
    _track_cy = -1
    _track_lost = 0
    _led_key = None

    try:
        if m == 3 or m == 5:
            cam.pixformat(csi.GRAYSCALE)
            if DIGIT_ENABLE and RING_VGA:
                cam.framesize(csi.VGA)
            else:
                cam.framesize(csi.QVGA)
        else:
            cam.pixformat(csi.RGB565)
            cam.framesize(csi.QVGA)

        cam.snapshot()
        cam.snapshot()
        cam.snapshot()
    except Exception:
        pass

# ================================================================
#  第 6 节  坐标换算
# ================================================================


def to_mm(px, py, kind):
    """
    像素 -> 车体偏差(mm)。

    kind = "TT" / "RING" / "STACK"
    输出约定：车体前方 +x，车体左侧 +y。
    """
    c = CAL[kind]
    dx = (px - c["zero"][0]) * c["kx"] + c["ox"]
    dy = (py - c["zero"][1]) * c["ky"] + c["oy"]

    if AXIS_SWAP:
        dx, dy = dy, dx

    return dx * FWD_SIGN, dy * LEFT_SIGN

# ================================================================
#  第 6.5 节  盘心检测 & 朝向误差
# ================================================================


def find_puck(img):
    """找转盘盘心（场地里最大的圆），返回 (cx,cy,r) 或 None。"""
    if not PUCK_ENABLE:
        return None

    try:
        circles = img.find_circles(threshold=PUCK_THRESHOLD,
                                   x_margin=20, y_margin=20, r_margin=20,
                                   r_min=PUCK_R_MIN, r_max=PUCK_R_MAX,
                                   r_step=PUCK_R_STEP)
    except Exception:
        return None

    if not circles:
        return None

    best = None
    best_r = 0
    for c in circles:
        rr = _v(c, "r")
        if rr > best_r:
            best_r = rr
            best = c
    if best is None:
        return None

    return _v(best, "x"), _v(best, "y"), best_r


def _axis_dev(theta):
    """把 0~179 度的线角度换算成离最近坐标轴的偏差（-45~+45）。"""
    if theta <= 45.0:
        return theta
    if theta <= 90.0:
        return 90.0 - theta
    if theta <= 135.0:
        return -(theta - 90.0)
    return -(180.0 - theta)


def find_dth(img):
    """用画面最长直线算车头朝向误差；当前 DTH_ENABLE=False，不启用。"""
    if not DTH_ENABLE:
        return 0.0, False

    try:
        lines = img.find_line_segments(threshold=1200,
                                       theta_margin=15, rho_margin=15)
    except Exception:
        return 0.0, False

    if not lines:
        return 0.0, False

    best = max(lines, key=lambda seg: _v(seg, "length"))
    if _v(best, "length") < DTH_MIN_LEN:
        return 0.0, False

    ang = _axis_dev(_v(best, "theta")) * DTH_SIGN

    if abs(ang) > DTH_MAX_DEG:
        return 0.0, False

    return ang, True

# ================================================================
#  第 7 节  模式 1：二维码
# ================================================================


def task_qr(img):
    if not ENABLE_QR:
        return

    codes = img.find_qrcodes()
    if not codes:
        send("$QR,")
        return

    q = max(codes, key=lambda c: _v(c, "w") * _v(c, "h"))

    payload = _v(q, "payload")
    if isinstance(payload, (bytes, bytearray)):
        payload = payload.decode("utf-8", "ignore")
    payload = (payload or "").strip()

    send("$QR,%s" % payload)
    print("QR:%s" % payload)

    cx = _v(q, "x") + _v(q, "w") // 2
    cy = _v(q, "y") + _v(q, "h") // 2

    img.draw_rectangle(_v(q, "rect"), color=(0, 255, 0))
    img.draw_cross((cx, cy), color=(255, 0, 0), size=6)

# ================================================================
#  第 8 节  模式 2：物料颜色
# ================================================================


def task_color(img):
    global xs, ys, raw_xs, raw_ys, _last_color, lost_cnt
    global _track_cx, _track_cy, _track_lost
    global _puck_last_ms

    if 1 <= target_color <= 6:
        ths = [thresholds[target_color - 1]]
        merge = True
    else:
        ths = thresholds
        merge = False

    # 优先跟踪窗口，找不到再退回全画面
    use_roi = roi_rect
    if _track_cx >= 0:
        rx = max(0, _track_cx - TRACK_HALF)
        ry = max(0, _track_cy - TRACK_HALF)
        rw = min(TRACK_HALF * 2, img.width() - rx)
        rh = min(TRACK_HALF * 2, img.height() - ry)
        if rw > 10 and rh > 10:
            use_roi = (rx, ry, rw, rh)

    blobs = img.find_blobs(ths,
                           pixels_threshold=MIN_AREA,
                           area_threshold=MIN_AREA,
                           merge=merge,
                           roi=use_roi)

    if not blobs and use_roi is not roi_rect:
        _track_lost += 1
        if _track_lost >= TRACK_MAX_LOST:
            _track_cx = -1
            _track_cy = -1
            _track_lost = 0
        blobs = img.find_blobs(ths,
                               pixels_threshold=MIN_AREA,
                               area_threshold=MIN_AREA,
                               merge=merge,
                               roi=roi_rect)
    else:
        _track_lost = 0

    gx, gy = CAL["TT"]["zero"]

    valid = []
    if blobs:
        for b in blobs:
            if _v(b, "area") > AREA_MAX:
                continue
            if abs(_v(b, "cx") - gx) < CENTER_BAND and \
               abs(_v(b, "cy") - gy) < CENTER_BAND:
                valid.append(b)

    if not valid:
        lost_cnt += 1
        if lost_cnt >= LOST_FRAMES:
            send("$TT,0,0,0,0")
            xs, ys = [], []
            raw_xs, raw_ys = [], []
            _last_color = -1
            _track_cx = -1
            _track_cy = -1
            _track_lost = 0
        return

    lost_cnt = 0

    def _dist2(b):
        ddx = _v(b, "cx") - gx
        ddy = _v(b, "cy") - gy
        return ddx * ddx + ddy * ddy

    t = min(valid, key=_dist2)

    if 1 <= target_color <= 6:
        color = target_color
    else:
        code = _v(t, "code")
        color = 0
        for i in range(len(thresholds)):
            if code & (1 << i):
                color = i + 1
                break
    if color == 0:
        return

    cx, cy = _v(t, "cx"), _v(t, "cy")

    # 换颜色时清空平滑/稳定/跟踪，避免把不同物料混在一起
    if color != _last_color:
        xs, ys = [], []
        raw_xs, raw_ys = [], []
        _last_color = color
        _track_cx = -1
        _track_cy = -1
        _track_lost = 0

    _track_cx = cx
    _track_cy = cy

    # 输出坐标平滑
    xs.append(cx)
    ys.append(cy)
    if len(xs) > WINDOW:
        xs.pop(0)
        ys.pop(0)
    ax = sum(xs) // len(xs)
    ay = sum(ys) // len(ys)

    # 稳定判定：用原始点
    raw_xs.append(cx)
    raw_ys.append(cy)
    if len(raw_xs) > STABLE_WINDOW:
        raw_xs.pop(0)
        raw_ys.pop(0)

    stable = _is_stable(raw_xs, raw_ys)

    dx, dy = to_mm(ax, ay, "TT")
    send("$TT,%d,%d,%.1f,%.1f" % (color, stable, dx, dy))

    if stable:
        vprint("TT color=%d(%s) dx=%.1f dy=%.1f"
               % (color, COLOR_NAME[color], dx, dy))

    # 盘心检测：主控当前不解析，保留原功能
    now2 = now_ms()
    if PUCK_ENABLE and ms_diff(now2, _puck_last_ms) >= 200:
        _puck_last_ms = now2
        puck = find_puck(img)
        if puck:
            pcx, pcy, pr = puck
            pdx, pdy = to_mm(pcx, pcy, "TT")
            send("$CENTER,1,%.1f,%.1f" % (pdx, pdy))
            if abs(pdx) > PUCK_WARN_MM or abs(pdy) > PUCK_WARN_MM:
                vprint("!! 车偏太多：盘心 dx=%.1f dy=%.1f（门限 %d）"
                       % (pdx, pdy, PUCK_WARN_MM))
            img.draw_circle((pcx, pcy, pr), color=(0, 0, 255))
            img.draw_cross((pcx, pcy), color=(255, 255, 0), size=8)
        else:
            send("$CENTER,0,0,0")

    img.draw_rectangle(_v(t, "rect"), color=(0, 255, 0))
    img.draw_cross((ax, ay), color=(255, 0, 0), size=6)

# ================================================================
#  第 9 节  模式 3/5：圆环 + 数字 + 朝向
# ================================================================


def task_ring(img):
    global lost_cnt, ring_xs, ring_ys, num_hist

    kind = "STACK" if current_mode == 5 else "RING"

    circles = None
    try:
        circles = img.find_circles(threshold=RING_THRESHOLD,
                                   x_margin=10, y_margin=10, r_margin=10,
                                   r_min=RING_R_MIN, r_max=RING_R_MAX,
                                   r_step=RING_R_STEP,
                                   roi=RING_ROI)
    except Exception:
        circles = None

    gx, gy = CAL[kind]["zero"]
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
            send("$RING,0,0,0")
        return

    lost_cnt = 0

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

    ring_xs.append(raw_x)
    ring_ys.append(raw_y)
    if len(ring_xs) > RING_WIN:
        ring_xs.pop(0)
        ring_ys.pop(0)

    cx = sum(ring_xs) // len(ring_xs)
    cy = sum(ring_ys) // len(ring_ys)

    # 数字识别：当前 DIGIT_ENABLE=False，基本不会执行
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

    dx, dy = to_mm(cx, cy, kind)
    dth, dth_ok = find_dth(img)

    # 主控兼容：无环号时只发 4 字段；有环号而 dth 关闭时补 0 占位，
    # 让第 6 字段始终是环号，不能把环号误当成第 5 字段 dth。
    if dth_ok and num:
        send("$RING,1,%.1f,%.1f,%.1f,%d" % (dx, dy, dth, num))
        vprint("RING dx=%.1f dy=%.1f r=%d num=%d dth=%.1f"
               % (dx, dy, r, num, dth))
    elif dth_ok:
        vprint("RING dx=%.1f dy=%.1f r=%d num=%d dth=%.1f"
               % (dx, dy, r, num, dth))
        send("$RING,1,%.1f,%.1f,%.1f" % (dx, dy, dth))
    elif num:
        send("$RING,1,%.1f,%.1f,0,%d" % (dx, dy, num))
        vprint("RING dx=%.1f dy=%.1f r=%d num=%d dth=off"
               % (dx, dy, r, num))
    else:
        send("$RING,1,%.1f,%.1f" % (dx, dy))
        vprint("RING dx=%.1f dy=%.1f r=%d raw=%d num=%d hist=%s"
               % (dx, dy, r, num_raw, num, num_hist))

    img.draw_circle((cx, cy, r), color=255)
    img.draw_cross((cx, cy), color=255, size=6)
    if num:
        img.draw_string((max(0, cx - 8), max(0, cy - 8)), str(num), color=255)

# ================================================================
#  第 10 节  主循环
# ================================================================


print("vision %s start, mount=%s, uart=%d@%d" % (VERSION, MOUNT, UART_ID, BAUD))
print("digit=%s vga=%s tpl=%d verbose=%s dth=%s puck=%s"
      % (DIGIT_ENABLE, RING_VGA, len(tpl_loaded),
         PRINT_VERBOSE, DTH_ENABLE, PUCK_ENABLE))

if SEND_VER:
    send("$VER,%s,%s" % (VERSION, BUILD))

last_hb_ms = now_ms()

while True:
    try:
        poll_cmd()
        led_tick(current_mode)

        img = cam.snapshot()

        if current_mode == 0 and preview_request is not None:
            token = preview_request
            preview_request = None
            preview_send(img, token)
        elif current_mode == 1:
            task_qr(img)
        elif current_mode == 2:
            task_color(img)
        elif current_mode == 3 or current_mode == 5:
            task_ring(img)

        _frame_no += 1

        if ms_diff(now_ms(), last_hb_ms) >= HB_MS:
            last_hb_ms = now_ms()
            send("$HB,%d,0" % current_mode)

    except Exception as e:
        try:
            print("ERR", e)
        except Exception:
            pass
        led_error()
        time.sleep(0.05)
