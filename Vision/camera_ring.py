# -*- coding: utf-8 -*-
# ================================================================
#  ring_only_v10_2.py —— 从 v10.2 里单独抽出的“圆环识别”
#  适配：OpenMV4 H7 Plus / v5.0 固件（csi 模块）
#
#  【它做什么】
#    每帧找圆环 → 算圆心相对基准点 T 的偏差 → 发 $RING
#    只做圆环，不含二维码、颜色识别、盘心、dth
#
#  【协议】
#    主控 → 视觉：$MODE,<n>   $PING
#    视觉 → 主控：
#      $RING,<found>,<dx>,<dy>,<dth>,<num>
#        found : 1=找到 0=没找到
#        dx/dy : 相对基准点 T 的偏差（mm，前+ 左+）
#        dth   : 朝向误差，本文件固定 0.0（占位，主控现在不用）
#        num   : 环号 0~6（0=没认出）
#      $HB,<m>,0      每 500ms
#      $ACK,<m>       模式切换确认
#      $VER,...       开机一次
# ================================================================

# ================================================================
#  0. 导入
# ================================================================
import csi
import time
import image
from pyb import UART
from pyb import LED
from image import SEARCH_EX


VERSION = "ring v10.2"
BUILD = "2026-12-27"

print("")
print("==========================================")
print("  %s   写入 %s" % (VERSION, BUILD))
print("  只跑圆环识别")
print("==========================================")
print("")

# ================================================================
#  1. 配置（现场只改这里）
# ================================================================

# ---- 调试开关 ----
PRINT_VERBOSE = True      # True：打印 px/dx/dy/num（标定用）
DRAW_DEBUG = True         # True：在图上画圆和十字

# ---- 是否跟随主控 $MODE ----
# False：一直跑圆环（单机/只要圆环时用）
# True ：只有主控发 $MODE,3 或 $MODE,5 时才跑
FOLLOW_MODE = False

# ---- 串口 ----
UART_ID = 3               # UART3 → P4/P5
BAUD = 115200

# ---- 圆环标定 ----
#  zero : 圆环中心正好在基准点 T 时的像素 (x,y)
#  kx   : 画面 x 方向每像素 = 多少 mm
#  ky   : 画面 y 方向每像素 = 多少 mm
#  ox/oy: 固定修正，先 0
#  当前是占位值，必须实车标定！
CAL = {
    "RING": {"zero": (160, 120), "kx": 0.50, "ky": 0.50, "ox": 0, "oy": 0},
}

# 画面轴 -> 车体轴
# 前移 100mm 时 dx 应 +100；左移 100mm 时 dy 应 +100
AXIS_SWAP = False
FWD_SIGN = 1
LEFT_SIGN = 1

# ---- 数字识别（环号）----
# 新主控 integrated.c 要 v.number == wanted，环号不对整条 align 都不过
DIGIT_ENABLE = True
templates = [
    "1_small.pgm", "1_A_small.pgm",
    "2_small.pgm", "2_A_small.pgm",
    "3_small.pgm", "3_A_small.pgm",
]
TPL_THRESHOLD = {1: 0.75, 2: 0.55, 3: 0.50}
TPL_STEP = 4
NUM_VOTE_WIN = 5
NUM_VOTE_NEED = 3

# ---- 圆环检测参数 ----
RING_THRESHOLD = 2500
RING_R_MIN = 15
RING_R_MAX = 60
RING_R_STEP = 4
RING_ROI = (60, 20, 200, 200)   # 只在画面这块里找
RING_CENTER_LIM = 60            # 圆心离 zero 超过就忽略
RING_WIN = 5                    # 圆心平滑窗口（帧）
LOST_FRAMES = 3                 # 连续几帧没目标才报 found=0

# ---- 朝向误差 dth（固定 0，仅占位）----
DTH_ENABLE = False
DTH_SIGN = 1.0
DTH_MAX_DEG = 20.0
DTH_MIN_LEN = 40

# ---- 心跳 ----
HB_MS = 500

# ================================================================
#  2. 状态灯
# ================================================================
LED_R, LED_G, LED_B = 1, 2, 3


def led_set(r, g, b):
    """1=亮 0=灭"""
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
    led_set(0, 0, 0)


def led_boot():
    """启动：蓝红交替 3 轮"""
    for _ in range(3):
        led_set(0, 0, 1)
        time.sleep(0.15)
        led_set(1, 0, 0)
        time.sleep(0.15)
    led_off()


_led_last = 0
_led_on = False


def led_tick():
    """每帧调一次；品红↔白闪，表示正在跑圆环"""
    global _led_last, _led_on
    now = _ms()
    if _diff(now, _led_last) < 400:
        return
    _led_last = now
    _led_on = not _led_on
    if _led_on:
        led_set(1, 0, 1)
    else:
        led_set(1, 1, 1)


# ================================================================
#  3. 工具函数
# ================================================================
def _v(obj, name):
    """兼容：属性是方法就调用，不是就直接返回"""
    a = getattr(obj, name)
    return a() if callable(a) else a


_frame_no = 0


def _ms():
    """当前毫秒时间"""
    try:
        return time.ticks_ms()
    except Exception:
        return _frame_no * 66


def _diff(a, b):
    """a-b 的毫秒差"""
    try:
        return time.ticks_diff(a, b)
    except Exception:
        return a - b


def vprint(*args):
    if PRINT_VERBOSE:
        print(*args)

# ================================================================
#  4. 相机初始化
# ================================================================
led_boot()

cam = csi.CSI()
cam.reset()
cam.pixformat(csi.GRAYSCALE)     # 圆环用灰度（快）
cam.framesize(csi.QVGA)          # 320×240
cam.vflip(True)                  # 垂直翻转
cam.hmirror(True)                # 水平镜像

for _ in range(30):
    cam.snapshot()

cam.auto_gain(True)
cam.auto_whitebal(True)
try:
    cam.auto_exposure(True)
except Exception:
    pass

for _ in range(20):
    cam.snapshot()

# 锁曝光
try:
    exp = cam.exposure_us()
    cam.auto_exposure(False, exposure_us=exp)
    print("exposure locked:", exp)
except Exception as e:
    print("exposure lock failed:", e)

# 锁增益
try:
    gain = cam.gain_db()
    cam.auto_gain(False, gain_db=gain)
    print("gain locked:", gain)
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
    print("whitebal locked:", gains)
except Exception as e:
    print("whitebal lock failed:", e)
    try:
        cam.auto_whitebal(False)
    except Exception:
        pass

uart = UART(UART_ID, BAUD)

# ================================================================
#  5. 模板预加载
# ================================================================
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
#  6. 通信
# ================================================================
def send(msg):
    """发一行（补换行）；失败不影响主循环"""
    try:
        uart.write(msg + "\n")
    except Exception:
        pass


rxbuf = bytearray()
current_mode = 0
last_hb_ms = 0


def handle_cmd(line):
    """解析主控命令：$MODE / $PING（$TARGET/$ROI 本文件不用）"""
    global current_mode
    if not line or line[0] != "$":
        return
    p = line.split("*")[0].split(",")
    cmd = p[0].upper()

    if cmd == "$MODE" and len(p) >= 2:
        try:
            m = int(p[1])
        except Exception:
            return
        if 0 <= m <= 5 and (FOLLOW_MODE or m == current_mode):
            if m != current_mode:
                current_mode = m
                print("mode -> %d" % m)
        send("$ACK,%d" % m)      # 无论跟不跟，都回 ACK
    elif cmd == "$PING":
        send("$HB,%d,0" % current_mode)


def poll_cmd():
    """非阻塞读串口，按换行切行"""
    global rxbuf
    try:
        n = uart.any()
        if n:
            data = uart.read(n)
            if data:
                rxbuf.extend(data)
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
#  7. 像素 → 毫米
# ================================================================
def to_mm(px, py):
    """圆环中心像素 → 车体偏差（前+ 左+，mm）"""
    c = CAL["RING"]
    dx = (px - c["zero"][0]) * c["kx"] + c["ox"]
    dy = (py - c["zero"][1]) * c["ky"] + c["oy"]

    if AXIS_SWAP:
        dx, dy = dy, dx

    return dx * FWD_SIGN, dy * LEFT_SIGN

# ================================================================
#  8. 朝向误差 dth（默认关，只是占位）
# ================================================================
def _axis_dev(theta):
    """线角度 → 离最近坐标轴的偏差（-45~+45）"""
    if theta <= 45.0:
        return theta
    if theta <= 90.0:
        return 90.0 - theta
    if theta <= 135.0:
        return -(theta - 90.0)
    return -(180.0 - theta)


def find_dth(img):
    """用最长直线算朝向误差；当前 DTH_ENABLE=False，不启用"""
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
#  9. 圆环识别（核心）
# ================================================================
ring_xs, ring_ys = [], []
num_hist = []
lost_cnt = 0


def task_ring(img):
    global ring_xs, ring_ys, num_hist, lost_cnt

    # ---- 找圆 ----
    circles = None
    try:
        circles = img.find_circles(threshold=RING_THRESHOLD,
                                   x_margin=10, y_margin=10, r_margin=10,
                                   r_min=RING_R_MIN, r_max=RING_R_MAX,
                                   r_step=RING_R_STEP,
                                   roi=RING_ROI)
    except Exception:
        circles = None

    gx, gy = CAL["RING"]["zero"]

    # ---- 只保留圆心在 zero 附近的 ----
    valid = []
    if circles:
        for c in circles:
            if abs(_v(c, "x") - gx) < RING_CENTER_LIM and \
               abs(_v(c, "y") - gy) < RING_CENTER_LIM:
                valid.append(c)

    # ---- 找不到 ----
    if not valid:
        lost_cnt += 1
        if lost_cnt >= LOST_FRAMES:
            ring_xs, ring_ys = [], []
            num_hist = []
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

    # ---- 数字识别（环号）----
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

    # ---- 换算 mm ----
    dx, dy = to_mm(cx, cy)
    dth, dth_ok = find_dth(img)

    # ---- 发 $RING（第5字段 dth 必须占位，第6字段是环号）----
    if dth_ok:
        send("$RING,1,%.1f,%.1f,%.1f,%d" % (dx, dy, dth, num))
        vprint("RING px=(%d,%d) dx=%.1f dy=%.1f r=%d num=%d dth=%.1f"
               % (cx, cy, dx, dy, r, num, dth))
    else:
        send("$RING,1,%.1f,%.1f,0.0,%d" % (dx, dy, num))
        vprint("RING px=(%d,%d) dx=%.1f dy=%.1f r=%d raw=%d num=%d hist=%s"
               % (cx, cy, dx, dy, r, num_raw, num, num_hist))

    # ---- 画图 ----
    if DRAW_DEBUG:
        img.draw_circle((cx, cy, r), color=255)
        img.draw_cross((cx, cy), color=255, size=6)
        if num:
            img.draw_string((max(0, cx - 8), max(0, cy - 8)),
                            str(num), color=255)

# ================================================================
#  10. 主循环
# ================================================================
print("ring_only start, follow_mode=%s, uart=%d@%d"
      % (FOLLOW_MODE, UART_ID, BAUD))
print("digit=%s tpl=%d verbose=%s" % (DIGIT_ENABLE, len(tpl_loaded), PRINT_VERBOSE))

send("$VER,%s,%s" % (VERSION, BUILD))
last_hb_ms = _ms()

while True:
    try:
        poll_cmd()
        led_tick()

        img = cam.snapshot()

        # FOLLOW_MODE=False：一直跑圆环
        # FOLLOW_MODE=True ：主控发 $MODE,3/5 才跑
        if (not FOLLOW_MODE) or current_mode == 3 or current_mode == 5:
            task_ring(img)

        _frame_no += 1

        if _diff(_ms(), last_hb_ms) >= HB_MS:
            last_hb_ms = _ms()
            send("$HB,%d,0" % current_mode)

    except Exception as e:
        try:
            print("ERR", e)
        except Exception:
            pass
        time.sleep(0.05)
