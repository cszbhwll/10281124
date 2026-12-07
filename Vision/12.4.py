# -*- coding: utf-8 -*-
# ================================================================
#  工创赛·智能搬运  视觉终端 v10.0（生产版）
#  适配：OpenMV4 H7 Plus / v5.0 固件（csi 模块）
#
#  串口：UART3   P4 = TX  →  STM32 PB11
#                P5 = RX  ←  STM32 PB10
#                115200 8N1，三线共地
#
#  ============ 这一版的特点 ============
#    ① 删除了所有自测代码（AUTO_FLOW / run_flow / parse_task）
#       —— 直接接上主控就能跑，不会自己抢控制权
#    ② 开启了 dth 朝向误差（主控 vision.h 里已支持的第 5 个字段）
#    ③ 新增 $CENTER 盘心检测，用于判断"车停得准不准"
#    ④ 转盘物料跟踪，转动时不容易丢
#    ⑤ 状态指示灯，不接电脑也能看出跑到哪一步
#    ⑥ 删除了 $ALIGN（主控不解析它，纯人工调试用）
#
#  ============ 协议一览 ============
#    主控 → 视觉：$MODE,<0-3>   $TARGET,<0-6>   $ROI,x,y,w,h   $PING
#    视觉 → 主控：
#      $ACK,<m>                    模式切换确认
#      $HB,<m>,<fps>               心跳（每 500ms）
#      $QR,<任务码>                 二维码
#      $TT,<色>,<稳>,<dx>,<dy>      转盘物料
#      $RING,<found>,<dx>,<dy>[,<dth>]   圆环（dth 可选）
#      $CENTER,<found>,<dx>,<dy>    转盘盘心（主控暂不解析，调试/预留）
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


VERSION = "v10.0"
BUILD = "2026-12-04"

print("")
print("==========================================")
print("  main.py = 视觉 %s   写入 %s" % (VERSION, BUILD))
print("  生产版：无自测代码，可直接接主控")
print("==========================================")
print("")

# ================================================================
#  第 0 节  配置区（现场只改这里）
# ================================================================

# ---- 调试输出开关 ----
#  【True】每帧都打印（接 IDE 时看得清楚）
#  【False】只打关键信息（独立运行、没接电脑时建议 False，省 CPU 和 USB）
PRINT_VERBOSE = True

# ---- 开机发一次 $VER（主控忽略，调试固件能看到）----
SEND_VER = True

MOUNT = "DOWN"       # 相机装法："DOWN"=朝下找物料/圆环  "GIMBAL"=前视找二维码
UART_ID = 3          # UART3 → P4/P5
BAUD = 115200        # 波特率，必须和主控一致
ENABLE_QR = True     # 是否启用二维码识别

# ---- 像素→毫米标定（单位：mm/像素）----
#  【怎么标定】
#    1. 物料放夹爪正下方 → 读像素坐标 cx0 → 填进 GRIPPER_PX
#    2. 物料左移 100mm → 读 cx1
#    3. kx = 100 / (cx0 - cx1)      （画面镜像时结果是负数，正常）
#  【注意】kx 随"相机到物料的距离"变化，所以要按高度分开标
CAL = {
    "DOWN":   {"kx": 0.50, "ky": 0.50, "ox": 0, "oy": 0},
    "GIMBAL": {"kx": 0.35, "ky": 0.35, "ox": 0, "oy": 0},
}

# ---- 夹爪在画面里的投影像素（所有偏差的零点）----
#  【原理】物料出现在这个像素时，它正好在夹爪正下方，dx=dy=0
#  【注意】相机装正上方、光轴对准理想点时，这里就是画面中心 (160,120)
GRIPPER_PX = {
    "DOWN":   (160, 120),
    "GIMBAL": (160, 120),
}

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
DIGIT_ENABLE = True      # 关掉可把帧率从 ~12fps 提到 ~15fps
RING_VGA = False         # 认不出时改 True：切 640×480，数字大 2 倍（但慢 4 倍）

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
    1: 0.85,
    2: 0.55,
    3: 0.45,
}

TPL_STEP = 4     # 模板搜索步长：4 比 2 快 4 倍

# ---- 数字多帧投票 ----
NUM_VOTE_WIN = 5     # 看最近 5 帧
NUM_VOTE_NEED = 3    # 至少 3 票相同才输出

# ---- 颜色识别参数 ----
LOST_FRAMES = 3      # 连续几帧没目标才报 found=0
WINDOW = 5           # 滑动平均窗口
STABLE_NEED = 5      # 连续几帧不跳算稳定
MIN_AREA = 100       # 色块最小面积
AREA_MAX = 20000     # 色块最大面积（超过 = 背景）
CENTER_BAND = 160    # 只认夹爪投影 ±160 像素内的块

# ---- 转盘物料跟踪 ----
#  【为什么需要】转盘 6~10 秒一圈，物料每帧移动 5~10 像素。
#                每帧全画面搜索容易误检到别处的同类色块；
#                记住上一帧位置只在周围找，命中率高得多。
TRACK_HALF = 70          # 跟踪窗口半边长（像素）
TRACK_MAX_LOST = 5       # 连续丢几帧后放弃跟踪，退回全画面

# ---- 转盘盘心检测 ----
#  【为什么需要】图纸上转盘位置是"距边 1100~1300mm"——有 200mm 不确定度。
#                盘心在场地上的位置是固定的，所以"盘心偏了多少"
#                就约等于"车相对理想停车位偏了多少"。
PUCK_ENABLE = True
PUCK_R_MIN = 45          # 盘心半径下限（像素）
PUCK_R_MAX = 170         # 半径上限
PUCK_THRESHOLD = 2000    # 霍夫投票门槛（比靶环低，因为可能被遮挡）
PUCK_R_STEP = 5          # 半径步长（粗一点更快）
PUCK_WARN_MM = 120       # 盘心偏差超过这值 → 警告"车偏太多"

# ---- 圆环检测参数 ----
RING_THRESHOLD = 2500    # 霍夫投票门槛
RING_R_MIN = 15          # 半径下限
RING_R_MAX = 60          # 半径上限
RING_R_STEP = 4          # 半径步长
RING_ROI = (60, 20, 200, 200)   # 只搜画面中心 200×200
RING_CENTER_LIM = 60     # 圆心必须落在夹爪投影 ±60 内
RING_WIN = 5             # 圆心多帧平滑窗口

# ---- 朝向误差 dth ----
#  【主控怎么用】vision.h 写明：$RING 的第 5 个可选字段是"车头朝向误差
#                （度，逆时针为正）"，mission.c 的 ring_target() 收到后
#                会顺便校正车头朝向，而不是只用陀螺仪/里程计。
#  【原理】车停得正时，场地上的区域边线在画面里应该是水平或垂直的。
#          检测画面里最长的直线段，看它偏离 0°/90° 多少度。
#  【风险】边线对比度不够、或画面里有别的直线时会算错。
#          所以下面留了 DTH_SIGN 和 DTH_MAX_DEG 两个保险。
DTH_ENABLE = True        # ★ 已开启
DTH_SIGN = 1.0           # ★ 符号；如果主控校正方向反了，改成 -1.0
DTH_MAX_DEG = 20.0       # 超过这个角度就不信，当作没算出来（回退到 3 字段）
DTH_MIN_LEN = 40         # 线段短于这个像素数就不可信

# ---- 心跳 ----
HB_MS = 500              # 每 500ms 发一次 $HB

# ================================================================
#  第 0.5 节  状态指示灯
# ================================================================
#  【这段干什么】
#    用板上的三色 LED 表示"程序跑到哪一步了"，不接电脑也能看。
#
#  【灯语表】
#    蓝 ↔ 红    150ms   启动（连闪 3 轮）→ 代码起来了
#    绿 ↔ 灭    800ms   空闲  MODE 0
#    蓝 ↔ 绿    400ms   二维码 MODE 1
#    黄 ↔ 红    400ms   颜色  MODE 2
#    品红 ↔ 白  400ms   圆环  MODE 3
#    红 ↔ 灭    120ms   出错（持续 1.5 秒）
#
#  【性能】全部非阻塞（时间戳比较，不用 sleep），不影响帧率。
#          只有 led_boot() 阻塞 0.9 秒，且只在开机执行一次。
#
#  【怎么确认颜色顺序】
#    先跑 led_check.py 依次点亮 LED(1)(2)(3)，
#    记下各是什么颜色，不一致就改下面这三个编号。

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


# 每个状态 = (颜色A, 颜色B, 切换间隔ms)
LED_PATTERN = {
    "ERR": ((1, 0, 0), (0, 0, 0), 120),   # 红   ↔ 灭     出错
    0:     ((0, 1, 0), (0, 0, 0), 800),   # 绿   ↔ 灭     空闲
    1:     ((0, 0, 1), (0, 1, 0), 400),   # 蓝   ↔ 绿     二维码
    2:     ((1, 1, 0), (1, 0, 0), 400),   # 黄   ↔ 红     颜色
    3:     ((1, 0, 1), (1, 1, 1), 400),   # 品红 ↔ 白     圆环
}

_led_last = 0        # 上次切换颜色的时刻
_led_phase = 0       # 当前是第一种还是第二种颜色
_led_key = None      # 当前状态（用来检测"状态变了"）
_led_err_until = 0   # 出错红闪截止时刻


def led_boot():
    """
    启动提示：蓝红交替 3 轮
    【注意】这里故意用阻塞的 time.sleep，因为只在开机跑一次，
            0.9 秒延迟不影响比赛。
    """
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
    主循环每帧调用一次；非阻塞
    【原理】用时间戳比较代替 sleep，能立刻返回，不拖慢拍照。
    """
    global _led_last, _led_phase, _led_key

    key = "ERR" if ms_diff(_led_err_until, now_ms()) > 0 else mode

    pat = LED_PATTERN.get(key)
    if pat is None:
        pat = LED_PATTERN[0]

    # 状态变了 → 立刻从第一种颜色开始
    if key != _led_key:
        _led_key = key
        _led_phase = 0
        _led_last = now_ms()
        c = pat[0]
        led_set(c[0], c[1], c[2])
        return

    # 时间没到 → 直接返回
    if ms_diff(now_ms(), _led_last) < pat[2]:
        return

    # 时间到 → 换另一种颜色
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


_frame_no = 0    # 全局帧计数器（给 now_ms 兜底）


def now_ms():
    """返回毫秒时间戳；固件没有 ticks_ms 就用帧号粗略估算"""
    try:
        return time.ticks_ms()
    except Exception:
        return _frame_no * 66


def ms_diff(a, b):
    """返回 a-b 的毫秒差；兼容有/没有 ticks_diff 的固件"""
    try:
        return time.ticks_diff(a, b)
    except Exception:
        return a - b


def vprint(*args):
    """受 PRINT_VERBOSE 控制的打印"""
    if PRINT_VERBOSE:
        print(*args)

# ================================================================
#  第 2 节  摄像头初始化
# ================================================================
#  【原理】自动白平衡会随画面内容变化，不锁死的话调好的阈值会失效。
#          所以让它自动跑 20 帧，记下增益再锁定。
#  【出错会怎样】不锁 → 画面里进一张白纸，红黄蓝全部认错


cam = csi.CSI()                  # 创建摄像头对象
cam.reset()                      # 复位
cam.pixformat(csi.RGB565)        # 彩色（颜色识别必须）
cam.framesize(csi.QVGA)          # 320×240

cam.vflip(True)                  # 垂直翻转（倒装时打开）
cam.hmirror(True)                # 水平镜像（左右反时打开）

for _ in range(30):              # 预热 30 帧让曝光稳定
    cam.snapshot()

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
#  【出错会怎样】模板不在根目录 → 打印 FAIL，num 永远是 0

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
#  【★ 关于 $HB 心跳：它不是无用帧】
#    主控 vision.c 的 handle_line 里：
#        if (line[0] != '$') return;
#        char *f[8];
#        int n = split(line + 1, f, 8);
#        uint32_t now = sys_now();
#        s_last_rx = now;            ← ★ 在"帧类型分发"之前
#        if (strcmp(f[0], "QR") == 0) { ... }
#    s_last_rx 在分发之前就更新，所以【任何 $ 开头的行】都会刷新它。
#    $HB 的作用：空闲时也保持 vision_last_rx_ms() 新鲜，
#    主控若用它判断"视觉是否在线"，就不会误判成断链。
#    结论：$HB 必须保留。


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
xs, ys = [], []
stable_count = 0
last_ax, last_ay = -1, -1

# —— 圆环识别状态 ——
ring_xs, ring_ys = [], []
num_hist = []

# —— 转盘物料跟踪状态 ——
_track_cx = -1           # 上一帧物料中心 x（-1 = 还没开始跟踪）
_track_cy = -1
_track_lost = 0          # 连续丢了几帧

# —— 盘心检测节流 ——
_puck_last_ms = 0        # 上次检测盘心的时刻

lost_cnt = 0             # 连续丢失计数
last_hb_ms = 0           # 上次发心跳的时刻


def handle_cmd(line):
    """解析一行命令；任何异常都不能让主循环挂掉"""
    global current_mode, target_color, roi_rect
    global xs, ys, stable_count, last_ax, last_ay, lost_cnt

    if not line or line[0] != "$":   # 空行 / 非协议帧 → 丢
        return

    body = line.split("*")[0]        # 去掉 NMEA 校验
    p = body.split(",")              # 按逗号切
    cmd = p[0].upper()               # 命令名大写

    # ---------- $MODE,<0-3> 切模式 ----------
    if cmd == "$MODE" and len(p) >= 2:
        try:
            m = int(p[1])
        except Exception:
            return
        if 0 <= m <= 3 and m != current_mode:
            set_mode(m)              # 切模式（会清状态）
            send("$ACK,%d" % m)      # 回确认
            print("mode -> %d" % m)

    # ---------- $TARGET,<0-6> 指定目标颜色 ----------
    #  【说明】主控目前靠"比对颜色"过滤，不发这个命令；
    #          保留是为了单机调阈值时能锁定一个颜色。
    elif cmd == "$TARGET" and len(p) >= 2:
        try:
            target_color = int(p[1])
        except Exception:
            return
        print("target -> %d" % target_color)

    # ---------- $ROI,x,y,w,h 指定搜索区域 ----------
    #  【说明】主控目前不发，预留。
    elif cmd == "$ROI" and len(p) >= 5:
        try:
            roi_rect = (int(p[1]), int(p[2]), int(p[3]), int(p[4]))
        except Exception:
            roi_rect = None
        print("roi ->", roi_rect)

    # ---------- $PING 保活 ----------
    #  【说明】主控目前靠 $HB 自己发，不发 $PING；预留。
    elif cmd == "$PING":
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
        rxbuf = rxbuf[-128:]             # 防无限增长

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
#  【出错会怎样】忘了切回彩色 → 颜色识别全失效


def set_mode(m):
    global current_mode, xs, ys, stable_count, last_ax, last_ay
    global ring_xs, ring_ys, num_hist, lost_cnt
    global _track_cx, _track_cy, _track_lost, _led_key

    current_mode = m                 # 记下模式

    xs, ys = [], []                  # 清颜色窗口
    stable_count = 0                 # 清稳定计数
    last_ax, last_ay = -1, -1        # 清上帧坐标
    ring_xs, ring_ys = [], []        # 清圆环平滑
    num_hist = []                    # 清投票
    lost_cnt = 0                     # 清丢失计数

    _track_cx = -1                   # 清跟踪（换了模式，位置没意义了）
    _track_cy = -1
    _track_lost = 0
    _led_key = None                  # 强制让灯立刻按新模式变色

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
#  第 6.5 节  盘心检测 & 朝向误差
# ================================================================


def find_puck(img):
    """
    找转盘盘心（场地里最大的那个圆）

    【返回】(cx, cy, r) 或 None
    【原理】和找靶环一样用霍夫圆，但半径范围放大、门槛放低，
            因为转盘可能被物料/机械臂遮挡，不是完整圆。
    【为什么需要】场地图纸上转盘位置是"距边 1100~1300mm"，
                  有 200mm 不确定度。盘心在场地上的位置固定，
                  所以"盘心偏了多少"约等于"车偏了多少"。
    """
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

    # 取半径最大的那个 = 转盘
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
    """
    把 0~179 度的线角度，换算成"离最近坐标轴的角度"

    【输入】theta：find_line_segments 给的角度（0~179）
    【输出】-45 ~ +45 度
            0      = 完全水平或垂直
            正值/负值 = 偏向哪一侧（符号由 DTH_SIGN 统一调整）

    【原理】水平线 theta≈0 或 180，垂直线 theta≈90。
            离哪个轴近，就算它和那个轴的偏差。
    """
    if theta <= 45.0:
        return theta                 # 靠水平，正
    if theta <= 90.0:
        return 90.0 - theta          # 靠垂直，正
    if theta <= 135.0:
        return -(theta - 90.0)       # 靠垂直，负
    return -(180.0 - theta)          # 靠水平，负


def find_dth(img):
    """
    用画面里最长的直线段，算车头朝向误差

    【返回】(角度, 是否可信)
    【原理】车停得正时，场地上的区域边线在画面里应该是水平或垂直的。
            检测画面里最长的线，看它偏离 0°/90° 多少度，
            那就是车头歪了多少度。
    【主控怎么用】mission.c 的 ring_target() 收到 dth 会顺便校正车头朝向。
    【注意】符号可能和主控约定相反，用 DTH_SIGN 翻转。
    """
    if not DTH_ENABLE:
        return 0.0, False

    try:
        lines = img.find_line_segments(threshold=1200,
                                       theta_margin=15, rho_margin=15)
    except Exception:
        return 0.0, False

    if not lines:
        return 0.0, False

    # 取最长的那条
    best = max(lines, key=lambda seg: _v(seg, "length"))
    if _v(best, "length") < DTH_MIN_LEN:      # 太短的线不可信
        return 0.0, False

    ang = _axis_dev(_v(best, "theta")) * DTH_SIGN

    if abs(ang) > DTH_MAX_DEG:                # 太离谱，不信
        return 0.0, False

    return ang, True

# ================================================================
#  第 7 节  模式 1：二维码
# ================================================================
#  【原理】find_qrcodes 内部：二值化 → 找定位角 → 透视校正 → 解码
#  【注意】没看到也要发 $QR, 让主控知道"还在找"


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

    img.draw_rectangle(_v(q, "rect"), color=(0, 255, 0))
    img.draw_cross((cx, cy), color=(255, 0, 0), size=6)

# ================================================================
#  第 8 节  模式 2：物料颜色
# ================================================================
#  【原理】① find_blobs 连通域标记
#          ② 选离夹爪最近的那个（不是最大的，因为背景永远更大）
#          ③ 滑动窗口去抖 + 连续帧判稳
#  【为什么 merge 分开】指定颜色时只有 1 组阈值可合并；
#          6 组阈值时必须 False，否则不同颜色会粘一起


def task_color(img):
    global xs, ys, stable_count, last_ax, last_ay, lost_cnt
    global _track_cx, _track_cy, _track_lost
    global _puck_last_ms

    if 1 <= target_color <= 6:           # 指定了颜色
        ths = [thresholds[target_color - 1]]
        merge = True
    else:                                # 没指定
        ths = thresholds
        merge = False

    # ---------- ① 决定搜索区域：优先用跟踪窗口 ----------
    #  【原理】转盘在转，物料每帧只移动 5~10 像素。
    #          记住上一帧位置，只在它周围 ±70 像素找，
    #          比全画面搜索准得多（不会误检到别处的同类色块）。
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

    # ---------- ② 跟踪窗口里没找到 → 退回全画面再找一次 ----------
    if not blobs and use_roi is not roi_rect:
        _track_lost += 1
        if _track_lost >= TRACK_MAX_LOST:
            _track_cx = -1               # 连续丢太多，放弃跟踪
            _track_cy = -1
            _track_lost = 0
        blobs = img.find_blobs(ths,
                               pixels_threshold=MIN_AREA,
                               area_threshold=MIN_AREA,
                               merge=merge,
                               roi=roi_rect)
    else:
        _track_lost = 0

    gx, gy = GRIPPER_PX[MOUNT]

    # ---------- ③ 过滤：面积过大（背景）、离夹爪太远 ----------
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
            send("$TT,0,0,0,0")                 # 告诉主控"没看到"
            xs, ys = [], []
            stable_count = 0
            last_ax, last_ay = -1, -1
            _track_cx = -1                      # 丢了就清跟踪
            _track_cy = -1
            _track_lost = 0
        return

    lost_cnt = 0

    def _dist2(b):                              # 到夹爪的平方距离
        ddx = _v(b, "cx") - gx
        ddy = _v(b, "cy") - gy
        return ddx * ddx + ddy * ddy

    t = min(valid, key=_dist2)                  # ★ 选最近的

    # ---------- ④ 判断颜色（位掩码逐位看）----------
    #  【原理】blob.code 是位掩码：bit0=第1组命中，bit1=第2组…
    #          必须逐位与，不能直接和编号比较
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

    # ★ 更新跟踪窗口中心
    _track_cx = cx
    _track_cy = cy

    # ---------- ⑤ 滑动窗口平滑 ----------
    xs.append(cx)
    ys.append(cy)
    if len(xs) > WINDOW:
        xs.pop(0)
        ys.pop(0)
    ax = sum(xs) // len(xs)
    ay = sum(ys) // len(ys)

    # ---------- ⑥ 稳定判定 ----------
    #  【原理】和上一帧比，变化都小于 10 像素 → 稳定计数 +1；
    #          有任何明显变化 → 归零重数。
    #          连续 5 帧都稳才算"停稳了"，机械臂才能抓。
    if last_ax >= 0 and abs(ax - last_ax) < 10 and abs(ay - last_ay) < 10:
        stable_count += 1
    else:
        stable_count = 0
    last_ax, last_ay = ax, ay

    stable = 1 if stable_count >= STABLE_NEED else 0

    # ---------- ⑦ 上报 $TT ----------
    dx, dy = to_mm(ax, ay)
    send("$TT,%d,%d,%d,%d" % (color, stable, dx, dy))

    if stable:
        vprint("TT color=%d(%s) dx=%d dy=%d" % (color, COLOR_NAME[color], dx, dy))

    # ---------- ⑧ 盘心检测（每 200ms 一次，不用每帧）----------
    #  【作用】盘心偏多少 ≈ 车偏多少，用来判断"这份 $TT 可不可信"。
    #          主控现在不解析 $CENTER，但：
    #            · 调试固件 raw on 能看到
    #            · 主控以后加一行解析就能用它校正车的位置
    now2 = now_ms()
    if PUCK_ENABLE and ms_diff(now2, _puck_last_ms) >= 200:
        _puck_last_ms = now2
        puck = find_puck(img)
        if puck:
            pcx, pcy, pr = puck
            pdx, pdy = to_mm(pcx, pcy)
            send("$CENTER,1,%d,%d" % (pdx, pdy))
            if abs(pdx) > PUCK_WARN_MM or abs(pdy) > PUCK_WARN_MM:
                vprint("!! 车偏太多：盘心 dx=%d dy=%d（门限 %d）"
                       % (pdx, pdy, PUCK_WARN_MM))
            img.draw_circle((pcx, pcy, pr), color=(0, 0, 255))
            img.draw_cross((pcx, pcy), color=(255, 255, 0), size=8)
        else:
            send("$CENTER,0,0,0")

    img.draw_rectangle(_v(t, "rect"), color=(0, 255, 0))
    img.draw_cross((ax, ay), color=(255, 0, 0), size=6)

# ================================================================
#  第 9 节  模式 3：圆环 + 数字 + 朝向
# ================================================================
#  【圆环原理：霍夫圆变换】
#    ① 找边缘点
#    ② 每个边缘点沿垂直边缘方向投票（同一圆的票交于圆心）
#    ③ 票数 > threshold 的位置 = 圆心
#    ④ 边缘点到圆心的距离 = 半径
#  【为什么取最外圈】同心环中半径最大 = 区域外边界，ROI 用它才包得住
#  【为什么圆心取平均】同心圆圆心是同一点；平均比"取最大半径那个"抗跳变
#  【数字原理】模板匹配：ROI 裁剪 → 模板滑动比对 → 相似度超阈值即命中
#  【为什么每个数字不同阈值】"1" 太容易误命中；"3" 太容易漏
#  【为什么多帧投票】单帧偶尔失败没关系，5 帧里 3 票相同才输出


def task_ring(img):
    global lost_cnt, ring_xs, ring_ys, num_hist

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
            send("$RING,0,0,0")
        return

    lost_cnt = 0

    # ---------- 圆心取平均，半径取最大 ----------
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

    # ---------- 多帧平滑 ----------
    ring_xs.append(raw_x)
    ring_ys.append(raw_y)
    if len(ring_xs) > RING_WIN:
        ring_xs.pop(0)
        ring_ys.pop(0)

    cx = sum(ring_xs) // len(ring_xs)
    cy = sum(ring_ys) // len(ring_ys)

    # ---------- 数字识别 ----------
    num_raw = 0
    if DIGIT_ENABLE and tpl_loaded:
        half = max(20, int(r * 0.9))    # ROI 半边长 = 0.9 倍半径
        rx = max(0, cx - half)
        ry = max(0, cy - half)
        rw = min(half * 2, img.width() - rx)
        rh = min(half * 2, img.height() - ry)

        if rw > 20 and rh > 20:
            roi = (rx, ry, rw, rh)
            for n, tpl in tpl_loaded:
                th = TPL_THRESHOLD.get(n, 0.55)   # 按数字取阈值
                try:
                    hit = img.find_template(tpl, th, roi=roi,
                                            step=TPL_STEP,
                                            search=SEARCH_EX)
                except Exception:
                    hit = None
                if hit:
                    num_raw = n
                    break

    # ---------- 多帧投票 ----------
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

    # ---------- 坐标换算 ----------
    dx, dy = to_mm(cx, cy)

    # ---------- ★ 朝向误差 dth ----------
    #  【主控怎么用】收到第 5 个字段就顺便校正车头朝向
    #  【兼容】算不出来就只发 3 个字段，主控沿用陀螺仪/里程计
    dth, dth_ok = find_dth(img)

    if dth_ok:
        # 5 个字段：$RING,found,dx,dy,dth
        send("$RING,1,%d,%d,%.1f" % (dx, dy, dth))
        vprint("RING dx=%d dy=%d r=%d num=%d dth=%.1f"
               % (dx, dy, r, num, dth))
    else:
        # 3 个字段：和以前一样，主控当没有朝向信息
        send("$RING,1,%d,%d" % (dx, dy))
        vprint("RING dx=%d dy=%d r=%d raw=%d num=%d hist=%s"
               % (dx, dy, r, num_raw, num, num_hist))

    # ---------- 画图（只影响预览）----------
    img.draw_circle((cx, cy, r), color=255)
    img.draw_cross((cx, cy), color=255, size=6)
    if num:
        img.draw_string((max(0, cx - 8), max(0, cy - 8)), str(num), color=255)

# ================================================================
#  第 10 节  主循环
# ================================================================
#  【结构】收命令 → 更新灯 → 拍一帧 → 按模式干活 → 心跳
#  【为什么心跳按时间】帧率低时"每 20 帧"会变成 6 秒一次，
#    主控 1.5 秒超时会误判断链。


print("vision %s start, mount=%s, uart=%d@%d" % (VERSION, MOUNT, UART_ID, BAUD))
print("digit=%s vga=%s tpl=%d verbose=%s dth=%s puck=%s"
      % (DIGIT_ENABLE, RING_VGA, len(tpl_loaded),
         PRINT_VERBOSE, DTH_ENABLE, PUCK_ENABLE))

led_boot()                         # ★ 启动：蓝红交替 3 轮

if SEND_VER:
    send("$VER,%s,%s" % (VERSION, BUILD))   # 主控忽略，调试固件能看到

last_hb_ms = now_ms()

while True:
    try:
        poll_cmd()                 # ① 收命令

        led_tick(current_mode)     # ② 更新状态灯（非阻塞）

        img = cam.snapshot()       # ③ 拍一帧

        if current_mode == 1:      # ④ 按模式执行
            task_qr(img)
        elif current_mode == 2:
            task_color(img)
        elif current_mode == 3:
            task_ring(img)

        _frame_no += 1             # 帧计数

        # ---- ⑤ 心跳：按时间，不按帧 ----
        #  【为什么必须有】任何 $ 行都会刷新主控的 s_last_rx，
        #                  $HB 保证空闲时"最后收到时间"也是新鲜的。
        if ms_diff(now_ms(), last_hb_ms) >= HB_MS:
            last_hb_ms = now_ms()
            send("$HB,%d,0" % current_mode)

    except Exception as e:
        try:
            print("ERR", e)
        except Exception:
            pass
        led_error()                # ★ 红闪 1.5 秒
        time.sleep(0.05)
