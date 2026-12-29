# -*- coding: utf-8 -*-
# ================================================================
#  ring_calib_guided.py —— 只标定圆环（RING）的“引导式”工具
#  适配：OpenMV4 H7 Plus / v5.0 固件（csi 模块）
#
#  ★ 这个文件只做圆环，不做转盘（TT）—— 不会去认黑色/彩色物料
#  ★ 圆环中心 = 用 find_circles 找到的圆心，不是黑色块的中心
#  ★ 用法：OpenMV IDE 打开 → 点绿色「运行」→ 按终端文字摆靶
#  ★ 最后会打印一段“粘贴到 CAL”的数据
# ================================================================
import csi
import time
from pyb import LED
# ---------------- 现场只需确认这两个数 ----------------
MOVE_MM = 40         # 每次移动距离（mm）；40 比较稳
BRIGHT = 1.0         # 画面太亮就改小（0.6 / 0.4）；太暗就改大（1.2）
# ---------------- 以下不用改 ----------------
VFLIP = True
HMIRROR = True
RING_THRESHOLD = 2500
RING_R_MIN = 15
RING_R_MAX = 70
RING_R_STEP = 4
RING_ROI = (10, 0, 300, 240)
SAMPLE_N = 15
STABLE_SPAN_RING = 5
CHECK_TOL_MM = 8.0
LED_R, LED_G, LED_B = 1, 2, 3
def led(r, g, b):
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
def _v(obj, name):
    a = getattr(obj, name)
    return a() if callable(a) else a
def median(vals):
    s = sorted(vals)
    n = len(s)
    if n == 0:
        return 0
    if n % 2:
        return s[n // 2]
    return (s[n // 2 - 1] + s[n // 2]) // 2
# ================================================================
#  相机初始化（与 v10.1 一致）
# ================================================================
cam = csi.CSI()
cam.reset()
cam.pixformat(csi.GRAYSCALE)
cam.framesize(csi.QVGA)
cam.vflip(VFLIP)
cam.hmirror(HMIRROR)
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
try:
    exp = cam.exposure_us()
    exp2 = int(exp * BRIGHT)
    cam.auto_exposure(False, exposure_us=exp2)
    print("曝光已锁定:", exp2, "(自动值", exp, ")")
except Exception as e:
    print("[!] 曝光锁定失败:", e)
try:
    gain = cam.gain_db()
    cam.auto_gain(False, gain_db=gain)
    print("增益已锁定:", gain)
except Exception as e:
    print("[!] 增益锁定失败:", e)
try:
    gains = cam.rgb_gain_db()
    cam.auto_whitebal(False, rgb_gain_db=gains)
    print("白平衡已锁定:", gains)
except Exception as e:
    print("[!] 白平衡锁定失败:", e)
# ================================================================
#  圆环检测：用霍夫圆，取“半径最大的那个圆”的圆心
# ================================================================
def detect_ring(img):
    try:
        circles = img.find_circles(threshold=RING_THRESHOLD,
                                   x_margin=10, y_margin=10, r_margin=10,
                                   r_min=RING_R_MIN, r_max=RING_R_MAX,
                                   r_step=RING_R_STEP,
                                   roi=RING_ROI)
    except Exception as e:
        print("[!] 圆环检测异常:", e)
        return None
    if not circles:
        return None
    c = max(circles, key=lambda x: _v(x, "r"))
    return _v(c, "x"), _v(c, "y"), _v(c, "r"), _v(c, "magnitude")
def detect(img):
    d = detect_ring(img)
    if d is None:
        return None
    img.draw_circle((d[0], d[1], d[2]), color=255)
    img.draw_cross((d[0], d[1]), color=255, size=8)
    return d[0], d[1], "r=%d mag=%d" % (d[2], d[3])
# ================================================================
#  等待清场 / 放稳
# ================================================================
def wait_clear():
    led(0, 0, 1)          # 蓝灯：请拿走
    n = 0
    t0 = time.ticks_ms()
    while n < 8:
        img = cam.snapshot()
        if detect(img) is None:
            n += 1
        else:
            n = 0
        if (time.ticks_ms() - t0) > 15000:
            print("  [等待清场] 请把圆环完全移出画面，等灯变绿…")
            t0 = time.ticks_ms()
        time.sleep_ms(20)
    print("  [OK] 画面已清空")
def wait_place():
    span_lim = STABLE_SPAN_RING
    led(1, 1, 0)          # 黄灯：等放稳
    xs, ys = [], []
    t0 = time.ticks_ms()
    last_tip = t0
    while True:
        img = cam.snapshot()
        d = detect(img)
        if d is None:
            xs, ys = [], []
            led(1, 1, 0)
        else:
            xs.append(d[0])
            ys.append(d[1])
            if len(xs) > 12:
                xs.pop(0)
                ys.pop(0)
            if len(xs) >= 12 and (max(xs) - min(xs)) <= span_lim \
               and (max(ys) - min(ys)) <= span_lim:
                led(0, 1, 0)
                allx, ally, extra = [], [], ""
                for _ in range(SAMPLE_N):
                    im2 = cam.snapshot()
                    d2 = detect(im2)
                    if d2:
                        allx.append(d2[0])
                        ally.append(d2[1])
                        extra = d2[2]
                    time.sleep_ms(20)
                if len(allx) >= SAMPLE_N - 3:
                    px, py = median(allx), median(ally)
                    print("  [OK] 已锁存 px=(%d, %d)  [%s]" % (px, py, extra))
                    return px, py
                xs, ys = [], []
        now = time.ticks_ms()
        if (now - last_tip) > 8000:
            print("  [等待放稳] 把圆环放好后松手，保持不动…")
            last_tip = now
        if (now - t0) > 60000:
            print("  [!] 60 秒没检测到圆环。请确认：")
            print("      · 圆环在画面里；")
            print("      · 灯光够亮；")
            print("      · 画面没有太亮（可把 BRIGHT 改小）")
            t0 = now
        time.sleep_ms(20)
def step(title, action):
    print("")
    print("  ------------------------------------------")
    print("  %s" % title)
    print("  %s" % action)
    wait_clear()
    print("  >>> 现在请把圆环放到上面说的位置，放好后松手别动")
    p = wait_place()
    led(0, 1, 0)
    time.sleep_ms(600)
    return p
# ================================================================
#  标定主流程（只做 RING）
# ================================================================
def calibrate_ring():
    while True:
        print("")
        print("==========================================")
        print("  只标定 RING（地面圆环）")
        print("  靶：一个圆环（全程用同一个）")
        print("  高度：直接放地面")
        print("  机械臂保持主控读视觉时的姿态，全程别动！")
        print("  画面里只放一个圆环，别让别的圆进来")
        print("==========================================")
        p0 = step("【第 1/3 步】找零点 zero",
                  "把圆环中心放到 T 点：\n"
                  "    从车体几何中心沿【车头方向】量 217mm，\n"
                  "    再往【右】量 45mm，贴胶带做记号。\n"
                  "    把圆环中心（那个圆圈的圆心）对准记号。")
        p1 = step("【第 2/3 步】从 T 点沿车头方向 %dmm" % MOVE_MM,
                  "把圆环放到：\n"
                  "    从 T 点记号出发，往【车头方向】%dmm 的地方。\n"
                  "    ★ 从 T 点量，不是从刚才位置量！" % MOVE_MM)
        p2 = step("【第 3/3 步】从 T 点沿车左方向 %dmm" % MOVE_MM,
                  "把圆环放到：\n"
                  "    从 T 点记号出发，往【车左侧方向】%dmm 的地方。\n"
                  "    ★ 还是从 T 点量！\n"
                  "    ★ 车左 = 你站在车尾、脸朝车头时的左手边" % MOVE_MM)
        dx_fwd, dy_fwd = p1[0] - p0[0], p1[1] - p0[1]
        dx_left, dy_left = p2[0] - p0[0], p2[1] - p0[1]
        print("")
        print("  前移%dmm 像素变化 = (%d, %d)" % (MOVE_MM, dx_fwd, dy_fwd))
        print("  左移%dmm 像素变化 = (%d, %d)" % (MOVE_MM, dx_left, dy_left))
        if abs(dx_fwd) < 25 and abs(dy_fwd) < 25:
            print("  [!] 前移后像素几乎没变 -> 重测")
            led(1, 0, 0)
            time.sleep_ms(1200)
            continue
        if abs(dx_left) < 25 and abs(dy_left) < 25:
            print("  [!] 左移后像素几乎没变 -> 重测")
            led(1, 0, 0)
            time.sleep_ms(1200)
            continue
        if abs(dx_fwd) >= abs(dy_fwd):
            axis_swap = False
            fwd_delta, left_delta = dx_fwd, dy_left
        else:
            axis_swap = True
            fwd_delta, left_delta = dy_fwd, dx_left
        if abs(fwd_delta) < 3 * abs(left_delta) or abs(left_delta) < 3 * abs(fwd_delta):
            print("  [!] 两次移动方向不是垂直的 -> 重测")
            led(1, 0, 0)
            time.sleep_ms(1200)
            continue
        fwd_scale = float(MOVE_MM) / abs(fwd_delta)
        left_scale = float(MOVE_MM) / abs(left_delta)
        fwd_sign = 1 if fwd_delta > 0 else -1
        left_sign = 1 if left_delta > 0 else -1
        if not (0.4 <= fwd_scale <= 4.0 and 0.4 <= left_scale <= 4.0):
            print("  [!] 比例尺不合理（%.2f / %.2f mm/px）-> 重测"
                  % (fwd_scale, left_scale))
            led(1, 0, 0)
            time.sleep_ms(1200)
            continue
        if not axis_swap:
            kx, ky = fwd_scale, left_scale
        else:
            kx, ky = left_scale, fwd_scale
        def to_mm(px, py):
            dx = (px - p0[0]) * kx
            dy = (py - p0[1]) * ky
            if axis_swap:
                dx, dy = dy, dx
            return dx * fwd_sign, dy * left_sign
        e1 = to_mm(p1[0], p1[1])
        e2 = to_mm(p2[0], p2[1])
        err = max(abs(e1[0] - MOVE_MM), abs(e1[1]),
                  abs(e2[0]), abs(e2[1] - MOVE_MM))
        print("  自检：前移应=(%.0f,0)，实测=(%.1f,%.1f)" % (MOVE_MM, e1[0], e1[1]))
        print("        左移应=(0,%.0f)，实测=(%.1f,%.1f)" % (MOVE_MM, e2[0], e2[1]))
        if err > CHECK_TOL_MM:
            print("  [!] 自检误差 %.1fmm > %.1fmm -> 重测" % (err, CHECK_TOL_MM))
            led(1, 0, 0)
            time.sleep_ms(1200)
            continue
        print("  [通过] RING 标定完成")
        print("    zero   = (%d, %d)" % (p0[0], p0[1]))
        print("    kx/ky  = %.3f / %.3f mm/px" % (kx, ky))
        print("    AXIS_SWAP=%s  FWD_SIGN=%d  LEFT_SIGN=%d"
              % (axis_swap, fwd_sign, left_sign))
        return {
            "zero": p0, "kx": kx, "ky": ky,
            "axis_swap": axis_swap, "fwd_sign": fwd_sign, "left_sign": left_sign,
        }
print("")
print("==========================================")
print("   引导式标定：只做 RING")
print("   你只管按提示摆圆环，程序自己采集和检查")
print("   移动距离 = %dmm" % MOVE_MM)
print("==========================================")
print("准备：卷尺、胶带、圆环靶")
print("重要：先固定好相机和灯光，机械臂摆成主控读视觉时的姿态")
time.sleep_ms(1500)
r = calibrate_ring()
print("")
print("============ 粘贴到 ring_only_v10_2.py ============")
print('    "RING": {"zero": (%d, %d), "kx": %.3f, "ky": %.3f, "ox": 0, "oy": 0},'
      % (r["zero"][0], r["zero"][1], r["kx"], r["ky"]))
print("AXIS_SWAP = %s" % r["axis_swap"])
print("FWD_SIGN  = %d" % r["fwd_sign"])
print("LEFT_SIGN = %d" % r["left_sign"])
print("==================================================")
ring_kx = (r["kx"] + r["ky"]) / 2.0
print("联动参数建议（按实测 kx=%.3f）：" % ring_kx)
print("  RING_R_MIN    = %d" % int(30.0 / ring_kx))
print("  RING_R_MAX    = %d" % int(75.0 / ring_kx))
print("  RING_CENTER_LIM = %d   (约 ±30mm)" % int(30.0 / ring_kx))
print("全部完成！把上面那几行改到 ring_only_v10_2.py 里。")
led(1, 0, 1)
