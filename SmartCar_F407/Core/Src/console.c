/**
 * console.c —— 串口调试命令
 *
 * 为什么要命令行？上车调试时不用每改一个数就重新下载程序：
 * 例如输入 "mot 1 20" 就能单独让 M1 通道转 2 秒，看是哪个轮子、往哪转。
 */
#include "console.h"
#include "display.h"
#include "port.h"
#include "sys.h"
#include "motor_drv.h"
#include "chassis.h"
#include "nav.h"
#include "arm.h"
#include "bus_servo.h"
#include "vision.h"
#include "mission.h"
#include "task_code.h"
#include "field.h"
#include "obstacle.h"
#include "robot_config.h"
#include "integrated.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>


#if SERVO_TEST_MODE && defined(STM32F407xx)
#include "stm32f4xx_hal.h"
extern UART_HandleTypeDef huart2, huart6;
static const uint32_t PROBE_BAUD[] = {1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400};

/* Diagnostic only: change the controller UART, never the servo EEPROM. */
static int cmd_servo_baud(uint32_t baud)
{
    bool valid = false;
    for (unsigned k = 0; k < sizeof(PROBE_BAUD) / sizeof(PROBE_BAUD[0]); k++)
        if (baud == PROBE_BAUD[k]) valid = true;
    if (!valid) return -1;
    UART_HandleTypeDef *uart = GRIP_ON_ST_BUS ? &huart2 : &huart6;
    uart->Init.BaudRate = baud;
    if (HAL_UART_Init(uart) != HAL_OK) return -1;
    __HAL_UART_ENABLE_IT(uart, UART_IT_RXNE);
    port_uart_flush_rx(PORT_UART_GRIP);
    sys_wait_ms(20);
    return 0;
}

static void cmd_servo_probe(void)
{
    UART_HandleTypeDef *uart = GRIP_ON_ST_BUS ? &huart2 : &huart6;
    uint32_t saved = uart->Init.BaudRate;
    int found = 0;
    for (unsigned k = 0; k < sizeof(PROBE_BAUD) / sizeof(PROBE_BAUD[0]) && !sys_aborted(); k++) {
        uint32_t baud = PROBE_BAUD[k];
        if (cmd_servo_baud(baud) != 0) continue;
        LOG("PROBE baud=%lu IDs=0..253 (read only)", (unsigned long)baud);
        for (int id = 0; id <= 253 && !sys_aborted(); id++) {
            servo_t s = { PORT_UART_GRIP, SERVO_SCS, (uint8_t)id };
            if (servo_ping(&s) != 0 || servo_ping(&s) != 0) continue;
            int pos = -1;
            uint8_t v = 0, temp = 0, actual_id = 255, rate = 255;
            servo_read_pos(&s, &pos);
            servo_read_byte(&s, SREG_VOLTAGE, &v);
            servo_read_byte(&s, SREG_TEMP, &temp);
            servo_read_byte(&s, SREG_ID, &actual_id);
            servo_read_byte(&s, 6, &rate);
            LOG("FOUND baud=%lu ID=%d regID=%u rateIndex=%u SCpos=%d V=%u.%u T=%u",
                (unsigned long)baud, id, actual_id, rate, pos, v / 10, v % 10, temp);
            found++;
        }
    }
    int restored = cmd_servo_baud(saved);
    LOG("PROBE done found=%d restored=%lu status=%d", found, (unsigned long)saved, restored);
}
#endif

static char s_buf[64];
static int  s_len;
static bool s_bad_line;
static char s_cmd[64];
static bool s_pending;
static bool s_test_active;

tune_params_t g_tune = {
    .fwd_scale    = FWD_SCALE,
    .strafe_scale = STRAFE_SCALE,
    .rot_scale    = ROT_SCALE,
    .imu_scale    = IMU_SCALE,
    .imu_yaw_sign = IMU_YAW_SIGN,
    .kp_pos       = NAV_KP_POS,
    .kp_ang       = NAV_KP_ANG,
    .vmax_mmps    = NAV_VMAX_MMPS,
    .acc_mmps2    = NAV_ACC_MMPS2,
    .wmax_dps     = NAV_WMAX_DPS,
    .wacc_dps2    = NAV_WACC_DPS2,
    .mot_limit    = MOTOR_SPEED_LIMIT,
};

void tune_reset_defaults(void)
{
    g_tune.fwd_scale    = FWD_SCALE;
    g_tune.strafe_scale = STRAFE_SCALE;
    g_tune.rot_scale    = ROT_SCALE;
    g_tune.imu_scale    = IMU_SCALE;
    g_tune.imu_yaw_sign = IMU_YAW_SIGN;
    g_tune.kp_pos       = NAV_KP_POS;
    g_tune.kp_ang       = NAV_KP_ANG;
    g_tune.vmax_mmps    = NAV_VMAX_MMPS;
    g_tune.acc_mmps2    = NAV_ACC_MMPS2;
    g_tune.wmax_dps     = NAV_WMAX_DPS;
    g_tune.wacc_dps2    = NAV_WACC_DPS2;
    g_tune.mot_limit    = MOTOR_SPEED_LIMIT;
}

static void log_f3(const char *name, float v)
{
    int sign = v < 0 ? -1 : 1;
    float av = v < 0 ? -v : v;
    int ip = (int)av;
    int fp = (int)((av - (float)ip) * 1000.0f + 0.5f);
    if (fp >= 1000) { ip++; fp -= 1000; }
    LOG("  %-13s = %s%d.%03d", name, sign < 0 ? "-" : "", ip, fp);
}

static void cmd_cfg(int n, char **a)
{
    if (n == 1 || !strcmp(a[1], "show")) {
        LOG("----- 联调运行参数 (断电恢复 robot_config.h 默认值) -----");
        log_f3("fwd_scale", g_tune.fwd_scale);
        log_f3("strafe_scale", g_tune.strafe_scale);
        log_f3("rot_scale", g_tune.rot_scale);
        log_f3("imu_scale", g_tune.imu_scale);
        LOG("  %-13s = %+d", "imu_sign", g_tune.imu_yaw_sign);
        log_f3("kp_pos", g_tune.kp_pos);
        log_f3("kp_ang", g_tune.kp_ang);
        log_f3("vmax", g_tune.vmax_mmps);
        log_f3("acc", g_tune.acc_mmps2);
        log_f3("wmax", g_tune.wmax_dps);
        log_f3("wacc", g_tune.wacc_dps2);
        LOG("  %-13s = %d", "mot_limit", g_tune.mot_limit);
        LOG("用法: cfg set <参数名> <数值> | cfg reset");
        return;
    }
    if (!strcmp(a[1], "reset") && n == 2) {
        tune_reset_defaults();
        LOG("cfg: 已恢复编译默认参数");
        return;
    }
    if (!strcmp(a[1], "set") && n == 4) {
        const char *k = a[2];
        float v = (float)atof(a[3]);
        int iv = atoi(a[3]);
        if (!strcmp(k, "fwd_scale") && v >= 0.5f && v <= 1.5f) g_tune.fwd_scale = v;
        else if (!strcmp(k, "strafe_scale") && v >= 0.5f && v <= 1.5f) g_tune.strafe_scale = v;
        else if (!strcmp(k, "rot_scale") && v >= 0.5f && v <= 1.5f) g_tune.rot_scale = v;
        else if (!strcmp(k, "imu_scale") && v >= 0.5f && v <= 1.5f) g_tune.imu_scale = v;
        else if (!strcmp(k, "imu_sign") && (iv == 1 || iv == -1)) g_tune.imu_yaw_sign = iv;
        else if (!strcmp(k, "kp_pos") && v >= 0.5f && v <= 20.0f) g_tune.kp_pos = v;
        else if (!strcmp(k, "kp_ang") && v >= 0.5f && v <= 20.0f) g_tune.kp_ang = v;
        else if (!strcmp(k, "vmax") && v >= 50.0f && v <= 800.0f) g_tune.vmax_mmps = v;
        else if (!strcmp(k, "acc") && v >= 100.0f && v <= 4000.0f) g_tune.acc_mmps2 = v;
        else if (!strcmp(k, "wmax") && v >= 20.0f && v <= 360.0f) g_tune.wmax_dps = v;
        else if (!strcmp(k, "wacc") && v >= 50.0f && v <= 2000.0f) g_tune.wacc_dps2 = v;
        else if (!strcmp(k, "mot_limit") && iv >= 5 && iv <= 45) g_tune.mot_limit = iv;
        else { LOG("cfg: 参数名无效或数值超限 (输入 cfg 查看列表)"); return; }
        LOG("cfg: %s 已更新，输入 cfg 查看当前全部参数", k);
        return;
    }
    LOG("用法: cfg [show] | cfg set <参数名> <数值> | cfg reset");
}
#if SERVO_TEST_MODE
static int s_last_arm_result = -1;
static bool s_last_sequence;
static unsigned s_completed;
static int s_match_zone = 1;
#endif

void console_poll(void)
{
    uint8_t c;
    if (port_uart_rx_fault()) {
        port_uart_flush_rx(PORT_UART_LOG);
        s_bad_line = s_pending = false;
        s_len = 0;
        sys_set_abort(true);
        LOG("console: RX error, stopped");
        return;
    }
    while (port_uart_read_byte(PORT_UART_LOG, &c)) {
        if (c == '\r' || c == '\n') {
            if (s_bad_line) { s_bad_line = false; s_len = 0; continue; }
            if (s_len == 0) continue;
            s_buf[s_len] = 0;
            s_len = 0;
            if (strcmp(s_buf, "stop") == 0 || strcmp(s_buf, "s") == 0) {   /* 急停：立即生效 */
                s_pending = false;  /* stop also cancels a queued start */
                sys_set_abort(true);
                LOG("急停！输入任意命令解除");
                continue;
            }
            if (!s_pending && !s_test_active) { strcpy(s_cmd, s_buf); s_pending = true; }
        } else if (c && s_len < (int)sizeof s_buf - 1) {
            s_buf[s_len++] = (char)c;
        } else s_bad_line = true;
    }
}

static int argi(char **a, int n, int i, int def) { return i < n ? atoi(a[i]) : def; }
static float argf(char **a, int n, int i, float def) { return i < n ? (float)atof(a[i]) : def; }

static void help(void)
{
    LOG("---------- 调试命令 ----------");
#if SERVO_TEST_MODE
    LOG("lcdtest             LCD test / 5 s");
    integrated_help();
#endif
    LOG("cfg [show|set|reset] 查看或在线调节底盘/导航/陀螺仪参数");
    LOG("i2c / bat           扫描 I2C 总线 / 读电池电压");
    LOG("mot <1-4> <速度>    单独转某个通道 2 秒（速度 -45~45，脉冲/10ms）");
    LOG("wheel / enc         检查四轮转向 / 显示四个轮子累计脉冲");
    LOG("move <前mm> <左mm> <转角度>  相对移动（转角在 ±180° 内）");
    LOG("spin <圈数>         原地逆时针转 N 圈（标定 ROT_SCALE / IMU_SCALE 用）");
    LOG("imu [0|off|on]      陀螺仪读数；0 累计角度清零；off/on 临时关闭/打开");
    LOG("goto <x> <y> <角度>  走到场地坐标；route 同参数但沿车道走");
    LOG("pose <x> <y> <角度>  设定当前位置；odom 显示当前位置");
    LOG("qr / tt / tof       显示二维码 / 转盘数据 / 8 路激光测距与障碍物");
    LOG("sprobe              Scan all IDs at 8 baud rates; read only; restores UART");
    LOG("sbaud <baud>        Set controller UART baud only (test firmware)");
    LOG("sscan               扫描舵机总线上的 ID 1~20，打印位置/电压/温度（舵机不动）");
    LOG("snudge <ID> <步数>  ST3215 从当前位置慢慢转一小步（±200 以内，4096 步 = 一圈）");
    LOG("snudge g <步数>     夹爪 SC09 慢慢转一小步（±60 以内，1024 步 = 300°）");
    LOG("snudge p <步数>     俯仰 SC09 ID 5 慢转（±20 以内）；sfree p 卸力");
    LOG("sfree <ID>          该 ST3215 卸力（可以用手掰）；sfree g 夹爪卸力");
    LOG("sfree all           停稳并托住机械臂后，让五个舵机卸力并逐个确认");
#if SERVO_TEST_MODE
    LOG("start [123]         一块物料依次往返三个盒子，最后归位。例：start 312");
    LOG("acycle demo         桌面空载演示一次，结束停在放料上方；运行中可用 stop");
    LOG("acycle box <1~3>    从地面示教点夹取，送到指定盒子");
    LOG("acycle unbox <1~3>  从指定盒子夹取，放回地面示教点");
    LOG("板载按键            KEY0 工位就绪后一键race(空表为桌面演示)，WK_UP 切启停区，KEY1 归位，KEY2 停止");
    LOG("acycle dry|load     固定位置取放一次（须先标定）");
    LOG("astatus             读取最近一次取放结果和停在哪一步");
    LOG("saxis <1~5>         只读单轴位置、舵机内限位和力矩");
    LOG("smove <ID> <目标>   连续转到原始位置，过程中输出反馈，stop 停止");
#endif
    LOG("scal <ID>           ST3215 中位校准：把它现在的位置定义为 2048（掉电保存，舵机不动）");
    LOG("sping               检查 5 个舵机（只检查，不动）；sread 读舵机原始位置");
#if !SERVO_TEST_MODE
    LOG("storque <0/1>       舵机卸力/上力（卸力后可用手掰，配合 sread 示教）");
    LOG("sraw <关节0-3> <值> 单独转一个舵机（0回转 1肩 2肘 3夹爪）");
#endif
    LOG("sid <st|sc> <旧ID> <新ID>  改舵机 ID（总线上只接一个）；夹爪 SC09：sid sc 1 4");
#if !SERVO_TEST_MODE
    LOG("arm <x> <y> <z>     机械臂夹持中心移动到车体坐标；ik 同参数只计算不动");
    LOG("grip <o|c>          夹爪开/合；fold 折叠；home 行车姿态");
    LOG("slot <0-2> <p|t>    放进(p)/取出(t)第 k 个载物槽");
    LOG("qr / tt             显示相机最近一次二维码/转盘数据");
#endif
    LOG("vcheck <颜色1~6>    停车测试转盘识别和取料点，只显示结果，不移动");
#if !SERVO_TEST_MODE
    LOG("tof                 8 个测距传感器的读数和已发现的障碍物；tof clear 清空障碍物");
    LOG("task <任务码> [区]  跳过读码，用给定任务码跑全程（调试用）");
    LOG("run [区]            跑全程（与按 KEY0 相同）");
#endif
    LOG("stop 或 s           急停");
}

static void cmd_wheel(void)
{
    static const char *NAME[4] = { "左前", "右前", "左后", "右后" };
    chassis_enable(false);
    for (int w = 0; w < 4; w++) {
        /* 用底盘的"单轮向前"效果：只给这个轮子向前的速度 */
        int8_t sp[4] = { 0, 0, 0, 0 };
        static const int8_t CH[4] = WHEEL_CH_INIT;
        static const int8_t SG[4] = WHEEL_SIGN_INIT;
        sp[CH[w]] = (int8_t)(15 * SG[w]);
        LOG("现在应该是【%s】轮向前转（通道 M%d）", NAME[w], CH[w] + 1);
        motor_drv_set_speed(sp);
        sys_wait_ms(1500);
        int8_t z[4] = { 0, 0, 0, 0 };
        motor_drv_set_speed(z);
        sys_wait_ms(500);
    }
    chassis_enable(true);
}

static void cmd_vcheck(int color)
{
    tt_pick_plan_t plan = {0};
    tt_pick_result_t result = TT_PICK_NO_FRAME;
    s_test_active = true;
    vision_set_mode(VMODE_TURNTABLE);
    uint32_t start = sys_now();
    while (!sys_aborted() && (uint32_t)(sys_now() - start) < 3000u) {
        sys_poll();
        if (sys_aborted()) break;
        result = mission_plan_turntable_pick(color, &plan);
        if (result == TT_PICK_READY) break;
    }
    vision_set_mode(VMODE_IDLE);
    s_test_active = false;
    if (sys_aborted()) { LOG("vcheck: 测试已停止"); return; }
    if (plan.has_sample) {
        if (fabsf(plan.sample.dx) <= 1000000.0f && fabsf(plan.sample.dy) <= 1000000.0f)
            LOG("vcheck: 颜色 %d，稳定 %d，偏差 前 %+d mm / 左 %+d mm",
                plan.sample.color, (int)plan.sample.stable,
                (int)lroundf(plan.sample.dx), (int)lroundf(plan.sample.dy));
        else
            LOG("vcheck: 颜色 %d，稳定 %d，偏差数值超范围", plan.sample.color, (int)plan.sample.stable);
    }
    if (result == TT_PICK_READY)
        LOG("vcheck: 旧模型可达，取料点 (%d,%d,%d) mm（前、左、高）；未发送动作",
            (int)lroundf(plan.base.x), (int)lroundf(plan.base.y), (int)lroundf(plan.base.z));
    else LOG("vcheck: %s；未发送动作", mission_turntable_pick_reason(result));
}

#if SERVO_TEST_MODE
static void run_arm_cycle(bool demo, bool dry, unsigned box, bool to_ground)
{
    if (port_key_down(PORT_KEY_AUX)) {
        LOG("KEY2 正按下，未下发动作");
        return;
    }
    arm_cycle_plan_t plan;
    if (box) {
        if (!arm_cycle_configured_box_plan(box, to_ground, &plan)) return;
        if (to_ground) LOG("%u 号盒取料 -> 地面", box);
        else LOG("地面取料 -> %u 号盒", box);
    } else {
        plan = arm_cycle_configured_plan(demo);
    }
    s_test_active = true;
    if (demo) port_led(0, true);
    display_begin(0);
    display_set_status(box?"ARM":"DEMO");
    if(box) display_note("BOX %u / %s",box,to_ground?"OUT":"IN");
    arm_cycle_result_t result = demo ? arm_cycle_demo_run(&plan) : arm_cycle_run(&plan, dry);
    s_last_sequence = false;
    display_arm_done(result,arm_cycle_last_stage());
    if(box && result==ARM_CYCLE_OK) display_set_counts(!to_ground,to_ground);
    s_last_arm_result = (int)result;
    if (demo) port_led(0, false);
    /* 运行中按过或一直按住的 KEY0 不排队，必须松开后重新按。 */
    sys_key_resync(PORT_KEY_START);
    sys_key_resync(PORT_KEY_ZONE);
    s_test_active = false;
    if (result == ARM_CYCLE_OK) {
        if (box && to_ground) LOG("%u 号盒物料放回地面的动作完成，机械臂停在地面放料位上方", box);
        else if (box) LOG("%u 号盒取放动作完成，夹爪已张开，机械臂停在盒子上方", box);
        else if (demo) LOG("取放完成，夹爪已张开，机械臂停在放料上方");
        else LOG("单次取放动作结束，机械臂停在放料上方并保持力矩");
    }
    else if (result == ARM_CYCLE_UNCALIBRATED) LOG("未完成对应实机标定，未下发动作");
    else if (result == ARM_CYCLE_BAD_PLAN) LOG("示教姿态、限位或夹爪参数不合法，未下发动作");
    else if (demo && result == ARM_CYCLE_STOPPED) LOG("已停止，等待下一次按键");
    else if (demo && result == ARM_CYCLE_BAD_START) LOG("无法从当前位置确认示教路线，已停止");
    else if (result == ARM_CYCLE_BAD_START) LOG("起点不对或舵机仍在动；未下发本段动作");
    else {
        static const char *const why[] = {
            [ARM_CYCLE_IO] = "舵机通信或状态异常",
            [ARM_CYCLE_LIMIT] = "位置超出安全范围",
            [ARM_CYCLE_TIMEOUT] = "动作未在规定时间内到位",
            [ARM_CYCLE_NO_CONTACT] = "未读到预期夹持反馈",
            [ARM_CYCLE_GRIP_LOAD] = "夹爪输出超过本次测试限值",
            [ARM_CYCLE_STOPPED] = "收到停止命令",
            [ARM_CYCLE_GRIP_HOT] = "夹爪温度偏高，冷却后再试",
            [ARM_CYCLE_AXIS_LOAD] = "关节输出过高",
            [ARM_CYCLE_AXIS_HOT] = "关节温度仍高，已停止动作"
        };
        if (box) LOG("%u 号盒取放已停止：%s；步骤 %s", box, why[result], arm_cycle_last_stage());
        else if (demo) LOG("桌面演示已停止：%s；步骤 %s", why[result], arm_cycle_last_stage());
        else LOG("单次取放已中止：%s；检查各轴位置与支撑后再操作", why[result]);
    }
}

static void run_arm_sequence(const char *order)
{
    if (port_key_down(PORT_KEY_AUX)) { LOG("KEY2 正按下，未启动"); return; }
    s_test_active = true;
    s_last_sequence = true;
    port_led(0, true);
    display_begin(0);
    display_set_status("home");
    s_last_arm_result = mission_arm_sequence(order, &s_completed);
    display_arm_done(s_last_arm_result,arm_cycle_last_stage());
    port_led(0, false);
    sys_key_resync(PORT_KEY_START);
    sys_key_resync(PORT_KEY_ZONE);
    s_test_active = false;
    if (s_last_arm_result == ARM_CYCLE_OK) LOG("start: 6/6 取放动作完成，已归位");
    else if (s_last_arm_result == ARM_CYCLE_BAD_PLAN && !s_completed)
        LOG("start: 请检查点位和盒号顺序，1、2、3 各用一次");
    else LOG("start: 已停止，已完成 %u/6 段，结果 %d，步骤 %s", s_completed, s_last_arm_result, arm_cycle_last_stage());
}

static void run_arm_home(void)
{
    const arm_cycle_plan_t plan = arm_calibrated_home_plan();
    s_test_active = true;
    port_led(0, true);
    display_begin(0);
    display_set_status("home");
    arm_cycle_result_t r = arm_cycle_home_key(&plan);
    display_arm_done(r,arm_cycle_last_stage());
    port_led(0, false);
    s_last_sequence = false;
    s_last_arm_result = r;
    sys_key_resync(PORT_KEY_START);
    sys_key_resync(PORT_KEY_ZONE);
    s_test_active = false;
    if (r == ARM_CYCLE_OK) LOG("归位完成：已到示教归位点");
    else LOG("归位未完成：结果 %d 步骤 %s", (int)r, arm_cycle_last_stage());
}

static void run_match_from_key(void)
{
    char zone[4];
    char *argv[] = { "race", zone };
    snprintf(zone, sizeof zone, "%d", s_match_zone);
    s_test_active = true;
    s_last_sequence = false;
    LOG("KEY0：四工位已就绪，一键启动 race %d（WK_UP 切区，KEY2 停止）", s_match_zone);
    integrated_command(2, argv);
    s_test_active = false;
    sys_key_resync(PORT_KEY_START);
    sys_key_resync(PORT_KEY_ZONE);
    sys_key_resync(PORT_KEY_WKUP);
}
#endif

void console_poll_arm_buttons(void)
{
#if SERVO_TEST_MODE
    bool zone_sel = sys_key_pressed(PORT_KEY_WKUP);
    bool start = sys_key_pressed(PORT_KEY_START), home = sys_key_pressed(PORT_KEY_ZONE);
    if (zone_sel && !s_pending && !s_test_active && !port_key_down(PORT_KEY_AUX)) {
        s_match_zone = s_match_zone == 1 ? 2 : 1;
        char ready[20];
        snprintf(ready, sizeof ready, "READY Z%d", s_match_zone);
        display_finish(ready, 0);
        LOG("待机：WK_UP 选择启停区 = %d（KEY0 一键启动）", s_match_zone);
        return;
    }
    if ((!start && !home) || s_pending || s_test_active || port_key_down(PORT_KEY_AUX)) return;
    display_cancel_action();
    sys_set_abort(false);
    if (home) run_arm_home();
    else if (integrated_stations_ready()) run_match_from_key();
    else {
        LOG("KEY0：工位未示教，运行桌面空载演示");
        run_arm_cycle(true, true, 0, false);
    }
#endif
}

static void cmd_servo_free_all(void)
{
    static const servo_t servos[] = {
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_YAW },
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_SHOULDER },
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_ELBOW },
        { PORT_UART_GRIP, SERVO_SCS, SERVO_ID_GRIP },
        { PORT_UART_PITCH, SERVO_SCS, SERVO_ID_PITCH },
    };
    const unsigned count = sizeof servos / sizeof servos[0];
    /* 先发完所有卸力指令，再读回；单轴失联不影响其余舵机。 */
    for (unsigned i = 0; i < count; i++) {
        servo_torque(&servos[i], false);
        sys_wait_ms(2);
    }
    unsigned released = 0;
    for (unsigned i = 0; i < count; i++) {
        uint8_t torque;
        if (servo_read_byte(&servos[i], SREG_TORQUE, &torque) != 0) {
            LOG("sfree all: ID %u 无应答，卸力未确认", servos[i].id);
        } else if (torque != 0) {
            LOG("sfree all: ID %u 仍上力", servos[i].id);
        } else {
            released++;
            LOG("sfree all: ID %u 已卸力", servos[i].id);
        }
        sys_wait_ms(2);
    }
    LOG("sfree all: %u/%u 已确认卸力", released, count);
}

static void execute(char *line)
{
    char *a[8];
    int n = 0;
    for (char *t = strtok(line, " "); t && n < 8; t = strtok(NULL, " ")) a[n++] = t;
    if (n == 0) return;
    const char *c = a[0];
#if SERVO_TEST_MODE
    s_test_active = true;
    bool handled = n==1 && !strcmp(c,"lcdtest");
    if(handled) display_test();
    else handled = integrated_command(n, a);
    s_test_active = false;
    if (handled) {
        sys_key_resync(PORT_KEY_START);
        sys_key_resync(PORT_KEY_ZONE);
        return;
    }
#endif
    if (strcmp(c, "astatus") && strcmp(c, "saxis") && (strcmp(c, "smove") || n > 1))
        sys_set_abort(false);
#if SERVO_TEST_MODE
    if (!strcmp(c, "arm") || !strcmp(c, "ik") || !strcmp(c, "grip") ||
        !strcmp(c, "fold") || !strcmp(c, "home") || !strcmp(c, "slot") ||
        !strcmp(c, "task") || !strcmp(c, "run") || !strcmp(c, "storque") || !strcmp(c, "sraw")) {
        LOG("五轴联调模式下请使用 start/acycle/sfree/smove/rehearse/race；输入 help 查看");
        return;
    }
#endif

    if (!strcmp(c, "help") || !strcmp(c, "?")) help();
    else if (!strcmp(c, "cfg")) cmd_cfg(n, a);
    else if (!strcmp(c, "vcheck")) {
        if (n != 2 || a[1][0] < '1' || a[1][0] > '6' || a[1][1] != 0) {
            LOG("用法：vcheck <颜色1~6>");
            return;
        }
        cmd_vcheck(a[1][0] - '0');
    }
#if SERVO_TEST_MODE
    else if (!strcmp(c, "start")) {
        if (n > 2) LOG("usage: start [123]");
        else run_arm_sequence(n == 2 ? a[1] : "123");
    }
    else if (!strcmp(c, "ahome") && n == 1) {
        if (!port_key_down(PORT_KEY_AUX)) run_arm_home();
    }
    else if (!strcmp(c, "saxis")) {
        if (n != 2 || a[1][0] < '1' || a[1][0] > '5' || a[1][1]) {
            LOG("用法：saxis <1~5>");
            return;
        }
        uint8_t id = (uint8_t)(a[1][0] - '0');
        servo_t s = { id <= 3 ? PORT_UART_SERVO_ST : (id == 4 ? PORT_UART_GRIP : PORT_UART_PITCH),
                      id <= 3 ? SERVO_STS : SERVO_SCS, id };
        servo_motion_t motion;
        int lo, hi;
        uint8_t torque;
        if (servo_read_motion(&s, &motion) != 0) { LOG("saxis: ID %u 位置无应答", id); return; }
        sys_wait_ms(2);
        if (servo_read_limits(&s, &lo, &hi) != 0) { LOG("saxis: ID %u 限位无应答", id); return; }
        sys_wait_ms(2);
        if (servo_read_byte(&s, SREG_TORQUE, &torque) != 0) { LOG("saxis: ID %u 力矩无应答", id); return; }
        LOG("AXIS id=%u pos=%d min=%d max=%d torque=%u load=%u temp=%u moving=%d",
            id, motion.pos, lo, hi, torque, motion.load_raw, motion.temperature, motion.moving);
    }
    else if (!strcmp(c, "astatus")) {
        if (s_last_sequence) LOG("start: 已完成 %u/6 段", s_completed);
        LOG("ARM RESULT %d stage=%s", s_last_arm_result, arm_cycle_last_stage());
    }
    else if (!strcmp(c, "smove")) {
        if (n == 1) { LOG("SMOVE READY"); return; }
        if (n != 3 || a[1][0] < '1' || a[1][0] > '5' || a[1][1] != 0) {
            LOG("用法：smove <1~5> <目标位置>");
            return;
        }
        uint8_t id = (uint8_t)(a[1][0] - '0');
        char *end;
        long raw = strtol(a[2], &end, 10);
        int actual = -1;
        arm_cycle_result_t result = ARM_CYCLE_LIMIT;
        if (!*end && raw >= 0 && raw <= 4095) {
            if (port_key_down(PORT_KEY_AUX)) result = ARM_CYCLE_STOPPED;
            else {
                s_test_active = true;
                result = arm_manual_move(id, (int)raw, &actual);
                sys_key_resync(PORT_KEY_START);
                sys_key_resync(PORT_KEY_ZONE);
                s_test_active = false;
            }
        }
        if(id==4) display_arm_done(result,"grip");
        LOG("SMOVE DONE id=%u result=%d pos=%d", id, (int)result, actual);
    }
    else if (!strcmp(c, "acycle")) {
        if (n == 3 && (!strcmp(a[1], "box") || !strcmp(a[1], "unbox")) &&
            a[2][0] >= '1' && a[2][0] <= '3' && !a[2][1]) {
            run_arm_cycle(true, true, (unsigned)(a[2][0] - '0'), !strcmp(a[1], "unbox"));
        } else if (n == 2 && (!strcmp(a[1], "demo") || !strcmp(a[1], "dry") || !strcmp(a[1], "load"))) {
            run_arm_cycle(!strcmp(a[1], "demo"), !strcmp(a[1], "dry"), 0, false);
        } else {
            LOG("用法：acycle box <1~3>（地面到盒子）/ unbox <1~3>（盒子到地面）");
            LOG("其他模式：acycle demo（桌面空载）/ dry（已标定空载）/ load（带料）");
        }
    }
#endif
#if SERVO_TEST_MODE && defined(STM32F407xx)
    else if (!strcmp(c, "sprobe")) cmd_servo_probe();
    else if (!strcmp(c, "sbaud") && n == 2) {
        uint32_t baud = (uint32_t)strtoul(a[1], NULL, 10);
        LOG("Controller baud=%lu status=%d (servo EEPROM unchanged)", (unsigned long)baud, cmd_servo_baud(baud));
    }
#endif
    else if (!strcmp(c, "i2c")) {
        for (int ad = 1; ad < 127; ad++) if (port_i2c_probe((uint8_t)ad) == 0) LOG("I2C 设备 0x%02X", ad);
        LOG("扫描结束（驱动板应为 0x34）");
    }
    else if (!strcmp(c, "bat")) { uint16_t mv = 0; if (motor_drv_read_battery_mv(&mv) == 0) LOG("电池 %u mV", mv); else LOG("读取失败"); }
    else if (!strcmp(c, "mot")) {
        int ch = argi(a, n, 1, 1) - 1, sp = argi(a, n, 2, 15);
        if (ch < 0 || ch > 3) { LOG("通道 1~4"); return; }
        chassis_enable(false);
        int8_t s[4] = { 0, 0, 0, 0 };
        s[ch] = (int8_t)sp;
        motor_drv_set_speed(s);
        sys_wait_ms(2000);
        s[ch] = 0;
        motor_drv_set_speed(s);
        chassis_enable(true);
    }
    else if (!strcmp(c, "wheel")) cmd_wheel();
    else if (!strcmp(c, "enc")) {
        LOG("左前 %ld  右前 %ld  左后 %ld  右后 %ld", (long)chassis_wheel_count(0), (long)chassis_wheel_count(1),
            (long)chassis_wheel_count(2), (long)chassis_wheel_count(3));
    }
    else if (!strcmp(c, "move")) {
        nav_result_t r = nav_move_rel(argf(a, n, 1, 0), argf(a, n, 2, 0), DEG2RAD(argf(a, n, 3, 0)), 250);
        LOG("move 结果 %d", r);
    }
    else if (!strcmp(c, "spin")) {
        /* 按里程计累计转过的角度，转满 N 圈后停：实际转多了/少了就说明 ROT_SCALE 要改 */
        float target = DEG2RAD(360.0f) * argf(a, n, 1, 2), acc = 0;
        float last = chassis_pose().th;
        uint32_t t0 = sys_now();
        chassis_set_velocity(0, 0, DEG2RAD(90.0f));
        while (acc < target - DEG2RAD(20.0f) && !sys_aborted() && (uint32_t)(sys_now() - t0) < 60000) {
            sys_poll();
            float th = chassis_pose().th;
            acc += wrap_pi(th - last);
            last = th;
        }
        nav_turn_to(chassis_pose().th + (target - acc));    /* 最后 20° 用走位控制精确停住 */
        float yaw;
        if (imu_get_yaw(&yaw))
            LOG("陀螺仪认为转了 %d°，请看实际转了多少：IMU_SCALE = 旧值 × 实际 / %d", (int)RAD2DEG(target), (int)RAD2DEG(target));
        else
            LOG("轮子认为转了 %d°，请看实际转了多少：ROT_SCALE = 旧值 × 实际 / %d", (int)RAD2DEG(target), (int)RAD2DEG(target));
    }
    else if (!strcmp(c, "imu")) {
        int act = 0;
        if (n > 1) act = !strcmp(a[1], "0") ? 1 : !strcmp(a[1], "off") ? 2 : !strcmp(a[1], "on") ? 3 : 0;
        imu_debug(act);
    }
    else if (!strcmp(c, "goto") || !strcmp(c, "route")) {
        pose_t t = { argf(a, n, 1, 0), argf(a, n, 2, 0), DEG2RAD(argf(a, n, 3, 0)) };
        nav_result_t r = !strcmp(c, "goto") ? nav_goto(t, 0) : nav_route_to(t);
        LOG("结果 %d", r);
    }
    else if (!strcmp(c, "pose")) { pose_t p = { argf(a, n, 1, 0), argf(a, n, 2, 0), DEG2RAD(argf(a, n, 3, 0)) }; chassis_set_pose(p); }
    else if (!strcmp(c, "odom")) { pose_t p = chassis_pose(); LOG("x=%d y=%d 角度=%d", (int)p.x, (int)p.y, (int)RAD2DEG(p.th)); }
    else if (!strcmp(c, "sping")) {
        /* 只检查应答，不上力、不动（以前这里会顺便收折叠姿态，没标定时动作很大） */
        static const char *NAME[5] = { "回转 ST ID", "肩 ST ID", "肘 ST ID", "夹爪 SC ID", "俯仰 SC ID" };
        static const uint8_t ID[5] = { SERVO_ID_YAW, SERVO_ID_SHOULDER, SERVO_ID_ELBOW, SERVO_ID_GRIP, SERVO_ID_PITCH };
        int ok = 0;
        for (int j = 0; j < 5; j++) {
            servo_t s = { j < 3 ? PORT_UART_SERVO_ST : PORT_UART_GRIP, j < 3 ? SERVO_STS : SERVO_SCS, ID[j] };
            bool r = servo_ping(&s) == 0;
            ok += r;
            LOG("%s%u  %s", NAME[j], ID[j], r ? "有应答" : "无应答");
        }
        LOG("%d / 5 个舵机有应答", ok);
    }
    else if (!strcmp(c, "sscan")) {
        int found = 0;
        for (int bus = 0; bus < 2; bus++) {
            if (bus == 1 && GRIP_ON_ST_BUS) break;        /* 夹爪也在 ST 总线上时，USART6 上什么都没接 */
            for (uint8_t id = 1; id <= 20; id++) {
                /* 电压/温度寄存器两个系列一样；位置的字节顺序不同：配置里的夹爪 ID 按 SC09 读，其余按 ST3215 读 */
                bool grip = (bus == 0) ? (GRIP_ON_ST_BUS && (id == SERVO_ID_GRIP || id == SERVO_ID_PITCH)) : true;
                servo_t s = { bus ? PORT_UART_SERVO_SC : PORT_UART_SERVO_ST, grip ? SERVO_SCS : SERVO_STS, id };
                if (servo_ping(&s) != 0) continue;
                int pos = -1; uint8_t v = 0, t = 0;
                servo_read_pos(&s, &pos);
                servo_read_byte(&s, SREG_VOLTAGE, &v);
                servo_read_byte(&s, SREG_TEMP, &t);
                LOG("%s 总线  ID %2u  %s  位置 %4d  电压 %d.%dV  温度 %u°C", bus ? "SC" : "ST", id,
                    grip ? (id == SERVO_ID_PITCH ? "SC09俯仰" : "SC09夹爪") : "ST/未识别SC", pos, v / 10, v % 10, t);
                if (v > 60 && grip) LOG("  !! SC09 电压 %d.%dV 超过 6.0V，请断电检查降压！", v / 10, v % 10);
                found++;
            }
        }
        LOG("共找到 %d 个舵机。注意：几个舵机 ID 相同时只会显示成 1 个，而且一起动——先一个一个改 ID", found);
        LOG("（SC09 出厂 ID 1 时会被当成 ST3215 读，位置数不准，改成 ID %d 后就正常了）", SERVO_ID_GRIP);
    }
    else if (!strcmp(c, "snudge") && n >= 3 && (!strcmp(a[1], "g") || !strcmp(a[1], "p"))) {
        /* 夹爪 SC09：1024 步 = 300°，一次最多 ±60 步 ≈ ±18° */
        bool pitch = a[1][0] == 'p';
        servo_t s = { PORT_UART_GRIP, SERVO_SCS, pitch ? SERVO_ID_PITCH : SERVO_ID_GRIP };
        const char *name = pitch ? "俯仰" : "夹爪";
        int d = atoi(a[2]), pos;
        int limit = pitch ? 20 : 60;
        if (d > limit) d = limit;
        if (d < -limit) d = -limit;
        if (servo_read_pos(&s, &pos) != 0) { LOG("%s SC09 ID %u 无应答", name, s.id); return; }
        int low, high;
        sys_wait_ms(2);
        if (servo_read_sc_limits(&s, &low, &high) != 0) { LOG("SC09 限位读不到，未发动作"); return; }
        if (low < 0 || high > 1023 || low >= high || pos < low || pos > high ||
            pos + d < low || pos + d > high) { LOG("SC09 当前位置或目标超出实测限位，拒绝动作"); return; }
        uint8_t torque = 0;
        sys_wait_ms(2);
        if (servo_read_byte(&s, SREG_TORQUE, &torque) != 0) { LOG("SC09 力矩状态读不到，未发动作"); return; }
        if (!torque) {
            /* 上力前先设当前位置，避免沿用被手动改变前的旧目标。 */
            sys_wait_ms(2);
            if (sys_aborted()) return;
            if (servo_write_pos(&s, pos, 100, 0) != 0) { LOG("SC09 当前位写入未确认"); return; }
            sys_wait_ms(2);
            if (sys_aborted()) return;
            if (servo_torque(&s, true) != 0) { LOG("SC09 上力未确认"); return; }
        }
        sys_wait_ms(2);
        if (sys_aborted()) return;
        if (servo_write_pos(&s, pos + d, 100, 0) != 0) { LOG("SC09 目标位写入未确认"); return; }
        sys_wait_ms((uint32_t)(abs(d) * 1000 / 100 + 300));
        int now = -1;
        sys_wait_ms(2);
        servo_read_pos(&s, &now);
        LOG("%s SC09 ID %u：%d → 目标 %d，现在 %d（%+d 步 ≈ %+d°）", name, s.id, pos, pos + d, now, d, d * 300 / 1024);
    }
    else if (!strcmp(c, "snudge") && n >= 3) {
        servo_t s = { PORT_UART_SERVO_ST, SERVO_STS, (uint8_t)atoi(a[1]) };
        if (s.id < 1 || s.id > 3) { LOG("ST3215 只用 ID 1~3；SC09 请用 snudge g / snudge p"); return; }
        int d = atoi(a[2]), pos;
        if (d > 200) d = 200;
        if (d < -200) d = -200;
        if (servo_read_pos(&s, &pos) != 0) { LOG("ST ID %u 无应答", s.id); return; }
        servo_torque(&s, true);
        servo_write_pos(&s, pos + d, 400, 10);           /* 400 步/秒 ≈ 35°/s，加速度很小 */
        sys_wait_ms((uint32_t)(abs(d) * 1000 / 400 + 400));
        int now = -1;
        servo_read_pos(&s, &now);
        LOG("ST ID %u：%d → 目标 %d，现在 %d（%+d 步 ≈ %+d°）", s.id, pos, pos + d, now, d, d * 360 / 4096);
    }
    else if (!strcmp(c, "scal") && n >= 2) {
        servo_t s = { PORT_UART_SERVO_ST, SERVO_STS, (uint8_t)atoi(a[1]) };
        if (s.id < 1 || s.id > 3) { LOG("scal 仅适用于 ST3215 ID 1~3"); return; }
        int before = -1, after = -1;
        if (servo_read_pos(&s, &before) != 0) { LOG("ST ID %u 无应答", s.id); return; }
        int r = servo_define_middle(&s);
        sys_wait_ms(20);
        servo_read_pos(&s, &after);
        LOG("ST ID %u 中位校准%s：校准前读数 %d，校准后读数 %d（应接近 2048）", s.id, r == 0 ? "完成" : "可能失败", before, after);
    }
    else if (!strcmp(c, "sfree") && n >= 2 && !strcmp(a[1], "all")) {
        if (n == 2) cmd_servo_free_all();
        else LOG("用法：sfree all");
    }
    else if (!strcmp(c, "sfree") && n >= 2 && (!strcmp(a[1], "g") || !strcmp(a[1], "p"))) {
        bool pitch = a[1][0] == 'p';
        servo_t s = { PORT_UART_GRIP, SERVO_SCS, pitch ? SERVO_ID_PITCH : SERVO_ID_GRIP };
        LOG("%s SC09 ID %u %s", pitch ? "俯仰" : "夹爪", s.id, servo_torque(&s, false) == 0 ? "已卸力" : "无应答");
    }
    else if (!strcmp(c, "sfree") && n >= 2) {
        servo_t s = { PORT_UART_SERVO_ST, SERVO_STS, (uint8_t)atoi(a[1]) };
        LOG("ST ID %u %s", s.id, servo_torque(&s, false) == 0 ? "已卸力" : "无应答");
    }
    else if (!strcmp(c, "sread")) {
        int raw[4];
        arm_read_raw(raw);
        LOG("回转 %d  肩 %d  肘 %d  夹爪 %d", raw[0], raw[1], raw[2], raw[3]);
        servo_t pitch = { PORT_UART_PITCH, SERVO_SCS, SERVO_ID_PITCH };
        int pos = -1;
        servo_read_pos(&pitch, &pos);
        LOG("俯仰 SC09 ID %u 位置 %d", pitch.id, pos);
        /* Read-only SC09 limits and load, for diagnosing a blocked gripper. */
        bool pitch_info = n > 1 && !strcmp(a[1], "p");
        servo_t grip = { pitch_info ? PORT_UART_PITCH : PORT_UART_GRIP, SERVO_SCS, pitch_info ? SERVO_ID_PITCH : SERVO_ID_GRIP };
        const uint8_t reg[] = {9, 10, 11, 12, 40, 42, 43, 60, 61, 62, 63, 66};
        uint8_t value[12] = {0};
        int read_errors = 0, retries = 0;
        for (unsigned k = 0; k < sizeof(reg); k++) {
            int rc = -1;
            for (unsigned attempt = 0; attempt < 3; attempt++) {
                /* 连续查询同一条舵机总线时，给适配板留出收发切换时间。 */
                sys_wait_ms(2);
                if (attempt) retries++;
                rc = servo_read_byte(&grip, reg[k], &value[k]);
                if (rc == 0) break;
            }
            if (rc != 0) {
                LOG("SC09 ID %u register %u no reply", grip.id, reg[k]);
                read_errors++;
            }
        }
        if (!read_errors) {
            LOG("%s min=%u max=%u torque=%u goal=%u loadRaw=%u V=%u.%u T=%u moving=%u", pitch_info ? "PINFO" : "GINFO",
                ((unsigned)value[0] << 8) | value[1], ((unsigned)value[2] << 8) | value[3], value[4],
                ((unsigned)value[5] << 8) | value[6], ((unsigned)value[7] << 8) | value[8],
                value[9] / 10, value[9] % 10, value[10], value[11]);
        } else LOG("%s read errors=%d", pitch_info ? "PINFO" : "GINFO", read_errors);
        if (retries) LOG("SC09 ID %u query retries=%d", grip.id, retries);

    }
    else if (!strcmp(c, "storque")) arm_torque(argi(a, n, 1, 1) != 0);
    else if (!strcmp(c, "sraw")) arm_write_raw(argi(a, n, 1, 0), argi(a, n, 2, 2048));
    else if (!strcmp(c, "sid") && n >= 4) {
        bool st = !strcmp(a[1], "st");
        servo_t s = { st ? PORT_UART_SERVO_ST : PORT_UART_GRIP, st ? SERVO_STS : SERVO_SCS, (uint8_t)atoi(a[2]) };
        int old_id = atoi(a[2]), new_id = atoi(a[3]);
        if ((strcmp(a[1], "st") && strcmp(a[1], "sc")) || old_id < 1 || old_id > 20 || new_id < 1 || new_id > 20 || old_id == new_id) {
            LOG("用法 sid st|sc <旧ID 1~20> <新ID 1~20>；新旧ID须不同"); return;
        }
        for (uint8_t id = 1; id <= 20; id++) {
            servo_t other = { s.uart, s.proto, id };
            if (id != s.id && servo_ping(&other) == 0) { LOG("总线上还有 ID %u，请只保留目标舵机后改ID", id); return; }
        }
        if (!st && GRIP_ON_ST_BUS) {
            /* 夹爪和 ST3215 在同一条总线上：改 SC09 的 ID 时 ST3215 必须拔掉，
               否则 ID 1 的底座舵机会一起收到改 ID 命令（两个系列的寄存器不同，会把底座搞乱） */
            for (uint8_t id = 1; id <= 3; id++) {
                servo_t t = { PORT_UART_SERVO_ST, SERVO_STS, id };
                if (id != s.id && servo_ping(&t) == 0) {
                    LOG("总线上还有 ID %u 的舵机在应答：先把 3 个 ST3215 的线拔掉，只留夹爪，再改 ID", id);
                    return;
                }
            }
        }
        if (servo_ping(&s) != 0) { LOG("ID %u 没有应答，检查接线/供电", s.id); return; }
        LOG("%s", servo_set_id(&s, (uint8_t)atoi(a[3])) == 0 ? "改 ID 成功" : "改 ID 失败");
    }
    else if (!strcmp(c, "arm") || !strcmp(c, "ik")) {
        vec3_t p = { argf(a, n, 1, 150), argf(a, n, 2, -45), argf(a, n, 3, 150) };
        float q[3];
        if (!arm_ik(p, q)) { LOG("够不到"); return; }
        LOG("关节角 回转%d 肩%d 肘%d（度）", (int)RAD2DEG(q[0]), (int)RAD2DEG(q[1]), (int)RAD2DEG(q[2]));
        if (!strcmp(c, "arm")) arm_move_safe(p);
    }
    else if (!strcmp(c, "grip")) { if (n > 1 && a[1][0] == 'c') { bool h; arm_grip_close(&h); LOG("%s", h ? "夹到东西" : "空夹"); } else arm_grip_open(); }
    else if (!strcmp(c, "fold")) arm_fold();
    else if (!strcmp(c, "home")) arm_home();
    else if (!strcmp(c, "slot")) {
        int k = argi(a, n, 1, 0);
        if (n > 2 && a[2][0] == 't') arm_pick_from_slot(k); else arm_place_to_slot(k);
    }
    else if (!strcmp(c, "qr")) {
        char b[24];
        if (vision_get_qr(b, sizeof b, 5000)) LOG("二维码：%s", b);
        else LOG("5 秒内没有二维码数据");
    }
    else if (!strcmp(c, "tt")) {
        vision_tt_t t;
        if (vision_get_tt(&t, 2000)) LOG("转盘：颜色%d(%s) 稳定%d 偏差 %d,%d mm", t.color, color_name(t.color), t.stable, (int)t.dx, (int)t.dy);
        else LOG("没有转盘数据（先发送 $MODE,2 或运行流程）");
    }
    else if (!strcmp(c, "tof")) {
        if (n > 1 && !strcmp(a[1], "clear")) { obs_reset(); LOG("已清空障碍物地图"); }
        else obs_debug();
    }
    else if (!strcmp(c, "task") && n >= 2) {
        mission_cfg_t cfg = { argi(a, n, 2, 1), true, "" };
        snprintf(cfg.fixed_task, sizeof cfg.fixed_task, "%s", a[1]);
        mission_result_t r;
        mission_run(&cfg, &r);
    }
    else if (!strcmp(c, "run")) {
        mission_cfg_t cfg = { argi(a, n, 1, 1), false, "" };
        mission_result_t r;
        mission_run(&cfg, &r);
    }
    else LOG("未知命令 %s，输入 help 查看", c);
}

bool console_execute_pending(void)
{
    char line[64];
#if SERVO_TEST_MODE && defined(STM32F407xx)
    const char *action=display_take_action(s_pending || s_test_active || port_key_down(PORT_KEY_AUX));
    if(action){
        snprintf(line,sizeof line,"%s",action);
        LOG("Touch > %s",line);
        sys_set_abort(false);
        bool grip=!strncmp(line,"smove ",6);
        if(grip){display_begin(0);display_set_status("ARM");}
        execute(line);
        display_action_end();
        sys_key_resync(PORT_KEY_START);
        sys_key_resync(PORT_KEY_ZONE);
        return true;
    }
#endif
    if (!s_pending) return false;
    display_cancel_action();
    strcpy(line, s_cmd);
    s_pending = false;
    LOG("> %s", line);
    execute(line);
    return true;
}
