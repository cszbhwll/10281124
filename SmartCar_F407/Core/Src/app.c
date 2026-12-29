/**
 * app.c —— 上电后的总流程
 *
 *   上电 → 初始化各模块 → 待机（屏幕显示 READY 和启停区号）
 *     五轴固件：工位就绪后 KEY0 一键比赛，空表时保留桌面演示；WK_UP 切区、KEY1 归位、KEY2 停止
 *     串口 link / track / rehearse / race 显式启动底盘联动
 *     电脑串口输入命令：单项调试（输入 help 查看）
 */
#include "app.h"
#include "port.h"
#include "sys.h"
#include "field.h"
#include "chassis.h"
#include "motor_drv.h"
#include "arm.h"
#include "vision.h"
#include "display.h"
#include "console.h"
#include "mission.h"
#include "obstacle.h"
#include "robot_config.h"
#include <stdio.h>

static void show_ready(int zone)
{
    char s[20];
    snprintf(s, sizeof s, "READY Z%d", zone);
    display_set_status(s);
}

static void beep(int ms)
{
    port_beep(true);
    sys_wait_ms((uint32_t)ms);
    port_beep(false);
}

void app_main(void)
{
    port_init();
    sys_init();
    LOG("==== 智能搬运小车 启动 ====");
    field_init();
    chassis_init();
    vision_init();
    int home_error=0;
    display_init();

#if SERVO_TEST_MODE
    motor_drv_init(); /* 上电置零。未接驱动板仍能独立调臂，行车命令会重新探测。 */
    LOG("固件：SmartCar F407 Unified v1.5.6，底盘+视觉+五轴，ST 1/2/3，夹爪 SC 4，俯仰 SC 5");
#if ARM_CYCLE_DEMO_HOME_ON_BOOT
    LOG("==== 五轴联动：从已记录的路线或确认净空的姿态上电归位 ====");
    if (!port_key_down(PORT_KEY_AUX)) {
        display_begin(0);
        display_set_status("HOME CHECK");
        home_error=ARM_CYCLE_STOPPED;
        sys_wait_ms(1000);  /* 给舵机上电与通信留出时间，KEY2/stop 可取消 */
        if (!sys_aborted() && !port_key_down(PORT_KEY_AUX)) {
            const arm_cycle_plan_t plan = arm_calibrated_home_plan();
            port_led(0, true);
            arm_cycle_result_t r = arm_cycle_demo_home(&plan);
            port_led(0, false);
            home_error=r;
            if (r == ARM_CYCLE_OK) LOG("上电归位：已在示教归位点");
            else LOG("上电归位未完成：结果 %d 步骤 %s", (int)r, arm_cycle_last_stage());
        }
    }
    sys_key_resync(PORT_KEY_START);
    sys_key_resync(PORT_KEY_ZONE);
#else
    LOG("==== 五轴联动：机械臂上电不动 ====");
#endif
    LOG("先输入 sscan 看总线上有哪些舵机；snudge <ID> <步数> 小幅度转（最多 ±200 步 ≈ ±17°）；sfree <ID> 卸力");
    LOG("三个舵机出厂 ID 都是 1：改 ID 时总线上只能接一个（sid st 1 2 / sid st 1 3）");
    LOG("夹爪 SC09：只接夹爪时 sid sc 1 4；之后 snudge g <步数> 小幅度转，sfree g 卸力");
    LOG("俯仰 SC09：单独接入时 sid sc 1 5；snudge p <步数>，sfree p 卸力");
#else
    if (motor_drv_init() != 0) LOG("警告：电机驱动板未就绪，底盘不会动");
    if (imu_init() == 0) LOG("陀螺仪已启用：朝向用陀螺仪测量");
    if (arm_init() != 0)       LOG("警告：有舵机未应答，机械臂可能不完整");
    obs_init();                /* 避障测距传感器；没接时只打印提示，比赛照常进行（不避障） */
#endif

    int zone = 1;
#if SERVO_TEST_MODE
    if(home_error) display_arm_done(home_error,arm_cycle_last_stage());
    else { display_finish("READY Z1",0); show_ready(zone); }
#else
    (void)home_error;
    show_ready(zone);
#endif
#if SERVO_TEST_MODE
    LOG("待机：键盘 KEY0 四工位就绪后一键比赛(未示教为演示)，WK_UP 切区，KEY1 归位，KEY2 停止；串口 help");
#else
    LOG("待机：KEY1 切换启停区，KEY0 启动；串口输入 help 查看调试命令");
#endif
    beep(80);

    uint32_t last_blink = 0;
    bool led = false;
    for (;;) {
        sys_poll();

#if !SERVO_TEST_MODE
        if (sys_key_pressed(PORT_KEY_ZONE)) {
            zone = (zone == 1) ? 2 : 1;
            show_ready(zone);
            LOG("出发启停区 = %d", zone);
            beep(40);
        }
#endif

#if SERVO_TEST_MODE
        console_poll_arm_buttons();
#else
        if (sys_key_pressed(PORT_KEY_START)) {
            beep(150);
            mission_cfg_t cfg = { zone, false, "" };
            mission_result_t res;
            imu_track_bias(false);          /* 出发后车在动，不能再修正零漂 */
            mission_run(&cfg, &res);
            imu_track_bias(true);
            beep(400);
        }
#endif

        console_execute_pending();

        /* 绿灯慢闪表示程序在正常运行 */
        uint32_t now = sys_now();
        if ((uint32_t)(now - last_blink) > 500) {
            last_blink = now;
            led = !led;
            port_led(1, led);
        }
    }
}
