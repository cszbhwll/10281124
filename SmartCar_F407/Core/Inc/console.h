/**
 * console.h —— 串口调试命令（电脑串口助手 115200，发送时勾选"发送新行"）
 * 输入 help 查看全部命令。调试顺序见 README 第 4 节。
 */
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdbool.h>

typedef struct {
    float fwd_scale;      /* FWD_SCALE */
    float strafe_scale;   /* STRAFE_SCALE */
    float rot_scale;      /* ROT_SCALE */
    float imu_scale;      /* IMU_SCALE */
    int   imu_yaw_sign;   /* IMU_YAW_SIGN (+1 / -1) */
    float kp_pos;         /* NAV_KP_POS */
    float kp_ang;         /* NAV_KP_ANG */
    float vmax_mmps;      /* NAV_VMAX_MMPS */
    float acc_mmps2;      /* NAV_ACC_MMPS2 */
    float wmax_dps;       /* NAV_WMAX_DPS */
    float wacc_dps2;      /* NAV_WACC_DPS2 */
    int   mot_limit;      /* MOTOR_SPEED_LIMIT */
} tune_params_t;

extern tune_params_t g_tune;
void tune_reset_defaults(void);

void console_poll(void);              /* 由 sys_poll 调用：只负责收字符；"stop" 立即生效 */
bool console_execute_pending(void);   /* 由主循环调用：执行收到的一条命令；执行了返回 true */
void console_poll_arm_buttons(void);   /* KEY0 一键比赛(未示教则演示)，WK_UP 切区，KEY1 归位，KEY2 停止 */

#endif
