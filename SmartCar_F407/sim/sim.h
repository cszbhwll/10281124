/* sim.h —— 电脑端模拟器内部接口（只在模拟时编译，不会下载到单片机） */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>
#include <stdbool.h>
#include "geom.h"
#include "arm.h"

typedef struct {
    unsigned seed;
    int      start_zone;
    char     task[20];
    float    slip;            /* 轮子打滑比例（0 = 理想；0.02 = 实际只走了 98%） */
    float    noise_mm;        /* 每步随机位置噪声 */
    bool     verbose;
    bool     vision_ring;     /* 相机能否看到圆环（关掉可看只靠里程计的效果） */
    bool     imu;             /* 是否装了陀螺仪 */
    int      n_obs;           /* 障碍物个数：-1 = 随机 1~3 个（默认，和比赛一样抽签随机），0 = 不放 */
    unsigned obs_seed;        /* 障碍物摆法编号（同一个编号 = 同一种摆法，方便复现）；0 = 用 seed */
} sim_cfg_t;

typedef struct {
    int   lane_violations;    /* 车身压到禁行区/加工区/出界的采样次数 */
    float worst_violation_x, worst_violation_y;
    int   rough_ring_score;   /* 粗加工区放置得分（按放下时偏差算） */
    int   stash_ring_score;   /* 暂存区第一批平放得分 */
    int   stack_score;        /* 第二批码垛得分（按底层分值） */
    int   correct_grabs;
    float max_place_err_mm;
    bool  in_start_zone;
    bool  qr_before_end;      /* 读码是在本轮结束之前完成的 */
    uint32_t ended_ms;        /* 第一次越出车道的时刻（0 = 没越线）：按规则本轮在此结束 */
    int   n_obs;              /* 场上障碍物个数 */
    int   obs_hits;           /* 被车身碰到的障碍物个数 */
    uint32_t first_hit_ms;    /* 第一次碰到障碍物的时刻（0 = 没碰） */
    int   obs_found;          /* 程序发现的障碍物里，和真实位置对得上的个数 */
    int   obs_false;          /* 程序以为有、实际没有的（误报） */
} sim_report_t;

void  sim_init(const sim_cfg_t *cfg);
void  sim_step_1ms(void);
uint32_t sim_time_ms(void);
void  sim_report(sim_report_t *r, int display_grabs, int display_places);
pose_t sim_true_pose(void);
void  sim_set_true_pose(pose_t p);          /* PC 测试专用：布置视觉/里程计场景 */
void  sim_set_qr_board_y(float y);          /* PC 测试专用：模拟二维码板随机摆放 */
void  sim_set_ring_number(int include);     /* PC 测试专用：模拟相机是否发送环号 */
unsigned sim_vision_modes_seen(void);       /* PC 测试专用：记录主控下发过的相机模式 */
int   sim_obstacle_count(void);
void  sim_obstacle_get(int i, float *x, float *y);
int   sim_write_replay(const char *path, const char *summary, const char *result_json);     /* 二维回放页（独立 HTML） */
int   sim_write_replay_js(const char *path, const char *summary, const char *result_json);  /* 三维回放用的数据文件 */

/* 固定位置取放测试夹具；俯仰模拟位置反馈，不模拟腕部几何或碰撞。 */
typedef enum {
    SIM_ARM_NORMAL, SIM_ARM_OFFLINE, SIM_ARM_STALL, SIM_ARM_STOP,
    SIM_ARM_OVERLOAD, SIM_ARM_HOT, SIM_ARM_TEMP_SPIKE
} sim_arm_fault_t;
void sim_arm_fixture(const arm_cycle_plan_t *plan, bool material);
void sim_arm_fault(sim_arm_fault_t fault, uint8_t id, uint32_t at_ms);
void sim_arm_fault_window(sim_arm_fault_t fault, uint8_t id, uint32_t at_ms, uint32_t until_ms);
unsigned sim_arm_write_count(void);
void sim_arm_trace_reset(void);
bool sim_arm_goal(unsigned i, arm_cycle_pose_t *goal, int *grip);
unsigned sim_arm_pitch_write_count(void);
bool sim_arm_pitch_write(unsigned i, int *goal, int *speed);
bool sim_arm_placed(const arm_cycle_pose_t *pose);
bool sim_arm_last_release_pose(arm_cycle_pose_t *pose);
void sim_arm_grip_bias(int opening, int closing);  /* 两个方向各自少走的格数 */
int sim_arm_first_grip_move(void);
void sim_arm_grip_temperature(uint8_t celsius);
void sim_arm_elbow_bias_at(int goal, int counts);
void sim_arm_pitch_bias_at(int goal, int counts);
bool sim_arm_yaw_command(unsigned i, int *target, arm_cycle_pose_t *before);
int sim_arm_grip_command_at_yaw(unsigned i);
void sim_arm_grip_contact_at(int raw);
void sim_arm_grip_load_on_lift(const arm_cycle_plan_t *plan, int output);

/* port_sim.c 调用 */
void  sim_i2c_write(uint8_t addr, uint8_t reg, const uint8_t *d, uint16_t n);
int   sim_i2c_read(uint8_t addr, uint8_t reg, uint8_t *d, uint16_t n);
void  sim_uart_tx(int ch, const uint8_t *d, uint16_t n);
int   sim_uart_rx(int ch, uint8_t *out);
void  sim_console_feed(const char *s);
/* Integrated control tests. Only active for explicitly selected scenarios. */
enum { CAM_NORMAL, CAM_COURSE, CAM_OFFSET, CAM_WRONG, CAM_FROZEN };
void sim_miss_limits(int n);
void sim_clearance_error(int sag,int shoulder,int jam);
void sim_descent_error(int v);
void sim_yaw_error(int v);
void sim_encoder_noise(int mode);
void sim_tt_delay(unsigned frames);
void sim_car_fixture(int camera, bool stall, unsigned stop_ms);
bool sim_car_quiet(void);
bool sim_car_overlap(void);
unsigned sim_car_starts(void);
void  sim_vision_feed(const char *wire);  /* 测试：将相机报文输入模拟串口 */
void  sim_keys_reset(void);
void  sim_key_down_between(int key, uint32_t first_ms, uint32_t last_ms);

#endif
