/**
 * mission.h —— 整场比赛流程（初赛）
 */
#ifndef MISSION_H
#define MISSION_H

#include <stdbool.h>
#include <stdint.h>
#include "robot_config.h"
#include "arm.h"
#include "vision.h"

typedef struct {
    int  start_zone;          /* 1 或 2：抽签确定的出发启停区 */
    bool skip_qr;             /* 调试用：不读二维码，直接用 fixed_task */
    char fixed_task[20];
} mission_cfg_t;

typedef struct {
    bool     qr_ok;
    char     task[20];
    int      grabs;           /* 任务抓取成功次数（不含车上载物槽的中转） */
    int      places;          /* 任务放置成功次数 */
    int      stacks;          /* 第二批在暂存区码垛次数 */
    bool     returned;        /* 是否回到启停区 */
    bool     aborted_by_time; /* 是否因为时间不够提前返程 */
    uint32_t time_ms;
} mission_result_t;

void mission_run(const mission_cfg_t *cfg, mission_result_t *res);

typedef enum {
    TT_PICK_READY, TT_PICK_NO_FRAME, TT_PICK_BAD_FRAME, TT_PICK_STALE, TT_PICK_NO_TARGET,
    TT_PICK_UNSTABLE, TT_PICK_WRONG_COLOR, TT_PICK_OFFSET_LIMIT, TT_PICK_UNREACHABLE
} tt_pick_result_t;

typedef struct {
    vision_tt_t sample;
    bool has_sample;
    vec3_t base;                 /* 车体坐标，物料底面中心，仅在返回 READY 时可用 */
} tt_pick_plan_t;

/* 使用已停车的转盘工作位。只算坐标和旧模型可达性，不向舵机或底盘发指令。 */
tt_pick_result_t mission_plan_turntable_pick(int wanted_color, tt_pick_plan_t *plan);
const char *mission_turntable_pick_reason(tt_pick_result_t result);

#if SERVO_TEST_MODE
/* One workpiece, three ground-box-ground round trips. */
arm_cycle_result_t mission_arm_sequence(const char *order, unsigned *completed);
#endif

#endif
