/**
 * arm.c —— 机械臂运动学与取放动作
 *
 * 关节定义：
 *   q[0] 回转角：小臂指向车头为 0，逆时针（向车左侧）为正
 *   q[1] 肩角：  大臂水平向前为 0，向上抬为正
 *   q[2] 肘角：  小臂与大臂共线为 0，向上折为正，向下折为负
 */
#include "arm.h"
#include <stdio.h>
#include "bus_servo.h"
#include "robot_config.h"
#include "geom.h"
#include "sys.h"

enum { J_YAW = 0, J_SHOULDER, J_ELBOW, J_GRIP };

static const servo_t SV[4] = {
    { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_YAW },
    { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_SHOULDER },
    { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_ELBOW },
    { PORT_UART_GRIP,     SERVO_SCS, SERVO_ID_GRIP },
};
static const int ZERO[3] = { YAW_ZERO_RAW, SHOULDER_ZERO_RAW, ELBOW_ZERO_RAW };
static const int DIR[3]  = { YAW_DIR, SHOULDER_DIR, ELBOW_DIR };
static const float QMIN[3] = { DEG2RAD(YAW_MIN_DEG), DEG2RAD(SHOULDER_MIN_DEG), DEG2RAD(ELBOW_MIN_DEG) };
static const float QMAX[3] = { DEG2RAD(YAW_MAX_DEG), DEG2RAD(SHOULDER_MAX_DEG), DEG2RAD(ELBOW_MAX_DEG) };

static bool s_ok;
static int  s_raw[3];          /* 最后一次下发的三个关节位置 */

/* ---------------- 运动学 ---------------- */

static int q_to_raw(int j, float q) { return ZERO[j] + (int)lroundf((float)DIR[j] * q * ST_COUNTS_PER_RAD); }
static float raw_to_q(int j, int raw) { return (float)(raw - ZERO[j]) / ((float)DIR[j] * ST_COUNTS_PER_RAD); }

/*
 * 俯视看：夹持中心 = 回转轴 + r·(小臂伸出方向) + ARM_TOOL_SIDE_MM·(伸出方向左转 90°)
 *   r 是在大臂/小臂摆动平面里量的水平伸出距离（含肩轴相对回转轴的偏移 ARM_SHOULDER_R0_MM）
 */
void arm_fk(const float q[3], vec3_t *p)
{
    float r = ARM_SHOULDER_R0_MM + ARM_L1_MM * cosf(q[1]) + ARM_L2_MM * cosf(q[1] + q[2]);
    p->z = ARM_SHOULDER_Z_MM + ARM_L1_MM * sinf(q[1]) + ARM_L2_MM * sinf(q[1] + q[2]);
    p->x = ARM_BASE_X_MM + r * cosf(q[0]) - ARM_TOOL_SIDE_MM * sinf(q[0]);
    p->y = ARM_BASE_Y_MM + r * sinf(q[0]) + ARM_TOOL_SIDE_MM * cosf(q[0]);
}

bool arm_ik(vec3_t p, float q[3])
{
    if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z)) return false;
    float dx = p.x - ARM_BASE_X_MM, dy = p.y - ARM_BASE_Y_MM;
    float c = hypotf(dx, dy);                               /* 回转轴到目标的水平距离 */
    if (c <= fabsf(ARM_TOOL_SIDE_MM)) return false;
    float reach = sqrtf(c * c - ARM_TOOL_SIDE_MM * ARM_TOOL_SIDE_MM);   /* 摆动平面内的水平伸出距离 */
    q[0] = atan2f(dy, dx) - atan2f(ARM_TOOL_SIDE_MM, reach); /* 回转：夹爪侧偏 16mm，所以要比"正对目标"少转一点 */
    if (q[0] < QMIN[0]) q[0] += 2.0f * PI_F;                /* 换算到回转的工作范围内（例如 -177° → 183°） */
    if (q[0] > QMAX[0]) q[0] -= 2.0f * PI_F;
    float r = reach - ARM_SHOULDER_R0_MM;                   /* 肩轴到目标的水平距离 */
    float h = p.z - ARM_SHOULDER_Z_MM;                      /* 肩轴到目标的竖直距离 */
    float d2 = r * r + h * h;
    /* 余弦定理求肘角 */
    float c3 = (d2 - ARM_L1_MM * ARM_L1_MM - ARM_L2_MM * ARM_L2_MM) / (2.0f * ARM_L1_MM * ARM_L2_MM);
    if (c3 > 1.0f || c3 < -1.0f) return false;              /* 太远或太近，够不到 */
    q[2] = -acosf(c3);                                      /* 取"肘部朝上"的解（和动画一致） */
    q[1] = atan2f(h, r) - atan2f(ARM_L2_MM * sinf(q[2]), ARM_L1_MM + ARM_L2_MM * cosf(q[2]));
    for (int j = 0; j < 3; j++) {
        if (q[j] < QMIN[j] || q[j] > QMAX[j]) return false;  /* 超出软限位 */
        int raw = q_to_raw(j, q[j]);
        if (raw < 0 || raw > 4095) return false;             /* 超出舵机行程：ZERO 标定不合理 */
    }
    return true;
}

vec3_t arm_current_point(void)
{
    float q[3];
    for (int j = 0; j < 3; j++) q[j] = raw_to_q(j, s_raw[j]);
    vec3_t p;
    arm_fk(q, &p);
    return p;
}

/* ---------------- 底层动作 ---------------- */

/* 三个关节同时出发、同时到达：按最大的转动量算时间，再给每个关节分配速度 */
static int move_raw(const int target[3])
{
    int maxd = 0;
    for (int j = 0; j < 3; j++) {
        int d = target[j] - s_raw[j];
        if (d < 0) d = -d;
        if (d > maxd) maxd = d;
    }
    if (maxd < 3) return 0;
    float T = (float)maxd / (float)ARM_SPEED_RAW_PER_S;     /* 秒 */
    uint8_t ids[3] = { SERVO_ID_YAW, SERVO_ID_SHOULDER, SERVO_ID_ELBOW };
    int spd[3];
    for (int j = 0; j < 3; j++) {
        int d = target[j] - s_raw[j];
        if (d < 0) d = -d;
        spd[j] = (int)((float)d / T) + 20;
    }
    servo_sync_write_pos(PORT_UART_SERVO_ST, ids, target, spd, ARM_ACC, 3);
    for (int j = 0; j < 3; j++) s_raw[j] = target[j];
    /* 先等理论时间（含加速段），再查询舵机"是否还在动"，三个都停了才算完成 */
    float ramp = (float)ARM_SPEED_RAW_PER_S / ((float)ARM_ACC * 100.0f);
    sys_wait_ms((uint32_t)((T + ramp) * 1000.0f));
    uint32_t t0 = sys_now();
    while ((uint32_t)(sys_now() - t0) < 400) {
        bool moving = false;
        for (int j = 0; j < 3; j++) {
            uint8_t m = 0;
            if (servo_read_byte(&SV[j], SREG_MOVING, &m) == 0 && m) moving = true;
        }
        if (!moving) break;
        sys_wait_ms(10);
    }
    return 0;
}

int arm_move_to(vec3_t p)
{
    float q[3];
    if (!arm_ik(p, q)) {
        LOG("arm: 够不到 (%d,%d,%d)", (int)p.x, (int)p.y, (int)p.z);
        return -2;
    }
    int raw[3];
    for (int j = 0; j < 3; j++) raw[j] = q_to_raw(j, q[j]);
    return move_raw(raw);
}

/* 目标正上方的"过渡点"：不低于安全高度 */
static vec3_t above_of(vec3_t p)
{
    vec3_t a = { p.x, p.y, p.z + ARM_APPROACH_DZ_MM };
    if (a.z < ARM_SAFE_Z_MM) a.z = ARM_SAFE_Z_MM;
    return a;
}

int arm_move_safe(vec3_t p)
{
    vec3_t cur = arm_current_point();
    if (cur.z < ARM_SAFE_Z_MM - 5.0f) {                        /* 1. 当前位置偏低：先原地抬高 */
        vec3_t up = { cur.x, cur.y, ARM_SAFE_Z_MM };
        if (arm_move_to(up) != 0 && arm_home() != 0) return -2;
    }
    if (arm_move_to(above_of(p)) != 0) return -2;             /* 2. 在高处转到目标上方 */
    return arm_move_to(p);                                    /* 3. 下降到目标 */
}

int arm_grip_open(void)
{
    servo_write_pos(&SV[J_GRIP], GRIP_RAW_OPEN, 0, 0);
    sys_wait_ms(GRIP_TIME_MS);
    return 0;
}

int arm_grip_close(bool *has_object)
{
    servo_write_pos(&SV[J_GRIP], GRIP_RAW_CLOSE, 0, 0);
    sys_wait_ms(GRIP_TIME_MS);
    int pos;
    bool has = true;
    if (servo_read_pos(&SV[J_GRIP], &pos) == 0) {
        int d = pos - GRIP_RAW_EMPTY_CLOSED;
        if (d < 0) d = -d;
        has = d > GRIP_EMPTY_THRESHOLD;                       /* 没被物料挡住、合到了底 → 空夹 */
    }
    if (has_object) *has_object = has;
    return 0;
}

/* 物料底面中心 → 夹持中心 */
static vec3_t grip_point(vec3_t base) { vec3_t g = { base.x, base.y, base.z + MAT_GRIP_FROM_BASE_MM }; return g; }

bool arm_pick_reachable(vec3_t base)
{
    float q[3];
    vec3_t g = grip_point(base);
    return arm_ik(g, q) && arm_ik(above_of(g), q);
}

/*
 * 取：张爪（不等，边移动边张开）→ 到上方 → 下降 → 合爪 → 直接抬回安全高度
 * 放：到上方 → 下降 → 张爪 → 抬回安全高度
 * 每次取或放只用 3 个移动动作；结束时机械臂总在安全高度，下一步可以直接转过去。
 */
int arm_pick(vec3_t base)
{
    vec3_t g = grip_point(base);
    if (!arm_pick_reachable(base)) { LOG("arm: 取料点或接近点不可达"); return -2; }
    servo_write_pos(&SV[J_GRIP], GRIP_RAW_OPEN, 0, 0);
    if (arm_move_safe(g) != 0) return -2;
    bool has = false;
    arm_grip_close(&has);
    arm_move_to(above_of(g));
    if (!has) { LOG("arm: 没夹到"); servo_write_pos(&SV[J_GRIP], GRIP_RAW_OPEN, 0, 0); return -1; }
    return 0;
}

int arm_place(vec3_t base)
{
    vec3_t g = grip_point(base);
    g.z += 1.0f;                                              /* 留 1mm，让物料自己落稳而不是被压下去 */
    float q[3];
    if (!arm_ik(g, q) || !arm_ik(above_of(g), q)) { LOG("arm: 放置点够不到 (%d,%d,%d)", (int)g.x, (int)g.y, (int)g.z); return -2; }
    if (arm_move_safe(g) != 0) return -2;
    arm_grip_open();
    arm_move_to(above_of(g));
    return 0;
}

vec3_t arm_slot_base(int k)
{
    static const float SX[3] = { SLOT0_X_MM, SLOT1_X_MM, SLOT2_X_MM };
    static const float SY[3] = { SLOT0_Y_MM, SLOT1_Y_MM, SLOT2_Y_MM };
    vec3_t p = { SX[k % 3], SY[k % 3], CAR_TRAY_FLOOR_Z_MM };
    return p;
}

int arm_pick_from_slot(int k) { return arm_pick(arm_slot_base(k)); }
int arm_place_to_slot(int k)  { return arm_place(arm_slot_base(k)); }

/* ---------------- 姿态与初始化 ---------------- */

int arm_fold(void)
{
    int raw[3] = { FOLD_YAW_RAW, FOLD_SHOULDER_RAW, FOLD_ELBOW_RAW };
    return move_raw(raw);
}

int arm_home(void)
{
    /* 行车姿态：夹持中心收在回转轴正上方偏前，高于屏幕和槽内物料 */
    vec3_t p = { ARM_BASE_X_MM + 90.0f, ARM_BASE_Y_MM, ARM_SAFE_Z_MM };
    return arm_move_to(p);
}

int arm_init(void)
{
    s_ok = true;
    for (int j = 0; j < 4; j++) {
        if (servo_ping(&SV[j]) != 0) {
            LOG("arm: 舵机 %d (总线%s, ID %u) 无应答", j, j < 3 ? "ST" : "SC", SV[j].id);
            s_ok = false;
        }
    }
    /* 用舵机当前实际位置作为起点，避免上电第一下猛甩 */
    for (int j = 0; j < 3; j++) {
        int pos;
        s_raw[j] = (servo_read_pos(&SV[j], &pos) == 0) ? pos : ZERO[j];
    }
    arm_torque(true);
    arm_fold();
    servo_write_pos(&SV[J_GRIP], GRIP_RAW_OPEN, 0, 0);
    return s_ok ? 0 : -1;
}

bool arm_ok(void) { return s_ok; }

void arm_torque(bool on)
{
    for (int j = 0; j < 4; j++) servo_torque(&SV[j], on);
}

int arm_read_raw(int raw[4])
{
    int bad = 0;
    for (int j = 0; j < 4; j++) if (servo_read_pos(&SV[j], &raw[j]) != 0) { raw[j] = -1; bad++; }
    return bad ? -1 : 0;
}

int arm_write_raw(int joint, int raw)
{
    if (joint < 0 || joint > 3) return -1;
    if (joint == J_GRIP) return servo_write_pos(&SV[J_GRIP], raw, 0, 0);
    int t[3] = { s_raw[0], s_raw[1], s_raw[2] };
    t[joint] = raw;
    return move_raw(t);
}

/* ---------------- 实测姿态的单次取放（独立于旧版比赛 IK） ---------------- */

enum { C_PITCH = 3, C_GRIP, C_GRIP_MASK = 1 << C_GRIP, C_AXIS_MASK = C_GRIP_MASK - 1 };

static const servo_t CYCLE_SERVO[ARM_CYCLE_SERVOS] = {
    { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_YAW },
    { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_SHOULDER },
    { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_ELBOW },
    { PORT_UART_PITCH,    SERVO_SCS, SERVO_ID_PITCH },
    { PORT_UART_GRIP,     SERVO_SCS, SERVO_ID_GRIP },
};
static const int CYCLE_SPEED[ARM_CYCLE_SERVOS] = { 1050, 920, 920, 220, 195 };
static const int FIELD_SPEED[ARM_CYCLE_SERVOS] = FIELD_AXIS_SPEED;
static const int CYCLE_TOL[ARM_CYCLE_SERVOS] = {
    ARM_POS_TOL_YAW_COUNTS, ARM_POS_TOL_SHOULDER_COUNTS, ARM_POS_TOL_ELBOW_COUNTS,
    ARM_POS_TOL_PITCH_COUNTS, ARM_POS_TOL_GRIP_COUNTS
};
static const char CYCLE_PREFLIGHT_STAGE[] = "preflight";
static const char *s_cycle_stage = "idle";
static bool s_demo_grip_clamping, s_demo_grip_holding, s_demo_grip_output_high;
static uint32_t s_demo_grip_output_since;
const char *arm_cycle_last_stage(void) { return s_cycle_stage; }

static int cycle_diff(int a, int b) { return a > b ? a - b : b - a; }

static int cycle_tolerance(const arm_cycle_plan_t *p, int i)
{
    (void)p;
    return CYCLE_TOL[i];
}

static int cycle_transit_tolerance(int i)
{
    static const int transit[ARM_CYCLE_SERVOS] = {
        ARM_TRANSIT_TOL_YAW_COUNTS, ARM_TRANSIT_TOL_SHOULDER_COUNTS,
        ARM_TRANSIT_TOL_ELBOW_COUNTS, ARM_TRANSIT_TOL_PITCH_COUNTS, ARM_POS_TOL_GRIP_COUNTS
    };
    return transit[i];
}

/* 关键低位取放用 CYCLE_TOL；上方、收臂、回转等过渡姿态用稍宽容差。 */
static int cycle_move_tolerance(const arm_cycle_plan_t *p, const arm_cycle_pose_t *pose, int i)
{
    if (pose && (pose == &p->pick || pose == &p->place)) return cycle_tolerance(p, i);
    return pose ? cycle_transit_tolerance(i) : cycle_tolerance(p, i);
}

static bool cycle_in_range(const arm_cycle_plan_t *p, int i, int raw)
{
    return raw >= p->min[i] && raw <= p->max[i];
}

static const arm_cycle_pose_t *cycle_retract_via(const arm_cycle_plan_t *p, bool at_place)
{
    if (at_place) return p->use_place_retract_via ? &p->place_retract_via : NULL;
    return p->use_pick_retract_via ? &p->pick_retract_via : NULL;
}

static bool cycle_plan_ok(const arm_cycle_plan_t *p, bool dry)
{
    if (!p) return false;
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        if (p->min[i] < 0 || p->max[i] > (i < C_PITCH ? 4095 : 1023) ||
            p->min[i] >= p->max[i]) return false;
    }
    for (int i = 0; i < ARM_CYCLE_AXES; i++) {
        if (!cycle_in_range(p, i, p->pick_above.raw[i]) ||
            !cycle_in_range(p, i, p->pick.raw[i]) ||
            !cycle_in_range(p, i, p->place_above.raw[i]) ||
            !cycle_in_range(p, i, p->place.raw[i])) return false;
    }
    if (cycle_diff(p->pick_above.raw[0], p->pick.raw[0]) > ARM_CYCLE_YAW_SEGMENT_MAX ||
        cycle_diff(p->place_above.raw[0], p->place.raw[0]) > ARM_CYCLE_YAW_SEGMENT_MAX) return false;
    if (p->use_retracted_transfer) {
        for (int i = 1; i < ARM_CYCLE_AXES; i++)
            if (!cycle_in_range(p, i, p->transfer_joint[i - 1])) return false;
    } else if (cycle_diff(p->pick_above.raw[0], p->place_above.raw[0]) > ARM_CYCLE_YAW_SEGMENT_MAX) {
        return false;
    }
    for (int side = 0; side < 2; side++) {
        const arm_cycle_pose_t *via = cycle_retract_via(p, side != 0);
        if (!via) continue;
        if (!p->use_retracted_transfer) return false;
        for (int i = 0; i < ARM_CYCLE_AXES; i++)
            if (!cycle_in_range(p, i, via->raw[i])) return false;
        const arm_cycle_pose_t *above = side ? &p->place_above : &p->pick_above;
        if (cycle_diff(above->raw[0], via->raw[0]) > ARM_CYCLE_PICK_VIA_YAW_MAX) return false;
    }
    if (p->use_box_lift) {
        if (p->box_lift.raw[0] != p->pick.raw[0]) return false;
        for (int i = 0; i < ARM_CYCLE_AXES; ++i)
            if (!cycle_in_range(p, i, p->box_lift.raw[i])) return false;
    }
    if (!cycle_in_range(p, C_GRIP, p->grip_open)) return false;
    if (dry) return cycle_in_range(p, C_GRIP, p->grip_dry_close) &&
                    p->grip_dry_close > p->grip_open + CYCLE_TOL[C_GRIP];
    return cycle_in_range(p, C_GRIP, p->grip_loaded_close) &&
           p->grip_contact_min > p->grip_open + CYCLE_TOL[C_GRIP] &&
           p->grip_contact_min <= p->grip_contact_max &&
           p->grip_contact_max < p->grip_loaded_close - CYCLE_TOL[C_GRIP];
}

static arm_cycle_result_t cycle_confirm_arm_temperature(const servo_t *s, uint8_t *temperature)
{
    /* 运动反馈里偶尔有跳温，用单独的寄存器读取复核；阈值保持不变。 */
    for (int sample = 0; sample < 2; sample++) {
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_read_byte(s, SREG_TEMP, temperature) != 0) return ARM_CYCLE_IO;
        if (*temperature >= ARM_CYCLE_HOME_TEMP_STOP) return ARM_CYCLE_AXIS_HOT;
    }
    return ARM_CYCLE_OK;
}

static int arm_segment_target(int current, int target)
{
    int span = ARM_CYCLE_YAW_COMMAND_SPAN;
    if (target > current + span) return current + span;
    if (target < current - span) return current - span;
    return target;
}

/* A single high sample can occur while the gripper is still moving. */
static bool grip_output_stalled(unsigned output, bool *high, uint32_t *since)
{
    if (output < ARM_CYCLE_DEMO_GRIP_OUTPUT_HIGH) {
        *high = false;
        return false;
    }
    uint32_t now = sys_now();
    if (!*high) {
        *high = true;
        *since = now;
    }
    return output >= ARM_CYCLE_DEMO_GRIP_OUTPUT_STOP ||
           now - *since >= ARM_CYCLE_DEMO_GRIP_OUTPUT_MS;
}

static arm_cycle_result_t arm_manual_feedback(int joint, const servo_t *s, servo_motion_t *motion,
                                              int min, int max)
{
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    if (servo_read_motion(s, motion) != 0) return ARM_CYCLE_IO;
    if (motion->pos < min || motion->pos > max) return ARM_CYCLE_LIMIT;
    unsigned load = motion->load_raw & 1023u;
    if (joint == C_GRIP) {
        if (motion->temperature >= ARM_CYCLE_DEMO_GRIP_MAX_TEMP) return ARM_CYCLE_GRIP_HOT;
    } else {
        if (load >= ARM_CYCLE_HOME_LOAD_STOP) return ARM_CYCLE_AXIS_LOAD;
        if (motion->temperature >= ARM_CYCLE_HOME_TEMP_STOP)
            return cycle_confirm_arm_temperature(s, &motion->temperature);
    }
    return ARM_CYCLE_OK;
}

arm_cycle_result_t arm_manual_move(uint8_t id, int target, int *actual)
{
    *actual = -1;
    int joint = 0;
    while (joint < ARM_CYCLE_SERVOS && CYCLE_SERVO[joint].id != id) joint++;
    if (joint == ARM_CYCLE_SERVOS) return ARM_CYCLE_BAD_PLAN;
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    const servo_t *s = &CYCLE_SERVO[joint];
    int min, max;
    if (servo_read_limits(s, &min, &max) != 0) return ARM_CYCLE_IO;
    if (min < 0 || max > (s->proto == SERVO_STS ? 4095 : 1023) || min >= max ||
        target < min || target > max) return ARM_CYCLE_LIMIT;

    servo_motion_t now;
    sys_wait_ms(2);
    arm_cycle_result_t rc = arm_manual_feedback(joint, s, &now, min, max);
    if (rc != ARM_CYCLE_OK) return rc;
    *actual = now.pos;
    if (now.moving) return ARM_CYCLE_BAD_START;
    int distance = cycle_diff(now.pos, target);
    if (!distance) return ARM_CYCLE_OK;

    const int speed = CYCLE_SPEED[joint];
    const int tolerance = ARM_MANUAL_TOL_COUNTS;
    bool grip_high = false;
    uint32_t grip_high_since = 0;
    uint8_t torque;
    sys_wait_ms(2);
    if (servo_read_byte(s, SREG_TORQUE, &torque) != 0) return ARM_CYCLE_IO;
    if (!torque) {
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_write_pos(s, now.pos, speed, 10) != 0) return ARM_CYCLE_IO;
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_torque(s, true) != 0) return ARM_CYCLE_IO;
    }

    int command = arm_segment_target(now.pos, target);
    sys_wait_ms(2);
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    if (servo_write_pos(s, command, speed, 10) != 0) {
        rc = ARM_CYCLE_IO;
        goto hold;
    }

    const uint32_t timeout = (uint32_t)(1000 * distance / speed) + 1600u;
    uint32_t start = sys_now(), last_report = start;
    unsigned stable = 0;
    LOG("SMOVE POS id=%u pos=%d", id, now.pos);
    do {
        sys_wait_ms(18);
        rc = arm_manual_feedback(joint, s, &now, min, max);
        if (rc != ARM_CYCLE_OK) goto hold;
        *actual = now.pos;
        unsigned output = now.load_raw & 1023u;
        if (joint == C_GRIP && grip_output_stalled(output, &grip_high, &grip_high_since)) {
            LOG("SMOVE grip output=%u pos=%d target=%d", output, now.pos, target);
            rc = ARM_CYCLE_GRIP_LOAD;
            goto hold;
        }
        if (sys_now() - last_report >= 85u) {
            LOG("SMOVE POS id=%u pos=%d", id, now.pos);
            last_report = sys_now();
        }
        if (command != target && cycle_diff(now.pos, command) <= ARM_CYCLE_YAW_COMMAND_SPAN / 2) {
            command = arm_segment_target(now.pos, target);
            sys_wait_ms(2);
            if (sys_aborted()) { rc = ARM_CYCLE_STOPPED; goto hold; }
            if (servo_write_pos(s, command, speed, 10) != 0) {
                rc = ARM_CYCLE_IO;
                goto hold;
            }
        }
        bool reached = cycle_diff(now.pos, target) <= tolerance;
        if (joint == C_GRIP && target == GRIP_RAW_OPEN)
            reached = now.pos >= target - tolerance && now.pos <= target + ARM_CYCLE_DEMO_OPEN_TOL;
        if (joint == C_GRIP && target == GRIP_RAW_CLOSE)
            reached = now.pos >= target - ARM_CYCLE_DEMO_CLOSE_TOL && now.pos <= target + tolerance;
        stable = !now.moving && !grip_high && reached ? stable + 1 : 0;
        if (stable == 2) return ARM_CYCLE_OK;
    } while (sys_now() - start < timeout);
    rc = ARM_CYCLE_TIMEOUT;

hold:
    sys_wait_ms(2);
    if (servo_read_motion(s, &now) == 0 && min <= now.pos && now.pos <= max) {
        *actual = now.pos;
        sys_wait_ms(2);
        if (servo_write_pos(s, now.pos, speed, 10) != 0)
            LOG("SMOVE hold unconfirmed id=%u", id);
    }
    return rc;
}

static arm_cycle_result_t cycle_read_grip(servo_motion_t *grip)
{
    const servo_t *servo = &CYCLE_SERVO[C_GRIP];
    int status = servo_read_motion(servo, grip);
    if (status == 0) return ARM_CYCLE_OK;
    int first = status;
    /* 单帧丢失或瞬时状态异常时复读；不把一次丢包当成机械动作失败。 */
    for (unsigned retry = 0; retry < ARM_READ_RETRIES && !sys_aborted(); retry++) {
        sys_wait_ms(8);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        status = servo_read_motion(servo, grip);
        if (status == 0) {
            LOG("acycle: ID 4 feedback restored, first status=%d", first);
            return ARM_CYCLE_OK;
        }
    }
    LOG("acycle: ID 4 feedback failed, first status=%d last status=%d", first, status);
    return ARM_CYCLE_IO;
}

static arm_cycle_result_t cycle_read(const arm_cycle_plan_t *p, servo_motion_t now[ARM_CYCLE_SERVOS])
{
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        const servo_t *s = &CYCLE_SERVO[i];
        sys_wait_ms(p->field_motion ? 1 : 2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (i == C_GRIP) {
            arm_cycle_result_t rc = cycle_read_grip(&now[i]);
            if (rc != ARM_CYCLE_OK) return rc;
        } else {
            int status = -1;
            for (unsigned retry = 0; retry <= ARM_READ_RETRIES; ++retry) {
                if (retry) {
                    sys_wait_ms(6);
                    if (sys_aborted()) return ARM_CYCLE_STOPPED;
                }
                status = servo_read_motion(s, &now[i]);
                if (status == 0) break;
            }
            if (status != 0) {
                LOG("acycle: ID %u no valid feedback after %u retries", s->id,
                    (unsigned)ARM_READ_RETRIES);
                return ARM_CYCLE_IO;
            }
        }
        /* 空载试调时 ID4 在上沿附近读数会跳 1 格。后续写入仍以 p->max 为上限。 */
        if (i == C_GRIP && p->demo_grip_feedback && !now[i].moving &&
            now[i].pos == p->max[i] + 1)
            now[i].pos = p->max[i];
        if (!cycle_in_range(p, i, now[i].pos)) {
            LOG("acycle: ID %u position %d outside range [%d,%d]", s->id, now[i].pos, p->min[i], p->max[i]);
            return ARM_CYCLE_LIMIT;
        }
        if (i < ARM_CYCLE_AXES && p->recovery_checks &&
            (now[i].load_raw & 1023) >= ARM_CYCLE_HOME_LOAD_STOP) {
            LOG("home: ID %u output=%u", s->id, now[i].load_raw & 1023u);
            return ARM_CYCLE_AXIS_LOAD;
        }
        if (i < ARM_CYCLE_AXES && p->demo_grip_feedback && now[i].temperature >= ARM_CYCLE_HOME_TEMP_STOP) {
            arm_cycle_result_t rc = cycle_confirm_arm_temperature(s, &now[i].temperature);
            if (rc == ARM_CYCLE_OK) continue;
            if (rc == ARM_CYCLE_AXIS_HOT)
                LOG("acycle: ID %u temperature=%u", s->id, now[i].temperature);
            return rc;
        }
    }
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    if (p->demo_grip_feedback && now[C_GRIP].temperature >= ARM_CYCLE_DEMO_GRIP_MAX_TEMP)
        return ARM_CYCLE_GRIP_HOT;
    unsigned output = now[C_GRIP].load_raw & 1023u;
    if (p->demo_grip_feedback)
        return grip_output_stalled(output, &s_demo_grip_output_high, &s_demo_grip_output_since) ?
               ARM_CYCLE_GRIP_LOAD : ARM_CYCLE_OK;
    return output >= ARM_CYCLE_GRIP_LOAD_STOP ? ARM_CYCLE_GRIP_LOAD : ARM_CYCLE_OK;
}

static arm_cycle_result_t cycle_wait_still(const arm_cycle_plan_t *p, servo_motion_t now[ARM_CYCLE_SERVOS])
{
    uint32_t start = sys_now();
    unsigned stable = 0;
    unsigned position_stable = 0;
    int previous[ARM_CYCLE_SERVOS];
    for (int i = 0; i < ARM_CYCLE_SERVOS; ++i) previous[i] = now[i].pos;
    do {
        sys_wait_ms(20);
        arm_cycle_result_t rc = cycle_read(p, now);
        if (rc != ARM_CYCLE_OK) return rc;
        bool still = true;
        bool unchanged = true;
        for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
            if (i == C_GRIP && s_demo_grip_clamping) continue;
            still &= !now[i].moving;
            if (cycle_diff(now[i].pos, previous[i]) > 1) unchanged = false;
            previous[i] = now[i].pos;
        }
        stable = still ? stable + 1 : 0;
        if (stable == 2) return ARM_CYCLE_OK;
        position_stable = unchanged ? position_stable + 1 : 0;
        /* MOVING 位粘滞但读回位置连续不变：视为已停稳，不再误报起点错误。 */
        if (position_stable >= ARM_POS_STABLE_SAMPLES) return ARM_CYCLE_OK;
    } while (sys_now() - start < 1200u);
    LOG("acycle: %s axes did not settle", s_cycle_stage);
    return ARM_CYCLE_BAD_START;
}

/* 只停止本段已发指令、仍可读位置的轴。不自动卸力，避免机械臂或物料下落。 */
static void cycle_hold(const arm_cycle_plan_t *p, unsigned active)
{
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        if (!(active & (1u << i))) continue;
        const servo_t *s = &CYCLE_SERVO[i];
        servo_motion_t now;
        if (servo_read_motion(s, &now) != 0 || !cycle_in_range(p, i, now.pos) ||
            servo_write_pos(s, now.pos, CYCLE_SPEED[i], 10) != 0) {
            LOG("acycle: ID %u hold unconfirmed", s->id);
        }
    }
}

static bool cycle_contact(const arm_cycle_plan_t *p, const servo_motion_t *grip)
{
    return !grip->moving && grip->pos >= p->grip_contact_min && grip->pos <= p->grip_contact_max;
}

static void cycle_log_grip(const char *status, int target, const servo_motion_t *grip)
{
    LOG("acycle: %s %s grip_target=%d actual=%d load=%u temp=%u moving=%d",
        s_cycle_stage, status, target, grip->pos, grip->load_raw & 1023u, grip->temperature, grip->moving);
}

static arm_cycle_result_t cycle_demo_grip_move(const arm_cycle_plan_t *p, int goal)
{
    const servo_t *servo = &CYCLE_SERVO[C_GRIP];
    const bool opening = goal == p->grip_open;
    servo_motion_t now[ARM_CYCLE_SERVOS];
    arm_cycle_result_t rc = cycle_read(p, now);
    if (rc != ARM_CYCLE_OK) return rc;
    unsigned active = 0;
    s_demo_grip_clamping = !opening;
    if (opening) s_demo_grip_holding = false;
    s_demo_grip_output_high = false;
    bool arm_moving = false;
    for (int i = 0; i < C_GRIP; ++i) if (now[i].moving) arm_moving = true;
    if (arm_moving) {
        rc = cycle_wait_still(p, now);
        if (rc != ARM_CYCLE_OK) goto failed;
    }
    if (now[C_GRIP].moving && !opening) return ARM_CYCLE_BAD_START;

    const int low = goal - (opening ? ARM_POS_TOL_GRIP_COUNTS : ARM_CYCLE_DEMO_CLOSE_TOL);
    const int high = goal + (opening ? ARM_CYCLE_DEMO_OPEN_TOL : ARM_POS_TOL_GRIP_COUNTS);
    if (opening && now[C_GRIP].pos >= low && now[C_GRIP].pos <= high) {
        LOG("acycle: gripper already open (pos=%d)", now[C_GRIP].pos);
        return ARM_CYCLE_OK;
    }

    /* 直接下发最终开口/夹紧目标；不再分多段试探或用输出值反推目标。
       成功只看实际位置/接触；严重过载、超温和急停仍由 cycle_read 拦截。 */
    const int speed = p->field_motion ? (opening ? FIELD_OPEN_SPEED : FIELD_SPEED[C_GRIP])
                                      : (opening ? 100 : CYCLE_SPEED[C_GRIP]);
    sys_wait_ms(2);
    if (sys_aborted()) { rc = ARM_CYCLE_STOPPED; goto failed; }
    if (servo_write_pos(servo, goal, speed, 0) != 0) { rc = ARM_CYCLE_IO; goto failed; }
    active = C_GRIP_MASK;
    uint32_t last_progress = sys_now();
    int previous = now[C_GRIP].pos;
    int previous_error = cycle_diff(previous, goal);
    unsigned stable = 0;
    do {
        sys_wait_ms(p->field_motion ? 8 : 20);
        rc = cycle_read(p, now);
        if (rc != ARM_CYCLE_OK) goto failed;
        const servo_motion_t *grip = &now[C_GRIP];
        int error = cycle_diff(grip->pos, goal);
        if (error < previous_error) {
            previous_error = error;
            last_progress = sys_now();
        }
        bool still = !grip->moving && cycle_diff(grip->pos, previous) <= 2;
        previous = grip->pos;
        bool in_range = grip->pos >= low && grip->pos <= high;
        bool contact = !opening && p->reject_empty && cycle_contact(p, grip) &&
                       (grip->load_raw & 1023u) > 0;
        if (contact) {
            cycle_log_grip("contact", goal, grip);
            s_demo_grip_holding = true;
            for (int i = 0; i < 3; i++) s_raw[i] = now[i].pos;
            return ARM_CYCLE_OK;
        }
        /* 场上取放先判空夹，再接受“合到目标”。只有几乎合到目标且几乎没有
           负载时才判空夹；实车带料可能停在887~890（距目标10~13格、负载180~225），
           不能按旧的16格位置容差误判。 */
        unsigned load = grip->load_raw & 1023u;
        if (!opening && p->reject_empty && !grip->moving &&
            grip->pos >= goal - ARM_CYCLE_EMPTY_CLOSE_MARGIN &&
            load < ARM_CYCLE_EMPTY_LOAD_MAX) {
            LOG("car: close at target with no load (pos=%d target=%d load=%u), possible empty pick",
                grip->pos, goal, load);
            rc = ARM_CYCLE_NO_CONTACT;
            goto failed;
        }
        stable = still && in_range ? stable + 1 : 0;
        if (stable >= 2) {
            cycle_log_grip("settled", goal, grip);
            if (!opening) s_demo_grip_holding = true;
            for (int i = 0; i < 3; i++) s_raw[i] = now[i].pos;
            return ARM_CYCLE_OK;
        }
    } while (sys_now() - last_progress < ARM_STALL_GRACE_MS);
    rc = ARM_CYCLE_TIMEOUT;

failed:
    cycle_log_grip(rc == ARM_CYCLE_TIMEOUT ? "timeout" : "interrupted", goal, &now[C_GRIP]);
    cycle_hold(p, active);
    return rc;
}

enum { CYCLE_BLEND_IN = 1u, CYCLE_BLEND_OUT = 2u, CYCLE_WRITE_TARGET = 4u,
       CYCLE_GENTLE_EXTRACT = 8u };

static arm_cycle_result_t cycle_move_segment_profile(const arm_cycle_plan_t *p, const arm_cycle_pose_t *pose,
                                                     int grip, bool closing_loaded, bool carrying, bool yaw_only,
                                                     unsigned blend, bool gentle_wrist)
{
    if (p->demo_grip_feedback && !pose && !closing_loaded)
        return cycle_demo_grip_move(p, grip);

    const bool holding_grip = p->demo_grip_feedback && pose && s_demo_grip_clamping;
    unsigned mask = pose ? (yaw_only ? 1u : C_AXIS_MASK) : C_GRIP_MASK;
    unsigned active = blend & CYCLE_BLEND_IN ? mask : 0;
    servo_motion_t now[ARM_CYCLE_SERVOS];
    arm_cycle_result_t rc = cycle_read(p, now);
    if (rc != ARM_CYCLE_OK) goto failed;
    if (p->demo_grip_feedback && !(blend & CYCLE_BLEND_IN)) {
        for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
            if (!now[i].moving || (i == C_GRIP && holding_grip)) continue;
            rc = cycle_wait_still(p, now);
            if (rc != ARM_CYCLE_OK) return rc;
            break;
        }
    }
    if (carrying && !cycle_contact(p, &now[C_GRIP])) {
        rc = ARM_CYCLE_NO_CONTACT;
        goto failed;
    }

    int target[ARM_CYCLE_SERVOS];
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        target[i] = pose && i < ARM_CYCLE_AXES ? pose->raw[i] : (!pose && i == C_GRIP ? grip : now[i].pos);
        if (i == C_GRIP && holding_grip) continue;
        if ((now[i].moving && !((blend & CYCLE_BLEND_IN) && (mask & (1u << i)))) ||
            (yaw_only && i > 0 && i < ARM_CYCLE_AXES &&
             cycle_diff(now[i].pos, target[i]) > cycle_move_tolerance(p, pose, i))) {
            rc = ARM_CYCLE_BAD_START;
            goto failed;
        }
    }
    int dist[ARM_CYCLE_SERVOS] = { 0 };
    /* 示教低位即使只差几格也写入目标，转运途中的小差值仍可跳过。 */
    bool skip_small = pose && pose != &p->pick && pose != &p->place &&
                      p->demo_grip_feedback && !p->recovery_checks && !(blend & CYCLE_WRITE_TARGET);
    int duration = 1;
    const int *speeds = p->field_motion ? FIELD_SPEED : CYCLE_SPEED;
    int acc = p->field_motion ? FIELD_ST_ACC : 10;
    static const int extract_speed[ARM_CYCLE_SERVOS] = ARM_BOX_EXTRACT_SPEED;
    static const int extract_field_speed[ARM_CYCLE_SERVOS] = ARM_BOX_EXTRACT_FIELD_SPEED;
    static const int stack_speed[ARM_CYCLE_SERVOS] = ARM_STACK_SPEED;
    /* 演示取放走 dry=true，carrying 始终为 false；缓抬必须按“盒内抬升姿态”
       判定，不能再依赖 carrying，否则真实台架路径完全不会生效。 */
    const bool gentle_extract = p->gentle_box_lift &&
        ((blend & CYCLE_GENTLE_EXTRACT) || pose == &p->box_lift);
    const bool gentle_stack = p->stack_motion && (pose == &p->place || pose == &p->place_above);
    const bool gentle_stack_pick = p->stack_pick_motion &&
        (pose == &p->pick || pose == &p->pick_above);
    if (gentle_extract) {
        speeds = p->field_motion ? extract_field_speed : extract_speed;
        acc = p->field_motion ? FIELD_ST_ACC : ARM_BOX_EXTRACT_ACC;
    } else if (gentle_stack) {
        speeds = stack_speed;
        acc = ARM_STACK_ACC;
    } else if (gentle_stack_pick) {
        speeds = stack_speed;
        acc = ARM_STACK_ACC;
    } else if (gentle_wrist && p->field_motion) {
        /* 场上取盒后不单独停一次转腕，而是并入收臂，但 5 号俯仰仍按缓转
           上限；肩/肘保持场上速度，由同段同步插值自然放慢。 */
        speeds = extract_field_speed;
        acc = FIELD_ST_ACC;
    }
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        if (!(mask & (1u << i))) continue;
        dist[i] = cycle_diff(now[i].pos, target[i]);
        if (skip_small && dist[i] <= cycle_move_tolerance(p, pose, i)) continue;
        int speed = speeds[i];
        int ms = (1000 * dist[i] + speed - 1) / speed;
        if (ms > duration) duration = ms;
    }

    bool pending_yaw = p->demo_grip_feedback && yaw_only && dist[0] > ARM_CYCLE_YAW_COMMAND_SPAN;
    int previous_pos[ARM_CYCLE_SERVOS];
    for (int i = 0; i < ARM_CYCLE_SERVOS; ++i) previous_pos[i] = now[i].pos;
    unsigned position_stable = 0;
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        if (!(mask & (1u << i)) || dist[i] == 0) continue;
        if (skip_small && dist[i] <= cycle_move_tolerance(p, pose, i)) continue;
        sys_wait_ms(2);
        if (sys_aborted()) { rc = ARM_CYCLE_STOPPED; goto failed; }
        int speed = (1000 * dist[i] + duration - 1) / duration;
        /* A 348 -> 350 wrist adjustment paired with a long shoulder move
           otherwise inherits a speed of only a few counts per second. */
        if (i==C_PITCH && p->demo_grip_feedback && (target[i]==350 || target[i]==525) && dist[i]<=32 && speed<60) speed=60;
        int first_target = target[i];
        if (i == 0 && pending_yaw) first_target = arm_segment_target(now[0].pos, target[0]);
        active |= 1u << i;  /* 无 ACK 时也可能已经执行，尝试就地停止。 */
        if (servo_write_pos(&CYCLE_SERVO[i], first_target, speed, acc) != 0) {
            LOG("acycle: ID %u target write not acknowledged", CYCLE_SERVO[i].id);
            rc = ARM_CYCLE_IO;
            goto failed;
        }
    }

    /* No settling delay for a motionless waypoint already verified above. */
    if (p->field_motion && !active && !pending_yaw && !closing_loaded) return ARM_CYCLE_OK;
    /* Only the two measured clearance poses have reproducible negative sag.
     * Keep the reference unchanged: an offset command never counts as arrival. */
    const bool trim_allowed = p->demo_grip_feedback && pose && !yaw_only &&
        pose != &p->pick && pose != &p->place &&
        (active & (1u << C_PITCH)) &&
        (target[C_PITCH] == 350 || target[C_PITCH] == 525);
    int trim = 0, previous_pitch = 0, settle_pos = -1;
    uint32_t settle_start = 0;
    uint32_t t0 = sys_now(), progress = t0;
    int best_remaining = 0;
    for (int i=0; i<ARM_CYCLE_SERVOS; ++i)
        if (mask & (1u<<i)) best_remaining += dist[i];
    int stable = 0;
    do {
        sys_wait_ms(p->field_motion ? 3 : p->demo_grip_feedback ? 13 : 20);
        rc = cycle_read(p, now);
        if (rc != ARM_CYCLE_OK) goto failed;
        if (p->demo_grip_feedback && yaw_only) {
            for (int i = 1; i < ARM_CYCLE_AXES; i++) {
                if (now[i].moving || cycle_diff(now[i].pos, target[i]) > cycle_move_tolerance(p, pose, i)) {
                    rc = ARM_CYCLE_BAD_START;
                    goto failed;
                }
            }
            /* 先让底座向正确方向起转，进入半圈内后在运动中接上最终目标。 */
            if (pending_yaw && cycle_diff(now[0].pos, target[0]) <= ARM_CYCLE_YAW_COMMAND_SPAN) {
                sys_wait_ms(2);
                if (sys_aborted()) { rc = ARM_CYCLE_STOPPED; goto failed; }
                if (servo_write_pos(&CYCLE_SERVO[0], target[0], speeds[0], acc) != 0) {
                    rc = ARM_CYCLE_IO;
                    goto failed;
                }
                pending_yaw = false;
            }
        }
        if (carrying && pose && !cycle_contact(p, &now[C_GRIP])) {
            rc = ARM_CYCLE_NO_CONTACT;
            goto failed;
        }
        int remaining = 0;
        for (int j=0; j<ARM_CYCLE_SERVOS; ++j)
            if (mask & (1u<<j)) remaining += cycle_diff(now[j].pos,target[j]);
        if (remaining + 3 <= best_remaining) {
            best_remaining = remaining;
            progress = sys_now();
        }
        if (trim_allowed) {
            const servo_motion_t *w = &now[C_PITCH];
            int err = target[C_PITCH] - w->pos;
            unsigned output = w->load_raw & 1023u;
            if (trim && output >= 650u) {
                rc = ARM_CYCLE_AXIS_LOAD;
                goto failed;
            }
            bool quiet = !w->moving && !now[0].moving && !now[1].moving && !now[2].moving;
            if (!quiet || err <= cycle_tolerance(p,C_PITCH) || err > 32 ||
                !output || output > 550u || trim >= 24) {
                settle_pos = -1;
            } else if (settle_pos < 0 || cycle_diff(w->pos,settle_pos)>1) {
                settle_pos=w->pos;
                settle_start=sys_now();
            } else if (sys_now()-settle_start >= 120u) {
                if (trim && w->pos < previous_pitch+3) {
                    LOG("wrist: no progress after trim, pos=%d load=%u",w->pos,output);
                    rc=ARM_CYCLE_TIMEOUT;
                    goto failed;
                }
                int correction=err-8;
                if (correction>8) correction=8;
                if (correction>24-trim) correction=24-trim;
                trim+=correction;
                int cmd=target[C_PITCH]+trim;
                if (!cycle_in_range(p,C_PITCH,cmd)) {rc=ARM_CYCLE_LIMIT;goto failed;}
                if (sys_aborted()) {rc=ARM_CYCLE_STOPPED;goto failed;}
                if (servo_write_pos(&CYCLE_SERVO[C_PITCH],cmd,100,0)) {
                    rc=ARM_CYCLE_IO;goto failed;
                }
                LOG("wrist trim: ref=%d pos=%d cmd=%d load=%u",target[C_PITCH],w->pos,cmd,output);
                previous_pitch=w->pos;
                settle_pos=-1;
                stable=0;
                continue;
            }
        }
        bool arrived = !pending_yaw;
        bool moving_flags = false;
        bool all_in_position = true;
        for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
            if (i == C_GRIP && (holding_grip || (carrying && pose))) continue; /* 夹持状态已另行检查。 */
            int tol = cycle_move_tolerance(p, pose, i);
            if (!pose && i == C_GRIP && grip == p->grip_open)
                tol = ARM_CYCLE_GRIP_OPEN_TOL;
            if (!(closing_loaded && i == C_GRIP) && cycle_diff(now[i].pos, target[i]) > tol)
                all_in_position = false;
            if (now[i].moving && !((blend & CYCLE_BLEND_OUT) && (mask & (1u << i))))
                moving_flags = true;
            if (closing_loaded && i == C_GRIP) {
                /* 完全合到目标表示没有得到预期的夹持反馈。 */
                if (!now[i].moving && cycle_diff(now[i].pos, target[i]) <= CYCLE_TOL[i]) {
                    rc = ARM_CYCLE_NO_CONTACT;
                    goto failed;
                }
                arrived &= cycle_contact(p, &now[i]);
            } else if (cycle_diff(now[i].pos, target[i]) > tol ||
                       (now[i].moving && !((blend & CYCLE_BLEND_OUT) && (mask & (1u << i))))) {
                arrived = false;
            }
        }
        bool unchanged = true;
        for (int i = 0; i < ARM_CYCLE_SERVOS; ++i) {
            if (cycle_diff(now[i].pos, previous_pos[i]) > 1) unchanged = false;
            previous_pos[i] = now[i].pos;
        }
        position_stable = (all_in_position && unchanged) ? position_stable + 1 : 0;
        /* 正常情况等待 MOVING 清零；若位置已在容差内且连续多拍完全不变，
           则把粘滞的 MOVING 标志视为已停稳，避免假超时。 */
        if (moving_flags && arrived && position_stable < ARM_POS_STABLE_SAMPLES)
            arrived = false;
        stable = arrived ? stable + 1 : 0;
        if (stable >= ((blend & CYCLE_BLEND_OUT) ? 1 : 2)) {
            for (int i = 0; i < 3; i++) s_raw[i] = now[i].pos;
            return ARM_CYCLE_OK;
        }
    } while (sys_now() - t0 < (uint32_t)duration + ARM_TIMEOUT_EXTRA_MS ||
             (sys_now() - progress < ARM_STALL_GRACE_MS &&
              sys_now() - t0 < ARM_TIMEOUT_FACTOR * (uint32_t)duration + ARM_TIMEOUT_EXTRA_MS));
    if (p->demo_grip_feedback) {
        for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
            int tol = cycle_move_tolerance(p, pose, i);
            if (!now[i].moving && cycle_diff(now[i].pos, target[i]) <= tol) continue;
            LOG("acycle: %s timeout ID %u target=%d actual=%d load=%u moving=%d",
                s_cycle_stage, CYCLE_SERVO[i].id, target[i], now[i].pos,
                now[i].load_raw & 1023u, now[i].moving);
        }
    }
    rc = ARM_CYCLE_TIMEOUT;

failed:
    cycle_hold(p, active);
    return rc;
}

static arm_cycle_result_t cycle_move_segment(const arm_cycle_plan_t *p, const arm_cycle_pose_t *pose,
                                             int grip, bool closing_loaded, bool carrying, bool yaw_only,
                                             unsigned blend)
{
    return cycle_move_segment_profile(p, pose, grip, closing_loaded, carrying, yaw_only, blend, false);
}

static arm_cycle_result_t cycle_move(const arm_cycle_plan_t *p, const arm_cycle_pose_t *pose,
                                     int grip, bool closing_loaded, bool carrying, bool yaw_only)
{
    return cycle_move_segment(p, pose, grip, closing_loaded, carrying, yaw_only, 0);
}

static bool cycle_can_blend(const arm_cycle_plan_t *p, const arm_cycle_pose_t *from,
                            const arm_cycle_pose_t *via, const arm_cycle_pose_t *to)
{
    for (int i = 0; i < ARM_CYCLE_AXES; i++) {
        int first = via->raw[i] - from->raw[i], second = to->raw[i] - via->raw[i];
        int tolerance = cycle_transit_tolerance(i);
        if (first * second < 0 && cycle_diff(first, 0) > tolerance && cycle_diff(second, 0) > tolerance)
            return false;
    }
    return true;
}

static int cycle_yaw_legs(int start, int end)
{
    return (cycle_diff(start, end) + ARM_CYCLE_YAW_SEGMENT_MAX - 1) / ARM_CYCLE_YAW_SEGMENT_MAX;
}

static int cycle_yaw_at(int start, int end, int i, int legs)
{
    return start + (end - start) * i / legs;
}

static arm_cycle_result_t cycle_transfer(const arm_cycle_plan_t *p, bool carrying, bool returning)
{
    const arm_cycle_pose_t *dest = returning ? &p->pick_above : &p->place_above;
    s_cycle_stage = returning ? "return: transfer" : "transfer";
    if (!p->use_retracted_transfer)
        return cycle_move(p, dest, 0, false, carrying, false);

    int start = p->pick_above.raw[0], end = p->place_above.raw[0];
    arm_cycle_pose_t folded = { { start, p->transfer_joint[0], p->transfer_joint[1], p->transfer_joint[2] } };
    if (returning) folded.raw[0] = end;
    const arm_cycle_pose_t *source = returning ? &p->place_above : &p->pick_above;
    const arm_cycle_pose_t *source_via = cycle_retract_via(p, returning);
    /* The loaded lift never runs during empty return or home. */
    if (!returning && p->use_box_lift) {
        /* Step 4 has already raised shoulder and elbow at fixed pitch
         * when there is no via. If lift and fold use the same wrist angle
         * within tolerance, set pitch while folding instead of stopping
         * for a wrist-only move and immediately reversing two ticks. */
        bool pitch_on_fold = p->field_motion && !source_via &&
            cycle_diff(p->box_lift.raw[C_PITCH],folded.raw[C_PITCH]) <= CYCLE_TOL[C_PITCH];
        if (!pitch_on_fold) {
            s_cycle_stage = "lift to carry height";
            arm_cycle_result_t rc = cycle_move_segment(p, &p->box_lift, 0, false, carrying, false, CYCLE_WRITE_TARGET);
            if (rc != ARM_CYCLE_OK) return rc;
        }
        source_via = NULL;
    }
    bool blend_source = source_via && p->demo_grip_feedback &&
                        cycle_can_blend(p, source, source_via, &folded);
    if (source_via) {
        s_cycle_stage = returning ? "return: place waypoint" : "transfer: pick waypoint";
        LOG("acycle: %s-side retract waypoint", returning ? "place" : "pick");
        arm_cycle_result_t rc = cycle_move_segment(p, source_via, 0, false, carrying, false,
                                                   blend_source ? CYCLE_BLEND_OUT : 0);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    s_cycle_stage = returning ? "return: retract" : "transfer: retract";
    LOG("acycle: retract at %s side", returning ? "place" : "pick");
    arm_cycle_result_t rc = cycle_move_segment_profile(p, &folded, 0, false, carrying, false,
                                                       CYCLE_WRITE_TARGET | (blend_source ? CYCLE_BLEND_IN : 0),
                                                       p->field_motion && p->gentle_box_lift && !returning);
    if (rc != ARM_CYCLE_OK) return rc;

    int legs = p->demo_grip_feedback ? 1 : cycle_yaw_legs(start, end);
    s_cycle_stage = returning ? "return: yaw" : "transfer: yaw";
    for (int i = 1; i <= legs; i++) {
        /* 同一原始位置区间内逐段走，不跨 0/4095，不改变肩、肘、腕。 */
        int k = returning ? legs - i : i;
        folded.raw[0] = cycle_yaw_at(start, end, k, legs);
        LOG("acycle: yaw %d/%d -> %d", i, legs, folded.raw[0]);
        rc = cycle_move(p, &folded, 0, false, carrying, true);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    const arm_cycle_pose_t *dest_via = cycle_retract_via(p, !returning);
    bool blend_dest = dest_via && p->demo_grip_feedback &&
                      cycle_can_blend(p, &folded, dest_via, dest);
    if (dest_via) {
        s_cycle_stage = returning ? "return: pick waypoint" : "transfer: place waypoint";
        LOG("acycle: %s-side extend waypoint", returning ? "pick" : "place");
        rc = cycle_move_segment(p, dest_via, 0, false, carrying, false,
                                blend_dest ? CYCLE_BLEND_OUT : 0);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    s_cycle_stage = returning ? "return: extend" : "transfer: extend";
    LOG("acycle: extend at %s side", returning ? "pick" : "place");
    return cycle_move_segment(p, dest, 0, false, carrying, false, blend_dest ? CYCLE_BLEND_IN : 0);
}

enum { CYCLE_HOME_POINTS = 7 };

static int cycle_home_route(const arm_cycle_plan_t *p, arm_cycle_pose_t route[CYCLE_HOME_POINTS])
{
    int n = 0;
    route[n++] = p->pick_above;
    if (p->calibrated_home && !p->use_retracted_transfer) route[n++] = p->pick;
    if (p->use_retracted_transfer) {
        if (p->use_pick_retract_via) route[n++] = p->pick_retract_via;
        int start = p->pick_above.raw[0], end = p->place_above.raw[0];
        arm_cycle_pose_t folded = { {start, p->transfer_joint[0], p->transfer_joint[1], p->transfer_joint[2]} };
        route[n++] = folded;
        if (start != end) {
            folded.raw[0] = end;
            route[n++] = folded;
        }
        if (p->use_place_retract_via) route[n++] = p->place_retract_via;
    }
    route[n++] = p->place_above;
    route[n++] = p->place;
    return n;
}

static bool cycle_near_pose(const arm_cycle_plan_t *p, const servo_motion_t now[ARM_CYCLE_SERVOS],
                            const arm_cycle_pose_t *pose)
{
    for (int i = 0; i < ARM_CYCLE_AXES; i++)
        if (cycle_diff(now[i].pos, pose->raw[i]) > cycle_move_tolerance(p, pose, i)) return false;
    return true;
}

/* 各轴必须在同一个插值进度上接近既有路线，不能只判断各自的最小/最大值。 */
static bool cycle_on_leg(const arm_cycle_plan_t *p, const servo_motion_t now[ARM_CYCLE_SERVOS],
                         const arm_cycle_pose_t *a, const arm_cycle_pose_t *b, int tracking_slack)
{
    float low = 0.0f, high = 1.0f;
    for (int i = 0; i < ARM_CYCLE_AXES; i++) {
        int delta = b->raw[i] - a->raw[i], offset = now[i].pos - a->raw[i];
        int tol = cycle_tolerance(p, i);
        if (!delta) {
            if (cycle_diff(now[i].pos, a->raw[i]) > tol) return false;
            continue;
        }
        tol += tracking_slack;
        if (delta < 0) { delta = -delta; offset = -offset; }
        float l = (float)(offset - tol) / (float)delta;
        float h = (float)(offset + tol) / (float)delta;
        if (l > low) low = l;
        if (h < high) high = h;
        if (low > high) return false;
    }
    return true;
}

/* 下一个安全检查点。-1 表示无法定位，-2 表示已在起点。 */
static int cycle_home_next(const arm_cycle_plan_t *p, const servo_motion_t now[ARM_CYCLE_SERVOS],
                           const arm_cycle_pose_t route[CYCLE_HOME_POINTS], int n)
{
    for (int i = 0; i < n; i++)
        if (cycle_near_pose(p, now, &route[i])) return i == 0 ? -2 : i - 1;
    if (cycle_near_pose(p, now, &p->pick)) return 0;
    /* 恢复时允许运动轴有少量跟踪差，原地保持的轴仍须满足正常容差。 */
    int slack = p->recovery_checks ? 8 : 0;
    if (slack) {
        int nearby = -1;
        for (int i = 1; i < n; i++) {
            bool near = true;
            for (int j = 0; j < ARM_CYCLE_AXES; j++) {
                int tol = cycle_tolerance(p, j);
                if (j > 0 && route[i - 1].raw[j] != route[i].raw[j]) tol += slack;
                near &= cycle_diff(now[j].pos, route[i].raw[j]) <= tol;
            }
            if (!near) continue;
            if (nearby >= 0) return -1;
            nearby = i - 1;
        }
        if (nearby >= 0) return nearby;
    }
    int chosen = cycle_on_leg(p, now, &route[0], &p->pick, slack) ? 0 : -1;
    for (int i = 1; i < n; i++) {
        if (!cycle_on_leg(p, now, &route[i - 1], &route[i], slack)) continue;
        if (chosen >= 0 && chosen != i - 1) return -1;
        chosen = i - 1;
    }
    return chosen;
}

arm_cycle_plan_t arm_cycle_configured_plan(bool demo)
{
    arm_cycle_plan_t p = {
        .pick_above = { ARM_CYCLE_PICK_ABOVE_RAW }, .pick = { ARM_CYCLE_PICK_RAW },
        .place_above = { ARM_CYCLE_PLACE_ABOVE_RAW }, .place = { ARM_CYCLE_PLACE_RAW },
        .use_retracted_transfer = ARM_CYCLE_USE_RETRACTED_TRANSFER,
        .transfer_joint = ARM_CYCLE_TRANSFER_JOINT_RAW,
        .use_pick_retract_via = ARM_CYCLE_USE_PICK_RETRACT_VIA,
        .pick_retract_via = { ARM_CYCLE_PICK_RETRACT_VIA_RAW },
        .min = ARM_CYCLE_MIN_RAW, .max = ARM_CYCLE_MAX_RAW,
        .grip_open = GRIP_RAW_OPEN,
        .grip_dry_close = ARM_CYCLE_GRIP_DRY_RAW, .grip_loaded_close = ARM_CYCLE_GRIP_LOAD_RAW,
        .grip_contact_min = ARM_CYCLE_CONTACT_MIN, .grip_contact_max = ARM_CYCLE_CONTACT_MAX
    };
    if (demo) {
        p.grip_open = ARM_CYCLE_DEMO_GRIP_OPEN_RAW;
        p.place_above.raw[C_PITCH] = ARM_CYCLE_DEMO_PLACE_ABOVE_PITCH_RAW;
        p.grip_dry_close = ARM_CYCLE_DEMO_GRIP_CLOSE_RAW;
        /* 执行前由 cycle_demo_plan 读取 EEPROM 中的实际行程。 */
        for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
            p.min[i] = 0;
            p.max[i] = i < C_PITCH ? 4095 : 1023;
        }
    }
    return p;
}

static const struct { arm_cycle_pose_t pick, place; } CYCLE_BOX_POSE[] = {
    { { ARM_CYCLE_BOX1_PICK_RAW }, { ARM_CYCLE_BOX1_PLACE_RAW } },
    { { ARM_CYCLE_BOX2_PICK_RAW }, { ARM_CYCLE_BOX2_PLACE_RAW } },
    { { ARM_CYCLE_BOX3_PICK_RAW }, { ARM_CYCLE_BOX3_PLACE_RAW } },
};

bool arm_cycle_configured_box_plan(unsigned box, bool to_ground, arm_cycle_plan_t *plan)
{
    if (!plan || box < 1 || box > sizeof CYCLE_BOX_POSE / sizeof CYCLE_BOX_POSE[0]) return false;

    *plan = arm_cycle_configured_plan(true);
    plan->pick_above = (arm_cycle_pose_t){ ARM_NEW_PICK_ABOVE_RAW };
    plan->pick_retract_via = (arm_cycle_pose_t){ ARM_NEW_PICK_RETRACT_VIA_RAW };
    const int transfer[] = ARM_NEW_TRANSFER_JOINT_RAW;
    for (int i = 0; i < ARM_CYCLE_AXES - 1; ++i) plan->transfer_joint[i] = transfer[i];
    plan->pick = (arm_cycle_pose_t){ ARM_CYCLE_GROUND_RAW };
    plan->pick_above.raw[0] = plan->pick.raw[0];
    plan->pick_retract_via.raw[0] = plan->pick.raw[0];
    plan->place = to_ground ? CYCLE_BOX_POSE[box - 1].pick : CYCLE_BOX_POSE[box - 1].place;

    /* 回转全程使用已有收臂高位，转到盒子方向后才下探。 */
    plan->place_above.raw[0] = plan->place.raw[0];
    for (int i = 1; i < ARM_CYCLE_AXES; i++)
        plan->place_above.raw[i] = plan->transfer_joint[i - 1];
    if (to_ground) {
        arm_cycle_pose_t ground = plan->pick, above_ground = plan->pick_above;
        plan->pick = plan->place;
        plan->pick_above = plan->place_above;
        plan->place = ground;
        plan->place_above = above_ground;
        plan->place_retract_via = plan->pick_retract_via;
        plan->use_place_retract_via = plan->use_pick_retract_via;
        plan->use_pick_retract_via = false;
    }
    const int lift[] = ARM_BOX_LIFT_JOINT_RAW;
    plan->use_box_lift = true;
    plan->gentle_box_lift = to_ground;
    plan->box_lift.raw[0] = plan->pick.raw[0];
    for (int i = 1; i < ARM_CYCLE_AXES; ++i) plan->box_lift.raw[i] = lift[i - 1];
    return true;
}

arm_cycle_plan_t arm_calibrated_home_plan(void)
{
    arm_cycle_plan_t plan;
    arm_cycle_configured_box_plan(1, false, &plan);
    plan.use_box_lift = false;
    plan.calibrated_home = true;
    plan.recovery_checks = true;
    plan.pick_above = (arm_cycle_pose_t){ ARM_HOME_RAW };
    plan.pick_retract_via.raw[0] = plan.pick_above.raw[0];
    return plan;
}

static bool cycle_pose_recorded(const arm_cycle_pose_t *p)
{
    if (!p) return false;
    for (int i = 0; i < ARM_CYCLE_AXES; ++i)
        if (p->raw[i] < 0 || p->raw[i] > (i == C_PITCH ? 1023 : 4095)) return false;
    return p->raw[C_PITCH] != 0;
}

bool arm_cycle_stack_plan(unsigned box, const arm_cycle_pose_t *low,
                          const arm_cycle_pose_t *above, arm_cycle_plan_t *plan)
{
    if (!plan || !cycle_pose_recorded(low)) return false;
    /* 先构造与 acycle unbox 相同的“指定盒取料”路线，再替换放料端为码垛位。 */
    if (!arm_cycle_configured_box_plan(box, true, plan)) return false;

    arm_cycle_pose_t folded = {{low->raw[0]}};
    const int transfer[] = ARM_NEW_TRANSFER_JOINT_RAW;
    for (int i = 1; i < ARM_CYCLE_AXES; ++i) folded.raw[i] = transfer[i - 1];

    arm_cycle_pose_t target_above = folded;
    if (cycle_pose_recorded(above)) {
        /* 真示教了 stack above 才使用；必须与低位同向，否则拒绝而不是猜。 */
        if (cycle_diff(above->raw[0], low->raw[0]) > ARM_CYCLE_PICK_VIA_YAW_MAX) return false;
        target_above = *above;
    }

    plan->place = *low;
    plan->place_above = target_above;
    /* 码垛低位下方没有实测中间点：不沿装盒侧的 via 伸臂，直接保持收臂高位
       转到码垛方向，再用 ARM_STACK_SPEED 低速受控下探/回撤。 */
    plan->use_pick_retract_via = false;
    plan->use_place_retract_via = false;
    plan->gentle_box_lift = true;
    plan->stack_motion = true;
    plan->reject_empty = true;       /* 空夹合到 900 时在 close 步拒绝继续搬运。 */
    plan->recovery_checks = true;    /* 下探/回撤途中关节输出过高也立即停。 */
    plan->calibrated_home = false;
    plan->field_motion = false;
    return true;
}

static arm_cycle_result_t cycle_return_home_from(const arm_cycle_pose_t *place_above)
{
    /* 在已知收臂高位结束后，再沿“收臂高位→归位”的已示教路线回位。
       这里把当前已到达的 place_above 交给同一条归位引擎，不猜测中断位置。 */
    arm_cycle_plan_t home = arm_calibrated_home_plan();
    home.calibrated_home = false;
    home.field_motion = false;
    home.use_pick_retract_via = false;
    home.use_place_retract_via = false;
    home.use_box_lift = false;
    home.pick_above = home.pick = (arm_cycle_pose_t){ ARM_HOME_RAW };
    home.place_above = home.place = *place_above;
    if (!cycle_plan_ok(&home, true)) return ARM_CYCLE_BAD_PLAN;
    return arm_cycle_demo_home(&home);
}

arm_cycle_result_t arm_cycle_stack_run(const arm_cycle_plan_t *plan)
{
    if (!plan) return ARM_CYCLE_BAD_PLAN;
    arm_cycle_result_t rc = arm_cycle_demo_run(plan);
    if (rc != ARM_CYCLE_OK) return rc;
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    return cycle_return_home_from(&plan->place_above);
}

bool arm_cycle_unstack_plan(unsigned box, const arm_cycle_pose_t *low,
                            const arm_cycle_pose_t *above, arm_cycle_plan_t *plan)
{
    if (!plan || box < 1 || box > sizeof CYCLE_BOX_POSE / sizeof CYCLE_BOX_POSE[0] ||
        !cycle_pose_recorded(low)) return false;

    const int transfer[] = ARM_NEW_TRANSFER_JOINT_RAW;
    arm_cycle_pose_t stack_above = {{low->raw[0]}};
    for (int i = 1; i < ARM_CYCLE_AXES; ++i) stack_above.raw[i] = transfer[i - 1];
    if (cycle_pose_recorded(above)) {
        /* 有实测 above 就用它的肩/肘/俯仰；回转仍与实测低位同向。 */
        if (cycle_diff(above->raw[0], low->raw[0]) > ARM_CYCLE_PICK_VIA_YAW_MAX) return false;
        stack_above = *above;
        stack_above.raw[0] = low->raw[0];
    }

    const arm_cycle_pose_t box_place = CYCLE_BOX_POSE[box - 1].place;
    arm_cycle_pose_t box_folded = {{box_place.raw[0]}};
    for (int i = 1; i < ARM_CYCLE_AXES; ++i) box_folded.raw[i] = transfer[i - 1];

    *plan = arm_cycle_configured_plan(true);
    plan->use_retracted_transfer = true;
    for (int i = 0; i < ARM_CYCLE_AXES - 1; ++i) plan->transfer_joint[i] = transfer[i];
    plan->pick = *low;
    plan->pick_above = stack_above;
    plan->place = box_place;
    plan->place_above = box_folded;
    /* 取料端没有实测中间点：从收臂高位低速下探，低位夹到物料后再沿原路
       收起，随后才转到指定盒方向。绝不经过地面取料点。 */
    plan->use_pick_retract_via = false;
    plan->use_place_retract_via = false;
    plan->use_box_lift = true;
    plan->box_lift = stack_above;
    plan->gentle_box_lift = true;     /* 低位收腕也限速，并用于低位抬升 */
    plan->stack_pick_motion = true;
    plan->stack_motion = false;
    plan->reject_empty = true;
    plan->recovery_checks = true;
    plan->calibrated_home = false;
    plan->field_motion = false;
    return true;
}

arm_cycle_result_t arm_cycle_unstack_run(const arm_cycle_plan_t *plan)
{
    if (!plan) return ARM_CYCLE_BAD_PLAN;
    arm_cycle_result_t rc = arm_cycle_demo_run(plan);
    if (rc != ARM_CYCLE_OK) return rc;
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    return cycle_return_home_from(&plan->place_above);
}

static arm_cycle_result_t cycle_run(const arm_cycle_plan_t *p, bool dry, bool demo, bool home_only, bool *grip_started)
{
    s_cycle_stage = CYCLE_PREFLIGHT_STAGE;
#if defined(STM32F407xx)
    if (!SERVO_TEST_MODE || (!demo && (!ARM_CYCLE_PATH_VALIDATED || (!dry && !ARM_CYCLE_GRIP_VALIDATED))))
        return ARM_CYCLE_UNCALIBRATED;
#endif
    if (!cycle_plan_ok(p, dry)) return ARM_CYCLE_BAD_PLAN;
    if (sys_aborted()) return ARM_CYCLE_STOPPED;

    /* 实机 SC09 内部限位可能与历史读取不同，整套范围必须仍有效。 */
    for (int i = C_PITCH; !demo && i <= C_GRIP; i++) {
        int min, max;
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_read_sc_limits(&CYCLE_SERVO[i], &min, &max) != 0) return ARM_CYCLE_IO;
        if (p->min[i] < min || p->max[i] > max) return ARM_CYCLE_LIMIT;
    }
    servo_motion_t now[ARM_CYCLE_SERVOS];
    arm_cycle_result_t rc = cycle_read(p, now);
    if (rc != ARM_CYCLE_OK) return rc;
    arm_cycle_pose_t route[CYCLE_HOME_POINTS];
    int route_len = 0, home_next = -1;
    if (home_only) {
        if (p->recovery_checks && !p->field_motion) {
            rc = cycle_wait_still(p, now);
            if (rc != ARM_CYCLE_OK) return rc;
        }
        route_len = cycle_home_route(p, route);
        for (int i = 0; i < ARM_CYCLE_SERVOS; i++) if (now[i].moving) return ARM_CYCLE_BAD_START;
        home_next = cycle_home_next(p, now, route, route_len);
        if (home_next == -2) return ARM_CYCLE_OK;
        if (home_next < 0) {
            LOG("acycle: no home route at yaw=%d shoulder=%d elbow=%d wrist=%d",
                now[0].pos, now[1].pos, now[2].pos, now[C_PITCH].pos);
            return ARM_CYCLE_BAD_START;
        }
    }
    bool at_pick_above = true, at_pick = demo, at_place_above = demo;
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        if (now[i].moving) {
            LOG("acycle: preflight ID %u is still moving at %d", CYCLE_SERVO[i].id, now[i].pos);
            return ARM_CYCLE_BAD_START;
        }
        if (i < ARM_CYCLE_AXES) {
            at_pick_above &= cycle_diff(now[i].pos, p->pick_above.raw[i]) <=
                             cycle_move_tolerance(p, &p->pick_above, i);
            at_pick &= cycle_diff(now[i].pos, p->pick.raw[i]) <= cycle_tolerance(p, i);
            at_place_above &= cycle_diff(now[i].pos, p->place_above.raw[i]) <=
                              cycle_move_tolerance(p, &p->place_above, i);
        }
    }
    if (!home_only && p->field_motion && !at_pick_above) {
        LOG("acycle: preflight not at field start pose");
        return ARM_CYCLE_BAD_START;
    }
    if (!home_only && !at_pick_above && !at_pick && !at_place_above) {
        LOG("acycle: preflight not at a known start pose");
        return ARM_CYCLE_BAD_START;
    }

    /* 先把目标设为当前位置，再逐个上力，避免沿用上一条位置命令。 */
    s_cycle_stage = "start hold";
    int powered_axes = home_only ? ARM_CYCLE_AXES : ARM_CYCLE_SERVOS;
    unsigned held = 0;
    /* Do not replace the active wrist hold with its deflected position on
       handoff from a successful approach. Check that the goal still matches. */
    if (demo && !home_only && !p->field_motion && at_pick_above &&
        p->pick_above.raw[C_PITCH]==525) {
        uint8_t enabled, hi, lo;
        const servo_t *w=&CYCLE_SERVO[C_PITCH];
        if (!servo_read_byte(w,SREG_TORQUE,&enabled) && enabled==1 &&
            !servo_read_byte(w,SREG_GOAL_POS,&hi) && !servo_read_byte(w,SREG_GOAL_POS+1,&lo)) {
            int goal=(hi<<8)|lo;
            if (goal>=525 && goal<=549) held|=1u<<C_PITCH;
        }
    }
    if (p->field_motion) {
        /* Already powered at a verified, stationary waypoint. ID4 is still
           rearmed explicitly after each release. */
        for (int i = 0; i < ARM_CYCLE_AXES; ++i) {
            uint8_t on;
            sys_wait_ms(1);
            if (sys_aborted()) return ARM_CYCLE_STOPPED;
            if (servo_read_byte(&CYCLE_SERVO[i],SREG_TORQUE,&on)) return ARM_CYCLE_IO;
            if (on == 1) held |= 1u << i;
        }
    }
    for (int i = 0; i < powered_axes; i++) {
        if (held & (1u << i)) continue;
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (i == C_GRIP && grip_started) *grip_started = true;
        if (servo_write_pos(&CYCLE_SERVO[i], now[i].pos, CYCLE_SPEED[i], 10) != 0)
            return ARM_CYCLE_IO;
    }
    for (int i = 0; i < powered_axes; i++) {
        if (held & (1u << i)) continue;
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_torque(&CYCLE_SERVO[i], true) != 0) return ARM_CYCLE_IO;
    }
    if (demo && held != ((1u << powered_axes)-1u)) {
        /* 上力后的短暂运动标志不算动作失败：先等全部稳定，再复核示教起点。 */
        s_cycle_stage = "power-on settle";
        const arm_cycle_pose_t *start = at_pick_above ? &p->pick_above : (at_pick ? &p->pick : &p->place_above);
        uint32_t begin = sys_now();
        unsigned stable = 0;
        do {
            sys_wait_ms(p->field_motion ? 8 : 20);
            rc = cycle_read(p, now);
            if (rc != ARM_CYCLE_OK) return rc;
            bool still = true;
            for (int i = 0; i < ARM_CYCLE_SERVOS; i++) still &= !now[i].moving;
            stable = still ? stable + 1 : 0;
        } while (stable < 2 && (uint32_t)(sys_now() - begin) < 500u);
        if (stable < 2) return ARM_CYCLE_BAD_START;
        if (home_only) {
            int next = cycle_home_next(p, now, route, route_len);
            if (next == -2) return ARM_CYCLE_OK;
            if (next != home_next) return ARM_CYCLE_BAD_START;
        } else if (!cycle_near_pose(p, now, start)) return ARM_CYCLE_BAD_START;
    }
    if (home_only) {
        s_cycle_stage = "return along demo route";
        bool blend_pick = p->use_pick_retract_via && home_next >= 1 &&
                          cycle_can_blend(p, &route[2], &route[1], &route[0]);
        for (int i = home_next; i >= 0; i--) {
            bool yaw_only = i > 0; /* 取料侧低位也可能直接回第 0 点。 */
            for (int j = 1; j < ARM_CYCLE_AXES; j++)
                yaw_only &= route[i].raw[j] == route[i + 1].raw[j];
            unsigned blend = blend_pick && i == 1 ? CYCLE_BLEND_OUT : blend_pick && i == 0 ? CYCLE_BLEND_IN : 0;
            LOG("home: waypoint %d yaw=%d", i, route[i].raw[0]);
            rc = cycle_move_segment(p, &route[i], 0, false, false, yaw_only, blend);
            if (rc != ARM_CYCLE_OK) return rc;
        }
        return ARM_CYCLE_OK;
    }
    if (!at_pick_above && !at_pick && at_place_above) {
        /* 仅桌面空载模式在这个已知姿态沿原路回起点，不猜测在哪里中断。 */
        LOG("acycle demo: return from taught place above before start");
        rc = cycle_transfer(p, false, true);
        if (rc != ARM_CYCLE_OK) return rc;
    } else if (!at_pick_above) {
        s_cycle_stage = "lift from pick";
        /* 桌面演示允许从刚示教的低位开始，先抬起再开爪。 */
        LOG("acycle demo: lift from taught pick position");
        rc = cycle_move(p, &p->pick_above, 0, false, false, false);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    arm_cycle_pose_t pick_lift = p->pick_above;
    /* Clear the source with the wrist fixed. Ground passes the taught
       waypoint once; box pickups move the shoulder and elbow to lift height. */
    if (p->use_box_lift)
        pick_lift = p->use_pick_retract_via ? p->pick_retract_via : p->box_lift;
    if (demo) {
        pick_lift.raw[C_PITCH] = p->pick.raw[C_PITCH];
    }
    const struct {
        const char *name;
        const arm_cycle_pose_t *pose;
        int grip;
        bool closing_loaded, carrying, transfer;
    } step[] = {
        { "open",          0,               p->grip_open, false, false, false },
        { "pick descend",  &p->pick,        0, false, false, false },
        { "close",         0,               dry ? p->grip_dry_close : p->grip_loaded_close, !dry, false, false },
        { "lift",          &pick_lift,     0, false, !dry, false },
        { "transfer",      0,               0, false, !dry, true },
        { "place descend", &p->place,       0, false, !dry, false },
        { "release",       0,               p->grip_open, false, !dry, false },
        { "retract",       &p->place_above, 0, false, false, false },
    };
    for (unsigned i = 0; i < sizeof step / sizeof step[0]; i++) {
        s_cycle_stage = step[i].name;
        if (step[i].pose || step[i].transfer)
            LOG("acycle: %u/8 %s", i + 1, step[i].name);
        else
            LOG("acycle: %u/8 %s grip_target=%d", i + 1, step[i].name, step[i].grip);
        unsigned blend = p->use_box_lift && step[i].pose == &pick_lift ? CYCLE_WRITE_TARGET : 0;
        if (p->gentle_box_lift && step[i].pose == &pick_lift) blend |= CYCLE_GENTLE_EXTRACT;
        rc = step[i].transfer ? cycle_transfer(p, step[i].carrying, false) :
             cycle_move_segment_profile(p, step[i].pose, step[i].grip, step[i].closing_loaded,
                                        step[i].carrying, false, blend, false);
        if (rc != ARM_CYCLE_OK) {
            LOG("acycle: stopped at %s (%d)", s_cycle_stage, (int)rc);
            return rc;
        }
    }
    return ARM_CYCLE_OK;
}

arm_cycle_result_t arm_cycle_run(const arm_cycle_plan_t *p, bool dry)
{
    return cycle_run(p, dry, false, false, 0);
}

/* 断电后腕部可比 EEPROM 上沿多读几格。只在当前已记录的三轴姿态
 * 附近让腕部低速向内退出；其余关节不写入，之后仍按正常起点检查。 */
static arm_cycle_result_t cycle_wrist_backoff(const arm_cycle_plan_t *p)
{
    static const int reference[] = ARM_CYCLE_BOOT_WRIST_RECOVERY_RAW;
    const servo_t *wrist = &CYCLE_SERVO[C_PITCH];
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    servo_motion_t m;
    if (servo_read_motion(wrist, &m) != 0) return ARM_CYCLE_IO;
    if (m.pos <= p->max[C_PITCH]) return ARM_CYCLE_OK;
    int lo, hi;
    sys_wait_ms(2);
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    if (servo_read_sc_limits(wrist, &lo, &hi) != 0) return ARM_CYCLE_IO;
    if (hi <= lo + 12 || hi > 1023) return ARM_CYCLE_LIMIT;
    if (m.pos >= lo && m.pos <= hi) return ARM_CYCLE_OK; /* 归位入口还会核对姿态和路线。 */
    if (m.pos <= hi || m.pos > hi + 8 ||
        m.pos > 1023 || m.moving || m.temperature >= ARM_CYCLE_DEMO_GRIP_MAX_TEMP ||
        (m.load_raw & 1023) >= ARM_CYCLE_GRIP_LOAD_STOP) return ARM_CYCLE_LIMIT;
    int initial = m.pos;
    for (int i = 0; i < C_PITCH; i++) {
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_read_motion(&CYCLE_SERVO[i], &m) != 0) return ARM_CYCLE_IO;
        if (m.moving || cycle_diff(m.pos, reference[i]) > 8) return ARM_CYCLE_BAD_START;
    }
    uint8_t torque;
    sys_wait_ms(2);
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    if (servo_read_byte(wrist, SREG_TORQUE, &torque) != 0) return ARM_CYCLE_IO;
    if (torque) return ARM_CYCLE_LIMIT; /* 已上力的越界不能当成手摆恢复。 */

    int target = hi - 12;
    s_cycle_stage = "wrist limit backoff";
    LOG("boot home: wrist backoff %d -> %d", initial, target);
    sys_wait_ms(2);
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    if (servo_write_pos(wrist, target, 40, 0) != 0) return ARM_CYCLE_IO;
    sys_wait_ms(2);
    if (sys_aborted()) return ARM_CYCLE_STOPPED;
    arm_cycle_result_t rc = ARM_CYCLE_IO;
    if (servo_torque(wrist, true) == 0) {
        rc = ARM_CYCLE_TIMEOUT;
        uint32_t start = sys_now();
        do {
            sys_wait_ms(20);
            if (sys_aborted()) { rc = ARM_CYCLE_STOPPED; break; }
            if (servo_read_motion(wrist, &m) != 0) { rc = ARM_CYCLE_IO; break; }
            if (m.pos < target - 8 || m.pos > initial + 2 || m.temperature >= ARM_CYCLE_DEMO_GRIP_MAX_TEMP ||
                (m.load_raw & 1023) >= ARM_CYCLE_GRIP_LOAD_STOP) { rc = ARM_CYCLE_LIMIT; break; }
            if (!m.moving && cycle_diff(m.pos, target) <= 5) { rc = ARM_CYCLE_OK; break; }
        } while ((uint32_t)(sys_now() - start) < 900u);
    }
    sys_wait_ms(2);
    int released = servo_torque(wrist, false);
    sys_wait_ms(2);
    if (released != 0 || servo_read_byte(wrist, SREG_TORQUE, &torque) != 0 || torque != 0)
        return ARM_CYCLE_IO;
    LOG("boot home: wrist backoff result=%d; torque released", (int)rc);
    return rc;
}

static arm_cycle_result_t cycle_home_arm_move(const arm_cycle_plan_t *p, const arm_cycle_pose_t *start,
                                              const arm_cycle_pose_t *goal)
{
    /* 保持底座不动。ST 关节跨半圈时分目标，避免舵机从另一侧绕过去。 */
    int steps = 1;
    for (int i = 1; i < C_PITCH; i++) {
        int span = ARM_CYCLE_YAW_COMMAND_SPAN - CYCLE_TOL[i];
        int n = (cycle_diff(start->raw[i], goal->raw[i]) + span - 1) / span;
        if (n > steps) steps = n;
    }
    for (int j = 1; j <= steps; j++) {
        arm_cycle_pose_t target = *start;
        for (int i = 1; i < ARM_CYCLE_AXES; i++)
            target.raw[i] += (goal->raw[i] - start->raw[i]) * j / steps;
        unsigned blend = (j > 1 ? CYCLE_BLEND_IN : 0) | (j < steps ? CYCLE_BLEND_OUT : 0);
        arm_cycle_result_t rc = cycle_move_segment(p, &target, 0, false, false, false, blend);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    return ARM_CYCLE_OK;
}

static arm_cycle_result_t cycle_home_clear(const arm_cycle_plan_t *p, bool requested)
{
    arm_cycle_plan_t home = *p;
    home.recovery_checks = true;
    s_cycle_stage = "direct home clearance check";
    servo_motion_t now[ARM_CYCLE_SERVOS];
    arm_cycle_result_t rc = cycle_read(&home, now);
    if (rc != ARM_CYCLE_OK) return rc;
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) if (now[i].moving) return ARM_CYCLE_BAD_START;
    const arm_cycle_pose_t clear_start = { ARM_CYCLE_BOOT_CLEAR_START_RAW };
    if (!requested && !cycle_on_leg(&home, now, &clear_start, &home.pick_above, 0))
        return ARM_CYCLE_BAD_START;

    arm_cycle_pose_t start;
    for (int i = 0; i < ARM_CYCLE_AXES; i++) start.raw[i] = now[i].pos;
    const bool turn = cycle_diff(start.raw[0], home.pick_above.raw[0]) > CYCLE_TOL[0];
    if (requested && turn && !home.use_retracted_transfer) return ARM_CYCLE_BAD_START;

    s_cycle_stage = "direct home hold";
    for (int i = 0; i < ARM_CYCLE_AXES; i++) {
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_write_pos(&CYCLE_SERVO[i], start.raw[i], CYCLE_SPEED[i], 10) != 0) return ARM_CYCLE_IO;
    }
    for (int i = 0; i < ARM_CYCLE_AXES; i++) {
        sys_wait_ms(2);
        if (sys_aborted()) return ARM_CYCLE_STOPPED;
        if (servo_torque(&CYCLE_SERVO[i], true) != 0) return ARM_CYCLE_IO;
    }
    int stable = 0;
    for (int i = 0; stable < 2 && i < 15; i++) {
        sys_wait_ms(20);
        rc = cycle_read(&home, now);
        if (rc != ARM_CYCLE_OK) return rc;
        if (!cycle_near_pose(&home, now, &start)) return ARM_CYCLE_BAD_START;
        bool still = true;
        for (int j = 0; j < ARM_CYCLE_SERVOS; j++) still &= !now[j].moving;
        stable = still ? stable + 1 : 0;
    }
    if (stable < 2) return ARM_CYCLE_BAD_START;

    if (requested) {
        if (turn) {
            arm_cycle_pose_t raised = start;
            for (int i = 1; i < ARM_CYCLE_AXES; i++) raised.raw[i] = home.transfer_joint[i - 1];
            if (!cycle_near_pose(&home, now, &raised)) {
                s_cycle_stage = "home lift for turn";
                LOG("home: raise arm before turning");
                rc = cycle_home_arm_move(&home, &start, &raised);
                if (rc != ARM_CYCLE_OK) return rc;
            }
            raised.raw[0] = home.pick_above.raw[0];
            s_cycle_stage = "home turn";
            LOG("home: rotate base to %d", raised.raw[0]);
            rc = cycle_move(&home, &raised, 0, false, false, true);
            if (rc != ARM_CYCLE_OK) return rc;
            rc = cycle_read(&home, now);
            if (rc != ARM_CYCLE_OK) return rc;
            for (int i = 0; i < ARM_CYCLE_AXES; i++) start.raw[i] = now[i].pos;
        }
        s_cycle_stage = "home arm to pick above";
        LOG("home: move arm to pick above");
        return cycle_home_arm_move(&home, &start, &home.pick_above);
    }

    /* 上电只沿前面确认匹配的已示教路线归位。 */
    int steps = 1;
    for (int i = 0; i < ARM_CYCLE_AXES; i++) {
        int d = cycle_diff(start.raw[i], home.pick_above.raw[i]);
        int limit = i == C_PITCH ? 30 : 180;
        int n = (d + limit - 1) / limit;
        if (n > steps) steps = n;
    }
    s_cycle_stage = "direct home step";
    for (int j = 1; j <= steps; j++) {
        arm_cycle_pose_t target;
        for (int i = 0; i < ARM_CYCLE_AXES; i++)
            target.raw[i] = start.raw[i] + (home.pick_above.raw[i] - start.raw[i]) * j / steps;
        LOG("home: step %d/%d shoulder=%d wrist=%d", j, steps, target.raw[1], target.raw[3]);
        unsigned blend = (j > 1 ? CYCLE_BLEND_IN : 0) | (j < steps ? CYCLE_BLEND_OUT : 0);
        rc = cycle_move_segment(&home, &target, 0, false, false, false, blend);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    return ARM_CYCLE_OK;
}

static arm_cycle_result_t cycle_demo_plan(const arm_cycle_plan_t *p, arm_cycle_plan_t *demo)
{
    s_cycle_stage = "read servo limits";
    if (!p) return ARM_CYCLE_BAD_PLAN;
#if defined(STM32F407xx)
    if (!SERVO_TEST_MODE) return ARM_CYCLE_UNCALIBRATED;
#endif
    *demo = *p;
    demo->demo_grip_feedback = true;
    unsigned missing=0;
    static char detail[40];
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        const servo_t *s = &CYCLE_SERVO[i];
        int rc=-1;
        for (unsigned attempt=0;attempt<3 && rc<0;attempt++) {
            sys_wait_ms(attempt ? 18 : 2);
            if (sys_aborted()) return ARM_CYCLE_STOPPED;
            rc=servo_read_limits(s,&demo->min[i],&demo->max[i]);
            if (sys_aborted()) return ARM_CYCLE_STOPPED;
        }
        if(rc>0){
            snprintf(detail,sizeof detail,"ID%u status %d",s->id,rc);
            s_cycle_stage=detail;
            LOG("servo: %s",detail);
            return ARM_CYCLE_IO;
        }
        if(rc<0) missing |= 1u<<(s->id-1);
    }
    if(missing){
        snprintf(detail,sizeof detail,"OFF %c%c%c%c%c",missing&1?'1':'-',missing&2?'2':'-',
                 missing&4?'3':'-',missing&8?'4':'-',missing&16?'5':'-');
        s_cycle_stage=detail;
        LOG("servo: %s (no valid read after 3 attempts per missing ID)",detail);
        return ARM_CYCLE_IO;
    }
    return cycle_plan_ok(demo, true) ? ARM_CYCLE_OK : ARM_CYCLE_BAD_PLAN;
}

bool arm_check_plan(const arm_cycle_plan_t *plan)
{
    arm_cycle_plan_t checked;
    return cycle_demo_plan(plan, &checked) == ARM_CYCLE_OK;
}

bool arm_sample_station(arm_cycle_pose_t *out)
{
    arm_cycle_pose_t first;
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < ARM_CYCLE_AXES; ++i) {
            servo_motion_t m;
            const servo_t *s = &CYCLE_SERVO[i];
            int lo, hi;
            if (sys_aborted() || servo_read_limits(s, &lo, &hi) || servo_read_motion(s, &m) ||
                m.moving || m.pos < lo || m.pos > hi || (j && cycle_diff(m.pos, first.raw[i]) > 3)) {
                LOG("teach: ID %u not stable/in range or no reply", s->id);
                return false;
            }
            if (!j) first.raw[i] = m.pos;
        }
        if (j < 2) sys_wait_ms(80);
    }
    if (sys_aborted()) return false;
    *out = first;
    return true;
}

static arm_cycle_result_t cycle_home_entry(const arm_cycle_plan_t *demo, bool requested)
{
    s_cycle_stage = "home wrist check";
    arm_cycle_result_t rc = cycle_wrist_backoff(demo);
    if (rc != ARM_CYCLE_OK) return rc;
    rc = cycle_run(demo, true, true, true, 0);
    /* 只从尚未下发动作的起点检查切换到直接归位。 */
    if (rc == ARM_CYCLE_BAD_START && s_cycle_stage == CYCLE_PREFLIGHT_STAGE)
        rc = cycle_home_clear(demo, requested);
    return rc;
}

static arm_cycle_result_t cycle_home_configured(const arm_cycle_plan_t *p, bool requested)
{
    arm_cycle_plan_t demo;
    arm_cycle_result_t rc = cycle_demo_plan(p, &demo);
    if (rc != ARM_CYCLE_OK) return rc;
    if (demo.calibrated_home) {
        servo_motion_t now[ARM_CYCLE_SERVOS];
        s_cycle_stage = "identify home route";
        rc = cycle_read(&demo, now);
        if (rc != ARM_CYCLE_OK) return rc;
        /* Ground return follows the measured approach in reverse. */
        const arm_cycle_pose_t low = { ARM_CYCLE_GROUND_RAW };
        arm_cycle_pose_t above = { ARM_NEW_PICK_ABOVE_RAW };
        arm_cycle_pose_t via = { ARM_NEW_PICK_RETRACT_VIA_RAW };
        above.raw[0] = via.raw[0] = low.raw[0];
        if (cycle_on_leg(&demo, now, &low, &above, 0) ||
            cycle_on_leg(&demo, now, &above, &via, 0)) {
            if (cycle_diff(low.raw[0], demo.pick_above.raw[0]) > CYCLE_TOL[0]) {
                demo.use_place_retract_via = true;
                demo.place_retract_via = via;
            } else {
                demo.use_retracted_transfer = false;
                demo.use_pick_retract_via = false;
            }
            demo.place = low;
            demo.place_above = above;
            demo.pick = via;
            if (!cycle_plan_ok(&demo, true)) return ARM_CYCLE_BAD_PLAN;
            return cycle_home_entry(&demo, requested);
        }
        /* A lift can end on any of the four taught headings. Fold at that
           heading before rotating, even when resuming from the lift itself. */
        for (unsigned box = 0; box <= 3; ++box) {
            arm_cycle_plan_t candidate;
            if (!arm_cycle_configured_box_plan(box ? box : 1, box != 0, &candidate))
                return ARM_CYCLE_BAD_PLAN;
            arm_cycle_pose_t folded = candidate.pick;
            for (int j = 1; j < ARM_CYCLE_AXES; ++j)
                folded.raw[j] = demo.transfer_joint[j - 1];
            if (cycle_on_leg(&demo, now, &candidate.box_lift, &folded, 0))
                demo.place = candidate.box_lift;
            else if (box && cycle_on_leg(&demo, now, &folded, &candidate.pick, 0))
                demo.place = candidate.pick;
            else continue;
            demo.place_above = folded;
            if (!cycle_plan_ok(&demo, true)) return ARM_CYCLE_BAD_PLAN;
            LOG("home: matched station %u", box);
            break;
        }
    }
    return cycle_home_entry(&demo, requested);
}

arm_cycle_result_t arm_cycle_demo_home(const arm_cycle_plan_t *p) { return cycle_home_configured(p, false); }
arm_cycle_result_t arm_cycle_home_key(const arm_cycle_plan_t *p) { return cycle_home_configured(p, true); }

static bool cycle_demo_release_grip(void)
{
    const servo_t *grip = &CYCLE_SERVO[C_GRIP];
    uint8_t torque = 1;
    sys_wait_ms(2);
    int sent = servo_torque(grip, false);
    sys_wait_ms(2);
    if (sent == 0 && servo_read_byte(grip, SREG_TORQUE, &torque) == 0 && !torque) return true;
    LOG("acycle demo: 夹爪卸力未确认");
    return false;
}

arm_cycle_result_t arm_cycle_demo_run(const arm_cycle_plan_t *p)
{
    arm_cycle_plan_t demo;
    arm_cycle_result_t rc = cycle_demo_plan(p, &demo);
    if (rc != ARM_CYCLE_OK) return rc;
    if (!p->field_motion) {
        LOG("acycle demo: home before start");
        rc = cycle_home_entry(&demo, true);
        if (rc != ARM_CYCLE_OK) return rc;
    }
    bool grip_started = false;
    rc = cycle_run(&demo, true, true, false, &grip_started);
    const bool keep_grip = rc == ARM_CYCLE_STOPPED && s_demo_grip_holding;
    s_demo_grip_clamping = false;
    s_demo_grip_holding = false;
    if (keep_grip) {
        LOG("已停止搬运，夹爪保持夹持");
    } else if (grip_started && !cycle_demo_release_grip() && rc == ARM_CYCLE_OK) {
        return ARM_CYCLE_IO;
    }
    return rc;
}
