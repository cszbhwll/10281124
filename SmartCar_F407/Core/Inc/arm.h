/**
 * arm.h —— 机械臂：回转 + 肩 + 肘（3×ST3215）+ 夹爪（SC09）
 *
 * 机械臂"逆运动学"（IK）：告诉它夹持中心要到车体坐标的 (x,y,z)，
 * 它自己算出三个关节各转多少度。原理见 README 的讲解部分。
 */
#ifndef ARM_H
#define ARM_H

#include <stdbool.h>
#include <stdint.h>

typedef struct { float x, y, z; } vec3_t;        /* 车体坐标，mm */

int    arm_init(void);                 /* 检查舵机、上力矩、收到折叠姿态。0=成功 */
bool   arm_ok(void);
int    arm_fold(void);                 /* 出发折叠姿态（必须满足 300×300×400 包络） */
int    arm_home(void);                 /* 行车姿态：抬高收在车上方 */

bool   arm_ik(vec3_t p, float q[3]);   /* 位置 → 关节角（弧度）；够不到返回 false */
void   arm_fk(const float q[3], vec3_t *p);
vec3_t arm_current_point(void);

int    arm_move_to(vec3_t p);          /* 直接移动（不绕行） */
int    arm_move_safe(vec3_t p);        /* 先抬到安全高度、转过去、再下降 */

int    arm_grip_open(void);
int    arm_grip_close(bool *has_object);

/* 取/放一个物料：p 为物料"底面中心"的位置（z=物料所在表面高度） */
bool   arm_pick_reachable(vec3_t base_point);  /* 只检查旧三轴模型的取料点和接近点 */
int    arm_pick(vec3_t base_point);    /* 0=夹到，-1=没夹到，-2=够不到 */
int    arm_place(vec3_t base_point);   /* 0=放下，-2=够不到 */

/* 车上三个载物槽 k=0,1,2 */
vec3_t arm_slot_base(int k);
int    arm_pick_from_slot(int k);
int    arm_place_to_slot(int k);

/* 调试用 */
void   arm_torque(bool on);
int    arm_read_raw(int raw[4]);       /* 读四个舵机当前原始位置 */
int    arm_write_raw(int joint, int raw);

/* 示教取放：按回转、肩、肘、腕部俯仰、夹爪的顺序使用原始位置，不依赖旧版 IK。 */
enum { ARM_CYCLE_AXES = 4, ARM_CYCLE_SERVOS = 5 };
typedef struct { int raw[ARM_CYCLE_AXES]; } arm_cycle_pose_t;
typedef struct {
    arm_cycle_pose_t pick_above, pick, place_above, place;
    bool use_retracted_transfer;
    int transfer_joint[ARM_CYCLE_AXES - 1];  /* 收臂高位的肩/肘/腕；底座单独回转 */
    bool use_pick_retract_via;
    arm_cycle_pose_t pick_retract_via;        /* 取料侧收臂中间姿态 */
    bool use_place_retract_via;
    arm_cycle_pose_t place_retract_via;       /* 放料侧伸臂中间姿态 */
    bool demo_grip_feedback;                 /* 仅桌面演示：空载上沿 1 格和夹爪实测容差 */
    bool use_box_lift;
    arm_cycle_pose_t box_lift;  /* Loaded lift, independent of the empty approach and folded turn. */
    bool gentle_box_lift;       /* 从车上盒内夹取后缓抬、缓收腕；不依赖 carrying 标志 */
    bool stack_motion;          /* 码垛低位下探/回撤使用独立低速、低加速度 */
    bool stack_pick_motion;     /* 反向码垛：从码垛低位下探/抬升取料使用独立低速 */
    bool field_motion;         /* competition stations only, not boot or manual moves */
    bool reject_empty;   /* Reject only near-closed gripper with negligible load. */
    bool calibrated_home;                    /* Select the measured box route before homing. */
    bool recovery_checks;                    /* 归位时复核已示教路线和各关节输出 */
    int min[ARM_CYCLE_SERVOS], max[ARM_CYCLE_SERVOS];
    int grip_open, grip_dry_close, grip_loaded_close;
    int grip_contact_min, grip_contact_max; /* 实测夹住物料时的稳定读数范围 */
} arm_cycle_plan_t;

typedef enum {
    ARM_CYCLE_OK = 0, ARM_CYCLE_UNCALIBRATED, ARM_CYCLE_BAD_PLAN,
    ARM_CYCLE_BAD_START, ARM_CYCLE_IO, ARM_CYCLE_LIMIT, ARM_CYCLE_TIMEOUT,
    ARM_CYCLE_NO_CONTACT, ARM_CYCLE_GRIP_LOAD, ARM_CYCLE_STOPPED, ARM_CYCLE_GRIP_HOT,
    ARM_CYCLE_AXIS_LOAD, ARM_CYCLE_RECOVERED_HOME, ARM_CYCLE_AXIS_HOT
} arm_cycle_result_t;

/* 从取料上方启动，放下后撤到放料上方。dry 时不把空载开合判为夹到物料。 */
arm_cycle_result_t arm_cycle_run(const arm_cycle_plan_t *plan, bool dry);
arm_cycle_plan_t arm_calibrated_home_plan(void);
/* 单次码垛：从指定盒取料，放到码垛低位并张爪，随后退出。above 未示教时
 * 以收臂高位作为下探起点，低速受控下探；不伪造站点 above。 */
bool arm_cycle_stack_plan(unsigned box, const arm_cycle_pose_t *low,
                          const arm_cycle_pose_t *above, arm_cycle_plan_t *plan);
arm_cycle_result_t arm_cycle_stack_run(const arm_cycle_plan_t *plan);
/* 反向码垛：从码垛低位取回物料，放入指定车载盒后退出。above 未示教时
 * 从收臂高位低速下探；不碰地面取料点。 */
bool arm_cycle_unstack_plan(unsigned box, const arm_cycle_pose_t *low,
                            const arm_cycle_pose_t *above, arm_cycle_plan_t *plan);
arm_cycle_result_t arm_cycle_unstack_run(const arm_cycle_plan_t *plan);
/* Record the four positioning joints only. No torque or position writes. */
bool arm_sample_station(arm_cycle_pose_t *out);
bool arm_check_plan(const arm_cycle_plan_t *plan);
arm_cycle_plan_t arm_cycle_configured_plan(bool demo);
/* 地面与指定盒子间的示教路线，box 为现场盒号 1~3。 */
bool arm_cycle_configured_box_plan(unsigned box, bool to_ground, arm_cycle_plan_t *plan);
/* 示教演示先归位，结束后停在目标放料位上方。 */
arm_cycle_result_t arm_cycle_demo_run(const arm_cycle_plan_t *plan);
/* 仅从已示教的起点回到取料上方，不执行取放，不驱动夹爪。 */
arm_cycle_result_t arm_cycle_demo_home(const arm_cycle_plan_t *plan);
arm_cycle_result_t arm_cycle_home_key(const arm_cycle_plan_t *plan);
arm_cycle_result_t arm_manual_move(uint8_t id, int target, int *actual);
const char *arm_cycle_last_stage(void);

#endif
