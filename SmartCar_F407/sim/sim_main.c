/**
 * sim_main.c —— 在电脑上跑整场比赛
 *
 * 用法：  双击"编译并运行仿真.bat"（Windows） 先重新编译最新代码，再按提示输入任务码和启停区，跑完自动打开浏览器回放
 *         （直接双击 sim.exe 也会自动转去运行这个 .bat，保证用的是最新代码）
 *         ./sim 156+123+516+231 2        指定任务码和启停区（第3个参数：打滑百分比；第4个：1=装陀螺仪；
 *                                        第5个：障碍物摆法编号，0 = 不放障碍物，不写 = 随机）
 *         make integrated  五轴整车联动测试，含限时和不限比赛时间两种入口
 *         ./sim --batch                  批量：多种任务码×两个启停区×打滑/噪声，打印汇总
 *
 * 单场运行结束后会生成 replay_<任务码>_zone<区>.html，用浏览器打开就能看动画回放。
 */
#include "sim.h"
#include "sys.h"
#include "field.h"
#include "chassis.h"
#include "motor_drv.h"
#include "arm.h"
#include "bus_servo.h"
#include "console.h"
#include "vision.h"
#include "display.h"
#include "mission.h"
#include "integrated.h"
#include "task_code.h"
#include "robot_config.h"
#include "obstacle.h"
#include <stdio.h>
#include <time.h>
#include <string.h>
#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#endif

static char g_summary[512];
static char g_result[640];   /* 结构化结果（JSON），三维回放页用来画成绩卡片 */

static int run_one(const char *task, int zone, unsigned seed, float slip, float noise, bool verbose, bool vision_ring, bool imu,
                   int n_obs, unsigned obs_seed, int *score_out)
{
    sim_cfg_t c = { seed, zone, "", slip, noise, verbose, vision_ring, imu, n_obs, obs_seed };
    snprintf(c.task, sizeof c.task, "%s", task);
    sim_init(&c);

    sys_init();
    field_init();
    chassis_init();
    vision_init();
    display_init();
    motor_drv_init();
    arm_init();
    obs_init();
    sys_wait_ms(500);

    mission_cfg_t mc = { zone, false, "" };
    mission_result_t r;
    mission_run(&mc, &r);

    sim_report_t rep;
    sim_report(&rep, r.grabs, r.places);

    /* 近似计分（评分规则摘要：读码1、正确抓取2/件、平面放置15/10/7/5/3/1、码垛按底层分、返程2、统计各2） */
    int score = 0;
    score += (r.qr_ok && rep.qr_before_end) ? 1 : 0;
    score += 2 * rep.correct_grabs;
    score += rep.rough_ring_score + rep.stash_ring_score + rep.stack_score;
    score += rep.in_start_zone ? 2 : 0;
    if (!rep.ended_ms) {          /* 正常跑完才有"抓取/放置数量统计正确"的分 */
        score += (r.grabs == rep.correct_grabs) ? 2 : 0;
        score += 2;   /* 放置统计：模拟器里程序计数与实际一致，按满分估 */
    }
    if (score_out) *score_out = score;

    printf("%-16s 区%d 种子%-3u 打滑%.0f%%%s | 用时 %5.1fs %s | 抓%2d 放%2d 码垛%d | 压线%3d | 粗加工%3d 暂存%3d 码垛分%3d | 最大偏差%5.1fmm | 回区%s | 约%3d分\n",
           task, zone, seed, slip * 100.0f, imu ? "+陀螺" : "     ", r.time_ms / 1000.0f, r.time_ms <= MATCH_TIME_LIMIT_MS ? "  " : "超时",
           r.grabs, r.places, r.stacks, rep.lane_violations,
           rep.rough_ring_score, rep.stash_ring_score, rep.stack_score, rep.max_place_err_mm,
           rep.in_start_zone ? "是" : "否", score);
    if (rep.n_obs) {
        printf("    障碍物 %d 个（摆法编号 %u）：", rep.n_obs, obs_seed ? obs_seed : seed);
        for (int k = 0; k < sim_obstacle_count(); k++) { float x, y; sim_obstacle_get(k, &x, &y); printf("(%.0f,%.0f) ", x, y); }
        printf("| 车身碰到 %d 个 | 程序发现 %d 个，误报 %d 个\n", rep.obs_hits, rep.obs_found, rep.obs_false);
    }
    if (rep.lane_violations) printf("    第 %.1f 秒首次压线，位置 (%.0f, %.0f)；按规则本轮在此结束，得分只算这之前的\n", rep.ended_ms / 1000.0f, rep.worst_violation_x, rep.worst_violation_y);
    char ended[96] = "", obs_txt[160] = "";
    if (rep.ended_ms) snprintf(ended, sizeof ended, "【第 %.1f 秒越出车道，按规则本轮结束，之后的动作不计分】 ", rep.ended_ms / 1000.0f);
    if (rep.n_obs) snprintf(obs_txt, sizeof obs_txt, " · 障碍物 %d 个（摆法编号 %u），车身碰到 %d 个，程序发现 %d 个、误报 %d 个",
                            rep.n_obs, obs_seed ? obs_seed : seed, rep.obs_hits, rep.obs_found, rep.obs_false);
    snprintf(g_summary, sizeof g_summary, "%s结果：用时 %.1f s · 抓取 %d 次 · 放置 %d 次 · 码垛 %d 组 · 压线 %d 次 · 粗加工得分 %d · 暂存得分 %d · 码垛得分 %d · 最大放置偏差 %.1f mm · 回到启停区：%s · 估算总分约 %d（仿真估算，不代表实车得分）%s",
             ended, r.time_ms / 1000.0f, r.grabs, r.places, r.stacks, rep.lane_violations, rep.rough_ring_score, rep.stash_ring_score, rep.stack_score,
             rep.max_place_err_mm, rep.in_start_zone ? "是" : "否", score, obs_txt);
    snprintf(g_result, sizeof g_result,
             "{\"time_ms\":%u,\"grabs\":%d,\"places\":%d,\"stacks\":%d,\"correct_grabs\":%d,\"violations\":%d,\"ended_ms\":%u,"
             "\"viol_x\":%.0f,\"viol_y\":%.0f,\"qr\":%d,\"rough\":%d,\"stash\":%d,\"stack\":%d,\"max_err\":%.1f,\"in_zone\":%d,\"score\":%d,\"limit_ms\":%d,"
             "\"obs\":%d,\"obs_hit\":%d,\"obs_found\":%d,\"obs_false\":%d,\"obs_seed\":%u}",
             (unsigned)r.time_ms, r.grabs, r.places, r.stacks, rep.correct_grabs, rep.lane_violations, (unsigned)rep.ended_ms,
             rep.worst_violation_x, rep.worst_violation_y, (r.qr_ok && rep.qr_before_end) ? 1 : 0,
             rep.rough_ring_score, rep.stash_ring_score, rep.stack_score, rep.max_place_err_mm, rep.in_start_zone ? 1 : 0, score, MATCH_TIME_LIMIT_MS,
             rep.n_obs, rep.obs_hits, rep.obs_found, rep.obs_false, obs_seed ? obs_seed : seed);
    return (r.time_ms <= MATCH_TIME_LIMIT_MS && rep.lane_violations == 0 && rep.in_start_zone && rep.obs_hits == 0) ? 0 : 1;
}

static int sim_main_body(int argc, char **argv);

int main(int argc, char **argv)
{
#ifdef _WIN32
    UINT old_out = GetConsoleOutputCP(), old_in = GetConsoleCP();
    SetConsoleOutputCP(CP_UTF8);     /* 让 Windows 控制台正常显示中文 */
    SetConsoleCP(CP_UTF8);
#endif
    int rc = sim_main_body(argc, argv);
#ifdef _WIN32
    SetConsoleOutputCP(old_out);     /* 还原，免得影响调用它的 .bat 脚本 */
    SetConsoleCP(old_in);
#endif
    return rc;
}

/* 避障统计：--obs N  跑 N 场随机障碍物（理想标定），只打印汇总。比较不同的传感器布置用 */
static int obs_stats(int N)
{
    static const char *TASKS[] = { "156+123+516+231", "134+123+431+231", "256+312+625+213", "421+321+142+132", "365+231+653+312" };
    int n = 0, total = 0, fails = 0, hit_runs = 0, hits = 0, viol = 0, tout = 0, nobs = 0, found = 0, fals = 0, sc;
    for (int k = 0; k < N; k++) {
        const char *task = TASKS[k % 5];
        int zone = 1 + (k / 5) % 2;
        int rc = run_one(task, zone, 1 + (unsigned)k, 0.0f, 0.0f, false, true, false, -1, 5000 + (unsigned)k, &sc);
        sim_report_t rep; sim_report(&rep, 0, 0);
        n++; total += sc; fails += rc;
        hits += rep.obs_hits; hit_runs += rep.obs_hits > 0; viol += rep.lane_violations > 0;
        tout += sim_time_ms() > MATCH_TIME_LIMIT_MS + 1000;
        nobs += rep.n_obs; found += rep.obs_found; fals += rep.obs_false;
    }
    printf("\n传感器 %d 个 | %d 场：未达标 %d 场，撞障碍物 %d 场（共 %d 次），压线 %d 场，超时 %d 场，平均约 %d 分 | 障碍物共 %d 个，发现 %d 个（%.0f%%），误报 %d 个\n",
           TOF_COUNT, n, fails, hit_runs, hits, viol, tout, total / n, nobs, found, nobs ? 100.0 * found / nobs : 0.0, fals);
    return 0;
}

static bool cycle_pose(vec3_t xyz, int pitch, arm_cycle_pose_t *pose)
{
    static const int zero[] = { YAW_ZERO_RAW, SHOULDER_ZERO_RAW, ELBOW_ZERO_RAW };
    static const int dir[] = { YAW_DIR, SHOULDER_DIR, ELBOW_DIR };
    float q[3];
    if (!arm_ik(xyz, q)) return false;
    for (int i = 0; i < 3; i++) pose->raw[i] = zero[i] + (int)lroundf(q[i] * dir[i] * ST_COUNTS_PER_RAD);
    pose->raw[3] = pitch;
    return true;
}

static bool cycle_pose_reached(const arm_cycle_pose_t *pose, int grip, bool demo)
{
    const servo_t servo[] = {
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_YAW },
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_SHOULDER },
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_ELBOW },
        { PORT_UART_PITCH, SERVO_SCS, SERVO_ID_PITCH },
        { PORT_UART_GRIP, SERVO_SCS, SERVO_ID_GRIP },
    };
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        int target = i < ARM_CYCLE_AXES ? pose->raw[i] : grip;
        servo_motion_t s;
        static const int relaxed[ARM_CYCLE_AXES] = {
            ARM_TRANSIT_TOL_YAW_COUNTS, ARM_TRANSIT_TOL_SHOULDER_COUNTS,
            ARM_TRANSIT_TOL_ELBOW_COUNTS, ARM_TRANSIT_TOL_PITCH_COUNTS
        };
        int tolerance = demo && i < ARM_CYCLE_AXES ? relaxed[i] : 0;
        if (servo_read_motion(&servo[i], &s) != 0 || abs(s.pos - target) > tolerance || s.moving)
            return false;
    }
    return true;
}

static bool cycle_at_pose(const arm_cycle_pose_t *pose, int grip)
{
    return cycle_pose_reached(pose, grip, false);
}

static bool cycle_at_end(const arm_cycle_plan_t *p)
{
    return cycle_at_pose(&p->place_above, p->grip_open);
}

static unsigned run_arm_transfer_tests(void)
{
    arm_cycle_plan_t plan = {
        /* 固定长距离回转场景，基于 11-20 示教；测试范围不用于实车。 */
        .pick_above = { {3791, 1719, 2203, 838} }, .pick = { {3791, 1299, 1942, 705} },
        .place_above = { {1642, 2960, 2857, 904} }, .place = { {1642, 2771, 2858, 908} },
        .transfer_joint = {3191, 2859, 915},
        .pick_retract_via = { {3771, 2011, 2279, 838} }, /* 略微偏角，便于用实际写入轨迹验证经过此点 */
        .min = { 0, 0, 0, 20, 20 }, .max = { 4095, 4095, 4095, 1003, 1003 },
        .grip_open = 750, .grip_dry_close = 800
    };
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    unsigned failed = 0;
    for (int i = 0; i < 4; i++) {
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        sim_arm_fixture(&plan, false);
        arm_cycle_plan_t p = plan;
        p.use_retracted_transfer = i != 0;
        p.use_pick_retract_via = i >= 2;
        if (i == 1) p.transfer_joint[2] = 1022; /* 超出腕部许可行程 */
        if (i == 2) p.pick_retract_via.raw[0] = 3000; /* 收臂过渡不得在另一侧 */
        arm_cycle_result_t result = arm_cycle_run(&p, true);
        if (i != 3) {
            static const char *const name[] = {
                "large direct turn blocked", "invalid retract pose blocked", "off-side retract waypoint blocked"
            };
            bool pass = result == ARM_CYCLE_BAD_PLAN && sim_arm_write_count() == 0;
            printf("%s %s\n", pass ? "PASS" : "FAIL", name[i]);
            if (!pass) failed++;
            continue;
        }
        unsigned sweeps = 0;
        bool pass = result == ARM_CYCLE_OK && cycle_at_end(&p);
        bool saw_via = false;
        int last = p.pick_above.raw[0], to;
        arm_cycle_pose_t before;
        for (unsigned j = 0; sim_arm_yaw_command(j, &to, &before); j++) {
            if (abs(to - before.raw[0]) <= ARM_CYCLE_PICK_VIA_YAW_MAX) {
                if (to == p.pick_above.raw[0] && abs(before.raw[0] - p.pick_retract_via.raw[0]) <= 8) {
                    saw_via = true;
                    for (int k = 1; k < ARM_CYCLE_AXES; k++)
                        pass &= abs(before.raw[k] - p.pick_retract_via.raw[k]) <= 8;
                }
                continue;
            }
            pass &= abs(before.raw[0] - last) <= 8 && to < last && last - to <= ARM_CYCLE_YAW_SEGMENT_MAX;
            for (int k = 1; k < ARM_CYCLE_AXES; k++)
                pass &= abs(before.raw[k] - p.transfer_joint[k - 1]) <= 8;
            last = to;
            sweeps++;
        }
        pass &= saw_via && sweeps == 3 && last == p.place_above.raw[0];
        printf("%s retract-then-turn route (%u yaw segments)\n", pass ? "PASS" : "FAIL", sweeps);
        if (!pass) failed++;
    }
    return failed;
}

static int run_arm_demo_tests(bool verbose)
{
    const arm_cycle_plan_t plan = arm_cycle_configured_plan(true);
    arm_cycle_plan_t start = plan;
    start.pick_above = plan.pick;
    start.pick_above.raw[1] -= 1; /* 复现当前低位读数在允许误差内的情形 */
    start.pick_above.raw[2] += 1;
    start.pick_above.raw[3] += 1;
    start.grip_open = GRIP_RAW_CLOSE_TRIAL_MAX + 1; /* 台架空载在上沿偶尔多读 1 格 */
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231", .verbose = verbose };
    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&start, false);
    const int open_bias = ARM_CYCLE_DEMO_OPEN_TOL - 2;
    const int insufficient_open_bias = ARM_CYCLE_DEMO_OPEN_TOL + 1;
    sim_arm_grip_bias(open_bias, 15);
    arm_cycle_result_t result = arm_cycle_demo_run(&plan);
    bool pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open + open_bias, true) &&
                sim_arm_first_grip_move() == plan.grip_open;
    int left = 0, right = 0, target, rolling = 0;
    int previous_target = plan.pick_above.raw[0];
    bool grip_held_until_release = true;
    arm_cycle_pose_t before;
    for (unsigned i = 0; sim_arm_yaw_command(i, &target, &before); i++) {
        int delta = target - before.raw[0];
        if (abs(delta) <= ARM_CYCLE_PICK_VIA_YAW_MAX) continue;
        pass &= abs(delta) <= ARM_CYCLE_YAW_COMMAND_SPAN + 8;
        for (int j = 1; j < ARM_CYCLE_AXES; j++)
            pass &= abs(before.raw[j] - plan.transfer_joint[j - 1]) <= 8;
        if ((target == plan.place_above.raw[0] || target == plan.pick_above.raw[0]) &&
            abs(before.raw[0] - previous_target) > 8)
            rolling++;
        if (delta < 0) {
            left++;
            int grip_command = sim_arm_grip_command_at_yaw(i);
            grip_held_until_release &= grip_command == plan.grip_dry_close;
        } else {
            right++;
            grip_held_until_release &= sim_arm_grip_command_at_yaw(i) <= plan.grip_open + ARM_CYCLE_DEMO_OPEN_TOL;
        }
        previous_target = target;
    }
    pass &= left == 2 && right == 0 && rolling == 1;
    printf("%s tabletop demo uses direct open target (yaw writes %d out / %d back, %d retargeted in motion, result=%d)\n",
           pass ? "PASS" : "FAIL", left, right, rolling, (int)result);
    unsigned failed = pass ? 0 : 1;
    printf("%s tabletop demo holds its close target through transfer and opens at the destination\n",
           left == 2 && right == 0 && grip_held_until_release ? "PASS" : "FAIL");
    if (left != 2 || right != 0 || !grip_held_until_release) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.grip_open = plan.grip_open + ARM_CYCLE_DEMO_OPEN_TOL;
    sim_arm_fixture(&start, false);
    sim_arm_grip_bias(open_bias, 15);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open + open_bias, true) &&
           sim_arm_first_grip_move() == plan.grip_dry_close;
    printf("%s tabletop demo skips opening at its open threshold and closes with one target\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;
    const servo_t grip = { PORT_UART_GRIP, SERVO_SCS, SERVO_ID_GRIP };
    const servo_t shoulder = { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_SHOULDER };
    uint8_t gr = 1, sh = 0;
    pass = servo_read_byte(&grip, SREG_TORQUE, &gr) == 0 && servo_read_byte(&shoulder, SREG_TORQUE, &sh) == 0 &&
           gr == 0 && sh == 1;
    printf("%s tabletop demo releases gripper but keeps arm supported\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    for (int i = 0; i < 3; i++) {
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        start = plan;
        start.pick_above = (arm_cycle_pose_t){ {3788, 1173, 155, 872} };
        if (i == 1) start.pick_above = (arm_cycle_pose_t){ {3457, 1173, 971, 863} }; /* 实机读回 */
        if (i == 2) start.pick_above.raw[0] = plan.place_above.raw[0];
        start.grip_open = 715;
        if (i == 2) {
            for (int j = 1; j < ARM_CYCLE_AXES; j++)
                start.pick_above.raw[j] = plan.transfer_joint[j - 1];
        }
        sim_arm_fixture(&start, false);
        sim_arm_grip_bias(7, 35);
        result = arm_cycle_demo_run(&plan);
        bool homes_first = result == ARM_CYCLE_OK &&
                           cycle_pose_reached(&plan.place_above, 407, true);
        if (i != 0) {
            homes_first &= sim_arm_yaw_command(0, &target, &before);
            homes_first &= target > before.raw[0];
            for (int j = 1; j < ARM_CYCLE_AXES; j++)
                homes_first &= abs(before.raw[j] - plan.transfer_joint[j-1]) <= 8;
            homes_first &= sim_arm_grip_command_at_yaw(0) == 715;
        }
        printf("%s automatic home regression %d (result=%d)\n",
               homes_first ? "PASS" : "FAIL", i, (int)result);
        if (!homes_first) failed++;
    }

    const int insufficient_close_bias = ARM_CYCLE_DEMO_CLOSE_TOL + 1;
    for (unsigned i = 0; i < 3; i++) {
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        start = plan;
        start.grip_open = 807;
        sim_arm_fixture(&start, false);
        sim_arm_grip_bias(i == 1 ? insufficient_open_bias : open_bias,
                          i == 2 ? insufficient_close_bias : 35);
        result = arm_cycle_demo_run(&plan);
        if (i == 0) {
            pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open + open_bias, true);
        } else {
            pass = result == ARM_CYCLE_TIMEOUT &&
                   cycle_pose_reached(i == 1 ? &plan.pick_above : &plan.pick,
                                      i == 1 ? plan.grip_open + insufficient_open_bias :
                                               plan.grip_dry_close - insufficient_close_bias, true);
        }
        printf("%s tabletop feedback case %u (result=%d)\n", pass ? "PASS" : "FAIL", i, (int)result);
        if (!pass) failed++;
    }

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    sim_arm_fault_window(SIM_ARM_OVERLOAD, SERVO_ID_GRIP, 2000, 2100);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo tolerates a brief gripper output spike\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    sim_arm_grip_bias(0, 35);
    sim_arm_grip_load_on_lift(&plan, ARM_CYCLE_DEMO_GRIP_OUTPUT_HIGH - 25);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && sim_arm_grip_command_at_yaw(0) == plan.grip_dry_close &&
           cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo keeps its tighter close target during lift\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    sim_arm_grip_bias(0, 35);
    sim_arm_grip_load_on_lift(&plan, ARM_CYCLE_DEMO_GRIP_OUTPUT_HIGH + 25);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_GRIP_LOAD && sim_arm_grip_command_at_yaw(0) == -1;
    printf("%s tabletop demo stops on sustained gripper overload\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    const int contact = plan.grip_dry_close - 35; /* Simulated contact 35 counts before target. */
    sim_arm_grip_contact_at(contact);
    result = arm_cycle_demo_run(&plan);
    /* 2026-11-23：OUTPUT_HIGH 由 800 放宽到 900，810 已落在允许带内，不再回退合爪目标。
     * 这里只要求“一直夹着（没松到张开值）、最后正常张开放在放料位”，具体目标由 HOLD_TRIM 决定。 */
    const int grip_cmd = sim_arm_grip_command_at_yaw(0);
    pass = result == ARM_CYCLE_OK && grip_cmd == plan.grip_dry_close &&
           cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo keeps the direct close target and opens at placement\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.pick_above = (arm_cycle_pose_t){ {2717, 3191, 2859, 915} };
    sim_arm_fixture(&start, false);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo starts from a known interrupted transfer\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.pick_above = (arm_cycle_pose_t){ {3791, 1669, 2158, 819} };
    start.grip_open = 875;
    sim_arm_fixture(&start, false);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo starts from real interrupted lift pose\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.pick_above.raw[0] = 2717; /* 伸臂状态没有示教过这段底座角度。 */
    sim_arm_fixture(&start, false);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo homes before starting from an untaught pose\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.pick_above = plan.place_above;
    start.pick_above.raw[0] += 2;
    start.pick_above.raw[1] += 4;
    start.pick_above.raw[3] += 6;  /* 实机中止后处于放料上方，腕部差6格 */
    start.grip_open = 799;
    sim_arm_fixture(&start, false);
    sim_arm_pitch_bias_at(plan.place_above.raw[3], 10);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo recovers from taught place above with wrist lag (result=%d)\n",
           pass ? "PASS" : "FAIL", (int)result);
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    arm_cycle_plan_t lag_plan = plan;
    lag_plan.place_above.raw[3] -= 10; /* 要求实际移动腕部，才能注入持续的跟踪偏差。 */
    sim_arm_pitch_bias_at(lag_plan.place_above.raw[3], 17);
    result = arm_cycle_demo_run(&lag_plan);
    int stopped_grip = -1;
    pass = servo_read_pos(&grip, &stopped_grip) == 0 &&
           servo_read_byte(&grip, SREG_TORQUE, &gr) == 0 && gr == 0 &&
           stopped_grip >= plan.grip_dry_close - ARM_CYCLE_DEMO_CLOSE_TOL &&
           stopped_grip <= plan.max[4] && result == ARM_CYCLE_TIMEOUT &&
           sim_arm_grip_command_at_yaw(2) == -1;
    printf("%s tabletop demo stops at a failed place extension without replay (result=%d)\n",
           pass ? "PASS" : "FAIL", (int)result);
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.pick_above = (arm_cycle_pose_t){ {1643, 3117, 2858, 914} };
    start.grip_open = 876;
    sim_arm_fixture(&start, false);
    sim_arm_fault_window(SIM_ARM_HOT, SERVO_ID_SHOULDER, 0, 600);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_AXIS_HOT && sim_arm_write_count() == 0;
    printf("%s tabletop demo waits for a fresh start after detecting a hot shoulder (result=%d)\n",
           pass ? "PASS" : "FAIL", (int)result);
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&start, false);
    sim_arm_fault(SIM_ARM_TEMP_SPIKE, SERVO_ID_YAW, 0);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
    printf("%s tabletop demo verifies a temperature spike before stopping (result=%d)\n",
           pass ? "PASS" : "FAIL", (int)result);
    if (!pass) failed++;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    sim_arm_grip_temperature(ARM_CYCLE_DEMO_GRIP_MAX_TEMP + 5);
    result = arm_cycle_demo_run(&plan);
    pass = result == ARM_CYCLE_GRIP_HOT && sim_arm_write_count() == 0;
    printf("%s tabletop demo refuses hot gripper without writes\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    for (unsigned i = 0; i < 5; i++) {
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        start = plan;
        start.grip_open = 772;
        if (i == 1) start.pick_above = plan.pick;
        if (i == 2) start.pick_above = plan.place_above;
        if (i >= 3) start.pick_above = (arm_cycle_pose_t){ {3791, 3697, 2204, i == 3 ? 1007 : 1015} };
        sim_arm_fixture(&start, false);
        result = arm_cycle_demo_home(&plan);
        gr = 1;
        pass = servo_read_byte(&grip, SREG_TORQUE, &gr) == 0 && gr == 0;
        if (i == 3) {
            const servo_t wrist = { PORT_UART_PITCH, SERVO_SCS, SERVO_ID_PITCH };
            uint8_t power = 0;
            pass &= result == ARM_CYCLE_OK && cycle_at_pose(&plan.pick_above, 772) &&
                    sim_arm_write_count() > 3 &&
                    servo_read_byte(&wrist, SREG_TORQUE, &power) == 0 && power == 1;
        } else if (i == 4) pass &= result == ARM_CYCLE_LIMIT && sim_arm_write_count() == 0;
        else pass &= result == ARM_CYCLE_OK && cycle_at_pose(&plan.pick_above, 772) &&
                     ((sim_arm_write_count() == 0) == (i == 0));
        if (i == 2)
            pass &= sim_arm_yaw_command(1, &target, &before) && target == plan.pick_above.raw[0] &&
                    !sim_arm_yaw_command(2, &target, &before);
        static const char *const label[] = {
            "already home, no writes", "lift from pick only", "return from place above only",
            "wrist backs off and homes from the clear pose", "reject wider wrist limit overrun"
        };
        printf("%s boot home: %s\n", pass ? "PASS" : "FAIL", label[i]);
        if (!pass) failed++;
    }
    const arm_cycle_pose_t from[] = {
        { {3791, 1509, 2073, 772} }, /* 取料下探中途 */
        { {3791, 2601, 2569, 877} }, /* 取料侧收臂中途 */
        { {2717, 3191, 2859, 915} }, /* 大角度回转中途 */
        { {1642, 2850, 2858, 906} }, /* 放料下探中途 */
        { {2717, 2601, 2569, 877} }, /* 各轴各自合法，但这个组合不在路线里 */
        { {3790, 3697, 2204, 995} }  /* 此时的实机位置 */
    };
    for (unsigned i = 0; i < sizeof from / sizeof from[0]; i++) {
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        start = plan;
        start.pick_above = from[i];
        start.grip_open = 772;
        sim_arm_fixture(&start, false);
        result = arm_cycle_demo_home(&plan);
        if (i != 4)
            pass = result == ARM_CYCLE_OK && cycle_at_pose(&plan.pick_above, 772);
        else
            pass = result == ARM_CYCLE_BAD_START && sim_arm_write_count() == 0;
        printf("%s boot home interruption case %u (result=%d)\n", pass ? "PASS" : "FAIL", i, (int)result);
        if (!pass) failed++;
    }
    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    start = plan;
    start.pick_above = (arm_cycle_pose_t){ {2790, 2100, 2480, 760} };
    start.grip_open = 772;
    sim_arm_fixture(&start, false);
    result = arm_cycle_home_key(&plan);
    pass = result == ARM_CYCLE_OK && cycle_at_pose(&plan.pick_above, 772);
    printf("%s explicit home from a new valid pose (result=%d)\n", pass ? "PASS" : "FAIL", (int)result);
    if (!pass) failed++;
    return (int)failed;
}

static unsigned run_arm_box_tests(bool to_ground)
{
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    /* 预期值来自本轮分别记录的实机姿态。 */
    static const arm_cycle_pose_t box_pick[] = {
        { ARM_CYCLE_BOX1_PICK_RAW }, { ARM_CYCLE_BOX2_PICK_RAW }, { ARM_CYCLE_BOX3_PICK_RAW },
    };
    static const arm_cycle_pose_t box_place[] = {
        { ARM_CYCLE_BOX1_PLACE_RAW }, { ARM_CYCLE_BOX2_PLACE_RAW }, { ARM_CYCLE_BOX3_PLACE_RAW },
    };
    const arm_cycle_pose_t ground = { ARM_CYCLE_GROUND_RAW };
    arm_cycle_plan_t previous;
    unsigned failed = 0;
    for (unsigned box = 1; box <= 3; box++) {
        arm_cycle_plan_t plan;
        if (!arm_cycle_configured_box_plan(box, to_ground, &plan)) return failed + 1;
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        arm_cycle_plan_t start = plan;
        if (to_ground) {
            /* 从地面低位、地面上方或本盒低位开始，先归位再取料。 */
            start.pick_above = box == 1 ? plan.place : box == 2 ? plan.place_above : plan.pick;
        } else if (box > 1) {
            start.pick_above = previous.place_above;
        }
        if (box == 1 && !to_ground) start.pick_above = arm_calibrated_home_plan().pick_above;
        sim_arm_fixture(&start, false);
        sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 35);
        arm_cycle_result_t result = arm_cycle_demo_run(&plan);

        int first_yaw = -1, last_yaw = -1, target;
        arm_cycle_pose_t before, release = {{0}};
        bool pass = result == ARM_CYCLE_OK && cycle_pose_reached(&plan.place_above, plan.grip_open, true);
        for (unsigned i = 0; sim_arm_yaw_command(i, &target, &before); i++) {
            int delta = target - before.raw[0];
            if (plan.place.raw[0] > plan.pick.raw[0] ?
                delta <= ARM_POS_TOL_YAW_COUNTS : delta >= -ARM_POS_TOL_YAW_COUNTS) continue;
            /* Ignore initial repositioning from the previous box to ground. */
            if (first_yaw < 0 && abs(before.raw[0] - plan.pick.raw[0]) > ARM_POS_TOL_YAW_COUNTS) continue;
            if (first_yaw < 0) first_yaw = before.raw[0];
            last_yaw = target;
            pass &= sim_arm_grip_command_at_yaw(i) == plan.grip_dry_close;
            static const int transfer_tol[ARM_CYCLE_AXES - 1] = {
                ARM_POS_TOL_SHOULDER_COUNTS, ARM_POS_TOL_ELBOW_COUNTS, ARM_POS_TOL_PITCH_COUNTS
            };
            for (int j = 1; j < ARM_CYCLE_AXES; j++)
                pass &= abs(before.raw[j] - plan.transfer_joint[j - 1]) <= transfer_tol[j - 1];
        }
        const arm_cycle_pose_t *box_expected = to_ground ? &box_pick[box - 1] : &box_place[box - 1];
        const arm_cycle_pose_t *box_actual = to_ground ? &plan.pick : &plan.place;
        pass &= abs(first_yaw - (to_ground ? box_expected->raw[0] : ground.raw[0])) <= ARM_POS_TOL_YAW_COUNTS;
        pass &= last_yaw == (to_ground ? ground.raw[0] : box_expected->raw[0]) && sim_arm_last_release_pose(&release);
        for (int j = 0; j < ARM_CYCLE_AXES; j++) {
            pass &= box_actual->raw[j] == box_expected->raw[j];
            pass &= release.raw[j] == plan.place.raw[j];
        }
        printf("%s %s box %u (result=%d, release=%d,%d,%d,%d)\n",
               pass ? "PASS" : "FAIL", to_ground ? "ground from" : "ground to", box, (int)result,
               release.raw[0], release.raw[1], release.raw[2], release.raw[3]);
        if (!pass) failed++;
        previous = plan;
    }
    return failed;
}

/* Replay consecutive commands without resetting the joints between them. */
static bool verify_lift_trace(int yaw, bool direct_pick)
{
    bool closed = false, lifted = false;
    int grip;
    arm_cycle_pose_t goal;
    const arm_cycle_pose_t ground = { ARM_CYCLE_GROUND_RAW };
    const arm_cycle_pose_t above = { ARM_NEW_PICK_ABOVE_RAW };
    for (unsigned i = 0; sim_arm_goal(i, &goal, &grip); ++i) {
        const int *v = goal.raw;
        if (direct_pick && !closed) {
            if (v[0] != ground.raw[0]) return false;
            for (int j = 1; j < ARM_CYCLE_AXES; ++j) {
                int lo = ground.raw[j] < above.raw[j] ? ground.raw[j] : above.raw[j];
                int hi = ground.raw[j] > above.raw[j] ? ground.raw[j] : above.raw[j];
                if (v[j] < lo || v[j] > hi) return false;
            }
            if (grip > GRIP_RAW_OPEN && (v[1] != ground.raw[1] ||
                v[2] != ground.raw[2] || v[3] != ground.raw[3])) return false;
        }
        if (grip == GRIP_RAW_CLOSE) closed = true;
        if (closed && !lifted) {
            if (v[0] != yaw || grip != GRIP_RAW_CLOSE) return false;
            lifted = v[1] == 2496 && v[2] == 1117 && v[3] == 348;
        }
    }
    return lifted;
}

static unsigned run_ground_repick_tests(void)
{
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    const arm_cycle_pose_t ground = { ARM_CYCLE_GROUND_RAW };
    unsigned failed = 0;
    for (unsigned src = 1; src <= 3; ++src) for (unsigned dst = 1; dst <= 3; ++dst) {
        arm_cycle_plan_t drop, take;
        if (!arm_cycle_configured_box_plan(src, true, &drop) ||
            !arm_cycle_configured_box_plan(dst, false, &take)) return failed + 1;
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        sim_arm_fixture(&drop, false);
        sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 35);
        bool ok = arm_cycle_demo_run(&drop) == ARM_CYCLE_OK &&
                  verify_lift_trace(drop.pick.raw[0], false);
        sim_arm_trace_reset();
        ok &= arm_cycle_demo_run(&take) == ARM_CYCLE_OK && verify_lift_trace(ground.raw[0], true);
        printf("%s direct ground repick %u -> %u\n", ok ? "PASS" : "FAIL", src, dst);
        if (!ok) ++failed;
    }
    return failed;
}

#if SERVO_TEST_MODE

static void car_reset(int zone, int camera, bool stall, unsigned stop_ms)
{
    sim_cfg_t c = { .seed = 1, .start_zone = zone, .task = "156+123+516+231",
                          .vision_ring = true, .verbose = getenv("CAR_TRACE") != NULL };
    const char *code = getenv("CAR_TASK");
    if (camera == CAM_COURSE && code) snprintf(c.task,sizeof c.task,"%s",code);
    sim_init(&c);
    sim_keys_reset();
    sys_init();
    sys_set_abort(false);
    field_init();
    chassis_init();
    vision_init();
    display_init();
    arm_cycle_plan_t h = arm_calibrated_home_plan();
    sim_arm_fixture(&h,false);
    sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 35);
    sim_car_fixture(camera,stall,stop_ms);
}

static bool issue(const char *cmd, const char *want, int count)
{
    sim_console_feed(cmd);
    sim_console_feed("\r\n");
    console_poll();
    if (!console_execute_pending()) return false;
    unsigned legs;
    const char *status = integrated_result(&legs);
    bool ok = !strcmp(status,want) && (count < 0 || legs == (unsigned)count)
        && sim_car_quiet() && !sim_car_overlap();
    printf("  %s -> %s, legs=%u t=%u starts=%u overlap=%d\n",cmd,status,legs,
           (unsigned)sim_time_ms(),sim_car_starts(),sim_car_overlap());
    return ok;
}

/* 5 号俯仰舵机在从 2 号盒取出时必须慢转：演示/场上两条真实执行路径都检查
 * 实际下发的速度，防止“缓抬”只写在宏里却被 carrying=false 或 fold 优化绕过。 */
static unsigned run_arm_extraction_speed_tests(void)
{
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    static const int lift_joint[] = ARM_BOX_LIFT_JOINT_RAW;
    static const int transfer_joint[] = ARM_NEW_TRANSFER_JOINT_RAW;
    static const int demo_speed[] = ARM_BOX_EXTRACT_SPEED;
    static const int field_speed[] = ARM_BOX_EXTRACT_FIELD_SPEED;
    unsigned failed = 0;
    for (int field = 0; field <= 1; ++field) {
        arm_cycle_plan_t plan;
        if (!arm_cycle_configured_box_plan(2, true, &plan)) return failed + 1;
        plan.field_motion = field != 0;
        plan.reject_empty = field != 0;
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        sim_arm_fixture(&plan, false);
        sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 35);
        arm_cycle_result_t rc = arm_cycle_demo_run(&plan);
        const int limit = field ? field_speed[3] : demo_speed[3];
        const int target = field ? transfer_joint[2] : lift_joint[2];
        bool saw_lift_angle = false, speed_ok = true;
        int goal, speed;
        for (unsigned i = 0; sim_arm_pitch_write(i, &goal, &speed); ++i) {
            if (goal != target) continue;
            saw_lift_angle = true;
            if (speed <= 0 || speed > limit) speed_ok = false;
        }
        bool pass = rc == ARM_CYCLE_OK && saw_lift_angle && speed_ok;
        printf("%s %s box2 extraction moves ID5 to %d at <=%d counts/s (result=%d)\n",
               pass ? "PASS" : "FAIL", field ? "field" : "demo", target, limit, (int)rc);
        if (!pass) ++failed;
    }
    return failed;
}

static bool pose_is(const arm_cycle_pose_t *a, const arm_cycle_pose_t *b)
{
    for (int i = 0; i < ARM_CYCLE_AXES; ++i) if (a->raw[i] != b->raw[i]) return false;
    return true;
}

static bool stack_sequence_ok(unsigned box)
{
    static const arm_cycle_pose_t picks[] = {
        { ARM_CYCLE_BOX1_PICK_RAW }, { ARM_CYCLE_BOX2_PICK_RAW }, { ARM_CYCLE_BOX3_PICK_RAW },
    };
    const arm_cycle_pose_t low = {{1728, 3406, 1035, 525}};
    const arm_cycle_pose_t home = { ARM_HOME_RAW };
    const int lift[] = ARM_BOX_LIFT_JOINT_RAW;
    const int transfer[] = ARM_NEW_TRANSFER_JOINT_RAW;
    arm_cycle_pose_t lift_pose = {{picks[box - 1].raw[0], lift[0], lift[1], lift[2]}};
    arm_cycle_pose_t folded = {{low.raw[0], transfer[0], transfer[1], transfer[2]}};
    int pick_i = -1, lift_i = -1, low_i = -1, release_i = -1, fold_i = -1, home_i = -1;
    bool home_before_pick = false, empty_after_release = true;
    arm_cycle_pose_t pose, last = {{0}};
    int grip, last_grip = -1;
    for (unsigned i = 0; sim_arm_goal(i, &pose, &grip); ++i) {
        if (pick_i < 0 && pose_is(&pose, &picks[box - 1]) && grip == GRIP_RAW_OPEN) {
            pick_i = (int)i;
            for (unsigned k = 0; k < i; ++k) {
                arm_cycle_pose_t before;
                int g;
                if (sim_arm_goal(k, &before, &g) && pose_is(&before, &home) && g == GRIP_RAW_OPEN)
                    home_before_pick = true;
            }
        }
        if (pick_i >= 0 && lift_i < 0 && pose_is(&pose, &lift_pose) && grip == GRIP_RAW_CLOSE)
            lift_i = (int)i;
        if (lift_i >= 0 && low_i < 0 && pose_is(&pose, &low) && grip == GRIP_RAW_CLOSE)
            low_i = (int)i;
        if (low_i >= 0 && release_i < 0 && pose_is(&pose, &low) && grip == GRIP_RAW_OPEN)
            release_i = (int)i;
        if (release_i >= 0 && fold_i < 0 && pose_is(&pose, &folded) && grip == GRIP_RAW_OPEN)
            fold_i = (int)i;
        if (release_i >= 0 && home_i < 0 && pose_is(&pose, &home) && grip == GRIP_RAW_OPEN)
            home_i = (int)i;
        if (release_i >= 0 && grip == GRIP_RAW_CLOSE) empty_after_release = false;
        last = pose; last_grip = grip;
    }
    return home_before_pick && pick_i >= 0 && lift_i > pick_i && low_i > lift_i &&
           release_i > low_i && fold_i > release_i && home_i > fold_i &&
           empty_after_release && pose_is(&last, &home) && last_grip == GRIP_RAW_OPEN;
}

/* 从盒内取料抬升时，5 号俯仰舵机必须实际按缓抬上限下发，不是只在宏里。 */
static bool stack_pitch_gentle_ok(void)
{
    static const int lift[] = ARM_BOX_LIFT_JOINT_RAW;
    static const int speed[] = ARM_BOX_EXTRACT_SPEED;
    bool saw = false;
    int goal, actual;
    for (unsigned i = 0; sim_arm_pitch_write(i, &goal, &actual); ++i) {
        if (goal != lift[2]) continue;
        saw = true;
        if (actual <= 0 || actual > speed[3]) return false;
    }
    return saw;
}

static bool stack_low_goal_seen(void)
{
    const arm_cycle_pose_t low = {{1728, 3406, 1035, 525}};
    arm_cycle_pose_t pose;
    int grip;
    for (unsigned i = 0; sim_arm_goal(i, &pose, &grip); ++i)
        if (pose_is(&pose, &low)) return true;
    return false;
}

static int arm_last_goal_grip(void)
{
    arm_cycle_pose_t pose;
    int grip = -1;
    for (unsigned i = 0; sim_arm_goal(i, &pose, &grip); ++i) {}
    return grip;
}

static bool unstack_sequence_ok(unsigned box)
{
    static const arm_cycle_pose_t places[] = {
        { ARM_CYCLE_BOX1_PLACE_RAW }, { ARM_CYCLE_BOX2_PLACE_RAW }, { ARM_CYCLE_BOX3_PLACE_RAW },
    };
    const arm_cycle_pose_t low = {{1728, 3406, 1035, 525}};
    const arm_cycle_pose_t ground = { ARM_CYCLE_GROUND_RAW };
    const arm_cycle_pose_t home = { ARM_HOME_RAW };
    const arm_cycle_pose_t box2_pick = { ARM_CYCLE_BOX2_PICK_RAW };
    const int transfer[] = ARM_NEW_TRANSFER_JOINT_RAW;
    arm_cycle_pose_t box_place = places[box - 1];
    arm_cycle_pose_t folded = {{box_place.raw[0], transfer[0], transfer[1], transfer[2]}};
    int low_open_i = -1, low_close_i = -1, box_close_i = -1, release_i = -1;
    int fold_i = -1, home_i = -1;
    bool home_before = false, ground_seen = false, wrong_box_pick = false;
    arm_cycle_pose_t pose, last = {{0}};
    int grip, last_grip = -1;
    for (unsigned i = 0; sim_arm_goal(i, &pose, &grip); ++i) {
        if (pose_is(&pose, &ground)) ground_seen = true;
        /* 2 号盒放置点与夹取点不同；反向码垛只能到放置点，不能回夹取点。 */
        if (box == 2 && pose_is(&pose, &box2_pick)) wrong_box_pick = true;
        if (low_open_i < 0 && pose_is(&pose, &low) && grip == GRIP_RAW_OPEN) {
            low_open_i = (int)i;
            for (unsigned k = 0; k < i; ++k) {
                arm_cycle_pose_t before;
                int g;
                if (sim_arm_goal(k, &before, &g) && pose_is(&before, &home) && g == GRIP_RAW_OPEN)
                    home_before = true;
            }
        }
        if (low_open_i >= 0 && low_close_i < 0 && pose_is(&pose, &low) && grip == GRIP_RAW_CLOSE)
            low_close_i = (int)i;
        if (low_close_i >= 0 && box_close_i < 0 && pose_is(&pose, &box_place) && grip == GRIP_RAW_CLOSE)
            box_close_i = (int)i;
        if (box_close_i >= 0 && release_i < 0 && pose_is(&pose, &box_place) && grip == GRIP_RAW_OPEN)
            release_i = (int)i;
        if (release_i >= 0 && fold_i < 0 && pose_is(&pose, &folded) && grip == GRIP_RAW_OPEN)
            fold_i = (int)i;
        if (release_i >= 0 && home_i < 0 && pose_is(&pose, &home) && grip == GRIP_RAW_OPEN)
            home_i = (int)i;
        last = pose; last_grip = grip;
    }
    return home_before && low_open_i >= 0 && low_close_i > low_open_i &&
           box_close_i > low_close_i && release_i > box_close_i && fold_i > release_i &&
           home_i > fold_i && !ground_seen && !wrong_box_pick &&
           pose_is(&last, &home) && last_grip == GRIP_RAW_OPEN;
}

static bool unstack_pitch_ok(void)
{
    const arm_cycle_pose_t low = {{1728, 3406, 1035, 525}};
    const int fold_pitch = 350;
    static const int stack_speed[] = ARM_STACK_SPEED;
    static const int extract_speed[] = ARM_BOX_EXTRACT_SPEED;
    bool saw_low = false, saw_fold = false;
    int goal, speed;
    for (unsigned i = 0; sim_arm_pitch_write(i, &goal, &speed); ++i) {
        if (!saw_low && goal == low.raw[3]) {
            if (speed <= 0 || speed > stack_speed[3]) return false;
            saw_low = true;
            continue;
        }
        if (saw_low && !saw_fold && goal == fold_pitch) {
            if (speed <= 0 || speed > extract_speed[3]) return false;
            saw_fold = true;
        }
    }
    return saw_low && saw_fold;
}

static bool box_place_goal_seen(unsigned box)
{
    static const arm_cycle_pose_t places[] = {
        { ARM_CYCLE_BOX1_PLACE_RAW }, { ARM_CYCLE_BOX2_PLACE_RAW }, { ARM_CYCLE_BOX3_PLACE_RAW },
    };
    arm_cycle_pose_t pose;
    int grip;
    for (unsigned i = 0; sim_arm_goal(i, &pose, &grip); ++i)
        if (pose_is(&pose, &places[box - 1])) return true;
    return false;
}

static unsigned run_car_tests(void)
{
    unsigned failed = 0;
    failed += run_arm_extraction_speed_tests();
    #define TEST(name,expr) do { bool pass = (expr); if (!pass) ++failed; \
        printf("%s %s\n", pass ? "PASS" : "FAIL",name); } while (0)
    const int sag_cases[]={18,20,21,22,23,25,26,32,33,20};
    for(unsigned j=0;j<sizeof sag_cases/sizeof sag_cases[0];j++){
        car_reset(1,CAM_NORMAL,false,0);
        arm_cycle_plan_t plan, from;
        if(!arm_cycle_configured_box_plan(1,false,&plan))return 1;
        from=plan;
        from.pick_above=(arm_cycle_pose_t){{1671,3085,2232,196}};
        sim_arm_fixture(&from,false);
        sim_clearance_error(sag_cases[j],10,j==9);
        arm_cycle_result_t rc=arm_cycle_demo_run(&plan);
        printf("  sag=%d jam=%d result=%d stage=%s\n",sag_cases[j],j==9,rc,arm_cycle_last_stage());
        TEST("wrist feedback recovery",j<8?rc==ARM_CYCLE_OK:rc!=ARM_CYCLE_OK);
    }
    for(int sag=20;sag<=32;sag+=12){
        car_reset(1,CAM_NORMAL,false,0);
        sim_clearance_error(sag,10,0);
        unsigned legs=0;
        arm_cycle_result_t rc=mission_arm_sequence("123",&legs);
        printf("  sequence sag=%d rc=%d legs=%u stage=%s\n",sag,rc,legs,arm_cycle_last_stage());
        TEST("six transfers under wrist sag",rc==ARM_CYCLE_OK && legs==6);
        car_reset(1,CAM_NORMAL,false,0);
        sim_clearance_error(sag,10,0);
        TEST("link under wrist sag",issue("link 1","ok",2));
    }
    for (int shoulder = 10; shoulder <= 20; shoulder += 5) {
        car_reset(1,CAM_NORMAL,false,0);
        arm_cycle_plan_t plan;
        if (!arm_cycle_configured_box_plan(1,false,&plan)) return 1;
        sim_arm_fixture(&plan,false);
        sim_clearance_error(0,shoulder,0);
        arm_cycle_result_t r = arm_cycle_demo_run(&plan);
        printf("  shoulder clearance error=%d result=%d stage=%s\n",
               shoulder,r,arm_cycle_last_stage());
        TEST("loaded shoulder lift within relaxed tolerance",r==ARM_CYCLE_OK);
    }
    car_reset(1,CAM_NORMAL,false,0);
    {
        arm_cycle_plan_t plan;
        if (!arm_cycle_configured_box_plan(1,false,&plan)) return 1;
        sim_arm_fixture(&plan,false);
        sim_clearance_error(0,24,0);
        arm_cycle_result_t r = arm_cycle_demo_run(&plan);
        printf("  shoulder clearance error=24 result=%d stage=%s\n",r,arm_cycle_last_stage());
        TEST("loaded shoulder lift still rejects real stall",r==ARM_CYCLE_TIMEOUT);
    }
    for(int bias=9;bias<=16;bias++){
        car_reset(1,CAM_NORMAL,false,0);
        arm_cycle_plan_t take;
        if(!arm_cycle_configured_box_plan(1,false,&take))return 1;
        sim_arm_fixture(&take,false);
        sim_descent_error(bias);
        arm_cycle_result_t r = arm_cycle_demo_run(&take);
        printf("  descent bias=%d result=%d stage=%s\n",bias,r,arm_cycle_last_stage());
        TEST("ground pick yaw within relaxed tolerance",r==ARM_CYCLE_OK);
    }
    car_reset(1,CAM_NORMAL,false,0);
    {
        arm_cycle_plan_t take;
        if(!arm_cycle_configured_box_plan(1,false,&take))return 1;
        sim_arm_fixture(&take,false);
        sim_descent_error(20);
        arm_cycle_result_t r = arm_cycle_demo_run(&take);
        printf("  descent bias=20 result=%d stage=%s\n",r,arm_cycle_last_stage());
        TEST("ground pick still rejects yaw beyond tolerance",
             r==ARM_CYCLE_TIMEOUT && !strcmp(arm_cycle_last_stage(),"pick descend"));
    }
    car_reset(1,CAM_NORMAL,false,0);
    arm_cycle_plan_t retry_plan=arm_calibrated_home_plan();
    sim_miss_limits(2);
    TEST("two missing replies recover",arm_check_plan(&retry_plan));
    sim_miss_limits(15);
    TEST("five missing devices, no writes",!arm_check_plan(&retry_plan) &&
         !strcmp(arm_cycle_last_stage(),"OFF 12345") && !sim_arm_write_count());
    for (int bias=11; bias<=13; ++bias) {
        car_reset(1,CAM_NORMAL,false,0);
        arm_cycle_plan_t h = arm_calibrated_home_plan(), start = h;
        start.pick_above = h.place_above;
        sim_arm_fixture(&start,false);
        sim_yaw_error(bias);
        arm_cycle_result_t result = arm_cycle_demo_home(&h);
        printf("  yaw bias=%d result=%d\n",bias,result);
        TEST("yaw recovery within relaxed tolerance",result == ARM_CYCLE_OK);
    }
    car_reset(1,CAM_NORMAL,false,0);
    {
        arm_cycle_plan_t h = arm_calibrated_home_plan(), start = h;
        start.pick_above = h.place_above;
        sim_arm_fixture(&start,false);
        sim_yaw_error(24);
        arm_cycle_result_t result = arm_cycle_demo_home(&h);
        printf("  yaw bias=24 result=%d\n",result);
        TEST("yaw recovery still rejects error beyond tolerance",result == ARM_CYCLE_TIMEOUT);
    }
    car_reset(1,CAM_NORMAL,false,0);
    TEST("missing calibration: no actuation",issue("race 1","failed",0) &&
         !sim_arm_write_count() && !sim_car_starts());
    vision_ring_t r;
    sim_vision_feed("$RING,1,4,-2,0,3\n");
    vision_poll();
    TEST("ring number",vision_get_ring(&r,300) && r.number == 3 && r.dy == -2);
    sim_vision_feed("$RING,1,nan,0,0,3\n");
    vision_poll();
    TEST("malformed ring invalidates last good frame",!vision_get_ring(&r,300));
    car_reset(1,CAM_NORMAL,false,0);
    TEST("timed forward",issue("jog f 8 900","ok",0) &&
         sim_true_pose().x < field_start_pose(1).x - 40 && !sim_arm_write_count());
    car_reset(1,CAM_NORMAL,false,0);
    sim_encoder_noise(1);
    TEST("jog left: one count oscillation settles",issue("jog l 8 900","ok",0) && sim_time_ms()>1300);
    car_reset(1,CAM_NORMAL,false,0);
    sim_encoder_noise(3);
    TEST("link recovers lost zero speed",issue("link 1","ok",2));
    car_reset(1,CAM_NORMAL,false,0);
    sim_encoder_noise(4);
    TEST("two count jitter",issue("jog f 8 900","ok",0));
    car_reset(1,CAM_NORMAL,false,0);
    sim_encoder_noise(5);
    TEST("four count jitter",issue("jog f 8 900","ok",0));
    for(int bias=10;bias<=13;bias++){
        car_reset(1,CAM_NORMAL,false,0);
        sim_arm_elbow_bias_at(1196,-bias);
        TEST("home elbow feedback within relaxed tolerance",issue("link 1","ok",2));
    }
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_elbow_bias_at(1196,-24);
    TEST("home still rejects elbow error beyond tolerance",issue("link 1","failed",0));
    car_reset(1,CAM_NORMAL,false,0);
    sim_encoder_noise(2);
    TEST("jog forward: creeping wheel rejects park",issue("jog f 8 900","failed",0) && !sim_arm_write_count());
    car_reset(1,CAM_NORMAL,true,0);
    TEST("encoder stopped",issue("jog f 8 2000","stopped",0) && sim_time_ms() < 1000);
    car_reset(1,CAM_NORMAL,false,620);
    TEST("serial stop",issue("jog f 8 2000","stopped",0) && sim_time_ms() < 650);
    car_reset(1,CAM_NORMAL,false,0);
    sim_key_down_between(PORT_KEY_AUX,2260,2440);
    TEST("KEY2 during drive",issue("link 1","stopped",0) && sim_time_ms() < 2350 && sim_car_starts() == 1);
    car_reset(1,CAM_NORMAL,false,8000);
    TEST("stop in arm step suppresses restart",issue("link 2","stopped",0) && sim_car_starts() == 1);
    car_reset(1,CAM_NORMAL,false,0);
    sim_encoder_noise(1);
    TEST("link survives single count noise",issue("link 1","ok",2));
    for (int box = 1; box <= 3; ++box) {
        char cmd[20];
        snprintf(cmd,sizeof cmd,"link %d",box);
        car_reset(1,CAM_NORMAL,false,0);
        TEST("drive, park, arm twice, resume",issue(cmd,"ok",2) && sim_car_starts() == 2);
    }
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_elbow_bias_at(1117,-12);
    TEST("link elbow 1105",issue("link 1","ok",2) && sim_car_starts()==2);
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_elbow_bias_at(1117,-13);
    TEST("track elbow 1104",issue("track 1","ok",2) && sim_car_starts()==17);
    car_reset(1,CAM_NORMAL,false,0);
    TEST("16 ground stages including split forward",issue("track 1","ok",2) && sim_car_starts() == 17);
    car_reset(1,CAM_OFFSET,false,0);
    TEST("correct 24 mm before confirmation",issue("align tt 6","ok",0) &&
        fabsf(sim_true_pose().x - field_start_pose(1).x + 24) <= 5 && !sim_arm_write_count());
    car_reset(1,CAM_COURSE,false,0);
    {
        /* 真车偏离理想停车位，控制器认为自己在理想位置；圆环相机给出
           实际偏差和朝向。对准后真实位姿与程序位姿都应回到理想停车位。 */
        pose_t ideal = field_place_pose(ZONE_ROUGH,3);
        point_t shifted = robot_to_field(ideal,12.0f,-8.0f);
        pose_t actual = { shifted.x, shifted.y, wrap_pi(ideal.th + DEG2RAD(1.5f)) };
        sim_set_true_pose(actual);
        chassis_set_pose(ideal);
        bool aligned = issue("align ring 3","ok",0);
        pose_t true_end = sim_true_pose(), told_end = chassis_pose();
        bool pose_ok = dist2d(true_end.x,true_end.y,ideal.x,ideal.y) <= VISION_ALIGN_TOL_MM + 1.0f &&
                       fabsf(wrap_pi(true_end.th-ideal.th)) < DEG2RAD(1.0f);
        bool odom_ok = dist2d(told_end.x,told_end.y,true_end.x,true_end.y) < 2.0f &&
                       fabsf(wrap_pi(told_end.th-true_end.th)) < DEG2RAD(0.8f);
        printf("  camera-ring true=(%.1f,%.1f,%.1f) told=(%.1f,%.1f,%.1f)\n",
               (double)true_end.x,(double)true_end.y,(double)RAD2DEG(true_end.th),
               (double)told_end.x,(double)told_end.y,(double)RAD2DEG(told_end.th));
        TEST("camera ring feedback aligns chassis and corrects odometry",aligned && pose_ok && odom_ok);
    }
    car_reset(1,CAM_WRONG,false,0);
    TEST("wrong color",issue("align tt 2","failed",0) && !sim_car_starts());
    car_reset(1,CAM_FROZEN,false,0);
    TEST("single stale frame",issue("align tt 3","failed",0) && !sim_car_starts());
    car_reset(1,CAM_NORMAL,false,0);
    /* 码垛指令必须在合成站点示教之前测试：此时只有实测 stack low，above 未示教。 */
    TEST("stack low only does not make the full station ready", !integrated_stations_ready());
    {
        const arm_cycle_pose_t low = {{1728, 3406, 1035, 525}}, zero = {{0}};
        const arm_cycle_pose_t above = {{1728, 3200, 1000, 500}};
        const arm_cycle_pose_t wrong_yaw = {{1900, 3200, 1000, 500}};
        const int transfer[] = ARM_NEW_TRANSFER_JOINT_RAW;
        arm_cycle_plan_t p;
        TEST("stack plan rejects missing stack low and invalid box numbers",
             !arm_cycle_stack_plan(1,&zero,NULL,&p) &&
             !arm_cycle_stack_plan(0,&low,NULL,&p) && !arm_cycle_stack_plan(4,&low,NULL,&p));
        bool fallback = arm_cycle_stack_plan(1,&low,NULL,&p);
        TEST("stack low-only plan descends from folded high, never fakes an above",
             fallback && pose_is(&p.place,&low) && p.place_above.raw[0] == low.raw[0] &&
             p.place_above.raw[1] == transfer[0] && p.place_above.raw[2] == transfer[1] &&
             p.place_above.raw[3] == transfer[2] && p.gentle_box_lift && p.stack_motion &&
             p.reject_empty && p.recovery_checks);
        TEST("stack plan uses a recorded measured above and rejects a misaligned one",
             arm_cycle_stack_plan(2,&low,&above,&p) && pose_is(&p.place_above,&above) &&
             !arm_cycle_stack_plan(1,&low,&wrong_yaw,&p));
        const arm_cycle_pose_t box2_place = { ARM_CYCLE_BOX2_PLACE_RAW };
        arm_cycle_pose_t box2_folded = {{box2_place.raw[0], transfer[0], transfer[1], transfer[2]}};
        TEST("unstack plan rejects missing low/invalid box and targets box place",
             !arm_cycle_unstack_plan(1,&zero,NULL,&p) &&
             !arm_cycle_unstack_plan(0,&low,NULL,&p) && !arm_cycle_unstack_plan(4,&low,NULL,&p) &&
             arm_cycle_unstack_plan(2,&low,NULL,&p) && pose_is(&p.pick,&low) &&
             pose_is(&p.place,&box2_place) && pose_is(&p.place_above,&box2_folded) &&
             p.stack_pick_motion && p.gentle_box_lift && p.use_box_lift &&
             p.reject_empty && p.recovery_checks);
        TEST("unstack plan uses a recorded above and rejects a misaligned one",
             arm_cycle_unstack_plan(1,&low,&above,&p) && pose_is(&p.pick_above,&above) &&
             !arm_cycle_unstack_plan(1,&low,&wrong_yaw,&p));
    }
    for (unsigned box = 1; box <= 3; ++box) {
        car_reset(1,CAM_NORMAL,false,0);
        char cmd[16], label[96];
        snprintf(cmd,sizeof cmd,"stack %u",box);
        snprintf(label,sizeof label,"stack %u: test box -> stack low -> release -> folded -> home",box);
        bool ok = issue(cmd,"ok",0) && stack_sequence_ok(box) && stack_pitch_gentle_ok();
        TEST(label, ok);
    }
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_grip_contact_at(0);
    TEST("stack rejects an empty gripper at close", issue("stack 1","failed",0) &&
         !strcmp(arm_cycle_last_stage(),"close") && !stack_low_goal_seen());
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_trace_reset();
    sim_console_feed("stack 4\r\n");
    console_poll();
    bool rejected = console_execute_pending();
    sim_console_feed("stack\r\n");
    console_poll();
    rejected = console_execute_pending() && rejected;
    TEST("stack rejects an invalid box or missing argument without motion",
         rejected && sim_arm_write_count() == 0 && sim_car_starts() == 0);
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_fault(SIM_ARM_STOP,0,7000);
    TEST("stack emergency stop holds material and never reaches the stack low",
         issue("stack 1","stopped",0) && !stack_low_goal_seen() &&
         arm_last_goal_grip() == GRIP_RAW_CLOSE);
    for (unsigned box = 1; box <= 3; ++box) {
        car_reset(1,CAM_NORMAL,false,0);
        char cmd[16], label[96];
        snprintf(cmd,sizeof cmd,"unstack %u",box);
        snprintf(label,sizeof label,"unstack %u: stack low -> box place -> release -> home, no ground pick",box);
        bool ok = issue(cmd,"ok",0) && unstack_sequence_ok(box) && unstack_pitch_ok();
        TEST(label, ok);
    }
    /* 复现实车带料合爪：目标900、实际887、负载225（以及890/180）。 */
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 13);
    TEST("stack accepts loaded close at 887/load 225",
         issue("stack 2","ok",0) && stack_sequence_ok(2) && stack_pitch_gentle_ok());
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 10);
    TEST("unstack accepts loaded close at 890/load 180",
         issue("unstack 2","ok",0) && unstack_sequence_ok(2) && unstack_pitch_ok());
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_grip_contact_at(0);
    TEST("unstack rejects an empty stack pick at close", issue("unstack 1","failed",0) &&
         !strcmp(arm_cycle_last_stage(),"close") && !box_place_goal_seen(1));
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_trace_reset();
    sim_console_feed("unstack 4\r\n");
    console_poll();
    rejected = console_execute_pending();
    sim_console_feed("unstack\r\n");
    console_poll();
    rejected = console_execute_pending() && rejected;
    TEST("unstack rejects an invalid box or missing argument without motion",
         rejected && sim_arm_write_count() == 0 && sim_car_starts() == 0);
    car_reset(1,CAM_NORMAL,false,0);
    sim_arm_fault(SIM_ARM_STOP,0,7000);
    TEST("unstack emergency stop holds material and never reaches the box",
         issue("unstack 1","stopped",0) && !box_place_goal_seen(1) &&
         arm_last_goal_grip() == GRIP_RAW_CLOSE);
    car_reset(1,CAM_NORMAL,false,0);
    /* Teach synthetic stations through the normal console. These coordinates
       exist only in this PC test process, never in firmware. */
    const char *sites[] = {"tt","rough","stash","stack"};
    for (int k=0; k<4; ++k) for (int above=0; above<2; ++above) {
        arm_cycle_plan_t p = arm_calibrated_home_plan();
        p.pick_above = (arm_cycle_pose_t){{1757, above?3110:3470-k*30, above?1250:1350-k*20,410+k*10}};
        sim_arm_fixture(&p,false);
        char cmd[40];
        snprintf(cmd,sizeof cmd,"teach %s %s\n",sites[k],above?"above":"low");
        sim_console_feed(cmd);
        console_poll();
        if (!console_execute_pending()) ++failed;
    }
    TEST("teach is read only",!sim_arm_write_count() && !sim_car_starts());
    car_reset(1,CAM_OFFSET,false,0);
    TEST("OpenMV ping response",issue("camera ping","ok",0) && !sim_arm_write_count());
    car_reset(1,CAM_NORMAL,false,0);
    TEST("missing camera blocks calibrated course",issue("rehearse 1","failed",0) &&
         !sim_arm_write_count() && !sim_car_starts());
    car_reset(1,CAM_OFFSET,false,0);
    sim_arm_grip_contact_at(0);
    TEST("zero-effort empty close blocks field transfer",issue("station tt take 1 3","failed",0) &&
         !strcmp(arm_cycle_last_stage(),"close"));
    car_reset(1,CAM_OFFSET,false,0);
    TEST("single camera-guided station transfer",issue("station tt take 1 3","ok",1));
    for (int zone=1; zone<=2; ++zone) {
        car_reset(zone,CAM_COURSE,false,0);
        char cmd[16];
        snprintf(cmd,sizeof cmd,"race %d",zone);
        unsigned legs;
        {
            bool ok = issue(cmd,"ok",24);
            integrated_result(&legs);
            sim_report_t timed_report;
            sim_report(&timed_report,0,0);
            TEST("competition deadline on taught five-axis route",ok && timed_report.in_start_zone && legs == 24 &&
                 sim_time_ms() <= 180000 && dist2d(sim_true_pose().x,sim_true_pose().y,
                 field_start_pose(zone).x,field_start_pose(zone).y) < 15);
        }
        car_reset(zone,CAM_COURSE,false,0);
        snprintf(cmd,sizeof cmd,"rehearse %d",zone);
        {
            TEST("full rehearsal: 24 transfers and return",issue(cmd,"ok",24) &&
                 dist2d(sim_true_pose().x,sim_true_pose().y,field_start_pose(zone).x,field_start_pose(zone).y) < 15);
        }
        sim_report_t sr;
        sim_report(&sr,0,0);
        printf("  course: lane=%d QR=%d inside=%d\n",sr.lane_violations,sr.qr_before_end,sr.in_start_zone);
        TEST("QR, lane and start box",sr.qr_before_end && !sr.lane_violations && sr.in_start_zone);
        int prev = GRIP_RAW_OPEN, changes = 0, grip;
        arm_cycle_pose_t pose;
        for (unsigned j=0; sim_arm_goal(j,&pose,&grip); ++j) {
            if (grip == prev) continue;
            if (grip == GRIP_RAW_OPEN || grip == GRIP_RAW_CLOSE) {
                ++changes;
                prev = grip;
            }
        }
        TEST("24 closes and 24 releases",changes == 48 && prev == GRIP_RAW_OPEN);
    }
    car_reset(2,CAM_COURSE,false,0);
    sim_keys_reset();
    sim_key_down_between(PORT_KEY_WKUP,20,80);
    sim_key_down_between(PORT_KEY_START,200,300);
    sys_set_abort(false);
    sys_wait_ms(90);
    console_poll_arm_buttons();              /* WK_UP: select start zone 2 */
    sys_wait_ms(160);
    console_poll_arm_buttons();              /* KEY0: one-key competition start */
    {
        unsigned legs = 0;
        const char *res = integrated_result(&legs);
        sim_report_t key_report;
        sim_report(&key_report,0,0);
        printf("  key race -> %s, legs=%u\n",res,legs);
        TEST("WK_UP picks zone and KEY0 starts full race",
             !strcmp(res,"ok") && legs==24 && key_report.in_start_zone &&
             !key_report.lane_violations && sim_time_ms()<=180000);
    }
    car_reset(1,CAM_COURSE,false,0);
    sim_set_ring_number(0);
    {
        bool ok = issue("rehearse 1","ok",24);
        printf("  vision modes mask=0x%X\n",sim_vision_modes_seen());
        TEST("course accepts ring frames without number and uses stack mode5",
             ok && (sim_vision_modes_seen() & (1u << VMODE_STACK)));
    }
    car_reset(1,CAM_COURSE,false,0);
    sim_set_qr_board_y(1440.0f);
    TEST("moves along board to find offset QR",issue("rehearse 1","ok",24));
    car_reset(1,CAM_COURSE,false,0);
    sim_tt_delay(30); /* Three seconds of empty frames on each target change */
    bool delayed = issue("race 1","time",-1);
    unsigned ran;
    integrated_result(&ran);
    sim_report_t delayed_report;
    sim_report(&delayed_report,0,0);
    TEST("late turntable still returns before deadline", delayed && ran < 24 && ran > 0 &&
         delayed_report.in_start_zone && sim_time_ms() <= 180000);
    car_reset(1,CAM_COURSE,false,0);
    sim_tt_delay(240);
    TEST("missing target: no pickup after alignment expires",issue("race 1","failed",0));
    #undef TEST
    return failed;
}

static int run_arm_sequence_tests(bool preview)
{
    const sim_cfg_t cfg = { .verbose = preview, .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    const arm_cycle_plan_t home = arm_calibrated_home_plan();
    static const char *const cmds[] = {
        "start", "start 132", "start 213", "start 231", "start 312", "start 321",
        "start 112", "start 1234", "start 12", "start 123 extra", "start\r\nstop",
        "start", "start", "start", "start"
    };
    int failed = 0;
    for (unsigned k = 0; k < (preview ? 1u : sizeof cmds / sizeof cmds[0]); ++k) {
        sim_init(&cfg);
        sim_keys_reset();
        if (k == 11) sim_key_down_between(PORT_KEY_AUX, 1400, 1700);
        sys_init();
        sys_set_abort(false);
        sim_arm_fixture(&home, false);
        sim_arm_grip_contact_at(GRIP_RAW_CLOSE - 35);
        if (k == 12) sim_arm_fault(SIM_ARM_OFFLINE, SERVO_ID_ELBOW, 0);
        if (k >= 13) sim_arm_elbow_bias_at(1117, k == 13 ? -16 : -24);
        sim_console_feed(cmds[k]);
        sim_console_feed("\r\n");
        console_poll();
        bool ran = console_execute_pending();
        bool ok = !console_execute_pending();
        unsigned closed = 0, opened = 0;
        int grip, last = GRIP_RAW_OPEN;
        arm_cycle_pose_t pose;
        const char *order = k >= 1 && k <= 5 ? cmds[k]+6 : "123";
        for (unsigned i = 0; sim_arm_goal(i, &pose, &grip); ++i) {
            bool close = grip == GRIP_RAW_CLOSE && last != grip;
            bool open = grip == GRIP_RAW_OPEN && last != grip;
            last = grip;
            if (!close && !open) continue;
            unsigned leg = close ? closed++ : opened++;
            if (leg >= 6) { ok = false; break; }
            arm_cycle_plan_t plan;
            arm_cycle_configured_box_plan(order[leg/2]-'0', leg%2, &plan);
            const arm_cycle_pose_t *want = close ? &plan.pick : &plan.place;
            for (int j=0; j<4; ++j) ok &= pose.raw[j] == want->raw[j];
        }
        if (k < 6 || k == 13)
            ok &= ran && closed == 6 && opened == 6 && cycle_pose_reached(&home.pick_above, home.grip_open, false);
        else if (k == 11) ok &= sys_aborted() && sys_now() < 1700 && !opened;
        else if (k == 14) ok &= closed == 1 && !opened;
        else ok &= sim_arm_write_count() == 0;
        printf("%s sequence case %u: close=%u open=%u time=%lu ms\n",
               ok ? "PASS" : "FAIL", k, closed, opened, (unsigned long)sys_now());
        if (!ok) ++failed;
    }
    sim_keys_reset();
    return failed ? 1 : 0;
}
#endif

static unsigned run_arm_free_all_tests(void)
{
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    static const servo_t servos[] = {
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_YAW },
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_SHOULDER },
        { PORT_UART_SERVO_ST, SERVO_STS, SERVO_ID_ELBOW },
        { PORT_UART_GRIP, SERVO_SCS, SERVO_ID_GRIP },
        { PORT_UART_PITCH, SERVO_SCS, SERVO_ID_PITCH },
    };
    unsigned failed = 0;
    for (int offline = 0; offline < 2; offline++) {
        sim_init(&cfg);
        sys_init();
        sys_set_abort(false);
        arm_cycle_plan_t start = arm_cycle_configured_plan(true);
        sim_arm_fixture(&start, false);
        bool pass = true;
        for (unsigned j = 0; j < sizeof servos / sizeof servos[0]; j++)
            pass &= servo_torque(&servos[j], true) == 0;
        if (offline) sim_arm_fault(SIM_ARM_OFFLINE, SERVO_ID_ELBOW, sim_time_ms());
        sim_console_feed("sfree all\r\n");
        console_poll();
        pass &= console_execute_pending();
        sim_arm_fault(SIM_ARM_NORMAL, 0, sim_time_ms());
        for (unsigned j = 0; j < sizeof servos / sizeof servos[0]; j++) {
            uint8_t torque = 255;
            pass &= servo_read_byte(&servos[j], SREG_TORQUE, &torque) == 0 &&
                    torque == (offline && servos[j].id == SERVO_ID_ELBOW ? 1 : 0);
        }
        printf("%s sfree all (%s)\n", pass ? "PASS" : "FAIL", offline ? "one axis offline" : "all online");
        if (!pass) failed++;
    }
    return failed;
}

static int run_manual_move_tests(void)
{
    const sim_cfg_t cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    const arm_cycle_plan_t plan = arm_cycle_configured_plan(true);
    const arm_cycle_pose_t end = { { 199, 1749, 2180, 800 } };
    const int ids[] = { SERVO_ID_YAW, SERVO_ID_SHOULDER, SERVO_ID_ELBOW, SERVO_ID_PITCH, SERVO_ID_GRIP };
    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    bool pass = true;
    for (int i = 0; i < ARM_CYCLE_SERVOS; i++) {
        int desired = i < ARM_CYCLE_AXES ? end.raw[i] : GRIP_RAW_CLOSE;
        int actual;
        pass &= arm_manual_move((uint8_t)ids[i], desired, &actual) == ARM_CYCLE_OK && actual == desired;
    }
    pass &= cycle_at_pose(&end, GRIP_RAW_CLOSE);
    int writes = 0, target;
    arm_cycle_pose_t before;
    while (sim_arm_yaw_command((unsigned)writes, &target, &before)) {
        pass &= abs(target - before.raw[0]) <= ARM_CYCLE_YAW_COMMAND_SPAN + 2;
        writes++;
    }
    pass &= writes >= 2 && writes <= 4;
    printf("%s continuous manual targets for all five servos (%d yaw writes)\n", pass ? "PASS" : "FAIL", writes);
    int failed = pass ? 0 : 1;

    sim_init(&cfg);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&plan, false);
    int actual;
    pass = arm_manual_move(SERVO_ID_PITCH, 1004, &actual) == ARM_CYCLE_LIMIT && sim_arm_write_count() == 0;
    printf("%s manual move declines a target past the physical servo limit\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_arm_fault(SIM_ARM_STOP, 0, 160);
    pass = arm_manual_move(SERVO_ID_YAW, end.raw[0], &actual) == ARM_CYCLE_STOPPED &&
           actual > end.raw[0] && actual < plan.pick_above.raw[0];
    pass &= sim_arm_yaw_command(1, &target, &before) && target == actual &&
            !sim_arm_yaw_command(2, &target, &before);
    printf("%s stopping a continuous manual move holds at the measured position\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;
    return failed;
}

static int run_arm_cycle_tests(void)
{
    /* 仅测试程序，姿态由旧模型构造；绝不写入实机标定参数。 */
    arm_cycle_plan_t p = {
        .min = { 0, 0, 0, 20, 20 }, .max = { 4095, 4095, 4095, 1003, 1003 },
        .grip_open = GRIP_RAW_OPEN, .grip_dry_close = 800, .grip_loaded_close = GRIP_RAW_CLOSE,
        .grip_contact_min = GRIP_RAW_CLOSE - 45, .grip_contact_max = GRIP_RAW_CLOSE - 35
    };
    if (!cycle_pose((vec3_t){220, -10, 125}, 600, &p.pick_above) ||
        !cycle_pose((vec3_t){220, -10, MAT_GRIP_FROM_BASE_MM}, 630, &p.pick) ||
        !cycle_pose((vec3_t){200, 85, 125}, 575, &p.place_above) ||
        !cycle_pose((vec3_t){200, 85, MAT_GRIP_FROM_BASE_MM}, 605, &p.place)) {
        puts("FAIL arm-cycle: fixture poses outside simulated workspace");
        return 1;
    }
    const struct {
        const char *name;
        sim_arm_fault_t fault;
        uint8_t id;
        uint32_t at;
        arm_cycle_result_t expected;
    } cases[] = {
        { "dry",            SIM_ARM_NORMAL, 0, 0, ARM_CYCLE_OK },
        { "loaded",         SIM_ARM_NORMAL, 0, 0, ARM_CYCLE_OK },
        { "no object",      SIM_ARM_NORMAL, 0, 0, ARM_CYCLE_NO_CONTACT },
        { "offline before", SIM_ARM_OFFLINE, SERVO_ID_PITCH, 0, ARM_CYCLE_IO },
        { "offline during", SIM_ARM_OFFLINE, SERVO_ID_PITCH, 120, ARM_CYCLE_IO },
        { "stalled pitch",  SIM_ARM_STALL, SERVO_ID_PITCH, 0, ARM_CYCLE_TIMEOUT },
        { "serial stop",    SIM_ARM_STOP, 0, 120, ARM_CYCLE_STOPPED },
        { "wrong start",    SIM_ARM_NORMAL, 0, 0, ARM_CYCLE_BAD_START },
        { "bad waypoint",   SIM_ARM_NORMAL, 0, 0, ARM_CYCLE_BAD_PLAN },
        { "SC travel limit",SIM_ARM_NORMAL, 0, 0, ARM_CYCLE_LIMIT },
        { "grip overload",  SIM_ARM_OVERLOAD, SERVO_ID_GRIP, 1700, ARM_CYCLE_GRIP_LOAD },
    };
    unsigned failed = 0;
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        const sim_cfg_t c = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
        bool dry = i == 0, material = i != 0 && i != 2;
        sim_init(&c);
        sys_init();
        sys_set_abort(false);  /* sys_init 不清除上一场已触发的停止状态 */
        sim_arm_fixture(&p, material);
        sim_arm_fault(cases[i].fault, cases[i].id, cases[i].at);
        arm_cycle_plan_t plan = p;
        if (i == 7) plan.pick_above.raw[3] += 20;
        if (i == 8) plan.place.raw[3] = GROUND_TEACH_PITCH_RAW;
        if (i == 9) plan.max[3] = 1023;

        arm_cycle_result_t actual = arm_cycle_run(&plan, dry);
        bool placed = sim_arm_placed(&p.place);
        bool pass = actual == cases[i].expected && placed == (i == 1);
        if (cases[i].expected == ARM_CYCLE_OK) pass &= cycle_at_end(&p);
        if (i == 3 || (i >= 7 && i <= 9)) pass &= sim_arm_write_count() == 0;
        if (!pass) failed++;
        printf("%s %-15s result=%d elapsed=%ums writes=%u placed=%d\n",
               pass ? "PASS" : "FAIL", cases[i].name, (int)actual, (unsigned)sim_time_ms(),
               sim_arm_write_count(), (int)placed);
    }
    failed += run_arm_transfer_tests();
    failed += (unsigned)run_arm_demo_tests(false);
    const sim_cfg_t home_cfg = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    for (int manual = 0; manual <= 1; ++manual) {
        for (int i = 0; i <= 14; ++i) {
            arm_cycle_plan_t home = arm_calibrated_home_plan(), start = home;
            if (i == 8) start.pick_above = (arm_cycle_pose_t){ ARM_CYCLE_GROUND_RAW };
            else if (i == 9) start.pick_above = (arm_cycle_pose_t){{1731, 3758, 1531, 490}};
            else if (i == 10) {
                arm_cycle_pose_t above = { ARM_NEW_PICK_ABOVE_RAW };
                above.raw[0] = (arm_cycle_pose_t){ ARM_CYCLE_GROUND_RAW }.raw[0];
                start.pick_above = above;
            }
            else if (i >= 11) {
                const int headings[] = {1731,731,225,3777};
                start.pick_above = (arm_cycle_pose_t){{headings[i-11],2496,1117,348}};
            }
            else if (i) {
                arm_cycle_plan_t box;
                arm_cycle_configured_box_plan(i == 7 ? 3 : (i - 1) % 3 + 1, false, &box);
                start.pick_above = i <= 3 ? box.place_above : box.place;
                if (i == 7) start.pick_above = (arm_cycle_pose_t){{3775,2517,699,333}};
            }
            sim_init(&home_cfg);
            sys_init();
            sys_set_abort(false);
            sim_arm_fixture(&start, false);
            arm_cycle_result_t rc = manual ? arm_cycle_home_key(&home) : arm_cycle_demo_home(&home);
            const arm_cycle_pose_t want = { ARM_HOME_RAW };
            /* 2号盒放置点已与夹取点分开，不再属于旧自动归位路线；
               上电时应安全拒绝，手动 KEY1 归位仍须成功。 */
            const bool distinct_box2_place = !manual && i == 5;
            bool ok = distinct_box2_place ?
                (rc == ARM_CYCLE_BAD_START && sim_arm_write_count() == 0) :
                (rc == ARM_CYCLE_OK && cycle_pose_reached(&want, home.grip_open, false));
            int target;
            arm_cycle_pose_t before;
            if (!distinct_box2_place) {
                for (unsigned k = 0; sim_arm_yaw_command(k, &target, &before); ++k) {
                    if (abs(target - before.raw[0]) <= 8) continue;
                    for (int j = 1; j < ARM_CYCLE_AXES; ++j)
                        ok &= abs(before.raw[j] - home.transfer_joint[j - 1]) <= 8;
                }
            }
            printf("%s calibrated home %s case %d result %d\n", ok ? "PASS" : "FAIL",
                   manual ? "manual" : "boot", i, rc);
            if (!ok) failed++;
        }
    }
    failed += run_arm_box_tests(false);
    failed += run_arm_box_tests(true);
    failed += run_ground_repick_tests();
    failed += (unsigned)run_manual_move_tests();
    failed += run_arm_free_all_tests();
    printf("arm-cycle: %u failed\n", failed);
    return failed ? 1 : 0;
}

static int run_vision_link_tests(void)
{
    const struct {
        const char *name, *wire;
        unsigned age;
        bool previous, mode_reset;
        tt_pick_result_t expected;
        int x, y;
    } cases[] = {
        { "no frame",       "", 0, false, false, TT_PICK_NO_FRAME, 0, 0 },
        { "center",         "$TT,1,1,0,0\n", 0, false, false, TT_PICK_READY, 197, -45 },
        { "left 20 mm",     "$TT,1,1,0,20\r\n", 300, false, false, TT_PICK_READY, 197, -25 },
        { "right 20 mm",    "$TT,1,1,0,-20\n", 0, false, false, TT_PICK_READY, 197, -65 },
        { "forward 20 mm",  "$TT,1,1,20,0\n", 0, false, false, TT_PICK_READY, 217, -45 },
        { "camera checksum","$TT,1,1,0,0*00\n", 0, false, false, TT_PICK_READY, 197, -45 },
        { "no object",      "$TT,0,0,0,0\n", 0, true, false, TT_PICK_NO_TARGET, 0, 0 },
        { "moving",         "$TT,1,0,0,0\n", 0, true, false, TT_PICK_UNSTABLE, 0, 0 },
        { "wrong color",    "$TT,2,1,0,0\n", 0, true, false, TT_PICK_WRONG_COLOR, 0, 0 },
        { "stale",          "$TT,1,1,0,0\n", 301, false, false, TT_PICK_STALE, 0, 0 },
        { "bad numeric",    "$TT,1,1,left,0\n", 0, true, false, TT_PICK_BAD_FRAME, 0, 0 },
        { "nonfinite",      "$TT,1,1,nan,0\n", 0, true, false, TT_PICK_BAD_FRAME, 0, 0 },
        { "missing field",  "$TT,1,1,,0\n", 0, true, false, TT_PICK_BAD_FRAME, 0, 0 },
        { "bad checksum",   "$TT,1,1,0,0*01\n", 0, true, false, TT_PICK_BAD_FRAME, 0, 0 },
        { "oversize",       "$TT,1,1,01234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890$TT,1,1,0,0\n",
          0, true, false, TT_PICK_BAD_FRAME, 0, 0 },
        { "offset limit",   "$TT,1,1,60,60\n", 0, false, false, TT_PICK_OFFSET_LIMIT, 0, 0 },
        { "unreachable",    "$TT,1,1,0,-70\n", 0, false, false, TT_PICK_UNREACHABLE, 0, 0 },
        { "mode reset",     "$TT,1,1,0,0\n", 0, true, true, TT_PICK_NO_FRAME, 0, 0 },
    };
    const sim_cfg_t c = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    unsigned failed = 0;
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        sim_init(&c);
        sys_init();
        sys_set_abort(false);
        vision_init();
        vision_set_mode(VMODE_TURNTABLE);
        if (cases[i].previous) {
            sim_vision_feed("$TT,1,1,0,0\n");
            vision_poll();
        }
        sim_vision_feed(cases[i].wire);
        if (cases[i].mode_reset) vision_set_mode(VMODE_TURNTABLE);
        vision_poll();
        /* 推进模拟时钟，不从场景自动取得新的串口帧。 */
        for (unsigned ms = 0; ms < cases[i].age; ms++) sim_step_1ms();
        tt_pick_plan_t p;
        tt_pick_result_t actual = mission_plan_turntable_pick(1, &p);
        bool pass = actual == cases[i].expected && sim_arm_write_count() == 0;
        if (actual == TT_PICK_READY) {
            pass &= fabsf(p.base.x - cases[i].x) < 0.05f &&
                    fabsf(p.base.y - cases[i].y) < 0.05f &&
                    fabsf(p.base.z - TURNTABLE_TOP_Z_MM) < 0.05f;
            printf("%s %-16s target=(%.0f,%.0f,%.0f) mm\n",
                   pass ? "PASS" : "FAIL", cases[i].name, p.base.x, p.base.y, p.base.z);
        } else {
            pass &= p.base.x == 0.0f && p.base.y == 0.0f && p.base.z == 0.0f;
            printf("%s %-16s blocked (code=%d expected=%d)\n",
                   pass ? "PASS" : "FAIL", cases[i].name, (int)actual, (int)cases[i].expected);
        }
        if (!pass) failed++;
    }
    printf("vision-link: %u/%u passed\n", (unsigned)(sizeof cases / sizeof cases[0]) - failed,
           (unsigned)(sizeof cases / sizeof cases[0]));
    return failed ? 1 : 0;
}

#if SERVO_TEST_MODE
static int run_arm_button_tests(void)
{
    const arm_cycle_plan_t p = arm_cycle_configured_plan(true);
    const sim_cfg_t c = { .seed = 1, .start_zone = 1, .task = "156+123+516+231" };
    unsigned failed = 0;

    sim_init(&c);
    sim_keys_reset();
    sim_key_down_between(PORT_KEY_START, 0, 80);      /* 上电时按住 */
    sim_key_down_between(PORT_KEY_START, 125, 240);   /* 一次点按 */
    sim_key_down_between(PORT_KEY_START, 320, 60000); /* 演示中又按住 */
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&p, false);
    sys_wait_ms(55);
    console_poll_arm_buttons();
    bool pass = sim_arm_write_count() == 0;
    printf("%s KEY0 held at boot stays idle\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;
    sys_wait_ms(120);
    console_poll_arm_buttons();
    unsigned writes = sim_arm_write_count();
    pass = writes > 0 && cycle_pose_reached(&p.place_above, p.grip_open, true);
    printf("%s new KEY0 press runs full demo\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;
    sys_wait_ms(50);
    console_poll_arm_buttons();
    pass = writes > 0 && sim_arm_write_count() == writes;
    printf("%s KEY0 held during demo does not queue a second run\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&c);
    sim_keys_reset();
    sim_key_down_between(PORT_KEY_START, 10, 110);
    sim_key_down_between(PORT_KEY_AUX, 420, 550);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&p, false);
    sys_wait_ms(55);
    console_poll_arm_buttons();
    pass = sys_aborted() && sim_arm_write_count() > 0 && sys_now() < 700 &&
           !cycle_at_pose(&p.pick_above, p.grip_open);
    printf("%s KEY2 interrupts a moving demo\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&c);
    sim_keys_reset();
    sim_key_down_between(PORT_KEY_START, 10, 110);
    sim_key_down_between(PORT_KEY_AUX, 4500, 4650);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&p, false);
    sys_wait_ms(55);
    console_poll_arm_buttons();
    const servo_t grip = { PORT_UART_GRIP, SERVO_SCS, SERVO_ID_GRIP };
    uint8_t torque = 0;
    pass = sys_aborted() && strncmp(arm_cycle_last_stage(), "transfer", 8) == 0 &&
           servo_read_byte(&grip, SREG_TORQUE, &torque) == 0 && torque == 1;
    printf("%s KEY2 stops transfer while the gripper keeps holding\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&c);
    sim_keys_reset();
    sim_key_down_between(PORT_KEY_START, 10, 110);
    sim_key_down_between(PORT_KEY_AUX, 0, 150);
    sys_init();
    sys_set_abort(false);
    sim_arm_fixture(&p, false);
    sys_wait_ms(55);
    console_poll_arm_buttons();
    sys_wait_ms(150);
    console_poll_arm_buttons();
    pass = sim_arm_write_count() == 0;
    printf("%s KEY2 held inhibits KEY0 and releasing it does not start\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;

    sim_init(&c);
    sim_keys_reset();
    sim_key_down_between(PORT_KEY_ZONE, 10, 110);
    sys_init();
    sys_set_abort(false);
    arm_cycle_plan_t off_route = p;
    off_route.pick_above = (arm_cycle_pose_t){ {2790, 2100, 2480, 760} };
    off_route.grip_open = 772;
    sim_arm_fixture(&off_route, false);
    sys_wait_ms(55);
    console_poll_arm_buttons();
    const arm_cycle_pose_t key_home = { ARM_HOME_RAW };
    pass = sim_arm_write_count() > 0 && cycle_at_pose(&key_home, 772);
    printf("%s KEY1 homes off-route without running a pick cycle\n", pass ? "PASS" : "FAIL");
    if (!pass) failed++;
    sim_keys_reset();
    return failed ? 1 : 0;
}
#endif

static int sim_main_body(int argc, char **argv)
{
#if SERVO_TEST_MODE
    if (argc > 1 && strcmp(argv[1], "--integrated") == 0) return run_car_tests() ? 1 : 0;
    if (argc > 1 && strcmp(argv[1], "--arm-sequence") == 0) return run_arm_sequence_tests(false);
    if (argc > 1 && strcmp(argv[1], "--arm-start") == 0) return run_arm_sequence_tests(true);
    if (argc > 1 && strcmp(argv[1], "--arm-buttons") == 0) return run_arm_button_tests();
#endif
    if (argc > 1 && strcmp(argv[1], "--arm-demo") == 0) return run_arm_demo_tests(true) ? 1 : 0;
    if (argc > 1 && strcmp(argv[1], "--arm-cycle") == 0) return run_arm_cycle_tests();
    if (argc > 1 && strcmp(argv[1], "--vision-link") == 0) return run_vision_link_tests();
    int rc;
    if (argc > 2 && strcmp(argv[1], "--obs") == 0) return obs_stats(atoi(argv[2]));
    if (argc > 1 && strcmp(argv[1], "--batch") == 0) {
        static const char *TASKS[] = { "156+123+516+231", "134+123+431+231", "256+312+625+213", "421+321+142+132", "365+231+653+312" };
        int fails = 0, n = 0, total = 0, sc;
        for (unsigned t = 0; t < sizeof TASKS / sizeof TASKS[0]; t++)
            for (int z = 1; z <= 2; z++)
                for (unsigned seed = 1; seed <= 2; seed++) {
                    fails += run_one(TASKS[t], z, seed + t * 7, 0.0f, 0.0f, false, true, false, 0, 0, &sc); n++; total += sc;
                }
        printf("共 %d 场（理想标定，没有障碍物），未达标（超时/压线/未回区）%d 场，平均约 %d 分\n", n, fails, total / n);
        printf("---- 理想标定 + 随机障碍物（每场 1~3 个，摆法各不相同） ----\n");
        int fo = 0, no = 0, to = 0;
        for (unsigned t = 0; t < sizeof TASKS / sizeof TASKS[0]; t++)
            for (int z = 1; z <= 2; z++)
                for (unsigned k = 0; k < 2; k++) {
                    fo += run_one(TASKS[t], z, 1 + t * 7 + k, 0.0f, 0.0f, false, true, false, -1, 100 + t * 10 + (unsigned)z * 3 + k, &sc); no++; to += sc;
                }
        printf("障碍物组 %d 场，未达标（超时/压线/未回区/撞障碍物）%d 场，平均约 %d 分\n", no, fo, to / no);
        int f2 = 0, n2 = 0, t2 = 0;
        printf("---- 轮子打滑 2%% + 随机噪声，没有陀螺仪 ----\n");
        for (int z = 1; z <= 2; z++) { f2 += run_one(TASKS[0], z, 11, 0.02f, 0.02f, false, true, false, 0, 0, &sc); }
        printf("---- 轮子打滑 2%% / 5%% + 随机噪声，装了陀螺仪 ----\n");
        for (int z = 1; z <= 2; z++) for (unsigned seed = 11; seed <= 13; seed++) { f2 += run_one(TASKS[0], z, seed, 0.02f, 0.02f, false, true, true, -1, 0, &sc); n2++; t2 += sc; }
        for (int z = 1; z <= 2; z++) for (unsigned seed = 14; seed <= 15; seed++) { f2 += run_one(TASKS[2], z, seed, 0.05f, 0.03f, false, true, true, -1, 0, &sc); n2++; t2 += sc; }
        printf("---- 打滑 2%% + 陀螺仪，但相机看不到圆环（只靠里程计放置） ----\n");
        for (int z = 1; z <= 2; z++) { f2 += run_one(TASKS[1], z, 21, 0.02f, 0.02f, false, false, true, -1, 0, &sc); }
        printf("陀螺仪组 %d 场，平均约 %d 分；以上打滑测试中未达标 %d 场\n", n2, n2 ? t2 / n2 : 0, f2);
        return 0;
    }
#ifdef _WIN32
    /* 直接双击 sim.exe 时：它是上次编译出来的，不含之后改的代码。
       所以改为自动启动"编译并运行仿真.bat"：先重新编译，再运行。 */
    if (argc <= 1) {
        wchar_t dir[MAX_PATH];
        DWORD n = GetModuleFileNameW(NULL, dir, MAX_PATH);
        while (n > 0 && dir[n - 1] != L'\\') n--;
        dir[n] = 0;
        printf("正在启动“编译并运行仿真.bat”：先把你最新改的代码重新编译，再运行仿真……\n");
        ShellExecuteW(NULL, L"open", L"编译并运行仿真.bat", NULL, dir, SW_SHOWNORMAL);
        return 0;
    }
#endif
    /* --from-bat：由"编译并运行仿真.bat"刚编译完后启动，交互输入任务码 */
    if (argc > 1 && strcmp(argv[1], "--from-bat") == 0) { argc = 1; }

    char task[64] = "156+123+516+231";
    int zone = 1;
    float slip = 0.0f;
    bool imu = false, interactive = (argc <= 1);
    if (argc > 1) snprintf(task, sizeof task, "%s", argv[1]);
    if (argc > 2) zone = atoi(argv[2]);
    if (argc > 3) slip = (float)atof(argv[3]) / 100.0f;      /* 第3个参数：打滑百分比 */
    if (argc > 4) imu = atoi(argv[4]) != 0;                   /* 第4个参数：1=装陀螺仪 */
    /* 第5个参数：障碍物。不写 = 随机摆（每次不同）；0 = 不放；其他数字 = 复现那个编号的摆法 */
    int n_obs = -1;
    unsigned obs_seed = (unsigned)time(NULL) % 9000u + 1000u;
    if (argc > 5) { obs_seed = (unsigned)strtoul(argv[5], NULL, 10); if (obs_seed == 0) n_obs = 0; }
    unsigned seed = 1;                                         /* 第6个参数：随机种子（转盘方向、物料顺序） */
    if (argc > 6) seed = (unsigned)strtoul(argv[6], NULL, 10);

    if (interactive) {
        printf("==== 智能搬运小车 电脑仿真 ====\n");
        printf("这个程序把单片机上的比赛程序原样放在电脑上运行，模拟场地、电机、舵机、转盘和摄像头。\n\n");
        for (;;) {
            char line[64];
            printf("请输入任务码（直接回车 = %s）：", task);
            fflush(stdout);
            if (!fgets(line, sizeof line, stdin)) break;
            line[strcspn(line, "\r\n")] = 0;
            if (line[0]) snprintf(task, sizeof task, "%s", line);
            task_t tt; const char *err;
            if (task_parse(task, &tt, &err)) break;
            printf("  任务码不对：%s。格式例如 156+123+516+231\n", err);
            snprintf(task, sizeof task, "156+123+516+231");
        }
        {
            char line[16];
            printf("请输入出发启停区 1 或 2（直接回车 = 1）：");
            fflush(stdout);
            if (fgets(line, sizeof line, stdin) && (line[0] == '2')) zone = 2;
        }
        {
            char line[32];
            printf("障碍物：直接回车 = 随机摆 1~3 个（每次不同）；输入 0 = 不放；输入编号 = 复现上次那一场的摆法：");
            fflush(stdout);
            if (fgets(line, sizeof line, stdin) && line[0] >= '0' && line[0] <= '9') {
                obs_seed = (unsigned)strtoul(line, NULL, 10);
                if (obs_seed == 0) n_obs = 0;
            }
        }
        printf("\n开始仿真（约 1~2 秒）……\n\n");
    }
    if (zone != 2) zone = 1;

    int sc;
    rc = run_one(task, zone, seed, slip, slip > 0 ? 0.02f : 0.0f, true, true, imu, n_obs, obs_seed, &sc);

    char path[128], jpath[128];
    snprintf(path, sizeof path, "replay_%s_zone%d.html", task, zone);
    snprintf(jpath, sizeof jpath, "replay_%s_zone%d.js", task, zone);
    bool ok2d = sim_write_replay(path, g_summary, g_result) == 0;
    bool ok3d = sim_write_replay_js(jpath, g_summary, g_result) == 0 &&
                sim_write_replay_js("replay_latest.js", g_summary, g_result) == 0;
    if (ok2d) printf("\n已生成二维回放：%s（用浏览器打开即可看动画）\n", path);
    if (ok3d) printf("已生成三维回放数据：replay_latest.js（用“三维仿真回放.html”查看；另存一份 %s）\n", jpath);
    if (!ok2d || !ok3d) printf("\n回放文件写入失败（文件夹是否只读？）\n");
#ifdef _WIN32
    if (interactive) {
        /* 有三维回放页就打开三维的，没有就打开二维的 */
        if (ok3d && GetFileAttributesW(L"三维仿真回放.html") != INVALID_FILE_ATTRIBUTES)
            ShellExecuteW(NULL, L"open", L"三维仿真回放.html", NULL, NULL, SW_SHOWNORMAL);
        else if (ok2d)
            ShellExecuteA(NULL, "open", path, NULL, NULL, SW_SHOWNORMAL);
    }
#endif
    if (interactive) {
        printf("\n按回车键退出……");
        fflush(stdout);
        getchar();
    }
    return rc;
}
