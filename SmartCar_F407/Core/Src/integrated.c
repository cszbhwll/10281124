/* Unified F407. Only the drive windows feed wheel commands. The arm runs
 * synchronously, after a zero command AND a stationary encoder window. */
#include "integrated.h"
#if SERVO_TEST_MODE
#include "arm.h"
#include "chassis.h"
#include "display.h"
#include "field.h"
#include "motor_drv.h"
#include "nav.h"
#include "obstacle.h"
#include "port.h"
#include "stations.h"
#include "sys.h"
#include "task_code.h"
#include "vision.h"
#include <stdlib.h>
#include <string.h>

typedef enum { SITE_TT, SITE_ROUGH, SITE_STASH, SITE_STACK, SITE_COUNT } site_id_t;
typedef struct { arm_cycle_pose_t low, above; } station_t;
static station_t sites[SITE_COUNT] = SMARTCAR_STATIONS;
static arm_cycle_pose_t observe_pose = SMARTCAR_RING_OBSERVE_RAW;
static const char *const names[] = { "tt", "rough", "stash", "stack" };
static bool drive, race, timed_match, sensors;
static unsigned completed;
static int screen_arm_error;
static bool screen_stop_error;
static const char *stage = "idle";
static const char *result = "idle";
static uint32_t errors, elapsed;
static bool expired;
static uint32_t drive_ms, align_ms, arm_ms;
static unsigned trips;
static int primed_color;
static bool prepare_ring, primed_ring;
static vision_mode_t primed_ring_mode = VMODE_RING, pending_ring_mode = VMODE_RING;
static void camera_mode(vision_mode_t mode, unsigned wanted);

static void phase(const char *s)
{
    stage = s;
    display_set_status(s);
    LOG("car: %s legs=%u", s, completed);
}

void integrated_tick(float dt)
{
    if (sys_aborted()) return;
    if (timed_match && sys_match_elapsed() >= MATCH_TIME_LIMIT_MS) {
        expired = true;
        sys_set_abort(true);
        return;
    }
    if (!drive) return;
    if (race && sensors) obs_update();
    nav_update();
    if (sys_aborted()) return;
    chassis_update(dt);
    if (motor_drv_error_count() != errors) {
        sys_set_abort(true);
        LOG("drive: I2C error");
    }
}

static bool stopped(void)
{
    int32_t prev[4], cnt[4];
    nav_cancel();
    chassis_stop_now();
    drive = false;
    if (sys_aborted() || motor_drv_error_count() != errors || motor_drv_read_counts(prev))
        return false;
    /* Let the camera sample while confirming the wheels have stopped.
     * Any encoder change invalidates all samples from that window. */
    if (prepare_ring) {
        prepare_ring = false;
        camera_mode(pending_ring_mode,0);
        primed_ring_mode = pending_ring_mode;
        primed_ring = true;
    }
    uint32_t t = sys_now(), last = t, anchor_ms = t;
    int32_t anchor[4], delta[4] = {0};
    int side[4] = {0};
    uint32_t changed[4] = {t,t,t,t};
    memcpy(anchor, prev, sizeof anchor);
    uint32_t retry = t;
    unsigned retries = 0;
    while (!sys_aborted() && sys_now() - t < CHASSIS_PARK_TIMEOUT_MS) {
        sys_wait_ms(CHASSIS_PARK_SAMPLE_MS);
        if (sys_aborted() || motor_drv_read_counts(cnt)) return false;
        if (memcmp(cnt, prev, sizeof cnt)) {
            /* An ACK does not prove the controller latched zero speed. */
            if (sys_now() - retry >= (retries ? CHASSIS_PARK_REZERO_MS : CHASSIS_PARK_REZERO_FIRST_MS)) {
                chassis_stop_now();
                if (motor_drv_error_count() != errors || sys_aborted()) return false;
                retry = sys_now();
                if (++retries == 1) LOG("drive: reasserting zero, checking encoders");
            }
            last = sys_now();
            if (primed_ring) camera_mode(primed_ring_mode,0);
        }
        else if (sys_now() - last >= CHASSIS_PARK_QUIET_MS) return true;
        /* Small encoder jitter can prevent exact silence forever.
         * Bound the entire window per motor, not each sample independently.
         * Each wheel must return to its anchor or be independently quiet. */
        bool reset = false, settled = true;
        for (int i=0; i<4; ++i) {
            delta[i] = (int32_t)((uint32_t)cnt[i] - (uint32_t)prev[i]);
            int32_t d = (int32_t)((uint32_t)cnt[i] - (uint32_t)anchor[i]);
            if (delta[i]) changed[i] = sys_now();
            if (d && sys_now() - changed[i] < CHASSIS_PARK_JITTER_SETTLE_MS) settled = false;
            if (d < -CHASSIS_PARK_JITTER_COUNTS || d > CHASSIS_PARK_JITTER_COUNTS ||
                (d && side[i] && d != side[i])) reset = true;
            if (d) side[i] = d;
        }
        if (reset) {
            memcpy(anchor, cnt, sizeof anchor);
            memset(side, 0, sizeof side);
            anchor_ms = sys_now();
        } else if (sys_now() - anchor_ms >= CHASSIS_PARK_JITTER_HOLD_MS && settled) {
            LOG("drive: parked, encoder jitter <=%d", CHASSIS_PARK_JITTER_COUNTS);
            return true;
        }
        memcpy(prev, cnt, sizeof cnt);
    }
    screen_stop_error=true;
    LOG("drive: stop not confirmed, last delta M1..4=%ld,%ld,%ld,%ld",
        (long)delta[0],(long)delta[1],(long)delta[2],(long)delta[3]);
    return false;
}

static bool begin_drive(void)
{
    if (sys_aborted() || !motor_drv_ok() || motor_drv_error_count() != errors) return false;
    drive = true;
    sys_wait_ms(race ? CTRL_PERIOD_MS + 1 : 45); /* refresh odometry before defining a relative target */
    return !sys_aborted();
}

static bool go(pose_t p, bool lane)
{
    uint32_t start_ms = sys_now();
    if (!begin_drive()) return false;
    nav_result_t rc = lane ? nav_route_to(p) : nav_goto_precise(p, race ? 400 : 110, 2, 1);
    bool parked = stopped();
    drive_ms += sys_now() - start_ms;
    ++trips;
    if (race) LOG("drive: %d,%d lane=%d ms=%lu", (int)p.x,(int)p.y,lane,(unsigned long)(sys_now()-start_ms));
    if (rc != NAV_OK) LOG("nav: failed rc=%d", rc);
    return parked && rc == NAV_OK;
}

/* GroundButtons_F407 convention: fwd/back/left/right/ccw/cw. */
static bool timed(unsigned dir, unsigned speed, unsigned ms)
{
    static const int d[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    if (!begin_drive()) return false;
    unsigned v = 0;
    uint32_t t = sys_now(), last = t - 80;
    while (!sys_aborted() && sys_now() - t < ms) {
        if (v < speed && sys_now() - last >= 80) {
            ++v;
            last = sys_now();
            chassis_ground((int)v*d[dir][0], (int)v*d[dir][1], (int)v*d[dir][2]);
        }
        sys_poll();
    }
    return stopped();
}

static bool arm_result_ok(arm_cycle_result_t rc)
{
    if (rc != ARM_CYCLE_OK) screen_arm_error=rc;
    if (rc != ARM_CYCLE_OK) LOG("car: arm rc=%d at %s", rc, arm_cycle_last_stage());
    return rc == ARM_CYCLE_OK && !sys_aborted();
}

static bool home(void)
{
    arm_cycle_plan_t h = arm_calibrated_home_plan();
    return arm_result_ok(arm_cycle_demo_home(&h));
}

static bool transfer(const arm_cycle_plan_t *p)
{
    if (drive || sys_aborted() || !arm_result_ok(arm_cycle_demo_run(p))) return false;
    ++completed;
    return true;
}

static bool recorded(const arm_cycle_pose_t *p)
{
    for (int i = 0; i < ARM_CYCLE_AXES; ++i)
        if (p->raw[i] < 0 || p->raw[i] > (i == 3 ? 1023 : 4095)) return false;
    return p->raw[3] != 0;
}

static bool station_ok(int k)
{
    station_t *s = &sites[k];
    return recorded(&s->low) && recorded(&s->above) &&
        abs(s->low.raw[0] - s->above.raw[0]) <= ARM_CYCLE_PICK_VIA_YAW_MAX &&
        (s->low.raw[1] != s->above.raw[1] || s->low.raw[2] != s->above.raw[2]);
}

bool integrated_stations_ready(void)
{
    for (int k = 0; k < SITE_COUNT; ++k) if (!station_ok(k)) return false;
    return true;
}

static bool report(void)
{
    bool all = true;
    for (int k = 0; k < SITE_COUNT; ++k) {
        const int *a = sites[k].low.raw, *b = sites[k].above.raw;
        bool ok = station_ok(k);
        all &= ok;
        LOG("site %s %s low=%d,%d,%d,%d above=%d,%d,%d,%d", names[k],
            ok ? "set" : "missing/invalid", a[0],a[1],a[2],a[3], b[0],b[1],b[2],b[3]);
    }
    LOG("site observe %s %d,%d,%d,%d", recorded(&observe_pose) ? "set" : "missing/invalid",
        observe_pose.raw[0], observe_pose.raw[1], observe_pose.raw[2], observe_pose.raw[3]);
    return all;
}

static void teach(const char *site, const char *level)
{
    if (!strcmp(site, "observe") && !level) {
        if (arm_sample_station(&observe_pose)) {
            LOG("teach observe saved in RAM only; copy rcheck to SMARTCAR_RING_OBSERVE_RAW in stations.h");
            report();
        }
        return;
    }
    if (!level) { LOG("usage: teach tt|rough|stash|stack low|above | teach observe"); return; }
    for (int k = 0; k < SITE_COUNT; ++k) {
        if (strcmp(site, names[k])) continue;
        arm_cycle_pose_t *dest = !strcmp(level,"above") ? &sites[k].above :
                                 !strcmp(level,"low") ? &sites[k].low : NULL;
        if (!dest) break;
        if (arm_sample_station(dest)) {
            LOG("teach %s %s saved in RAM only; copy rcheck to stations.h before reboot",site,level);
            report();
        }
        return;
    }
    LOG("usage: teach tt|rough|stash|stack low|above | teach observe");
}

static void teach_adj(const char *site, const char *level, int axis, int delta)
{
    static const int ax_id[4] = { 1, 2, 3, 5 };
    int idx = -1;
    for (int j = 0; j < 4; ++j) if (ax_id[j] == axis) idx = j;
    if (idx < 0 || delta < -300 || delta > 300) {
        LOG("usage: teach adj tt|rough|stash|stack low|above <axis 1|2|3|5> <delta -300..300>");
        return;
    }
    if (!strcmp(site, "observe")) {
        if (!recorded(&observe_pose)) { LOG("teach adj: observe not recorded yet"); return; }
        int maxv = idx < 3 ? 4095 : 1023;
        int nv = observe_pose.raw[idx] + delta;
        if (nv < 0 || nv > maxv) { LOG("teach adj: out of range %d (0..%d)", nv, maxv); return; }
        observe_pose.raw[idx] = nv;
        LOG("teach adj observe axis %d %+d -> %d (RAM only)", axis, delta, nv);
        report();
        return;
    }
    for (int k = 0; k < SITE_COUNT; ++k) {
        if (strcmp(site, names[k])) continue;
        arm_cycle_pose_t *dest = !strcmp(level,"above") ? &sites[k].above :
                                 !strcmp(level,"low") ? &sites[k].low : NULL;
        if (!dest || !recorded(dest)) { LOG("teach adj: %s %s not recorded yet", site, level); return; }
        int maxv = idx < 3 ? 4095 : 1023;
        int nv = dest->raw[idx] + delta;
        if (nv < 0 || nv > maxv) { LOG("teach adj: out of range %d (0..%d)", nv, maxv); return; }
        dest->raw[idx] = nv;
        LOG("teach adj %s %s axis %d %+d -> %d (RAM only)", site, level, axis, delta, nv);
        report();
        return;
    }
    LOG("usage: teach adj tt|rough|stash|stack low|above <axis 1|2|3|5> <delta>");
}

/* Station work is done with the taught 1/2/3/5 pose. ID4 still uses the
 * calibrated gripper controller. No XYZ IK or guessed wrist angles here. */
static bool station_plan(int k, unsigned box, bool unload, arm_cycle_plan_t *p)
{
    if (!station_ok(k) || !arm_cycle_configured_box_plan(box, unload, p)) return false;
    const station_t *s = &sites[k];
    p->field_motion = true;
    p->reject_empty = true;
    if (unload) {
        p->place = s->low;
        p->place_above = s->above;
        p->use_place_retract_via = false;
    } else {
        p->pick = s->low;
        p->pick_above = s->above;
        p->use_pick_retract_via = false;
        /* Lift shoulder/elbow to this station's measured clearance first.
         * Then set the taught pitch, fold and turn. */
        p->box_lift = s->above;
        p->box_lift.raw[0] = s->low.raw[0];
    }
    return true;
}

/* 单次码垛：低位必须已示教；above 未示教时不伪造，交给收臂高位低速下探。 */
static bool stack_plan(unsigned box, arm_cycle_plan_t *p, bool *has_above)
{
    const station_t *s = &sites[SITE_STACK];
    bool above = recorded(&s->above);
    if (!recorded(&s->low) || !arm_cycle_stack_plan(box, &s->low, above ? &s->above : NULL, p))
        return false;
    if (has_above) *has_above = above;
    return true;
}

/* 反向码垛：同样只依赖实测低位；above 未示教时从收臂高位低速下探。 */
static bool unstack_plan(unsigned box, arm_cycle_plan_t *p, bool *has_above)
{
    const station_t *s = &sites[SITE_STACK];
    bool above = recorded(&s->above);
    if (!recorded(&s->low) || !arm_cycle_unstack_plan(box, &s->low, above ? &s->above : NULL, p))
        return false;
    if (has_above) *has_above = above;
    return true;
}

/* Stay folded on the last working heading during a course. No intermediate
 * home extension between stations. The reverse-route engine holds this
 * folded shape during every yaw change, including the first and last. */
static arm_cycle_pose_t travel;

static bool connect_poses(arm_cycle_pose_t from, arm_cycle_pose_t to)
{
    arm_cycle_plan_t path = arm_calibrated_home_plan();
    path.calibrated_home = false;
    path.field_motion = race;
    path.use_pick_retract_via = path.use_place_retract_via = false;
    path.pick = path.pick_above = to;
    path.place = path.place_above = from;
    return !drive && !sys_aborted() && arm_result_ok(arm_cycle_demo_home(&path));
}

static bool fold_from(arm_cycle_pose_t above)
{
    arm_cycle_plan_t h = arm_calibrated_home_plan();
    travel = above;
    for (int i=1; i<ARM_CYCLE_AXES; ++i) travel.raw[i] = h.transfer_joint[i-1];
    return connect_poses(above, travel);
}

static bool finish_parked(void)
{
    arm_cycle_plan_t h = arm_calibrated_home_plan();
    return connect_poses(travel, h.pick_above);
}

static bool ground_route(unsigned box, bool full)
{
    arm_cycle_plan_t h = arm_calibrated_home_plan();
    if (!fold_from(h.pick_above)) return false;
    phase("forward A");
    if (!timed(0, 24, 3000)) return false;
    phase("parked: box round trip");
    if (!finish_parked()) return false;
    for (int i = 0; i < 2; ++i) {
        arm_cycle_plan_t p;
        display_note("BOX %u / %s",box,i?"OUT":"IN");
        if (!arm_cycle_configured_box_plan(box, i != 0, &p) || !transfer(&p)) return false;
        display_set_counts(1,i);
    }
    if (!home() || !fold_from(h.pick_above)) return false;
    phase("forward B");
    if (!timed(0, 24, 3000)) return false;
    if (full) {
        for (int i = 0; i < 8; ++i) {
            phase("track CCW");
            if (!timed(4, 18, 2400)) return false;
            if (i < 7 && !timed(0, 24, 6000)) return false;
        }
    }
    return finish_parked();
}

/* Ask the camera for a target. vision_set_mode flushes old frames, so only
 * measurements from after the mode change can enter the control loop. */
static void camera_mode(vision_mode_t mode, unsigned wanted)
{
    vision_set_mode(VMODE_IDLE); /* reset the OpenMV tracking window */
    vision_target(mode == VMODE_TURNTABLE ? wanted : 0);
    vision_set_mode(mode);
}

static int ring_zone_for_site(int site)
{
    return site == SITE_ROUGH ? ZONE_ROUGH : ZONE_STASH;
}

/* align ring N has no site argument; use the parking pose nearest to current
 * odometry. Course/station code always passes the real site explicitly. */
static int nearest_ring_site(int ring)
{
    pose_t p = chassis_pose();
    pose_t rough = field_place_pose(ZONE_ROUGH, ring);
    pose_t stash = field_place_pose(ZONE_STASH, ring);
    return dist2d(p.x, p.y, rough.x, rough.y) <= dist2d(p.x, p.y, stash.x, stash.y)
        ? SITE_ROUGH : SITE_STASH;
}

/*
 * Camera -> chassis odometry. A ring is fixed in field coordinates. The
 * camera reports its centre as "ideal ring position in robot coordinates +
 * (dx,dy)". If a heading error is supplied, it is the measured vehicle
 * heading relative to the nominal parking pose. Invert this observation to
 * recover the vehicle pose; the motor loop then removes the remaining offset.
 */
static bool ring_pose_from_frame(int site, int ring, const vision_ring_t *v,
                                 const pose_t *belief, pose_t *fixed)
{
    if (!v || !belief || !fixed || ring < 1 || ring > 3 ||
        site == SITE_TT || site < 0 || site >= SITE_COUNT) return false;
    const int zone = ring_zone_for_site(site);
    const point_t target = field_ring_point(zone, ring);
    const pose_t nominal = field_place_pose(zone, ring);
    point_t local = field_to_robot(nominal, target.x, target.y);
    local.x += v->dx;
    local.y += v->dy;
    /* 部分 OpenMV 脚本把 dth 固定为 0；这种占位值不能当成真实航向观测。 */
    const bool use_dth = VISION_USE_DTH && v->has_dth &&
                         fabsf(v->dth_deg) >= VISION_DTH_TRUST_MIN_DEG;
    const float th = use_dth ? wrap_pi(nominal.th + DEG2RAD(v->dth_deg)) : belief->th;
    const float c = cosf(th), s = sinf(th);
    fixed->x = target.x - (c * local.x - s * local.y);
    fixed->y = target.y - (s * local.x + c * local.y);
    fixed->th = th;
    return isfinite(fixed->x) && isfinite(fixed->y) && isfinite(fixed->th);
}

/*
 * Closed visual-servo loop. One fresh frame is an observation, not an action:
 *   ring frame -> correct chassis pose/odometry -> measure remaining error
 *   tt frame   -> relative error only (the turntable is not a fixed landmark)
 * Any offset outside the camera's trusted range moves the chassis by a bounded
 * step. After the move, the next decision must use a frame newer than the
 * stop; the pre-move frame can never confirm the new position. Bad, stale,
 * unstable or wrong-target frames are still rejected.
 */
static bool align_target(bool tt, int wanted, int site, bool verify_only)
{
    const vision_mode_t ring_mode = site == SITE_STACK ? VMODE_STACK : VMODE_RING;
    if (tt) {
        /* Rechecking the same colour keeps the OpenMV target selection. */
        if (verify_only || primed_color == wanted) vision_set_mode(VMODE_TURNTABLE);
        else camera_mode(VMODE_TURNTABLE, (unsigned)wanted);
    } else if (!primed_ring || primed_ring_mode != ring_mode) {
        camera_mode(ring_mode, 0);
    }
    primed_ring = false;
    primed_color = 0;
    const uint32_t limit = verify_only ? VISION_VERIFY_TIMEOUT_MS :
                           tt ? TURNTABLE_WAIT_MAX_MS : VISION_RING_ALIGN_TIMEOUT_MS;
    uint32_t t = sys_now(), last_stamp = 0, accept_after = 0;
    unsigned corrections = 0, confirmed = 0;
    bool have_stamp = false, need_new = false;
    const float max_offset = tt ? TURNTABLE_VISION_MAX_OFFSET_MM : VISION_RING_MAX_OFFSET_MM;
    while (!sys_aborted() && sys_now() - t < limit) {
        sys_poll();
        if (sys_aborted()) break;
        float dx = 0, dy = 0;
        uint32_t stamp = 0;
        bool has_dth = false;
        vision_ring_t ring_frame = {0};
        if (tt) {
            vision_tt_t v;
            if (!vision_get_tt(&v, VISION_ALIGN_FRAME_AGE_MS) ||
                !v.stable || v.color != wanted) continue;
            dx = v.dx; dy = v.dy; stamp = v.stamp;
        } else {
            if (!vision_get_ring(&ring_frame, VISION_ALIGN_FRAME_AGE_MS) ||
                !ring_frame.found ||
                (ring_frame.number != 0 && ring_frame.number != wanted)) continue;
            dx = ring_frame.dx; dy = ring_frame.dy; stamp = ring_frame.stamp;
        }
        /* 先验帧时间戳，再允许任何位姿校正或电机动作；移动前缓存的旧帧
           即使仍留在最新缓存里，也不能再次覆盖已更新的里程计。 */
        if (have_stamp && stamp == last_stamp) continue;
        if (need_new && (int32_t)(stamp - accept_after) <= 0) continue;
        last_stamp = stamp;
        have_stamp = true;
        if (!tt) {
            has_dth = VISION_USE_DTH && ring_frame.has_dth &&
                      fabsf(ring_frame.dth_deg) >= VISION_DTH_TRUST_MIN_DEG;
            pose_t cur = chassis_pose(), fixed;
            if (!ring_pose_from_frame(site, wanted, &ring_frame, &cur, &fixed)) continue;
            chassis_set_pose(fixed);
            float moved = dist2d(cur.x, cur.y, fixed.x, fixed.y);
            float turned = fabsf(RAD2DEG(wrap_pi(fixed.th - cur.th)));
            if (moved >= VISION_POSE_LOG_MIN_MM || turned >= VISION_POSE_LOG_MIN_DEG)
                LOG("vision: ring %d pose corrected %d mm / %d deg",
                    wanted, (int)lroundf(moved), (int)lroundf(turned));
        }
        float dist = hypotf(dx,dy);
        float head_err = 0.0f;
        if (!tt && has_dth)
            head_err = fabsf(wrap_pi(field_place_pose(ring_zone_for_site(site), wanted).th -
                                     chassis_pose().th));
        if (dist > max_offset) {
            LOG("align: %s %d offset %.1f mm exceeds %.1f mm",
                tt ? "tt" : "ring", wanted, (double)dist, (double)max_offset);
            break;
        }
        if (dist <= VISION_ALIGN_TOL_MM && head_err <= DEG2RAD(VISION_ALIGN_ANG_TOL_DEG)) {
            /* 静止在容差内也要两帧不同时间戳确认，防止冻结的零误差帧授权动作。 */
            if (++confirmed >= 2) return true;
            accept_after = stamp;
            need_new = true;
            continue;
        }
        confirmed = 0;
        if (verify_only || corrections >= VISION_ALIGN_MAX_CORRECTIONS) break;
        float gain = dist > VISION_ALIGN_MAX_STEP_MM ? VISION_ALIGN_MAX_STEP_MM/dist : 1.0f;
        pose_t pose = chassis_pose();
        point_t q = robot_to_field(pose, dx * gain, dy * gain);
        pose_t next = { q.x, q.y, pose.th };
        if (!tt && has_dth) next.th = field_place_pose(ring_zone_for_site(site), wanted).th;
        if (race && !field_pose_on_lane(next)) break;
        LOG("align: %s %d dx=%d dy=%d dh=%d step=%d", tt ? "tt" : "ring", wanted,
            (int)dx, (int)dy, (int)lroundf(RAD2DEG(head_err)), (int)corrections + 1);
        if (!go(next, false)) return false;
        ++corrections;
        /* A frame received before this instant belongs to the old position. */
        accept_after = sys_now();
        need_new = true;
        confirmed = 0;
    }
    LOG("align: %s %d not confirmed after %u corrections", tt ? "tt" : "ring", wanted, corrections);
    return false;
}

/*
 * 机械臂展平识别圆环并停靠到正下方固定位置：
 *   1. 确认底盘停稳，机械臂从归位点展开到示教的 observe_pose（展平观察姿态）
 *   2. 切到 OpenMV $MODE,3，连续两帧有效采样后按相对坐标 (dx, dy) 闭环微移底盘
 *   3. 偏差 <= VISION_ALIGN_TOL_MM 且连续两帧确认后锁定位置
 */
static bool ring_dock(int wanted, bool fold_after)
{
    if (!recorded(&observe_pose)) {
        LOG("ringdock: 请先用 sfree all 手摆展平姿态并执行 teach observe");
        return false;
    }
    if (motor_drv_init() != 0 || sys_aborted()) return false;
    errors = motor_drv_error_count();
    if (!stopped()) return false;
    arm_cycle_plan_t h = arm_calibrated_home_plan();
    phase("ringdock: flatten arm");
    if (!connect_poses(h.pick_above, observe_pose)) return false;
    sys_wait_ms(250);
    if (sys_aborted()) return false;
    camera_mode(VMODE_RING, 0);

    uint32_t t = sys_now(), last_stamp = 0, accept_after = 0;
    unsigned corrections = 0, confirmed = 0;
    bool have_stamp = false, need_new = false, locked = false;
    const float max_offset = VISION_RING_MAX_OFFSET_MM * 2.0f;

    while (!sys_aborted() && sys_now() - t < VISION_RING_ALIGN_TIMEOUT_MS) {
        sys_poll();
        if (sys_aborted()) break;
        vision_ring_t rf;
        if (!vision_get_ring(&rf, VISION_ALIGN_FRAME_AGE_MS) || !rf.found) continue;
        if (wanted > 0 && rf.number != 0 && rf.number != wanted) continue;
        if (have_stamp && rf.stamp == last_stamp) continue;
        if (need_new && (int32_t)(rf.stamp - accept_after) <= 0) continue;
        last_stamp = rf.stamp;
        have_stamp = true;

        float dist = hypotf(rf.dx, rf.dy);
        if (dist > max_offset) {
            LOG("ringdock: offset %.1f mm exceeds %.1f mm", (double)dist, (double)max_offset);
            break;
        }
        if (dist <= VISION_ALIGN_TOL_MM) {
            if (++confirmed >= 2) {
                LOG("ringdock: locked! dx=%d dy=%d mm", (int)rf.dx, (int)rf.dy);
                locked = true;
                break;
            }
            accept_after = rf.stamp;
            need_new = true;
            continue;
        }
        confirmed = 0;
        if (corrections >= VISION_ALIGN_MAX_CORRECTIONS) break;
        float gain = dist > VISION_ALIGN_MAX_STEP_MM ? VISION_ALIGN_MAX_STEP_MM / dist : 1.0f;
        pose_t pose = chassis_pose();
        point_t q = robot_to_field(pose, rf.dx * gain, rf.dy * gain);
        pose_t next = { q.x, q.y, pose.th };
        LOG("ringdock: step=%u dx=%d dy=%d mm", corrections + 1, (int)rf.dx, (int)rf.dy);
        if (!go(next, false)) break;
        ++corrections;
        accept_after = sys_now();
        need_new = true;
    }
    if (!locked) LOG("ringdock: failed after %u steps", corrections);
    if (locked && !sys_aborted()) {
        /* 相机基准点 (132, 86) 对准后，按实测固定偏置平移到夹爪正上方（向后 40 mm，向左 55 mm） */
        pose_t pose = chassis_pose();
        point_t q = robot_to_field(pose, -40.0f, 55.0f);
        pose_t final_pose = { q.x, q.y, pose.th };
        LOG("ringdock: shift to gripper dx=-40 dy=55 mm");
        if (!go(final_pose, false)) locked = false;
    }
    if (fold_after && !sys_aborted()) {
        phase("ringdock: retract");
        if (!connect_poses(observe_pose, h.pick_above)) return false;
    }
    return locked;
}

static bool qr_wait(task_t *task, uint32_t timeout_ms)
{
    char line[24];
    const char *err = NULL;
    uint32_t t = sys_now();
    while (!sys_aborted() && sys_now() - t < timeout_ms) {
        sys_poll();
        if (vision_get_qr(line, sizeof line, 500) && task_parse(line, task, &err)) {
            LOG("task: %s", task->text);
            display_set_task(task->text);
            return !sys_aborted();
        }
    }
    LOG("QR: %s", err ? err : "no valid task");
    return false;
}

static bool qr(task_t *task)
{
    vision_set_mode(VMODE_QR);
    return qr_wait(task, QR_TIMEOUT_MS);
}

/*
 * 规则允许二维码板沿右侧车道在范围内移动。先看标准位置，再沿车道作短距离
 * 平移搜索；每个位置只等一个短时间片，找到即停，不把等码时间浪费在一个点。
 */
static bool qr_search(task_t *task)
{
    static const float offsets[] = { 0.0f, 120.0f, -120.0f, 240.0f, -240.0f };
    const pose_t base = field_qr_pose();
    for (unsigned k = 0; k < sizeof offsets / sizeof offsets[0]; ++k) {
        if (k) {
            pose_t scan = base;
            scan.y += offsets[k];
            if (!go(scan, true)) return false;
        }
        vision_set_mode(VMODE_QR);
        if (qr_wait(task, QR_SEARCH_SLICE_MS)) return true;
    }
    return false;
}

static bool camera_test(const char *mode)
{
    if (!strcmp(mode,"ping")) return vision_ping();
    if (!strcmp(mode,"qr")) { task_t task; return qr(&task); }
    bool tt = !strcmp(mode,"tt");
    if (!tt && strcmp(mode,"ring")) return false;
    camera_mode(tt ? VMODE_TURNTABLE : VMODE_RING, 0);
    uint32_t t = sys_now(), last = 0;
    unsigned frames = 0;
    while (!sys_aborted() && sys_now() - t < 3000) {
        sys_poll();
        vision_tt_t v;
        vision_ring_t r;
        if (tt && vision_get_tt(&v,300) && v.stamp != last) {
            last = v.stamp;
            display_note("COLOR %d   X %d   Y %d   STABLE %d",v.color,(int)v.dx,(int)v.dy,v.stable);
            LOG("TT color=%d stable=%d x=%d y=%d",v.color,v.stable,
                (int)clampf(v.dx,-9999,9999),(int)clampf(v.dy,-9999,9999));
            ++frames;
        } else if (!tt && vision_get_ring(&r,300) && r.stamp != last) {
            last = r.stamp;
            display_note("RING %d   X %d   Y %d",r.number,(int)r.dx,(int)r.dy);
            LOG("RING found=%d number=%d x=%d y=%d",r.found,r.number,
                (int)clampf(r.dx,-9999,9999),(int)clampf(r.dy,-9999,9999));
            ++frames;
        }
    }
    LOG("camera: frames=%u",frames);
    return frames && !sys_aborted();
}

static bool operate(int k, bool unload, unsigned box, int target, int next_color)
{
    arm_cycle_plan_t p;
    if (!station_plan(k, box, unload, &p)) return false;
    LOG("car: %s %s box=%u target=%d", names[k], unload ? "from" : "to", box, target);
    uint32_t start_ms = sys_now(), drive_before = drive_ms;
    if (!align_target(k == SITE_TT, target, k, false)) return false;
    align_ms += sys_now()-start_ms-(drive_ms-drive_before);
    start_ms = sys_now();
    if (!connect_poses(travel,p.pick_above)) return false;
    /* The turntable may have restarted during arm approach. */
    arm_ms += sys_now()-start_ms;
    start_ms = sys_now();
    if (k == SITE_TT && !align_target(true, target, k, true)) return false;
    align_ms += sys_now()-start_ms;
    start_ms = sys_now();
    /* The fixed camera can look for the next distinct color during the
       previous arm stroke. Never use a cached sample to authorize a pick. */
    if (next_color) {
        camera_mode(VMODE_TURNTABLE,(unsigned)next_color);
        primed_color = next_color;
    } else vision_set_mode(VMODE_IDLE);
    if (!transfer(&p) || !fold_from(p.place_above)) return false;
    arm_ms += sys_now()-start_ms;
    return true;
}

static bool ready_plans(void)
{
    if (!report()) {
        LOG("race: preflight blocked; teach tt/rough/stash/stack low+above, rcheck, import and rebuild");
        return false;
    }
    for (int site = 0; site < SITE_COUNT; ++site) {
        for (unsigned box = 1; box <= 3; ++box) {
            for (int unload = 0; unload < 2; ++unload) {
                if ((site == SITE_TT && unload) || (site >= SITE_STASH && !unload)) continue;
                arm_cycle_plan_t p;
                if (!station_plan(site,box,unload,&p) || !arm_check_plan(&p)) {
                    LOG("race: invalid station/servo limits %s box %u",names[site],box);
                    return false;
                }
            }
        }
    }
    return true;
}

static bool dock(pose_t start)
{
    if (!go(start,true) || !begin_drive()) return false;
    /* 296 mm wide chassis in a 300 mm bay: route tolerances alone
       cannot establish that all four corners are inside. */
    nav_result_t rc = nav_goto_precise(start,80,1,0.3f);
    return stopped() && rc == NAV_OK && finish_parked();
}

static bool course(int zone)
{
    task_t task;
    pose_t start = field_start_pose(zone);
    chassis_set_pose(start);
    phase("QR");
    if (!go(field_qr_pose(),true) || !qr_search(&task)) return false;
    vision_set_mode(VMODE_IDLE);
    /* Keep the QR order, but make the last and first slots neighbours.
     * Across a pass boundary this cuts the empty return from 3126 to
     * 475 ticks, without crossing the yaw encoder seam. */
    static const unsigned slot[] = {1,3,2};
    uint32_t placement_ms[3] = {0};
    int grabs = 0, places = 0;
    for (int b = 0; b < 2; ++b) {
        for (int pass = 0; pass < 4; ++pass) {
            bool unload = pass == 1 || pass == 3;
            int site = pass == 0 ? SITE_TT : pass < 3 ? SITE_ROUGH : b == 0 ? SITE_STASH : SITE_STACK;
            LOG("race: batch=%d pass=%d",b+1,pass+1);
            phase(names[site]);
            for (int i = 0; i < 3; ++i) {
                if (sys_aborted()) return false;
                int id = pass == 0 ? task.color[b][i] :
                         pass == 3 ? task.stash_ring[b][i] : task.rough_ring[b][i];
                pose_t goal = pass == 0 ? field_turntable_pose() :
                              field_place_pose(pass == 3 ? ZONE_STASH : ZONE_ROUGH,id);
                if (timed_match) {
                    /* Estimate from the actual destination. For the last two
                     * adjacent rings use this run's slowest placement from
                     * the same box plus a ramp/settle and translation budget. */
                    uint32_t step = 15000;
                    if (site == SITE_STACK && i && placement_ms[i]) {
                        pose_t cur = chassis_pose();
                        float mm = dist2d(cur.x,cur.y,goal.x,goal.y);
                        step = placement_ms[i] + 1200u + (uint32_t)(1000*mm/310);
                    }
                    uint32_t back = nav_estimate_path_ms(goal,start) + MATCH_RETURN_RESERVE_MS;
                    if (site == SITE_STACK) LOG("stack budget: elapsed=%lu back=%lu step=%lu", (unsigned long)sys_match_elapsed(),(unsigned long)back,(unsigned long)step);
                    if (sys_match_elapsed() + back + step >= MATCH_TIME_LIMIT_MS) {
                        expired = true;
                        phase("time: return");
                        if (!dock(start)) phase("time: dock failed");
                        return false;
                    }
                }
                if (!pass && !i) {
                    camera_mode(VMODE_TURNTABLE,(unsigned)id);
                    primed_color = id;
                }
                display_note("Z%d  B%d  %u/24   BOX %u   %s %d",zone,b+1,completed+1,slot[i],pass?"RING":"COLOR",id);
                prepare_ring = pass != 0;
                if (prepare_ring) pending_ring_mode = site == SITE_STACK ? VMODE_STACK : VMODE_RING;
                if ((pass || !i) && !go(goal, i == 0 && pass != 2)) return false;
                uint32_t started = sys_now();
                if (!operate(site,unload,slot[i],id, !pass && i<2 ? task.color[b][i+1] : 0)) return false;
                uint32_t took = sys_now() - started;
                if (unload && took > placement_ms[i]) placement_ms[i] = took;
                if (unload) places++; else grabs++;
                display_set_counts(grabs,places);
            }
        }
    }
    phase("return");
    return dock(start) && completed == 24;
}

static int number(const char *s, unsigned max)
{
    unsigned v = 0;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return 0;
        v = v*10 + (unsigned)(*s-'0');
        if (v > max) return 0;
    }
    return (int)v;
}

void integrated_help(void)
{
    LOG("jog f|b|l|r|ccw|cw <1-30> <100-10000ms>  底盘单步");
    LOG("link <1-3>          前行3s、停车、地面与指定盒往返、继续前行3s");
    LOG("track <1-3>         地面工程16段路线，首段中途执行往返");
    LOG("camera ping|qr|tt|ring   只查视觉。align tt <颜色1-6> 或 align ring <环号1-3> 会移动车身");
    LOG("teach tt|rough|stash|stack low|above  只读示教，断电丢失；rcheck 查看");
    LOG("teach observe                         记录机械臂展平观察圆环姿态");
    LOG("teach adj <工位> <low|above> <轴1|2|3|5> <增量>  微调已示教工位单轴坐标");
    LOG("ringdock [fold] [环号0-3]  机械臂展平识别圆环并移动到圆环正下方固定位置");
    LOG("station <工位> take|put <盒1-3> <颜色或环号>  停车点对准并单次转运");
    LOG("stack <1-3>         从指定车载盒取料，送到码垛低位张爪并安全归位");
    LOG("unstack <1-3>       反向码垛：从码垛低位取回物料，放入指定盒并安全归位");
    LOG("rehearse <1|2>      实车全程联调，两批24次转运后返程，不按3分钟提前返程");
    LOG("race <1|2>          从启停区扫码执行两批比赛。rstatus 查看上次联动");
}

const char *integrated_result(unsigned *completed_legs)
{
    if (completed_legs) *completed_legs = completed;
    return result;
}

static void status(void)
{
    LOG("car: result=%s stage=%s completed=%u elapsed=%lu ms",result,stage,completed,(unsigned long)elapsed);
}

bool integrated_command(int n, char **a)
{
    const char *cmd = a[0];
    if (!strcmp(cmd,"rstatus")) { status(); return true; }
    if (!strcmp(cmd,"rcheck")) { report(); return true; }
    if (!strcmp(cmd,"teach")) {
        if (n == 2 && !strcmp(a[1],"observe")) {
            if (!port_key_down(PORT_KEY_AUX)) {
                sys_set_abort(false);
                teach("observe", NULL);
            }
        } else if (n == 6 && !strcmp(a[1],"adj")) {
            teach_adj(a[2], a[3], atoi(a[4]), atoi(a[5]));
        } else if (n == 5 && !strcmp(a[1],"adj") && !strcmp(a[2],"observe")) {
            teach_adj("observe", "observe", atoi(a[3]), atoi(a[4]));
        } else if (n != 3) {
            integrated_help();
        } else if (!port_key_down(PORT_KEY_AUX)) {
            sys_set_abort(false);
            teach(a[1],a[2]);
        }
        return true;
    }
    if (!strcmp(cmd,"ringdock")) {
        bool fold_after = false;
        int wanted = 0;
        for (int i = 1; i < n; ++i) {
            if (!strcmp(a[i], "fold")) fold_after = true;
            else wanted = atoi(a[i]);
        }
        if (wanted < 0 || wanted > 3) { integrated_help(); return true; }
        if (!port_key_down(PORT_KEY_AUX)) {
            sys_set_abort(false);
            ring_dock(wanted, fold_after);
        }
        return true;
    }
    enum { JOG, LINK, TRACK, CAMERA, ALIGN, STATION, STACK, UNSTACK, RACE, REHEARSE, COUNT };
    static const char *const commands[] = {"jog","link","track","camera","align","station","stack","unstack","race","rehearse"};
    int op = 0;
    while (op < COUNT && strcmp(cmd,commands[op])) ++op;
    if (op == COUNT) return false;
    const bool course_cmd = op == RACE || op == REHEARSE;
    int dir = 0, speed = 0, ms = 0, box = 0, zone = 0, target = 0, k = 0;
    bool valid = false, tt = false, unload = false;
    if (op == JOG && n == 4) {
        static const char *const dirs[] = {"f","b","l","r","ccw","cw"};
        while (dir < 6 && strcmp(a[1],dirs[dir])) ++dir;
        speed = number(a[2],MOTOR_SPEED_LIMIT);
        ms = number(a[3],10000);
        valid = dir < 6 && speed && ms >= 100;
    } else if ((op == LINK || op == TRACK) && n == 2) {
        box = number(a[1],3);
        valid = box != 0;
    } else if (op == CAMERA && n == 2) valid = true;
    else if (op == ALIGN && n == 3) {
        tt = !strcmp(a[1],"tt");
        target = number(a[2],tt ? 6 : 3);
        valid = (tt || !strcmp(a[1],"ring")) && target;
    } else if (op == STATION && n == 5) {
        while (k < SITE_COUNT && strcmp(names[k],a[1])) ++k;
        unload = !strcmp(a[2],"put");
        box = number(a[3],3);
        target = number(a[4], k == SITE_TT ? 6 : 3);
        valid = k < SITE_COUNT && (unload || !strcmp(a[2],"take")) &&
                (k != SITE_TT || !unload) && (k < SITE_STASH || unload) && box && target;
    } else if (op == STACK && n == 2) {
        box = number(a[1],3);
        valid = box != 0;
    } else if (op == UNSTACK && n == 2) {
        box = number(a[1],3);
        valid = box != 0;
    } else if (course_cmd && n == 2) {
        zone = number(a[1],2);
        valid = zone != 0;
    }
    if (!valid) {
        if (op == STACK) LOG("用法：stack <1|2|3>  从指定盒取料，码垛张爪后安全归位");
        if (op == UNSTACK) LOG("用法：unstack <1|2|3>  从码垛低位取回物料，放入指定盒后安全归位");
        integrated_help();
        return true;
    }
    if (port_key_down(PORT_KEY_AUX)) { LOG("KEY2 held"); return true; }
    sys_set_abort(false);
    uint32_t t = sys_now();
    bool ok = false;
    primed_color = 0;
    prepare_ring = primed_ring = false;
    primed_ring_mode = pending_ring_mode = VMODE_RING;
    drive_ms = align_ms = arm_ms = trips = 0;
    completed = 0;
    errors = motor_drv_error_count();
    expired = false;
    if (course_cmd) {
        timed_match = op == RACE;
        sys_match_start();  /* Include device checks and the initial fold. */
    }
    screen_arm_error=0;
    screen_stop_error=false;
    display_begin(course_cmd || (op==CAMERA && !strcmp(a[1],"qr")));
    if(zone) display_note("%s   Z%d",commands[op],zone);
    else display_note("%s",commands[op]);
    phase("preflight");
    if (op == CAMERA) {
        phase("camera");
        ok = camera_test(a[1]);
        goto done;
    }
    if (course_cmd && !ready_plans()) goto done;
    arm_cycle_plan_t stack, unstack;
    if (op == STACK) {
        bool has_above = false;
        if (!stack_plan(box, &stack, &has_above) || !arm_check_plan(&stack)) {
            LOG("stack: 码垛低位/盒取料点或舵机限位无效，未下发动作");
            goto done;
        }
        if (!has_above) LOG("stack: stack above 未示教；使用收臂高位和低速下探，工位仍不完整");
    } else if (op == UNSTACK) {
        bool has_above = false;
        if (!unstack_plan(box, &unstack, &has_above) || !arm_check_plan(&unstack)) {
            LOG("unstack: 码垛低位/盒放置点或舵机限位无效，未下发动作");
            goto done;
        }
        if (!has_above) LOG("unstack: stack above 未示教；使用收臂高位和低速下探，工位仍不完整");
    }
    if (course_cmd || op == STATION || op == ALIGN) {
        phase("camera link");
        if (!vision_ping()) goto done;
    }
    if (op == STATION) {
        arm_cycle_plan_t p;
        if (!station_plan(k,box,unload,&p) || !arm_check_plan(&p)) {
            LOG("station: check teach data and servo limits");
            goto done;
        }
    }
    if(sys_aborted()) goto done;
    if(motor_drv_init()!=0){phase("MOTOR 0x34 OFF");goto done;}
    if(sys_aborted()) goto done;
    errors = motor_drv_error_count();
    nav_cancel();
    if (op != ALIGN) chassis_init();       /* align ring 保留当前位姿并由视觉校正 */
    if (!stopped()) goto done;
    if (course_cmd) {
        field_init();
        imu_init();
        if (sys_aborted()) goto done;
        obs_init();
        sensors = obs_enabled();
        obs_reset();
        if (sys_aborted()) goto done;
        race = true;
        imu_track_bias(false);
    }
    if (op != JOG && op != ALIGN) {
        phase("home");
        if (!home()) goto done;
    }
    if (course_cmd || op == STATION) {
        arm_cycle_plan_t h = arm_calibrated_home_plan();
        if (!fold_from(h.pick_above)) goto done;
    }
    phase(commands[op]);
    if (op == JOG) { display_note("JOG  %s  %d  %d ms",a[1],speed,ms); ok = timed(dir,speed,ms); }
    else if (op == LINK || op == TRACK) ok = ground_route(box,op == TRACK);
    else if (op == ALIGN) ok = align_target(tt,target,tt ? SITE_TT : nearest_ring_site(target),false);
    else if (op == STATION) ok = operate(k,unload,box,target,0) && finish_parked();
    else if (op == STACK) {
        display_note("STACK %u", box);
        ok = arm_result_ok(arm_cycle_stack_run(&stack));
        if (ok) { display_set_counts(0,1); display_note("STACK %u / HOME OK", box); }
    }
    else if (op == UNSTACK) {
        display_note("UNSTACK %u", box);
        ok = arm_result_ok(arm_cycle_unstack_run(&unstack));
        if (ok) { display_set_counts(1,0); display_note("UNSTACK %u / HOME OK", box); }
    }
    else if (course_cmd) ok = course(zone);
done:
    if (op != CAMERA) {
        nav_cancel();
        chassis_stop_now();
    }
    drive = false;
    if (race) imu_track_bias(true);
    if (course_cmd) sys_match_end();
    race = timed_match = false;
    vision_set_mode(VMODE_IDLE);
    vision_target(0);
    elapsed = sys_now() - t;
    if (op == RACE && elapsed >= MATCH_TIME_LIMIT_MS) expired = true;
    if (op != CAMERA && motor_drv_error_count() != errors) {
        LOG("car: driver I/O error, verify motor board");
        ok = false;
    }
    result = expired ? "time" : sys_aborted() ? "stopped" : ok ? "ok" : "failed";
    if (course_cmd) LOG("split ms: arm=%lu align=%lu drive=%lu trips=%u total=%lu",
        (unsigned long)arm_ms,(unsigned long)align_ms,(unsigned long)drive_ms,trips,(unsigned long)elapsed);
    if(screen_arm_error) display_note("ARM E%d / %.30s",screen_arm_error,arm_cycle_last_stage());
    else if(screen_stop_error) display_note("STOP CHECK / %s",stage);
    else if(!ok || expired) display_note("%s / %s",commands[op],stage);
    else if(course_cmd) display_note("Z%d   %u/24   RETURN OK",zone,completed);
    else if(op==STATION) display_set_counts(!unload,unload);
    display_finish(result,!ok || expired);
    status();
    return true;
}
#endif
