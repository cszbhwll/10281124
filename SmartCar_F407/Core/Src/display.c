/**
 * display.c —— 显示内容管理（与具体屏幕无关）
 */
#include "display.h"
#include "sys.h"
#include <stdio.h>
#include <stdlib.h>
#include "robot_config.h"
#include <stdarg.h>
#include <string.h>

static void log_init(void) {}
static void log_clear(void) {}
/* 没接屏幕时：4 行攒成 1 行打印，减少串口占用时间 */
static char s_lines[4][20];
static void log_text(int line, const char *s)
{
    if (line < 0 || line > 3) return;
    snprintf(s_lines[line], sizeof s_lines[line], "%s", s);
    if (line == 3) LOG("[屏幕] %s | %s | %s | %s", s_lines[0], s_lines[1], s_lines[2], s_lines[3]);
}
static const display_backend_t LOG_BACKEND = { log_init, log_clear, log_text };

static const display_backend_t *s_be = &LOG_BACKEND;
static char s_task[20] = "---+---+";
static char s_task2[12] = "---+---";
static int  s_grab, s_place;
static char s_status[32] = "BOOT";
static bool s_dirty = true;
static uint32_t s_last;

static unsigned s_mv;
static bool s_running,s_error;
static uint32_t s_begin,s_elapsed;
static char s_detail[48]="SmartCar / V1.5.6";
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
static bool panel_on, demo_panel;
#ifdef PANEL_PREVIEW
#include "preview_bus.h"
#else
#include "panel_bus.h"
#endif
#include "panel_ui.h"
#ifdef PANEL_PREVIEW
static bool gt_init(void){return true;}
static int gt_scan(int *x,int *y){(void)x;(void)y;return -1;}
#else
#include "touch_bus.h"
#endif
#include "touch_ui.h"
#endif

void display_init(void) {
    s_be->init(); s_be->clear(); s_dirty = true;
    s_grab=s_place=0;
    s_running=s_error=false;
    s_elapsed=s_mv=0;
    strcpy(s_task,"---+---+"); strcpy(s_task2,"---+---");
    strcpy(s_status,"BOOT"); strcpy(s_detail,"SmartCar / V1.5.6");
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
    panel_init();
    memcpy(boxes,dashboard,sizeof boxes);
    gt_ready=panel_on && SERVO_TEST_MODE && gt_init();
    if(gt_ready) label(0,"点击进入控制",AQUA);
    dirty_mask=(1u<<NBOX)-1;
    panel_update();
#endif
}

void display_voltage(unsigned mv) { s_mv=mv; s_dirty=true; }
void display_begin(int reset_code) {
    s_error=false; s_running=true; s_begin=sys_now(); s_elapsed=0;
    if(reset_code) display_set_task("---+---+---+---");
    display_set_counts(0,0);
    s_detail[0]=0; s_dirty=true;
}
void display_note(const char *fmt, ...) {
    va_list ap; va_start(ap,fmt);
    vsnprintf(s_detail,sizeof s_detail,fmt,ap);
    va_end(ap); s_dirty=true;
}
void display_finish(const char *result, int error) {
    if(s_running) s_elapsed=sys_now()-s_begin;
    s_running=false; s_error=error!=0; s_dirty=true;
    display_set_status(result);
}
void display_arm_done(int result, const char *step) {
    if(result) display_note("ARM E%d / %.30s",result,step?step:"-");
    else display_note("ARM OK");
    display_finish(result?"failed":"ok",result);
}

#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
static uint32_t demo_start;
#endif
void display_test(void) {
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
    if (!panel_on) { LOG("LCD: not detected, check startup ID"); return; }
    if(page) pad_show(DASH);
    demo_panel=true;
    demo_start=sys_now();
    label(0,"LCD TEST / 800x480",INK);
    label(1,"RED",RED); label(2,"GREEN",0x07e0);
    label(4,"156+123+",INK); label(5,"516+231",INK);
    label(7,"09",AQUA); label(9,"06",GOLD);
    label(10,"BLUE",0x001f); label(11,"TEST / 5 s",INK);
    LOG("LCD: TEST 5s");
#else
    LOG("LCD: simulator");
#endif
}

void display_set_backend(const display_backend_t *b)
{
    s_be = b ? b : &LOG_BACKEND;
    s_be->init();
    s_be->clear();
    s_dirty = true;
}

void display_set_task(const char *code)
{
    /* 拆成两行："156+123+" 和 "516+231"，每行 8 个字符以内，方便用大字号 */
    if (strlen(code) >= 15) {
        memcpy(s_task, code, 8);  s_task[8] = 0;
        memcpy(s_task2, code + 8, 7); s_task2[7] = 0;
    } else {
        snprintf(s_task, sizeof s_task, "%s", code);
        s_task2[0] = 0;
    }
    s_dirty = true;
}

void display_set_counts(int g, int p) { if (g != s_grab || p != s_place) { s_grab = g; s_place = p; s_dirty = true; } }

void display_set_status(const char *s)
{
    if (strncmp(s, s_status, sizeof s_status - 1) != 0) {
        snprintf(s_status, sizeof s_status, "%s", s);
        s_dirty = true;
    }
}

const char *display_take_action(bool blocked) {
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
    if(!queued)return NULL;
    if(blocked || sys_now()-queued_t>90){pad_cancel();return NULL;}
    const char *cmd=queued;
    pad_busy=true; queued=NULL;
    return cmd;
#else
    (void)blocked;return NULL;
#endif
}
void display_action_end(void) {
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
    if(pad_busy){held_drive=false;pad_busy=false;queued=NULL;latched=finger;last_key=-1;}
#endif
}
void display_cancel_action(void) {
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
    if(queued || finger || held_drive){queued=NULL;held_drive=false;last_key=-1;latched=finger;}
#endif
}
void display_poll(void)
{
    uint32_t now = sys_now();
#if defined(STM32F407xx) || defined(PANEL_PREVIEW)
    static uint32_t refresh;
    if(demo_panel && (s_running || now-demo_start>=5000u)) {
        demo_panel=false;
        label(0,gt_ready?"点击进入控制":"智能搬运车  F407",gt_ready?AQUA:INK);
        panel_update();
    }
    if(!demo_panel && (uint32_t)(now-refresh)>=100){refresh=now; panel_update();}
    pad_poll(now);
    if(return_clear){
        window(0,480-return_clear,800,2);
        for(int i=0;i<1600;i++)pixel(BG);
        return_clear-=2;
    } else panel_step();
#endif
    if (!s_dirty || (uint32_t)(now - s_last) < 200) return;   /* 最快 5 次/秒，避免占用太多时间 */
    s_last = now;
    s_dirty = false;
    char l3[20];
    snprintf(l3, sizeof l3, "G%d P%d", s_grab, s_place);
    s_be->text(0, s_task);
    s_be->text(1, s_task2);
    s_be->text(2, l3);
    s_be->text(3, s_status);
}
