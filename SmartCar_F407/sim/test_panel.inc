/* gcc -std=c99 -O2 -x c -I../Core/Inc -I. test_panel.inc -o panel_test -lm */
#define PANEL_PREVIEW
#include "../Core/Src/display.c"
static unsigned clock_ms;
uint32_t sys_now(void){return clock_ms;}
static bool cancelled;
void sys_set_abort(bool value){cancelled=value;}
void log_printf(const char *fmt,...){(void)fmt;}
static void capture(const char *file){
    clock_ms+=110;
    for(int i=0;i<800;i++) display_poll();
    assert(!dirty_mask && !row && py==y1);
    FILE *f=fopen(file,"wb");assert(f);
    fprintf(f,"P6\n800 480\n255\n");
    fwrite(rgb,1,sizeof rgb,f);fclose(f);
}
/* After calibration the panel has swap_xy=true and mirror_x=true, so
 * panel=(799-raw_y, raw_x). 3x3 tile (row,col) centre is raw
 * (122+108*row, 666-266*col); e.g. raw (122,666) is the top-left tile.
 * Top bar keys are raw x=30 with y=666 (home), 399 (next page), 100 (stop). */
static void grid_down(int r,int c){
    clock_ms+=20; touch_sample(1,122+108*r,666-266*c,clock_ms);
}
static void grid_up(void){ clock_ms+=20; touch_sample(0,0,0,clock_ms); }
static void grid_long(int r,int c){
    for(int i=0;i<30;i++) grid_down(r,c);
    grid_up();
}
static void expect_cmd(int r,int c,const char *cmd){
    grid_long(r,c);
    assert(queued && !strcmp(queued,cmd));
    display_cancel_action();
    assert(!queued);
}
static void expect_jog(int r,int c,const char *cmd){
    for(int i=0;i<7;i++) grid_down(r,c);
    const char *got=display_take_action(false);
    assert(got && !strcmp(got,cmd));
    grid_up();
    display_action_end();
    cancelled=false;
}
static void tap_raw(int x,int y){
    clock_ms+=20; touch_sample(1,x,y,clock_ms);
    clock_ms+=20; touch_sample(0,0,0,clock_ms);
}
int main(void){
    display_init();display_voltage(12058);display_begin(1);
    display_set_task("156+123+516+231");
    display_set_status("rough");display_set_counts(9,6);
    display_note("Z1  B2  16/24   BOX 1   RING 3");
    clock_ms=107000;capture("running.ppm");
    display_arm_done(6,"home turn");capture("fault.ppm");
    display_begin(1);display_set_status("QR");capture("new.ppm");
    display_finish("ok",0);
    display_test(); capture("test.ppm");
    assert(!strcmp(boxes[7].text,"09"));
    clock_ms+=5000; capture("restored.ppm");
    assert(!strcmp(boxes[7].text,"00") && !strcmp(boxes[4].text,"---+---+"));
    assert(s_grab==0 && s_place==0 && !s_error && !strcmp(s_task,"---+---+"));
    #define TOUCH(s,x,y) do{clock_ms+=20;touch_sample(s,x,y,clock_ms);}while(0)
    #define UP() TOUCH(0,0,0)
    #define DOWN(x,y) TOUCH(1,x,y)
    /* Calibration keeps its original DASH -> AIM_LEFT -> AIM_RIGHT path. */
    DOWN(100,20);UP();capture("left.ppm");
    assert(page==AIM_LEFT && !calibrated && !queued);
    DOWN(122,666);UP();capture("right.ppm");
    assert(page==AIM_RIGHT && !calibrated && !queued);
    DOWN(122,134);UP();capture("drive.ppm");
    assert(page==DRIVE_PAD && calibrated && !queued);

    /* DRIVE jog: hold-to-run, centre stop, slide-out and stale-touch cancel. */
    for(int i=0;i<8;i++) DOWN(122,399);
    const char *cmd=display_take_action(false);
    assert(cmd && !strcmp(cmd,"jog f 8 10000"));
    UP();assert(cancelled);display_action_end();
    cancelled=false;
    for(int i=0;i<8;i++) DOWN(122,399);
    assert(display_take_action(false));DOWN(240,399);
    assert(cancelled);display_action_end();UP();
    cancelled=false;
    for(int i=0;i<8;i++) DOWN(122,399);
    assert(display_take_action(false));clock_ms+=120;TOUCH(-1,0,0);
    assert(cancelled);display_action_end();UP();

    /* DRIVE -> ARM: original labels, timing and blocking rules. */
    DOWN(30,399);UP();capture("arm.ppm");
    assert(page==ARM_PAD);
    assert(!strcmp(boxes[1].text,"切换 码垛"));
    assert(!strcmp(boxes[12].text,"长按半秒后松开执行   放入和取出对应盒号"));
    DOWN(122,666);UP();assert(!queued);
    for(int i=0;i<30;i++)DOWN(122,666);
    UP();assert(queued && !strcmp(display_take_action(false),"acycle box 1"));
    cancelled=false;DOWN(30,100);assert(cancelled);UP();display_action_end();
    for(int i=0;i<30;i++)DOWN(122,666);
    UP(); assert(queued); display_cancel_action();assert(!display_take_action(false));
    for(int i=0;i<30;i++)DOWN(122,666);
    UP(); assert(queued); assert(!display_take_action(true));UP();
    for(int i=0;i<30;i++)DOWN(122,666);
    TOUCH(-2,0,0);UP();assert(!queued);
    /* ARM keeps its original nine mappings. */
    expect_cmd(0,0,"acycle box 1");
    expect_cmd(0,1,"acycle box 2");
    expect_cmd(0,2,"acycle box 3");
    expect_cmd(1,0,"acycle unbox 1");
    expect_cmd(1,1,"acycle unbox 2");
    expect_cmd(1,2,"acycle unbox 3");
    expect_cmd(2,0,"ahome");
    expect_cmd(2,1,"start");
    expect_cmd(2,2,"link 1");

    /* ARM -> STACK (码垛). */
    tap_raw(30,399);capture("stack.ppm");
    assert(page==STACK_PAD);
    assert(!strcmp(boxes[1].text,"切换 任务"));
    assert(!strcmp(boxes[3].text,"码垛1") && !strcmp(boxes[11].text,"机械臂检查"));
    assert(!strcmp(boxes[12].text,"长按半秒执行   码垛取料归位   放入回盒中"));
    /* Short tap, 400 ms hold, 4 s timeout and slide-out must not queue. */
    grid_down(0,0);grid_up();assert(!queued);
    for(int i=0;i<20;i++) grid_down(0,0);
    grid_up();assert(!queued);
    for(int i=0;i<200;i++) grid_down(0,0);
    grid_up();assert(!queued);
    for(int i=0;i<30;i++) grid_down(0,0);
    grid_down(0,1);grid_up();assert(!queued);
    expect_cmd(0,0,"stack 1");
    expect_cmd(0,1,"stack 2");
    expect_cmd(0,2,"stack 3");
    expect_cmd(1,0,"unstack 1");
    expect_cmd(1,1,"unstack 2");
    expect_cmd(1,2,"unstack 3");
    expect_cmd(2,0,"ahome");
    expect_cmd(2,1,"start");
    expect_cmd(2,2,"astatus");
    /* A busy action (pad_busy) and a pending command block new presses. */
    grid_long(0,0);assert(queued && !strcmp(queued,"stack 1"));
    assert(display_take_action(false));assert(pad_busy);
    for(int i=0;i<30;i++) grid_down(0,1);
    grid_up();assert(!queued);
    display_action_end();assert(!pad_busy);
    grid_long(0,2);assert(queued && !strcmp(queued,"stack 3"));
    for(int i=0;i<30;i++) grid_down(0,1);
    grid_up();assert(!queued);

    /* STACK -> MATCH (比赛/任务). */
    tap_raw(30,399);capture("match.ppm");
    assert(page==MATCH_PAD);
    assert(!strcmp(boxes[1].text,"切换 相机"));
    assert(!strcmp(boxes[3].text,"工位检查") && !strcmp(boxes[11].text,"行驶取放1"));
    assert(!strcmp(boxes[12].text,"长按半秒启动   运行中按停止"));
    cancelled=false;DOWN(30,100);assert(cancelled);UP();   /* top stop is immediate */
    expect_cmd(0,0,"rcheck");
    expect_cmd(0,1,"rstatus");
    expect_cmd(0,2,"race 1");
    expect_cmd(1,0,"race 2");
    expect_cmd(1,1,"rehearse 1");
    expect_cmd(1,2,"rehearse 2");
    expect_cmd(2,0,"ahome");
    expect_cmd(2,1,"start");
    expect_cmd(2,2,"link 1");
    /* Running (s_running) blocks a long press even for a new tab, but the
     * top-right stop key still aborts immediately. */
    display_begin(0);
    grid_long(0,0);assert(!queued);
    cancelled=false;DOWN(30,100);assert(cancelled);UP();
    display_finish("ok",0);

    /* MATCH -> CAMERA (相机/诊断). */
    tap_raw(30,399);capture("camera.ppm");
    assert(page==CAMERA_PAD);
    assert(!strcmp(boxes[1].text,"切换 底盘"));
    assert(!strcmp(boxes[3].text,"相机检查") && !strcmp(boxes[11].text,"屏幕检测"));
    assert(!strcmp(boxes[12].text,"长按半秒检测   相机检测不动机械臂"));
    cancelled=false;DOWN(30,100);assert(cancelled);UP();   /* top stop stays available */
    expect_cmd(0,0,"camera ping");
    expect_cmd(0,1,"camera qr");
    expect_cmd(0,2,"camera tt");
    expect_cmd(1,0,"camera ring");
    expect_cmd(1,1,"sread");
    expect_cmd(1,2,"astatus");
    expect_cmd(2,0,"sping");
    expect_cmd(2,1,"rcheck");
    expect_cmd(2,2,"lcdtest");

    /* CAMERA -> DRIVE closes the key1 cycle. */
    tap_raw(30,399);capture("drive_cycle.ppm");
    assert(page==DRIVE_PAD);
    assert(!strcmp(boxes[1].text,"切换 机械臂"));
    assert(!strcmp(boxes[12].text,"按住行驶   松手停车   夹爪长按后松开"));
    expect_jog(0,0,"jog ccw 8 10000");
    expect_jog(0,1,"jog f 8 10000");
    expect_jog(0,2,"jog cw 8 10000");
    expect_jog(1,0,"jog l 8 10000");
    expect_jog(1,2,"jog r 8 10000");
    expect_jog(2,1,"jog b 8 10000");
    cancelled=false;DOWN(240,399);assert(cancelled && !queued);UP();   /* centre stop */
    char grip[32];
    snprintf(grip,sizeof grip,"smove 4 %d",(int)GRIP_RAW_OPEN);
    grid_long(2,0);assert(queued && !strcmp(queued,grip));display_cancel_action();
    snprintf(grip,sizeof grip,"smove 4 %d",(int)GRIP_RAW_CLOSE);
    grid_long(2,2);assert(queued && !strcmp(queued,grip));display_cancel_action();

    /* Status bar: translated status + detail, including new tab commands. */
    display_set_status("race");display_note("race   Z1");pad_status();
    assert(!strcmp(boxes[13].text,"任务启动  race   Z1"));
    display_set_status("rehearse");display_note("rehearse   Z2");pad_status();
    assert(!strcmp(boxes[13].text,"演示  rehearse   Z2"));
    display_set_status("link");display_note("link");pad_status();
    assert(!strcmp(boxes[13].text,"行驶取放  link"));
    display_set_status("stack");display_note("STACK 2");pad_status();
    assert(!strcmp(boxes[13].text,"码垛  STACK 2"));
    display_set_status("unstack");display_note("UNSTACK 3");pad_status();
    assert(!strcmp(boxes[13].text,"取回  UNSTACK 3"));

    /* Top-left returns to the dashboard. */
    DOWN(30,666);UP();capture("dashboard.ppm");
    assert(page==DASH && !queued);
    assert(!strcmp(boxes[0].text,"点击进入控制"));
    /* DASH still opens DRIVE with the original hit area. */
    tap_raw(30,700);capture("drive_enter.ppm");
    assert(page==DRIVE_PAD && !queued);
    DOWN(30,666);UP();capture("dashboard_final.ppm");
    assert(page==DASH && !queued);
    return 0;
}
