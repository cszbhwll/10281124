/* gcc -x c -I../Core/Inc -I. test_panel.inc -o panel_test */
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
    DOWN(100,20);UP();capture("left.ppm");
    DOWN(122,666);UP();capture("right.ppm");
    DOWN(122,134);UP();capture("drive.ppm");
    assert(page==DRIVE_PAD && calibrated && !queued);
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
    DOWN(30,399);UP();capture("arm.ppm");
    assert(page==ARM_PAD);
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
    DOWN(30,666);UP();capture("dashboard.ppm");
    assert(page==DASH && !queued);
    return 0;
}