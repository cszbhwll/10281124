/* No motion from the poll callback. Dispatch only in the idle main loop. */
#include "robot_config.h"
#define PAD_STR_IMPL(x) #x
#define PAD_STR(x) PAD_STR_IMPL(x)
enum { DASH, AIM_LEFT, AIM_RIGHT, DRIVE_PAD, ARM_PAD, STACK_PAD, MATCH_PAD, CAMERA_PAD };
static bool gt_ready, pad_busy, latched, held_drive, finger, calibrated;
static int first_x, first_y, last_key=-1;
static bool swap_xy, mirror_x, mirror_y;
static unsigned last_scan, last_fresh, press_t, paint_t, queued_t;
static unsigned samples;
static const char *queued;
static unsigned return_clear;
static const char *const drive_text[]={"左转","前进","右转","左移","停止","右移","张开","后退","夹紧"};
static const char *const arm_text[]={"放入 1","放入 2","放入 3","取出 1","取出 2","取出 3","归位","六段取放","行驶取放 1"};
static const char *const stack_text[]={"码垛1","码垛2","码垛3","放入1","放入2","放入3","归位","六段取放","机械臂检查"};
static const char *const match_text[]={"工位检查","任务检查","启动1区","启动2区","演示1区","演示2区","机械臂归位","六段取放","行驶取放1"};
static const char *const camera_text[]={"相机检查","读取任务码","转盘检测","色块检测","读取位置","机械臂检查","位置检测","工位检查","屏幕检测"};
static const char *const drive_cmd[]={"jog ccw 8 10000","jog f 8 10000","jog cw 8 10000",
    "jog l 8 10000",NULL,"jog r 8 10000","smove 4 " PAD_STR(GRIP_RAW_OPEN),"jog b 8 10000","smove 4 " PAD_STR(GRIP_RAW_CLOSE)};
static const char *const arm_cmd[]={"acycle box 1","acycle box 2","acycle box 3",
    "acycle unbox 1","acycle unbox 2","acycle unbox 3","ahome","start","link 1"};
static const char *const stack_cmd[]={"stack 1","stack 2","stack 3",
    "unstack 1","unstack 2","unstack 3","ahome","start","astatus"};
static const char *const match_cmd[]={"rcheck","rstatus","race 1","race 2",
    "rehearse 1","rehearse 2","ahome","start","link 1"};
static const char *const camera_cmd[]={"camera ping","camera qr","camera tt","camera ring",
    "sread","astatus","sping","rcheck","lcdtest"};
/* All pad rows are indexed by page-DRIVE_PAD. */
static const char *const *const pad_texts[]={drive_text,arm_text,stack_text,match_text,camera_text};
static const char *const *const pad_cmds[]={drive_cmd,arm_cmd,stack_cmd,match_cmd,camera_cmd};
static const char *const pad_tabs[]={"切换 机械臂","切换 码垛","切换 任务","切换 相机","切换 底盘"};
static const char *const pad_hints[]={
    "按住行驶   松手停车   夹爪长按后松开",
    "长按半秒后松开执行   放入和取出对应盒号",
    "长按半秒执行   码垛取料归位   放入回盒中",
    "长按半秒启动   运行中按停止",
    "长按半秒检测   相机检测不动机械臂"
};
static int pad_next(int mode) {
    switch(mode){
    case DRIVE_PAD: return ARM_PAD;
    case ARM_PAD: return STACK_PAD;
    case STACK_PAD: return MATCH_PAD;
    case MATCH_PAD: return CAMERA_PAD;
    default: return DRIVE_PAD;
    }
}
static void pad_tile(unsigned i,unsigned x,unsigned y,unsigned w,unsigned h,const char *txt,unsigned color,unsigned bg) {
    boxes[i]=(region_t){x,y,w,h,1,color,bg,""};
    label(i,txt,color);
}
static void pad_show(int mode) {
    page=mode; row=cursor=0;dirty_mask=(1u<<NBOX)-1;
    queued=NULL;latched=true;last_key=-1;
    if(!page){
        memcpy(boxes,dashboard,sizeof boxes);
        label(0,"点击进入控制",AQUA);
        return_clear=480;
        panel_update();
        return;
    }
    return_clear=0;
    bool setup=mode<DRIVE_PAD,drive_pad=mode==DRIVE_PAD;
    int idx=setup?0:mode-DRIVE_PAD;
    const char *const *texts=pad_texts[idx];
    pad_tile(0,0,0,260,68,setup?"触摸方向":"返回仪表",INK,0x134c);
    pad_tile(1,260,0,280,68,setup?"按顺序点亮":pad_tabs[idx],AQUA,0x124a);
    pad_tile(2,540,0,260,68,setup?"校准中":"停止",INK,setup?0x134c:0xb165);
    for(int i=0;i<9;i++){
        bool target=(mode==AIM_LEFT && i==0)||(mode==AIM_RIGHT && i==2);
        const char *txt=setup?(target?"点击这里":""):texts[i];
        pad_tile(i+3,(i%3)*266,(i/3)*108+68,i%3==2?268:266,108,txt,
                 setup?INK:(drive_pad && i==4)?INK:i>=6?GOLD:AQUA,
                 target?0x0492:(!setup && drive_pad && i==4)?0xb165:TILE);
    }
    pad_tile(12,0,392,800,44,setup?"请点击亮色方块中心":pad_hints[idx],INK,BG);
    pad_tile(13,0,436,800,44,"",DIM,BG);
}
static bool wheel_key(int k);
static void pad_status(void) {
    if(page<DRIVE_PAD)return;
    if(finger && last_key>=3 && !wheel_key(last_key) && !latched){
        unsigned t=sys_now()-press_t;
        label(12,t>=4000?"已取消":t>=500?"松开执行   滑出取消":"长按确认",GOLD);
    }else if(held_drive) label(12,"松手停车",GOLD);
    else label(12,pad_hints[page-DRIVE_PAD],INK);
    char msg[52];
    snprintf(msg,sizeof msg,"%.28s  %.20s",translate(s_status),s_detail);
    label(13,msg,s_error?RED:DIM);
}
static int pad_key(int x,int y) {
    if(x<0||x>=800||y<0||y>=392)return -1;
    if(y<68)return x<260?0:x<540?1:2;
    if(x%266<6||x%266>259||(y-68)%108<6||(y-68)%108>101)return -1;
    return 3+(y-68)/108*3+x/266;
}
static bool wheel_key(int k) {
    return page==DRIVE_PAD && k>=3 && k<12 && k!=7 && k!=9 && k!=11;
}
static void pad_cancel(void) {
    queued=NULL;latched=true;last_key=-1;
    if(held_drive){held_drive=false;sys_set_abort(true);}
}
static void touch_sample(int state,int x,int y,unsigned now) {
    if(state==-2 || (finger && now-last_fresh>110)){
        pad_cancel();finger=false;
        if(state!=0)return;
    }
    if(state<0)return;
    last_fresh=now;
    if(state==0){
        finger=false;
        if(!latched && page>=DRIVE_PAD && last_key>=3 && samples>=3 && !held_drive && !pad_busy && !s_running &&
           !wheel_key(last_key) && now-press_t>=500 && now-press_t<4000){
            const char *cmd=pad_cmds[page-DRIVE_PAD][last_key-3];
            if(cmd){queued=cmd; queued_t=now;}
        }
        if(held_drive)pad_cancel();
        last_key=-1;latched=false; samples=0;
        return;
    }
    if(latched && !(calibrated && page>=DRIVE_PAD && (pad_busy||s_running)))return;
    finger=true;
    if(demo_panel || return_clear){pad_cancel();return;}
    if(!calibrated){
        if(s_running || pad_busy || dirty_mask || row){pad_cancel();return;}
        if(page==DASH){ pad_show(AIM_LEFT);return; }
        if(page==AIM_LEFT){ first_x=x; first_y=y;pad_show(AIM_RIGHT);return; }
        swap_xy=abs(y-first_y)>abs(x-first_x);
        int u=swap_xy?first_y:first_x,v=swap_xy?first_x:first_y;
        int r=swap_xy?y:x,t=swap_xy?x:y;
        mirror_x=u>400;mirror_y=v>240;
        if(mirror_x){u=799-u;r=799-r;}
        if(mirror_y){v=479-v;t=479-t;}
        calibrated=abs(u-133)<85 && abs(r-665)<85 && abs(v-122)<70 && abs(t-122)<70;
        pad_show(calibrated?DRIVE_PAD:AIM_LEFT);
        return;
    }
    if(swap_xy){int tmp=x;x=y;y=tmp;}
    if(mirror_x)x=799-x;
    if(mirror_y)y=479-y;
    int key=pad_key(x,y);
    if(page==DASH){
        if(!pad_busy && !s_running && x>=0 && x<332 && y>=0 && y<65)pad_show(DRIVE_PAD);
        else pad_cancel();
        return;
    }
    if(key==2 || (page==DRIVE_PAD && key==7)){
        pad_cancel();sys_set_abort(true);return;
    }
    if(latched)return;
    if(held_drive){if(key!=last_key)pad_cancel();return;}
    if(pad_busy||s_running||queued||key<0||(dirty_mask&0xfffu)||(row&&cursor<12)){pad_cancel();return;}
    if(last_key<0){
        if(key==0){pad_show(DASH);return;}
        if(key==1){pad_show(pad_next(page));return;}
        last_key=key; press_t=now; samples=0;
    }
    if(key!=last_key){pad_cancel();return;}
    ++samples;
    if(wheel_key(key) && samples>=3 && now-press_t>=100){
        queued=drive_cmd[key-3];queued_t=now;held_drive=true;
    }
}
static void pad_poll(unsigned now){
    if(!gt_ready || now-last_scan<16)return;
    last_scan=now;
    int x=0,y=0;
    int state=gt_scan(&x,&y);
    touch_sample(state,x,y,now);
    if(page && now-paint_t>=100){pad_status();paint_t=now;}
}
