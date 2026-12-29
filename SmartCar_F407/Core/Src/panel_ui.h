/* Fixed geometry, RGB565. Refresh one changed scan strip per poll. */
#include "panel_font.h"
#define INK 0xffff
#define AQUA 0x3f59
#define DIM 0x9ddc
#define GOLD 0xfe09
#define RED 0xfb6c
#define BG 0x08e4
#define TILE 0x11a8
typedef struct { unsigned x,y,w,h,scale,fg,bg; char text[80]; } region_t;
static int page;
static const region_t dashboard[14]={
    {16,10,316,44,1,INK,BG,"智能搬运车  F407"},
    {352,10,180,44,1,AQUA,BG,""},
    {544,10,240,44,1,INK,BG,""},
    {16,65,464,48,1,DIM,TILE,"任务码"},
    {16,113,464,114,3,INK,TILE,""},
    {16,227,464,114,3,INK,TILE,""},
    {494,65,290,34,1,AQUA,TILE,"已抓取"},
    {494,99,290,100,2,AQUA,TILE,""},
    {494,207,290,34,1,GOLD,TILE,"已放置"},
    {494,241,290,100,2,GOLD,TILE,""},
    {16,356,768,52,1,AQUA,TILE,""},
    {16,420,768,44,1,DIM,BG,""}
};
static region_t boxes[14];
enum { NBOX=sizeof boxes/sizeof boxes[0] };
static unsigned dirty_mask, cursor, row;
static region_t drawing;
static unsigned glyph(const char **pp) {
    const unsigned char *p=(const unsigned char *)*pp;
    unsigned c=*p++;
    if(c>=0xe0 && c<0xf0 && p[0] && p[1]){
        unsigned code=((c&15)<<12)|((p[0]&63)<<6)|(p[1]&63);
        p+=2;
        for(unsigned k=95;k<sizeof codes/sizeof codes[0];k++)
            if(codes[k]==code){*pp=(const char *)p;return k;}
    }
    *pp=(const char *)p;
    return (c<32 || c>126)?31:c-32;
}
static void label(int n,const char *text,unsigned color) {
    region_t *b=&boxes[n];
    if(color==b->fg && !strcmp(text,b->text)) return;
    snprintf(b->text,sizeof b->text,"%s",text);
    b->fg=color; dirty_mask |= 1u<<n;
}
static const char *translate(const char *s) {
    static const char *const names[][2]={
        {"READY Z1","待机 / 1 区"},{"READY Z2","待机 / 2 区"},{"BOOT","系统启动"},{"HOME CHECK","开机归位"},
        {"home","机械臂归位"},{"preflight","启动检查"},{"forward A","前进 A"},
        {"forward B","前进 B"},{"parked: box round trip","停车取放"},{"camera link","相机连接"},
        {"link","行驶取放"},
        {"camera","视觉检测"},{"QR","读取任务码"},{"tt","转盘取料"},{"rough","粗加工"},
        {"stash","暂存区"},{"stack","码垛"},{"unstack","取回"},{"return","返回启停区"},{"ok","完成"},
        {"failed","任务失败"},{"stopped","已停止"},{"time","时间不足"},{"jog","底盘点动"},
        {"align","视觉对准"},{"station","工位取放"},{"track CCW","底盘左转"},
        {"race","任务启动"},{"rehearse","演示"},
        {"ARM","机械臂取放"},{"DEMO","空载演示"},{"time: return","提前返程"}
    };
    for(unsigned i=0;i<sizeof names/sizeof names[0];i++) if(!strcmp(s,names[i][0]))return names[i][1];
    return s;
}
static void panel_update(void) {
    if(!panel_on || page) return;
    char buf[52];
    if(s_mv) snprintf(buf,sizeof buf,"%u.%02u V",s_mv/1000,(s_mv/10)%100);
    else strcpy(buf,"--.-- V");
    label(1,buf,s_mv?AQUA:GOLD);
    unsigned sec=(s_running ? sys_now()-s_begin : s_elapsed)/1000;
    snprintf(buf,sizeof buf,"用时 %02u:%02u",sec/60,sec%60);
    label(2,buf,INK);
    label(4,s_task,INK); label(5,s_task2,INK);
    snprintf(buf,sizeof buf,"%02d",s_grab); label(7,buf,AQUA);
    snprintf(buf,sizeof buf,"%02d",s_place); label(9,buf,GOLD);
    label(10,translate(s_status),s_error?RED:AQUA);
    label(11,s_detail,s_error?GOLD:DIM);
}
/* Full-height numerals. One row mask per digit and scanline. */
static uint64_t digit_row(char c,int y) {
    static const unsigned char segments[]={0x3f,6,0x5b,0x4f,0x66,0x6d,0x7d,7,0x7f,0x6f};
    if(y<0 || y>=100) return 0;
    if(c=='+' || c=='-') {
        if(y>=45 && y<55) return ((1ULL<<40)-1)<<7;
        return c=='+' && y>=30 && y<70 ? 1023ULL<<22 : 0;
    }
    if(c<'0' || c>'9') return 0;
    unsigned bits=segments[c-'0'];
    uint64_t r=0;
    if((y<10 && (bits&1)) || (y>=45 && y<55 && (bits&64)) || (y>=90 && (bits&8)))
        r=((1ULL<<36)-1)<<9;
    if(y>=4 && y<96) {
        if(bits&(y<50?32:16)) r|=1023ULL<<4;
        if(bits&(y<50?2:4)) r|=1023ULL<<40;
    }
    return r;
}
static void panel_step(void) {
    if(!panel_on) return;
    if(!row){
        if(!dirty_mask) return;
        for(unsigned n=0;n<NBOX;n++){
            cursor=(cursor+1)%NBOX;
            if(dirty_mask&(1u<<cursor))break;
        }
        drawing=boxes[cursor]; dirty_mask &= ~(1u<<cursor);
        if(!drawing.w)return;
    }
    const region_t *b=&drawing;
    bool numeric=!page && (cursor==4 || cursor==5 || cursor==7 || cursor==9);
    unsigned ids[50], count=0, width=0, scale=b->scale;
    const char *p=b->text;
    while(*p && count<50){
        unsigned id=glyph(&p), w=numeric?54:(id<95?16:32)*scale;
        if(width+w>b->w) break;
        ids[count++]=id; width+=w;
    }
    unsigned rows=1600/b->w;
    if(row+rows>b->h)rows=b->h-row;
    window(b->x,b->y+row,b->w,rows);
    for(unsigned k=0;k<rows;k++,row++){
        if(page && (row<3 || row+3>=b->h)){
            for(unsigned x=0;x<b->w;x++)pixel(BG);
            continue;
        }
        unsigned left=(b->w-width)/2;
        for(unsigned x=0;x<left;x++) pixel(page && x<3?BG:b->bg);
        unsigned y=(row-(b->h-32*scale)/2)/scale;
        for(unsigned i=0;i<count;i++){
            if(numeric){
                uint64_t line=digit_row(b->text[i],(int)row-((int)b->h-100)/2);
                for(int x=0;x<54;x++,line>>=1)pixel((line&1)?b->fg:b->bg);
                continue;
            }
            unsigned id=ids[i], bits=y<32?font[id][y]:0;
            for(unsigned x=0;x<(id<95?16u:32u);x++,bits<<=1){
                uint16_t color=(bits&0x80000000u)?b->fg:b->bg;
                for(unsigned j=0;j<scale;j++) pixel(color);
            }
        }
        for(unsigned x=left+width;x<b->w;x++) pixel(page && x+3>=b->w?BG:b->bg);
    }
    if(row==b->h)row=0;
}
