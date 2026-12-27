/* Off-board renderer for the actual LCD strip writer. */
#include <assert.h>
static unsigned char rgb[480][800][3];
static unsigned px,py,x0,x1,y1;
static void panel_init(void) {
    panel_on=true;
    for(int y=0;y<480;y++)for(int x=0;x<800;x++){
        rgb[y][x][0]=8;rgb[y][x][1]=28;rgb[y][x][2]=32;
    }
}
static void window(unsigned x,unsigned y,unsigned w,unsigned h) {
    assert(x+w<=800 && y+h<=480 && py==y1);
    px=x0=x;py=y;x1=x+w;y1=y+h;
}
static void pixel(uint16_t v) {
    assert(py<y1);
    rgb[py][px][0]=(v>>11)*255/31;
    rgb[py][px][1]=((v>>5)&63)*255/63;
    rgb[py][px][2]=(v&31)*255/31;
    if(++px==x1){px=x0;py++;}
}
