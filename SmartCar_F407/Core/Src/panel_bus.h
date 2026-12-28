/* Explorer F407 NE4, 16-bit asynchronous bus, RS=A6. Only display.c uses it. */
#include "stm32f4xx_hal.h"
#define PANEL_REG  (*(volatile uint16_t *)0x6C000000u)
#define PANEL_DATA (*(volatile uint16_t *)0x6C000080u)
static void reg16(unsigned reg,unsigned val) { PANEL_REG=reg; PANEL_DATA=val; }
static unsigned get8(unsigned reg) {
    PANEL_REG=reg;
    __DSB();
    return PANEL_DATA & 255u;
}
static void span(unsigned reg,unsigned a,unsigned b) {
    reg16(reg,a>>8); reg16(reg+1,a&255);
    reg16(reg+2,b>>8); reg16(reg+3,b&255);
}
static void window(unsigned x,unsigned y,unsigned w,unsigned h) {
    span(0x2A00,x,x+w-1); span(0x2B00,y,y+h-1);
    PANEL_REG=0x2C00;
}
static inline void pixel(uint16_t c) { PANEL_DATA=c; }
static void panel_page(int page) {
    reg16(0xf000,0x55); reg16(0xf001,0xaa); reg16(0xf002,0x52);
    reg16(0xf003,8); reg16(0xf004,page);
}
static void panel_init(void) {
    __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE(); __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_FSMC_CLK_ENABLE();
    GPIO_InitTypeDef pin={.Pin=GPIO_PIN_15,.Mode=GPIO_MODE_OUTPUT_PP,.Speed=GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOB,&pin);
    pin.Mode=GPIO_MODE_AF_PP; pin.Alternate=GPIO_AF12_FSMC; pin.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
    pin.Pin=0xC733; HAL_GPIO_Init(GPIOD,&pin); /* 0,1,4,5,8..10,14,15 */
    pin.Pin=0xFF80; HAL_GPIO_Init(GPIOE,&pin);
    pin.Pin=GPIO_PIN_12; HAL_GPIO_Init(GPIOF,&pin); HAL_GPIO_Init(GPIOG,&pin);
    FSMC_Bank1->BTCR[6]=0;
    FSMC_Bank1->BTCR[7]=12u|(60u<<8);
    FSMC_Bank1E->BWTR[6]=4u|(7u<<8);
    FSMC_Bank1->BTCR[6]=FSMC_BCR1_MWID_0|FSMC_BCR1_WREN|FSMC_BCR1_EXTMOD|FSMC_BCR1_MBKEN;
    HAL_Delay(120);
    unsigned hi=get8(0xdb00), lo=get8(0xdc00);
    unsigned id=(hi<<8)|lo;
    if (id!=0x8000 && id!=0x5510) {
        panel_page(1);
        hi=get8(0xc500); lo=get8(0xc501);
        id=(hi<<8)|lo;
    }
    LOG("LCD: ID=0x%04X %s",id,(id==0x8000 || id==0x5510)?"NT35510 800x480":"unknown, serial only");
    if (id!=0x8000 && id!=0x5510) return;
    panel_page(1);
    /* AVDD, AVEE, VCL, VGH, VGL and their charge pumps. */
    static const uint8_t rails[][2]={{0xb0,13},{0xb6,52},{0xb1,13},{0xb7,52},
        {0xb2,0},{0xb8,36},{0xb3,15},{0xb9,52},{0xb5,8},{0xba,36}};
    for(unsigned i=0;i<sizeof rails/sizeof rails[0];++i)
        for(int j=0;j<3;++j) reg16((rails[i][0]<<8)+j,rails[i][1]);
    reg16(0xbf00,1);
    for(int r=0xbc00;r<=0xbd00;r+=256) {reg16(r,0);reg16(r+1,0x78);reg16(r+2,0);}
    reg16(0xbe00,0); reg16(0xbe01,0x64);
    static const uint16_t curve[]={0x33,0x34,0x3a,0x4a,0x5c,0x81,0xa6,0xe5,0x113,0x154,0x182,
        0x1ca,0x200,0x201,0x234,0x267,0x284,0x2a4,0x2b7,0x2cf,0x2de,0x2f2,0x2fe,0x310,0x333,0x36d};
    for(int r=0xd100;r<=0xd600;r+=256)
        for(unsigned j=0;j<sizeof curve/sizeof curve[0];++j) {
            reg16(r+2*j,curve[j]>>8); reg16(r+2*j+1,curve[j]&255);
        }
    panel_page(0);
    reg16(0xb100,0xcc);reg16(0xb101,0);reg16(0xb600,5);
    reg16(0xb700,0x70);reg16(0xb701,0x70);
    reg16(0xb800,1);reg16(0xb801,3);reg16(0xb802,3);reg16(0xb803,3);
    reg16(0xbc00,2);reg16(0xbc01,0);reg16(0xbc02,0);
    reg16(0xc900,0xd0);reg16(0xc901,2);reg16(0xc902,0x50);reg16(0xc903,0x50);reg16(0xc904,0x50);
    reg16(0x3a00,0x55);reg16(0x3600,0x68);
    PANEL_REG=0x1100;HAL_Delay(125);
    window(0,0,800,480);
    for(int i=0;i<800*480;i++) pixel(0x08e4);
    PANEL_REG=0x2900; HAL_Delay(20);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
    panel_on=true;
}
