/* Explorer V3 touch connector: PB0 clock, PF11 data, PC13 reset, PB1 interrupt.
 * Open drain software I2C, separate from the motor bus. */
static uint8_t gt_addr;
static void gt_delay(void) {
    uint32_t t=DWT->CYCCNT;
    for(unsigned i=0;i<600 && (uint32_t)(DWT->CYCCNT-t)<SystemCoreClock/400000;i++) __NOP();
}
static void gt_sda(int high) {GPIOF->BSRR=high?GPIO_PIN_11:((uint32_t)GPIO_PIN_11<<16);}
static void gt_scl(int high) {GPIOB->BSRR=high?GPIO_PIN_0:((uint32_t)GPIO_PIN_0<<16);gt_delay();}
static void gt_start(void) {gt_sda(1);gt_delay();gt_scl(1);gt_sda(0);gt_delay();gt_scl(0);}
static void gt_end(void) {gt_sda(0);gt_delay();gt_scl(1);gt_sda(1);gt_delay();}
static int gt_bit(int high) {
    gt_sda(high);gt_delay();gt_scl(1);
    int b=!!(GPIOF->IDR&GPIO_PIN_11);gt_scl(0);return b;
}
static bool gt_write(unsigned v) {
    for(int i=7;i>=0;i--) gt_bit((v>>i)&1);
    return !gt_bit(1);
}
static bool gt_io(unsigned reg,uint8_t *dst,unsigned n) {
    gt_start();
    bool ok=gt_write(gt_addr<<1)&&gt_write(reg>>8)&&gt_write(reg&255);
    if(ok && !n) ok=gt_write(0);
    if(ok && n){
        gt_start();ok=gt_write((gt_addr<<1)|1);
        for(unsigned j=0;ok && j<n;j++){
            unsigned v=0;
            for(int i=0;i<8;i++) v=(v<<1)|gt_bit(1);
            dst[j]=v;gt_bit(j+1==n);
        }
    }
    gt_end();return ok;
}
static bool gt_init(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();__HAL_RCC_GPIOF_CLK_ENABLE();
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    GPIO_InitTypeDef p={.Mode=GPIO_MODE_OUTPUT_OD,.Pull=GPIO_PULLUP,.Speed=GPIO_SPEED_FREQ_HIGH};
    gt_sda(1);gt_scl(1);
    p.Pin=GPIO_PIN_0;HAL_GPIO_Init(GPIOB,&p);p.Pin=GPIO_PIN_11;HAL_GPIO_Init(GPIOF,&p);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,GPIO_PIN_RESET);
    p.Pin=GPIO_PIN_13;p.Pull=GPIO_NOPULL;p.Mode=GPIO_MODE_OUTPUT_PP;p.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC,&p);HAL_Delay(12);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_SET);
    p.Pin=GPIO_PIN_1;HAL_GPIO_Init(GPIOB,&p);HAL_Delay(2);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,GPIO_PIN_SET);HAL_Delay(8);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);HAL_Delay(55);
    p.Mode=GPIO_MODE_INPUT;HAL_GPIO_Init(GPIOB,&p);HAL_Delay(60);
    for(unsigned i=0;i<4;i++){
        uint8_t id[5]={0};
        gt_addr=(i&1)?0x5d:0x14;
        if(gt_io(0x8140,id,4) && (id[0]=='9'||id[0]=='1') &&
           id[1]>='0' && id[1]<='9' && id[2]>='0' && id[2]<='9'){
            LOG("Touch: GT%.4s addr=0x%02X",(char*)id,gt_addr);
            return gt_io(0x814e,NULL,0);
        }
        HAL_Delay(8);
    }
    LOG("Touch: Goodix not detected; display only");
    return false;
}
/* -2 fault or multiple contacts, -1 no fresh report, 0 release, 1 single touch */
static int gt_scan(int *x,int *y) {
    uint8_t status,xy[4];
    if(!gt_io(0x814e,&status,1))return -2;
    if(!(status&128))return -1;
    int count=status&15;
    bool ok=count!=1 || gt_io(0x8150,xy,4);
    if(!gt_io(0x814e,NULL,0)||!ok||count>1)return -2;
    if(!count)return 0;
    *x=xy[0]+256*xy[1];*y=xy[2]+256*xy[3];
    return (*x<800 && *y<800)?1:-2;
}
