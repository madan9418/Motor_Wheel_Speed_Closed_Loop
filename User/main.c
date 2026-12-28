#include "stm32f4xx.h"

static void encoder_init(void)
{
    SystemCoreClockUpdate();
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE);
	  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1,ENABLE);
	
		GPIO_PinAFConfig(GPIOA,GPIO_PinSource5,GPIO_AF_SPI1);
	  GPIO_PinAFConfig(GPIOA,GPIO_PinSource7,GPIO_AF_SPI1);
	  GPIO_PinAFConfig(GPIOA,GPIO_PinSource6,GPIO_AF_SPI1);
	  	
	  GPIO_InitTypeDef gpio;
	  GPIO_StructInit(&gpio);
	  gpio.GPIO_Pin = GPIO_Pin_5|GPIO_Pin_6| GPIO_Pin_7;
	  gpio.GPIO_Mode = GPIO_Mode_AF;
	  GPIO_Init(GPIOA,&gpio);
	
	  //片选
	  GPIO_SetBits(GPIOA,GPIO_Pin_4); //准备输出的值设为高(初始不被选中)
		gpio.GPIO_Pin = GPIO_Pin_4;
		gpio.GPIO_Mode = GPIO_Mode_OUT; //普通输出 由程序控制高低
		GPIO_Init(GPIOA,&gpio);
	  //确定好信号由哪几根线走
	
	  //接下来告诉SPI1这次通信由STM32发起
		SPI_InitTypeDef spi;
		SPI_StructInit(&spi);
		spi.SPI_Mode = SPI_Mode_Master;//主机负责打节拍的一方
		//告诉SPI 每次传16位  AS5047P手册规定 一帧命令占16位。
	  spi.SPI_DataSize = SPI_DataSize_16b;
		//告诉STM32每一拍到什么时候，接收方才读这一位数据
		spi.SPI_CPOL = SPI_CPOL_Low;
		spi.SPI_CPHA = SPI_CPHA_2Edge;//每个周期在第二个边沿采样
		//告诉SPI 片选由我的程序控制 
		spi.SPI_NSS =SPI_NSS_Soft;//表示使用软件片选管理
		//设置 SPI时钟速度
		spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;//把SPI时钟除以16 按当前工程时钟配置
		//每1微秒一拍  决定一拍多快
		spi.SPI_FirstBit = SPI_FirstBit_MSB;//最高位先发
		spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;//双线全双工 PA7MOSI发 PA6MISO接收
		
		SPI_Init(SPI1,&spi);
		SPI_Cmd(SPI1,ENABLE);//打开自己的收发功能
}

#include "wheel_control.h"
#include <stdio.h>
#include <string.h>

#define SAMPLE_MS 10u
#define PWM_PERIOD 800u   /* TIM4 at 16 MHz gives 20 kHz */
#define ENCODER_DIRECTION 1 /* set to -1 if forward rotation decreases angle */

static volatile uint32_t ticks;
void SysTick_Handler(void) { ++ticks; }

static int spi_wait(uint16_t flag, FlagStatus wanted)
{
    uint32_t start = ticks;
    while (SPI_I2S_GetFlagStatus(SPI1, flag) != wanted) {
        if (ticks - start >= 2u) return 0;
    }
    return 1;
}

static int transfer16(uint16_t tx, uint16_t *rx)
{
    int ok;
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);
    ok = spi_wait(SPI_I2S_FLAG_TXE, SET);
    if (ok) {
        SPI_I2S_SendData(SPI1, tx);
        ok = spi_wait(SPI_I2S_FLAG_RXNE, SET);
    }
    if (ok) {
        *rx = SPI_I2S_ReceiveData(SPI1);
        ok = spi_wait(SPI_I2S_FLAG_BSY, RESET);
    }
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
    return ok;
}

static int encoder_read(uint16_t address, uint16_t *data)
{
    uint16_t reply, command = 0x4000u | address;
    if (!even_parity(command)) command |= 0x8000u;
    if (!transfer16(command, &reply) || !transfer16(0x0000u, &reply)) return 0;
    if (!even_parity(reply) || (reply & 0x4000u)) return 0;
    *data = reply & 0x3fffu;
    return 1;
}

static void outputs_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef oc;
    USART_InitTypeDef uart;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4 | RCC_APB1Periph_USART2, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Pin = GPIO_Pin_6;
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4);
    GPIO_Init(GPIOB, &gpio);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Period = PWM_PERIOD - 1u;
    TIM_TimeBaseInit(TIM4, &timer);
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = 0;
    TIM_OC1Init(TIM4, &oc);
    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_Cmd(TIM4, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);
    GPIO_Init(GPIOA, &gpio);
    USART_StructInit(&uart);
    uart.USART_BaudRate = 115200;
    USART_Init(USART2, &uart);
    USART_Cmd(USART2, ENABLE);
}

enum Mode { STOP, OPEN, CLOSED };
static enum Mode mode;
static unsigned target, duty;
static float rpm, integral;
static uint16_t angle;
static int have_sample, have_speed;
static const char *fault = "START";
static uint32_t last_motion;
static char output[128];
static unsigned tx_index;

static void set_duty(unsigned permille)
{
    duty = permille;
    TIM_SetCompare1(TIM4, PWM_PERIOD * duty / 1000u);
}

static void stop_motor(void)
{
    set_duty(0);
    mode = STOP;
    target = 0;
    integral = 0;
}

static void sample(unsigned dt)
{
    uint16_t diag, current, ignored;
    if (dt > 20 || !encoder_read(0x3ffcu, &diag) ||
        (diag & 0x0f00u) != 0x0100u || !encoder_read(0x3fffu, &current)) {
        stop_motor();
        fault = dt > 20 ? "TIMING" : "ENCODER";
        have_sample = have_speed = 0;
        rpm = 0;
        /* Reading ERRFL clears a latched protocol error. */
        encoder_read(0x0001u, &ignored);
        return;
    }
    if (have_sample) {
        float measured = wheel_rpm(ENCODER_DIRECTION * wheel_delta(current, angle), dt);
        rpm = have_speed ? rpm + 0.25f * (measured - rpm) : measured;
        have_speed = 1;
    }
    angle = current;
    have_sample = 1;
    if (mode != STOP && rpm < -5.0f) {
        stop_motor();
        fault = "DIRECTION";
        return;
    }
    if (mode == CLOSED) set_duty(wheel_pi((float)target - rpm, dt, &integral));
    if (duty < 150 || rpm >= 2.0f) last_motion = ticks;
    else if (ticks - last_motion >= 1000u) {
        stop_motor();
        fault = "STALL";
        return;
    }
    if (strcmp(fault,"START")==0 || strcmp(fault,"ENCODER")==0 ||
        strcmp(fault,"TIMING")==0) fault = "OK";
}

static void command(const char *line)
{
    enum Mode next;
    unsigned value = 0;
    if (strcmp(line,"stop")==0) { stop_motor(); fault = "OK"; return; }
    if (strncmp(line,"rpm ",4)==0) { next=CLOSED; line+=4; }
    else if (strncmp(line,"pwm ",4)==0) { next=OPEN; line+=4; }
    else { fault="COMMAND"; return; }
    if (*line == 0) { fault="COMMAND"; return; }
    for (; *line; ++line) {
        if (*line<'0' || *line>'9' || value>1000u) { fault="COMMAND"; return; }
        value=value*10u+(unsigned)(*line-'0');
    }
    if (value > (next==OPEN ? 1000u : 300u)) { fault="RANGE"; return; }
    stop_motor();
    if (!value) { fault="OK"; return; }
    if (!have_speed) { fault="ENCODER"; return; }
    last_motion=ticks;
    mode=next;
    if (mode==OPEN) set_duty(value); else target=value;
    fault="OK";
}

static void poll_serial(void)
{
    static char line[32];
    static unsigned length;
    static int discard;
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        char c = (char)USART2->DR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) discard=1;
        if (c=='\r' || c=='\n') {
            line[length]=0;
            if (discard) fault="UART";
            else if (length) command(line);
            length=0; discard=0;
        } else if (length < sizeof(line)-1 && c>=32 && c<=126) line[length++]=c;
        else discard=1;
    }
    if (output[tx_index] && USART_GetFlagStatus(USART2, USART_FLAG_TXE))
        USART_SendData(USART2,(uint8_t)output[tx_index++]);
}

int main(void)
{
    uint32_t last, report;
    encoder_init();
    outputs_init();
    SysTick_Config(SystemCoreClock / 1000u);
    last=report=ticks;
    strcpy(output,"ms,mode,target_rpm,angle,rpm_x10,duty_permille,status\r\n");
    while (1) {
        uint32_t now=ticks, elapsed=now-last;
        if (elapsed>=SAMPLE_MS) { last=now; sample(elapsed); }
        poll_serial();
        if (now-report>=100u && !output[tx_index]) {
            report=now;
            sprintf(output,"%lu,%s,%u,%u,%ld,%u,%s\r\n",(unsigned long)now,
                    mode==CLOSED?"PI":mode==OPEN?"PWM":"STOP",
                    target,angle,(long)(rpm*10),duty,fault);
            tx_index=0;
        }
    }
}
