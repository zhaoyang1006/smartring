/******************************************************************************
  * @file     dht11_usart.c
  * @brief    野火指南者 STM32F103 —— DHT11 温湿度经 USART1 打印（单文件自包含版）
  *
  * 说明：
  *   本文件把 DHT11 驱动、SysTick 延时、USART1 串口和 main() 全部整合在一个
  *   .c 文件里，不依赖工程中的 bsp_dht11.c/.h 与 bsp_delay.c，可直接拿去用。
  *
  * 使用方法（二选一）：
  *   1) 用它替换工程的 main.c（推荐）：把本文件改名为 main.c 覆盖原文件；
  *   2) 把它加入工程，但必须把原来的 main.c 从工程中移除，否则两个 main() 冲突。
  *      同时建议把 bsp_dht11.c 也从工程移除（本文件已自带驱动，避免多余符号）。
  *
  * 硬件接线（指南者 JP4 排针）：
  *   DHT11 DATA -> PE6（JP4 的 E6）
  *   DHT11 VCC  -> 3.3V 或 5V
  *   DHT11 GND  -> GND（必须与 STM32 共地）
  *   DATA 与 VCC 之间接 4.7kΩ 上拉电阻（带 PCB 的小模块通常已内置，可省）
  *
  * 串口参数：USART1 PA9(TX) / PA10(RX)，115200 - 8 - N - 1
  * 功能：上电等 2s 越过传感器初始化期，之后每 2s 读一次温湿度并打印到串口助手。
  *
  * 协议依据：奥松电子 DHT11 说明书（2022-12）第 5 节单总线时序。
  ******************************************************************************/
#include "stm32f10x.h"

/*==================== 1. 引脚配置（按实际接线修改） ====================*/
#define DHT11_GPIO_PORT    GPIOE
#define DHT11_GPIO_PIN     GPIO_Pin_6
#define DHT11_GPIO_CLK     RCC_APB2Periph_GPIOE

/*==================== 2. 私有 SysTick 延时 ====================*/
/* 用私有函数名，避免与 bsp_delay.c 的 Delay_ms/Delay_us 冲突 */

/** @brief 毫秒延时（SysTick 轮询，不占中断） */
static void dht_delay_ms(uint32_t ms)
{
    uint32_t reload = SystemCoreClock / 1000U - 1U;

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD  = reload;
    SysTick->VAL   = 0U;
    SysTick->CTRL  = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms--)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) { }
    }

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
}

/** @brief 微秒延时（SysTick 轮询） */
static void dht_delay_us(uint32_t us)
{
    uint32_t ticks = (SystemCoreClock / 1000000U) * us - 1U;

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD  = ticks;
    SysTick->VAL   = 0U;
    SysTick->CTRL  = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) { }

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
}

/*==================== 3. DHT11 单总线驱动 ====================*/
#define DHT11_OK             0u
#define DHT11_ERR_TIMEOUT    1u
#define DHT11_ERR_CHECKSUM   2u

typedef struct {
    uint8_t humi_int;    /* 湿度整数 %RH */
    uint8_t humi_dec;    /* 湿度小数（DHT11 实际恒为 0） */
    uint8_t temp_int;    /* 温度整数 ℃（已去符号位） */
    uint8_t temp_dec;    /* 温度小数（DHT11 实际恒为 0） */
    uint8_t temp_neg;    /* 0=正温度，1=负温度 */
} DHT11_Data_TypeDef;

#define DHT11_DQ_HIGH()   GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_DQ_LOW()    GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_DQ_READ()   GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)

/* 数据线切换为输入（内部上拉，空闲保持高电平） */
static void dht_io_in(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin   = DHT11_GPIO_PIN;
    g.GPIO_Mode  = GPIO_Mode_IPU;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &g);
}

/* 数据线切换为推挽输出 */
static void dht_io_out(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin   = DHT11_GPIO_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &g);
}

static void dht_gpio_config(void)
{
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);
    dht_io_in();
    DHT11_DQ_HIGH();
}

/** @brief 等待数据线变为 level，带超时；0=等到，1=超时 */
static uint8_t dht_wait_level(uint8_t level, uint16_t us)
{
    while (DHT11_DQ_READ() != level)
    {
        dht_delay_us(1);
        if (--us == 0u)
        {
            return 1u;
        }
    }
    return 0u;
}

/** @brief 读一个字节（高位先传） */
static uint8_t dht_read_byte(void)
{
    uint8_t i;
    uint8_t byte = 0u;

    for (i = 0u; i < 8u; i++)
    {
        dht_wait_level(0, 100);     /* 等本数据位低电平到来 */
        dht_wait_level(1, 100);     /* 等低电平结束（约 54us） */
        dht_delay_us(40);           /* 采样：0 的高仅 24us 已变低；1 的高 71us 仍为高 */
        byte <<= 1;
        if (DHT11_DQ_READ() != 0u)
        {
            byte |= 0x01u;
        }
    }
    return byte;
}

/** @brief 读一次温湿度；返回 DHT11_OK / ERR_TIMEOUT / ERR_CHECKSUM */
static uint8_t dht_read_data(DHT11_Data_TypeDef *data)
{
    uint8_t buf[5];
    uint8_t i;
    uint8_t sum;

    /* 主机起始信号：拉低 20ms，释放 13us，切回输入 */
    dht_io_out();
    DHT11_DQ_LOW();
    dht_delay_ms(20);
    DHT11_DQ_HIGH();
    dht_io_in();
    dht_delay_us(13);

    /* 等响应：低 83us + 高 87us */
    if (dht_wait_level(0, 100) != 0u) { return DHT11_ERR_TIMEOUT; }
    if (dht_wait_level(1, 200) != 0u) { return DHT11_ERR_TIMEOUT; }
    if (dht_wait_level(0, 200) != 0u) { return DHT11_ERR_TIMEOUT; }

    /* 读 5 字节（40 bit） */
    for (i = 0u; i < 5u; i++)
    {
        buf[i] = dht_read_byte();
    }

    /* 校验 */
    sum = (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]);
    if (sum != buf[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    /* 解析 */
    data->humi_int = buf[0];
    data->humi_dec = buf[1];
    data->temp_int = (uint8_t)(buf[2] & 0x7Fu);
    data->temp_dec = (uint8_t)(buf[3] & 0x0Fu);
    data->temp_neg = (uint8_t)((buf[3] & 0x80u) ? 1u : 0u);

    return DHT11_OK;
}

/*==================== 4. USART1 串口 ====================*/
static void usart1_init(void)
{
    /* PA9=TX(复用推挽 50MHz=0xB)，PA10=RX(浮空输入=0x4) */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN;
    GPIOA->CRH &= ~((uint32_t)0xFF << 4);
    GPIOA->CRH |=  ((uint32_t)0x4B << 4);

    USART1->BRR = (uint16_t)0x0271;   /* 72MHz / 115200 */
    USART1->CR1 = (uint16_t)(USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);
}

static void usart1_send_char(uint16_t ch)
{
    while (!(USART1->SR & USART_SR_TXE)) { }
    USART1->DR = ch;
}

static void usart1_send_string(const char *str)
{
    while (*str)
    {
        usart1_send_char((uint16_t)*str++);
    }
}

static void usart1_send_number(uint16_t num)
{
    char buf[4];
    uint8_t i = 0u;

    if (num == 0u)
    {
        usart1_send_char('0');
        return;
    }
    while (num > 0u)
    {
        buf[i++] = (char)('0' + (num % 10u));
        num /= 10u;
    }
    while (i > 0u)
    {
        usart1_send_char((uint16_t)buf[--i]);
    }
}

static void dht11_print(const DHT11_Data_TypeDef *dht)
{
    usart1_send_string("Humidity: ");
    usart1_send_number(dht->humi_int);
    usart1_send_char('.');
    usart1_send_number(dht->humi_dec);
    usart1_send_string(" %RH, Temperature: ");
    if (dht->temp_neg)
    {
        usart1_send_char('-');
    }
    usart1_send_number(dht->temp_int);
    usart1_send_char('.');
    usart1_send_number(dht->temp_dec);
    usart1_send_string(" C\r\n");
}

/*==================== 5. 主程序 ====================*/
int main(void)
{
    DHT11_Data_TypeDef dht;
    uint8_t ret;

    usart1_init();
    usart1_send_string("\r\n=== DHT11 Temperature & Humidity (USART1 115200) ===\r\n");
    usart1_send_string("Read every 2s. DHT11 DATA = PE6.\r\n");

    dht_gpio_config();
    dht_delay_ms(2000);              /* 上电等 2s 越过传感器初始化期 */

    while (1)
    {
        /* 连续读 2 次：第一次触发采集，取第二次为当前值 */
        ret = dht_read_data(&dht);
        dht_delay_ms(2000);
        ret = dht_read_data(&dht);

        if (ret == DHT11_OK)
        {
            dht11_print(&dht);
        }
        else if (ret == DHT11_ERR_CHECKSUM)
        {
            usart1_send_string("DHT11 checksum error, data discarded.\r\n");
        }
        else
        {
            usart1_send_string("DHT11 no response, check wiring.\r\n");
        }
        /* 上面已延时 2s，满足两次通信间隔 >= 2s 的要求 */
    }
}
