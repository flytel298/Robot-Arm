#include "stm32f10x.h"
#include "Delay.h"

uint32_t fac_us;
uint32_t fac_ms;
void SysTick_Init(void) {
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8); // 选择时钟源
    fac_us = SystemCoreClock / 8 / 1000000; // 计算1微秒的计数值
    fac_ms = fac_us * 1000; // 计算1毫秒的计数值
}

void delay_us(uint32_t nus) {
    uint32_t temp;
    SysTick->LOAD = fac_us * nus; // 设置重装载值
    SysTick->VAL = 0x00; // 清空计数器
    SysTick->CTRL = 0x01; // 启动定时器
    do {
        temp = SysTick->CTRL; // 读取当前倒计数值
    } while ((temp & 0x01) && (!(temp & (1 << 16)))); // 等待时间到达
    SysTick->CTRL = 0x00; // 关闭定时器
    SysTick->VAL = 0x00; // 清空计数器
}

void delay_ms(uint16_t nms) {
    uint32_t temp;
    SysTick->LOAD = fac_ms * nms; // 设置重装载值
    SysTick->VAL = 0x00; // 清空计数器
    SysTick->CTRL = 0x01; // 启动定时器
    do {
        temp = SysTick->CTRL; // 读取当前倒计数值
    } while ((temp & 0x01) && (!(temp & (1 << 16)))); // 等待时间到达
    SysTick->CTRL = 0x00; // 关闭定时器
    SysTick->VAL = 0x00; // 清空计数器
}
