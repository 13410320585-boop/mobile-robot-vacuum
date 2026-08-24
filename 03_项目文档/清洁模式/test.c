#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_tim.h"
#include "stm32f4xx_rcc.h"
#include "test.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"     // 必须加，解决 vTaskDelay 问题

// 15kHz PWM 鼓风机
#define PWM_PSC     3
#define PWM_ARR     1399

#include "usartx.h"   // 一定要加
// 替换成工程真实的串口3接收数据
extern RECEIVE_DATA Receive_Data;

void Fan_PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct;
    TIM_OCInitTypeDef TIM_OCStruct;

    // 开时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM12, ENABLE);

    // PB14
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    // 正确复用功能
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_TIM12);

    // 定时器配置
    TIM_TimeBaseStruct.TIM_Prescaler = PWM_PSC;
    TIM_TimeBaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStruct.TIM_Period = PWM_ARR;
    TIM_TimeBaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM12, &TIM_TimeBaseStruct);

    // PWM 配置：低电平有效
    TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCStruct.TIM_Pulse = 0;
    TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_Low;
    TIM_OC1Init(TIM12, &TIM_OCStruct);

    TIM_OC1PreloadConfig(TIM12, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM12, ENABLE);
    
    // 初始化时不启动，等待指令
    // TIM_Cmd(TIM12, ENABLE);
}

void Fan_Set_Duty(uint16_t duty)
{
    if(duty > PWM_ARR)
        duty = PWM_ARR;
    
    TIM_SetCompare1(TIM12, duty);
}

//=============================================
// 清洁任务
//=============================================
void Clean_Task(void *pvParameters)
{
    (void)pvParameters;

    while(1)
    {
        // 判断是否收到一帧完整数据（你工程是11字节）
        if (Receive_Data.buffer[0] == FRAME_HEADER &&
            Receive_Data.buffer[10] == FRAME_TAIL)
        {
            // 接收数据转字符串（安全判断）
            if (strstr((char*)Receive_Data.buffer, "clean_start") != NULL)
            {
                Fan_Set_Duty(1399);
                TIM_Cmd(TIM12, ENABLE);
            }
            if (strstr((char*)Receive_Data.buffer, "clean_stop") != NULL)
            {
                TIM_Cmd(TIM12, DISABLE);
                Fan_Set_Duty(0);
            }
            // 清空
            memset(Receive_Data.buffer, 0, 11);
        }

        vTaskDelay(20);
    }
}
