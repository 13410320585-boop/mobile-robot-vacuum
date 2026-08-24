#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_tim.h"
#include "stm32f4xx_rcc.h"
#include "test.h"
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "usartx.h"

extern RECEIVE_DATA Receive_Data;

/************************************************
 * TIM12_CH1 -> PB14
 * STM32F407VET6
 * PWM = 25kHz
 ************************************************/
#define PWM_PSC    3
#define PWM_ARR    839

void Fan_PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_OCInitTypeDef TIM_OCStruct;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM12, ENABLE);

    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_PinAFConfig(GPIOB,
                     GPIO_PinSource14,
                     GPIO_AF_TIM12);

    TIM_BaseStruct.TIM_Prescaler     = PWM_PSC;
    TIM_BaseStruct.TIM_Period        = PWM_ARR;
    TIM_BaseStruct.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_BaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;

    TIM_TimeBaseInit(TIM12,
                     &TIM_BaseStruct);

    TIM_OCStruct.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;

    TIM_OCStruct.TIM_Pulse       = 0;

    /* 先用高电平有效测试 */
    TIM_OCStruct.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(TIM12,
                &TIM_OCStruct);

    TIM_OC1PreloadConfig(TIM12,
                         TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM12,
                         ENABLE);

    /* 上电直接启动PWM */
    TIM_Cmd(TIM12,
            ENABLE);
}

void Fan_Set_Duty(uint16_t duty)
{
    if(duty > PWM_ARR)
        duty = PWM_ARR;

    TIM_SetCompare1(TIM12,
                    duty);
}
