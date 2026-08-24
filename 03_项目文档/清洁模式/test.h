#ifndef __TEST_H
#define __TEST_H

void Fan_PWM_Init(void);
void Fan_Set_Duty(uint16_t duty);
void Clean_Task(void *pvParameters);

#endif
