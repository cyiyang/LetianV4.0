//
// Created by zhangyucong on 2023/11/25.
//

#include "mission_loop.h"
#include "stdint.h"
//电机转速计算
#include "foc_utils.h"
#include "stm32f1xx_hal.h"
#include "mission_can.h"
#include "FOCMotor.h"
#include "SimpleKalman.h"
#include "mission_uart.h"
#include "as5600.h"
#include "stdio.h"

#define speedLpfLen 5
float speed;//RPM
float filteredAngle;//经过卡尔曼滤波过的机械角度 rad/s

float Motor_SpeedCalcProcess(float angle_now) {
    static float speedLpfBuf[speedLpfLen] = {0}; //存放5个filteredAngle

    float curSpeed = (angle_now - speedLpfBuf[0]) * 1000 / speedLpfLen / _2PI * 60;//1000是1000ms == 1s

    for (uint8_t i = 0; i < speedLpfLen - 1; i++)
        speedLpfBuf[i] = speedLpfBuf[i + 1];
    speedLpfBuf[speedLpfLen - 1] = angle_now;

    return  curSpeed;
}

void LED_Blink(void) {
    if (HAL_GetTick() % 200 == 0) {
      HAL_GPIO_TogglePin(LED_GPIO_Port,LED_Pin);
    }
}

void mission_loop(void) {
    LED_Blink();
    CAN_offlineCheckProcess();
    speed=Motor_SpeedCalcProcess(filteredAngle);
    if (HAL_GetTick() % 2)
        CAN_SendState(shaft_angle, speed);
    filteredAngle = Kalman_Filter(&angleFilter, shaft_angle);

}
