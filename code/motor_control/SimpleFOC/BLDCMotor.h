//
// Created by zhangyucong on 2023/11/4.
//

#ifndef SIMPLEFOC_BLDCMOTOR_H
#define SIMPLEFOC_BLDCMOTOR_H

#include "main.h"

#define MOTOR_ENABLE HAL_GPIO_WritePin(DRV_EN_GPIO_Port,DRV_EN_Pin,GPIO_PIN_SET)
#define MOTOR_DISENABLE HAL_GPIO_WritePin(DRV_EN_GPIO_Port,DRV_EN_Pin,GPIO_PIN_RESET)
#define PWM_Period 1280

typedef enum
{
    CW      = 1,  //clockwise
    CCW     = -1, // counter clockwise
    UNKNOWN = 0   //not yet known or invalid state
} Direction;

extern int sensor_direction;
extern float voltage_power_supply;
extern float voltage_limit;
extern float voltage_sensor_align;
extern int  pole_pairs;

void Motor_Init(void);
void FOC_Init(void);
uint8_t alignSensor(void);
void setPhaseVoltage(float Uq, float Ud, float angle_el);
void loopFOC(void);
void setTargetVotage(float new_target);
float velocityOpenloop(float target_velocity);

#endif //SIMPLEFOC_BLDCMOTOR_H
