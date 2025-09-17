//
// Created by zhangyucong on 2023/11/4.
//

#ifndef SIMPLEFOC_FOCMOTOR_H
#define SIMPLEFOC_FOCMOTOR_H

#include "foc_utils.h"

extern float shaft_angle;      //当前机械角度
extern float electrical_angle; //当前电角度

extern DQVoltage_s voltage;    //DQ坐标系 电压


extern float zero_electric_angle;//电角度与机械角度的零点偏差

float shaftAngle(void);
float electricalAngle(void);

#endif //SIMPLEFOC_FOCMOTOR_H
