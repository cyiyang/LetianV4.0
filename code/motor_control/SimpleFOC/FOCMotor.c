//
// Created by zhangyucong on 2023/11/4.
//

#include "FOCMotor.h"
#include "foc_utils.h"
#include "as5600.h"
#include "BLDCMotor.h"

float shaft_angle;      //当前机械角度
float electrical_angle; //当前电角度

DQVoltage_s voltage;    //DQ坐标系 电压

float zero_electric_angle;//电角度与机械角度的零点偏差

/******************************************************************************/
// shaft angle calculation
float shaftAngle(void)
{
    // if no sensor linked return previous value ( for open loop )
    //if(!sensor) return shaft_angle;
    return sensor_direction*as5600getAngle();
}

/******************************************************************************/
float electricalAngle(void)
{
    return _normalizeAngle((shaft_angle) * pole_pairs - zero_electric_angle);
}
/******************************************************************************/


