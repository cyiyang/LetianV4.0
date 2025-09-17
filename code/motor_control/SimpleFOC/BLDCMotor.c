//
// Created by zhangyucong on 2023/11/4.
//

#include "BLDCMotor.h"
#include "main.h"
#include "foc_utils.h"
#include "FOCMotor.h"
#include "as5600.h"
#include "tim.h"
#include "Beep.h"
#include "mission_uart.h"
#include "FlashStorage.h"
#include "stdio.h"

int pole_pairs = 7;               //极对数 2805 7 4310 14

//下面按照极对数设置 下面的数不需要调整！！！！
float voltage_power_supply = 16.8f;         //V 供电电压Udc，使用4s电池，设定为16.8V
float voltage_limit = 0;                    //V 电压限制 逆变器输出的不失真最大正弦相电压幅值为√3Udc/3  0.577 4310 9.69 2805 4.75 
float voltage_sensor_align =0;              //V 用于传感器对齐时候的开环电压，这个电压不要太小（电机转不起来），也不要太大（烧电机）
int sensor_direction = UNKNOWN;             //传感器方向

void Motor_Init(void) {

    if (pole_pairs == 7)
    {
      voltage_limit = 4.5f;
      voltage_sensor_align = 2.0f;
    }
    else 
    {
      voltage_limit = 9.69f;
      voltage_sensor_align = 6.0f;
    }
    
    if (voltage_sensor_align > voltage_limit) //电压设定超标
        voltage_sensor_align = voltage_limit;

      
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

    MOTOR_ENABLE;

}

void FOC_Init(void) {

    if(Flash_ReadMotorParam(&pole_pairs, &zero_electric_angle,  &sensor_direction) != HAL_OK)
    {
        if (alignSensor())    //检测零点偏移量和极对数)
        {
          Flash_SaveMotorParam(pole_pairs,zero_electric_angle,sensor_direction);
          printf("Save:\r\n");
          printf("pairs:%d\t,zero_angle:%.4f\t,dir:%d\r\n",pole_pairs,zero_electric_angle,sensor_direction);
        }
    }
    else
    {
      printf("Read:\r\n");
      printf("pairs:%d\t,zero_angle:%.4f\t,dir:%d\r\n",pole_pairs,zero_electric_angle,sensor_direction);
    }

    //shaft_angle update
    angle_prev = as5600getAngle();  //getVelocity(),make sure velocity=0 after power on
    HAL_Delay(5);
    shaft_angle = shaftAngle();// shaft angle

    HAL_Delay(100);
}

uint8_t alignSensor(void) {
    long i;
    float angle;
    float mid_angle, end_angle;
    float moved;

    printf("Align sensor.\r\n");

    // find natural direction
    // move one electrical revolution forward 先正转一周
    for (i = 0; i <= 500; i++) {
        angle = _3PI_2 + _2PI * i / 500.0;
        setPhaseVoltage(voltage_sensor_align, 0, angle);
        HAL_Delay(2);
    }
    mid_angle = as5600getAngle();
    for (i = 500; i >= 0; i--)   //然后反转一周
    {
        angle = _3PI_2 + _2PI * i / 500.0;
        setPhaseVoltage(voltage_sensor_align, 0, angle);
        HAL_Delay(2);
    }
    end_angle = as5600getAngle();
    setPhaseVoltage(0, 0, 0);
    HAL_Delay(200);

    printf("mid_angle=%.4f\r\n", mid_angle);
    printf("end_angle=%.4f\r\n", end_angle);

    moved = fabs(mid_angle - end_angle);
    if ((mid_angle == end_angle) || (moved < 0.02))  //相等或者几乎没有动
    {
        printf("Failed");
        MOTOR_DISENABLE;    //电机检测不正常，关闭驱动
        return 0;
    } else if (mid_angle < end_angle) {
        sensor_direction = CCW;
    } else {
        sensor_direction = CW;
    }

    setPhaseVoltage(voltage_sensor_align, 0, _3PI_2);  //计算零点偏移角度
    HAL_Delay(700);
    zero_electric_angle = _normalizeAngle(_electricalAngle(sensor_direction * as5600getAngle(), pole_pairs));
    HAL_Delay(20);
    printf("zero_angle:");
    printf("%.4f\r\n", zero_electric_angle);

    setPhaseVoltage(0, 0, 0);
    HAL_Delay(100);

    return 1;
}

/******************************************************************************/
void setPhaseVoltage(float Uq, float Ud, float angle_el) {
    float Uout;
    uint32_t sector;
    float T0, T1, T2;
    float Ta, Tb, Tc;

    Uq = _constrain(Uq, -voltage_limit, voltage_limit);
    Ud = _constrain(Ud, -voltage_limit, voltage_limit);

    if (Ud) // only if Ud and Uq set
    {// _sqrt is an approx of sqrt (3-4% error)
        Uout = _sqrt(Ud * Ud + Uq * Uq) / voltage_power_supply;
        // angle normalisation in between 0 and 2pi
        // only necessary if using _sin and _cos - approximation functions
        angle_el = _normalizeAngle(angle_el + atan2(Uq, Ud));
    } else {// only Uq available - no need for atan2 and sqrt
        Uout = Uq / voltage_power_supply;
        // angle normalisation in between 0 and 2pi
        // only necessary if using _sin and _cos - approximation functions
        angle_el = _normalizeAngle(angle_el + _PI_2);
    }
    if (Uout > 0.577)Uout = 0.577;
    if (Uout < -0.577)Uout = -0.577;

    sector = (angle_el / _PI_3) + 1;
    T1 = _SQRT3 * _sin(sector * _PI_3 - angle_el) * Uout;
    T2 = _SQRT3 * _sin(angle_el - (sector - 1.0) * _PI_3) * Uout;
    T0 = 1 - T1 - T2;

    // calculate the duty cycles(times)
    switch (sector) {
        case 1:
            Ta = T1 + T2 + T0 / 2;
            Tb = T2 + T0 / 2;
            Tc = T0 / 2;
            break;
        case 2:
            Ta = T1 + T0 / 2;
            Tb = T1 + T2 + T0 / 2;
            Tc = T0 / 2;
            break;
        case 3:
            Ta = T0 / 2;
            Tb = T1 + T2 + T0 / 2;
            Tc = T2 + T0 / 2;
            break;
        case 4:
            Ta = T0 / 2;
            Tb = T1 + T0 / 2;
            Tc = T1 + T2 + T0 / 2;
            break;
        case 5:
            Ta = T2 + T0 / 2;
            Tb = T0 / 2;
            Tc = T1 + T2 + T0 / 2;
            break;
        case 6:
            Ta = T1 + T2 + T0 / 2;
            Tb = T0 / 2;
            Tc = T1 + T0 / 2;
            break;
        default:  // possible error state
            Ta = 0;
            Tb = 0;
            Tc = 0;
    }

    __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_1, Tc * PWM_Period);
    __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_2, Tb * PWM_Period);
    __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_3, Ta * PWM_Period);
}

/******************************************************************************/
void loopFOC(void) {
    shaft_angle = shaftAngle();// shaft angle
    electrical_angle = electricalAngle();// electrical angle - need shaftAngle to be called first
    // set the phase voltage - FOC heart function :)
    if(beepPlaying == 0) //没在蜂鸣状态则正常输出电压
    {
        setPhaseVoltage(voltage.q, voltage.d, electrical_angle);
    }
}

void setTargetVotage(float new_target) {
    voltage.q = new_target;
}

