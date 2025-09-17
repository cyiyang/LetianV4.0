//
// Created by zhangyucong on 2023/11/3.
//

#ifndef MYMINIFOC_CLION_AS5600_H
#define MYMINIFOC_CLION_AS5600_H


#include "i2c.h"


#define AS5600_I2C_HANDLE (hi2c1)


/*
注意:AS5600的地址0x36是指的是原始7位设备地址,而ST I2C库中的设备地址是指原始设备地址左移一位得到的设备地址
*/
#define I2C_TIME_OUT_BASE   10
#define I2C_TIME_OUT_BYTE   1

/*
注意:AS5600的地址0x36是指的是原始7位设备地址,而ST I2C库中的设备地址是指原始设备地址左移一位得到的设备地址
*/

#define AS5600_RAW_ADDR    0x36
#define AS5600_ADDR        (AS5600_RAW_ADDR << 1)


#define AS5600_RESOLUTION 4096 //12bit Resolution

#define AS5600_RAW_ANGLE_REGISTER  0x0C

extern float angle_prev;

void as5600Init(void);

uint16_t as5600GetRawAngle(void);

float as5600getAngle(void);

#endif //MYMINIFOC_CLION_AS5600_H
