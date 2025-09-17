//
// Created by zhangyucong on 2023/11/3.
//

#include "as5600.h"

#define abs(x) ((x)>0?(x):-(x))
#define _2PI 6.28318530718
//参考资料：https://blog.csdn.net/xiaoyuanwuhui/article/details/118970127
//static修饰全局变量 限制了作用域为本文件，其他文件不可使用
static float angle_data_prev = 0; //上次位置
static float full_rotation_offset; //转过的整圈数
float angle_prev;//之前的角度

static int i2cWrite(uint8_t dev_addr, uint8_t *pData, uint32_t count) {
    int status;
    int i2c_time_out = I2C_TIME_OUT_BASE + count * I2C_TIME_OUT_BYTE;

    status = HAL_I2C_Master_Transmit(&AS5600_I2C_HANDLE, dev_addr, pData, count, i2c_time_out);
    return status;
}

static int i2cRead(uint8_t dev_addr, uint8_t *pData, uint32_t count) {
    int status;
    int i2c_time_out = I2C_TIME_OUT_BASE + count * I2C_TIME_OUT_BYTE;

    status = HAL_I2C_Master_Receive(&AS5600_I2C_HANDLE, (dev_addr | 1), pData, count, i2c_time_out);
    return status;
}

uint16_t as5600GetRawAngle(void) {
    uint16_t raw_angle;
    uint8_t buffer[2] = {0};
    uint8_t raw_angle_register = AS5600_RAW_ANGLE_REGISTER;

    i2cWrite(AS5600_ADDR, &raw_angle_register, 1);
    i2cRead(AS5600_ADDR, buffer, 2);
    raw_angle = ((uint16_t) buffer[0] << 8) | (uint16_t) buffer[1];
    return raw_angle;
}

//弧度制
float as5600getAngle(void) {
    float angle_data = as5600GetRawAngle();

    float d_angle = angle_data - angle_data_prev;
    if (abs(d_angle) > (0.8 * AS5600_RESOLUTION)) {
        full_rotation_offset += (d_angle > 0 ? -_2PI : _2PI);
    }
    angle_data_prev = angle_data;

    if (full_rotation_offset >= (_2PI * 1000)) //转动圈数过多后浮点数精度下降，并导致堵转，每隔一千圈归零一次
    {                                        //这个问题针对电机长时间连续转动；如果不是长时间一个方向转动也可以屏蔽掉这几句
        full_rotation_offset = 0;
        angle_prev = angle_prev - _2PI * 1000;
    }
    if (full_rotation_offset <= (-_2PI * 1000)) {
        full_rotation_offset = 0;
        angle_prev = angle_prev + _2PI * 1000;
    }

    return (full_rotation_offset + (angle_data / (float) AS5600_RESOLUTION) * _2PI);
}

void as5600Init(void) {
    /* init i2c interface */

    /* init var */
    full_rotation_offset = 0;
    angle_data_prev = as5600GetRawAngle();
    HAL_Delay(5);
    angle_prev = as5600getAngle();
}

