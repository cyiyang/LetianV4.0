//
// Created by zhangyucong on 2023/11/23.
//
#include "tim.h"
#include "Beep.h"
#include "BLDCMotor.h"
#include "foc_utils.h"

uint8_t beepPlaying = 0;   //当前是否在蜂鸣状态


//根据蜂鸣周期配置并触发定时器
void Beep_Play(uint16_t period)
{
    if(period!=0)
    {
        __HAL_TIM_SetAutoreload(&htim1,period/2);
        HAL_TIM_Base_Start_IT(&htim1);
        beepPlaying = 1;
    }
    else
    {
        HAL_TIM_Base_Stop_IT(&htim1);
        beepPlaying = 0;
    }
}

//播放一串音符
void Beep_PlayNotes(uint8_t num, uint16_t notes[][2])
{
    for(uint8_t i=0; i<num; i++)
    {
        Beep_Play(notes[i][0]);
        HAL_Delay(notes[i][1]);
    }
    Beep_Play(0);
}

//蜂鸣中断处理，在定时器中断回调中调用
void Beep_IRQHandler(void)
{
    static uint8_t flipFlag = 0;
    if(targetVotage == 0)
    {
        setPhaseVoltage(voltage_limit/2, 0, _PI/3 * flipFlag); //使磁场方向在0-PI/3间震荡
        flipFlag = !flipFlag;
    }
}

void Motor_PlaySong(void)
{
  Beep_PlayNotes(3,(uint16_t[][2]){{T_H1,200},{T_H3,200},{T_H5,500}}); //播放开机音效
}
