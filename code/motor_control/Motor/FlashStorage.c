//
// Created by zhangyucong on 2023/11/22.
//

#include "FlashStorage.h"
#include "stm32f1xx_hal_flash.h"
#include "stm32f1xx_hal_flash_ex.h"

//C6T6 FLASH 大小为32K RAM 10K 的 RAM 
#define FLASH_STORAGE_PARAM_ADDR 0x08007800 //电机结构参数存在Flash第30页
#define FLASH_STORAGE_ID_ADDR 0x08007C00 //电机ID存在Flash第31页
#define FLASH_STORAGE_AVAIL_FLAG 0xA5A5A5A5 //Flash数据有效标志

static void Flash_ErasePage(uint32_t PageAddress)
{
    HAL_FLASH_Unlock();                           //解锁扇区
    FLASH_EraseInitTypeDef erase;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;      //标明Flash执行页面只做擦除操作
    erase.PageAddress = PageAddress; //擦除电机结构参数
    erase.NbPages = 1;                            //只擦除一页
    uint32_t error = 0;
    HAL_StatusTypeDef result;
    result=HAL_FLASHEx_Erase(&erase, &error);
    if((result!=HAL_OK )||(error!=0xFFFFFFFF))
    {
       
    }
    HAL_FLASH_Lock();

}

void Flash_EraseAllPages(void)
{
    HAL_FLASH_Unlock();                           //解锁扇区
    FLASH_EraseInitTypeDef erase;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;      //标明Flash执行页面只做擦除操作
    erase.PageAddress = FLASH_STORAGE_PARAM_ADDR; //从第30页开始
    erase.NbPages = 2;                            //擦除2页
    uint32_t error = 0;
    HAL_StatusTypeDef result;
    result=HAL_FLASHEx_Erase(&erase, &error);
    if((result!=HAL_OK )||(error!=0xFFFFFFFF))
    {
       
    }
    HAL_FLASH_Lock();
}

//将电机ID存入Flash
void Flash_SaveMotorID(uint8_t id)
{
    Flash_ErasePage(FLASH_STORAGE_ID_ADDR);
    HAL_FLASH_Unlock();

    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_ID_ADDR, FLASH_STORAGE_AVAIL_FLAG);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_ID_ADDR+4, id);

    HAL_FLASH_Lock();
}


//将电机结构参数存入Flash
void Flash_SaveMotorParam(int poles, float zero_elec_angle, int dir)
{
    Flash_ErasePage(FLASH_STORAGE_PARAM_ADDR);
    HAL_FLASH_Unlock();
    uint32_t buf[4];
    buf[0] = FLASH_STORAGE_AVAIL_FLAG;
    buf[1] = *((uint32_t*)&poles);
    buf[2] = *((uint32_t*)&zero_elec_angle);
    buf[3] = *((uint32_t*)&dir);
    for(uint8_t i=0; i<4; i++)
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_PARAM_ADDR+i*4, buf[i]);

    HAL_FLASH_Lock();
}


//从Flash中读取电机ID
uint8_t Flash_ReadMotorID(void)
{
    uint32_t *buf = (uint32_t*)FLASH_STORAGE_ID_ADDR;
    if(buf[0] != FLASH_STORAGE_AVAIL_FLAG)
        return 0;
    return buf[1];
}

//从Flash中读取电机结构参数
HAL_StatusTypeDef Flash_ReadMotorParam(int* poles, float* zero_elec_angle, int* dir)
{

    uint32_t *buf = (uint32_t*)FLASH_STORAGE_PARAM_ADDR;
    if(buf[0] != FLASH_STORAGE_AVAIL_FLAG)
        return HAL_ERROR;
    *poles = *((int*)&buf[1]);
    *zero_elec_angle = *((float*)&buf[2]);
    *dir = *((int*)&buf[3]);
     
    return HAL_OK;
}


