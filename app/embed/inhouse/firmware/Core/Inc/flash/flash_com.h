/*
flash_com.h
phronomorphz
*/

#ifndef FLASH_COM_H_
#define FLASH_COM_H_

#include <stdint.h>
#include "main.h"

#define USER_FLASH_ADDR   0x080E0000U   // Bank 2, Sector 7
#define USER_FLASH_SECTOR FLASH_SECTOR_7
#define USER_FLASH_BANK   FLASH_BANK_2
#define CALIB_MAGIC  0xCA1BDA7AU


typedef struct
{
    uint32_t magic;
    float offset_x;
    float offset_y;
    float offset_z;
    float scale_x;
    float scale_y;
    float scale_z;
    uint32_t crc;
} calib_data_t;

static HAL_StatusTypeDef Flash_Erase_UserSector(void);
HAL_StatusTypeDef Flash_Write_Calib(const calib_data_t *data);

#endif /*FLASH_COM_H_*/