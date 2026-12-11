/*
flash_com.c
phronomorphz
*/

#include "flash_com.h"

static HAL_StatusTypeDef Flash_Erase_UserSector(void){
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error;

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks     = USER_FLASH_BANK;
    erase.Sector    = USER_FLASH_SECTOR;
    erase.NbSectors = 1;

    HAL_StatusTypeDef status =
        HAL_FLASHEx_Erase(&erase, &sector_error);

    HAL_FLASH_Lock();
    return status;
}

HAL_StatusTypeDef Flash_Write_Calib(const calib_data_t *data){
    uint64_t flash_word[4] __attribute__((aligned(32)));

    memcpy(flash_word, data, sizeof(calib_data_t));

    HAL_FLASH_Unlock();

    HAL_StatusTypeDef status =
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                          USER_FLASH_ADDR,
                          (uint32_t)flash_word);

    HAL_FLASH_Lock();

    /* Cache maintenance is mandatory on H7 */
    SCB_CleanInvalidateDCache();
    SCB_InvalidateICache();

    return status;
}

const calib_data_t *Flash_Read_Calib(void){
    return (const calib_data_t *)USER_FLASH_ADDR;
}
