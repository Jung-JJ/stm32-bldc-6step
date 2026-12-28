/*
 * calibration_flash.c
 *
 *  Created on: 2026. 12. 14.
 *      Author: Jung-JJ
 */

#include "calibration_flash.h"
#include "stm32f1xx_hal.h"
#include <string.h>

/* CRC-32/ISO-HDLC */
#define CRC32_POLYNOMIAL  0xEDB88320U
#define CRC32_INIT        0xFFFFFFFFU
#define CRC32_XOR_OUT     0xFFFFFFFFU

#define CALIB_MAGIC    0x43414C42U
#define CALIB_VERSION  1U

typedef struct
{
    uint32_t magic;
    uint32_t version;
    float alignAngle;
    int32_t encoderDirection;
    uint32_t crc;

} CalibrationData_t;

extern const uint32_t __calib_flash_start__;

#define CALIB_FLASH_ADDR ((uintptr_t)&__calib_flash_start__)

static HAL_StatusTypeDef CalibrationFlash_Erase(void)
{
    FLASH_EraseInitTypeDef eraseInit = {0};
    uint32_t pageError = 0U;

    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.PageAddress = CALIB_FLASH_ADDR;
    eraseInit.NbPages = 1U;

    return HAL_FLASHEx_Erase(&eraseInit, &pageError);
}

static HAL_StatusTypeDef CalibrationFlash_Program(uint32_t address, uint32_t data)
{
    return HAL_FLASH_Program(
        FLASH_TYPEPROGRAM_WORD,
        address,
        data
    );
}

static HAL_StatusTypeDef CalibrationFlash_ProgramData(const CalibrationData_t *data)
{
    const uint8_t *ptr = (const uint8_t *)data;
    uint32_t word;
    HAL_StatusTypeDef status;

    for (size_t offset = 4U; offset < sizeof(CalibrationData_t); offset += 4U)
    {
        memcpy(&word, ptr + offset, sizeof(word));

        status = CalibrationFlash_Program(CALIB_FLASH_ADDR + offset, word);

        if (status != HAL_OK)
        {
            return status;
        }
    }

    return CalibrationFlash_Program(CALIB_FLASH_ADDR, data->magic);
}

static uint32_t CalibrationFlash_CalculateCRC(const uint8_t *data, size_t length)
{
    uint32_t crc = CRC32_INIT;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= (uint32_t)data[i];

        for (uint8_t bit = 0; bit < 8U; bit++)
        {
            if (crc & 0x00000001U)
            {
                crc = (crc >> 1) ^ CRC32_POLYNOMIAL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return crc ^ CRC32_XOR_OUT;
}

HAL_StatusTypeDef CalibrationFlash_Save(float alignAngle, int8_t encoderDirection)
{
    CalibrationData_t data = {0};
    HAL_StatusTypeDef status;

    if (!(alignAngle >= 0.0f && alignAngle < 360.0f))
    {
        return HAL_ERROR;
    }

    if (encoderDirection != 1 && encoderDirection != -1)
    {
        return HAL_ERROR;
    }

    data.magic = CALIB_MAGIC;
    data.version = CALIB_VERSION;
    data.alignAngle = alignAngle;
    data.encoderDirection = encoderDirection;

    data.crc = CalibrationFlash_CalculateCRC(
        (const uint8_t *)&data,
        offsetof(CalibrationData_t, crc)
    );

    status = HAL_FLASH_Unlock();

    if (status != HAL_OK)
    {
        return status;
    }

    status = CalibrationFlash_Erase();

    if (status == HAL_OK)
    {
        status = CalibrationFlash_ProgramData(&data);
    }

    if (HAL_FLASH_Lock() != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (status != HAL_OK)
    {
        return status;
    }

    if (memcmp(&data, (const void *)CALIB_FLASH_ADDR, sizeof(data)) != 0)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef CalibrationFlash_Load(float *alignAngle, int8_t *encoderDirection)
{
    CalibrationData_t data;

    if (alignAngle == NULL || encoderDirection == NULL)
    {
        return HAL_ERROR;
    }

    memcpy(&data, (const void *)CALIB_FLASH_ADDR, sizeof(data));

    if (data.magic != CALIB_MAGIC)
    {
        return HAL_ERROR;
    }

    if (data.version != CALIB_VERSION)
    {
        return HAL_ERROR;
    }

    uint32_t calculatedCRC = CalibrationFlash_CalculateCRC(
        (const uint8_t *)&data,
        offsetof(CalibrationData_t, crc)
    );

    if (calculatedCRC != data.crc)
    {
        return HAL_ERROR;
    }

    if (!(data.alignAngle >= 0.0f && data.alignAngle < 360.0f))
    {
        return HAL_ERROR;
    }

    if (data.encoderDirection != 1 && data.encoderDirection != -1)
    {
        return HAL_ERROR;
    }

    *alignAngle = data.alignAngle;
    *encoderDirection = (int8_t)data.encoderDirection;

    return HAL_OK;
}
