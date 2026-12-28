/*
 * encoder.c
 *
 *  Created on: 2026. 12. 13.
 *      Author: Jung-JJ
 */


#include "encoder.h"

extern I2C_HandleTypeDef hi2c1;

HAL_StatusTypeDef Encoder_ReadRaw(uint16_t *raw)
{
    uint8_t rxData[2];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        AS5600_ADDRESS,
        AS5600_RAW_ANGLE,
        I2C_MEMADD_SIZE_8BIT,
        rxData,
        2,
        5
    );

    if (status != HAL_OK)
    {
        return status;
    }

    *raw = ((uint16_t)(rxData[0] & 0x0F) << 8)
           | rxData[1];

    return HAL_OK;
}

HAL_StatusTypeDef Encoder_ReadAngle(float *angle)
{
    uint16_t raw;

    HAL_StatusTypeDef status = Encoder_ReadRaw(&raw);

    if (status != HAL_OK)
    {
        return status;
    }

    *angle = (float)raw * 360.0f / AS5600_RESOLUTION;

    return HAL_OK;
}

HAL_StatusTypeDef Encoder_ReadStatus(uint8_t *status)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        AS5600_ADDRESS,
        AS5600_STATUS,
        I2C_MEMADD_SIZE_8BIT,
        status,
        1,
        5
    );
}
