/*
 * calibration_flash.h
 *
 *  Created on: 2026. 12. 14.
 *      Author: Jung-JJ
 */

#ifndef INC_CALIBRATION_FLASH_H_
#define INC_CALIBRATION_FLASH_H_

#include <stdint.h>
#include "stm32f1xx_hal.h"

HAL_StatusTypeDef CalibrationFlash_Save(
    float alignAngle,
    int8_t encoderDirection
);

HAL_StatusTypeDef CalibrationFlash_Load(
    float *alignAngle,
    int8_t *encoderDirection
);

#endif /* INC_CALIBRATION_FLASH_H_ */
