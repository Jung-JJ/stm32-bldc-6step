/*
 * encoder.h
 *
 *  Created on: 2026. 12. 13.
 *      Author: Jung-JJ
 */

#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_

#include "main.h"

#define AS5600_ADDRESS       (0x36U << 1)
#define AS5600_RAW_ANGLE     0x0CU
#define AS5600_STATUS        0x0BU
#define AS5600_RESOLUTION    4096.0f

/* STATUS bits: MD(0x20) detected, ML(0x10) too weak, MH(0x08) too strong */
#define AS5600_STATUS_MASK   0x38U
#define AS5600_STATUS_MD     0x20U
#define ENCODER_MAGNET_OK(status) \
    (((status) & AS5600_STATUS_MASK) == AS5600_STATUS_MD)

HAL_StatusTypeDef Encoder_ReadRaw(uint16_t *raw);
HAL_StatusTypeDef Encoder_ReadAngle(float *angle);
HAL_StatusTypeDef Encoder_ReadStatus(uint8_t *status);

#endif /* INC_ENCODER_H_ */
