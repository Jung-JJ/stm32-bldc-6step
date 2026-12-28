/*
 * bldc_driver.h
 *
 *  Created on: 2026. 12. 13.
 *      Author: Jung-JJ
 */

#ifndef INC_BLDC_DRIVER_H_
#define INC_BLDC_DRIVER_H_

#include "main.h"

#define BLDC_PWM_PERIOD 3600U

void BLDC_Driver_Init(void);
void BLDC_Driver_Enable(void);
void BLDC_Driver_Disable(void);

void BLDC_Driver_SetPWM(uint16_t u, uint16_t v, uint16_t w);

#endif /* INC_BLDC_DRIVER_H_ */
