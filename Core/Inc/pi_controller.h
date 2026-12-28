/*
 * pi_controller.h
 *
 *  Created on: 2026. 12. 14.
 *      Author: Jung-JJ
 */

#ifndef INC_PI_CONTROLLER_H_
#define INC_PI_CONTROLLER_H_

typedef struct
{
    float kp;
    float ki;

    float integral;

    float outputMin;
    float outputMax;

} PI_Controller_t;

void PI_Reset(PI_Controller_t *pi);

float PI_Update(PI_Controller_t *pi,
                float error,
                float dt);


#endif /* INC_PI_CONTROLLER_H_ */
