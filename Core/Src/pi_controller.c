/*
 * pi_controller.c
 *
 *  Created on: 2026. 12. 14.
 *      Author: Jung-JJ
 */


#include "pi_controller.h"

void PI_Reset(PI_Controller_t *pi)
{
    pi->integral = 0.0f;
}


float PI_Update(PI_Controller_t *pi,
                float error,
                float dt)
{
    /* Proportional term */
    float pTerm = pi->kp * error;

    /* Output before integration */
    float output = pTerm + pi->integral;

    /* Conditional integration */
    if (!((output >= pi->outputMax && error > 0.0f) ||
          (output <= pi->outputMin && error < 0.0f)))
    {
        pi->integral += pi->ki * error * dt;
    }

    /* PI output */
    output = pTerm + pi->integral;

    /* Output saturation */
    if (output > pi->outputMax)
        output = pi->outputMax;

    else if (output < pi->outputMin)
        output = pi->outputMin;

    return output;
}
