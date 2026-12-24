#include "pid.h"

void IncPID_Init(IncPID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    IncPID_Reset(pid);
}

void IncPID_Reset(IncPID_t *pid)
{
    pid->err_prev1 = 0.0f;
    pid->err_prev2 = 0.0f;
    pid->output = 0.0f;
}

int8_t IncPID_Update(IncPID_t *pid, float target, float measured)
{
    /* Stop immediately and clear integrator/history when target is near zero */
    if (target > -0.1f && target < 0.1f) {
        IncPID_Reset(pid);
        return 0;
    }

    float err = target - measured;
    float du = pid->kp * (err - pid->err_prev1)
             + pid->ki * err
             + pid->kd * (err - 2.0f * pid->err_prev1 + pid->err_prev2);

    pid->output += du;
    if (pid->output > pid->out_max) {
        pid->output = pid->out_max;
    } else if (pid->output < pid->out_min) {
        pid->output = pid->out_min;
    }

    pid->err_prev2 = pid->err_prev1;
    pid->err_prev1 = err;

    if (pid->output >= 0.0f) {
        return (int8_t)(pid->output + 0.5f);
    }
    return (int8_t)(pid->output - 0.5f);
}
