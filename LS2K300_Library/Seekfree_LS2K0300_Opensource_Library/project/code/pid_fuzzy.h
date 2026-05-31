#ifndef PID_FUZZY_H
#define PID_FUZZY_H

#include "zf_common_headfile.hpp"

class FuzzyPIDController
{
public:
    int pwml = 0;
    int pwmr = 0;
    int encoder_left = 0;
    int encoder_right = 0;

    void Speed_Measure(float speed_act);
    void madasudu();

private:
    float last_track_err = 0.0f;
    float last_err_l = 0.0f;
    float last_err2_l = 0.0f;
    float last_err_r = 0.0f;
    float last_err2_r = 0.0f;
};

extern FuzzyPIDController fuzzy_pid;

#endif
