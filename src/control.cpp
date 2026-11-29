#include "control.hpp"
#include "common.hpp"
#include <math.h>

uint16_t filter_rpm(uint16_t rpm);

// to maximize resolution, want to shift left as much as possible before converting to int so that coeff * shift is 15 bits or less

#define Vff_COEFF_SHIFT 15 // max of about 16 for p of 1 (16-log2(Vff))
#define Vff 0.08            // throttle counts per rpm
#define LOOPS_PER_Vff_ADJ 50 //Number of loops per vff adjust (if one, will take 2^(Vff_COEFF_SHIFT-RPM_SHIFT) to adjust by 1)
#define Vff_MAX_ADJ_RATIO 0.5 // Max adjustment of Vff, ratio, give or take one loop of adjustment

#define P_COEFF_SHIFT 14
#define Kp 0.5 // throttle counts per rpm error
#define Kp_Low 0.2
#define Kp_LOW_RPM RPM_2_RAW(2000)
#define Kp_LOW_BP RPM_2_RAW(5000)

#define I_COEFF_SHIFT 20 // max of like 22 for i of 1 (because of extra scaling for loop time)
#define Ki 0.8           // throttle counts per rpm*second of iacc

#define Vff_int FLOAT_2_INT16(Vff, Vff_COEFF_SHIFT - RPM_SHIFT)
#define Kp_int FLOAT_2_INT16(Kp, P_COEFF_SHIFT - RPM_SHIFT)
#define Kp_Low_int FLOAT_2_INT16(Kp_Low, P_COEFF_SHIFT - RPM_SHIFT)
#define Ki_int FLOAT_2_INT16(Ki *main_loop_halfmicros / 2000000, I_COEFF_SHIFT)

#define IACC_MAX (1l<<17)

void run_control(uint16_t filtered_rpm, uint16_t speed_tgt, bool dir_tgt, uint16_t *throttle_ptr, bool *motor_dir, ControlLogStruct *logStruct)
{
    static bool current_dir;
    static int32_t iacc; // LSB of 1 rpm*loop
    uint16_t throttle;
    int16_t scheduled_Kp;
    static int16_t dynamic_Vff = Vff_int;

    if (filtered_rpm == 0) // clipped to 0 at low speeds
    {
        *motor_dir = dir_tgt;
        current_dir = dir_tgt;
    }
    else // not changing direction
    {
        *motor_dir = current_dir;
        if (dir_tgt != current_dir) // slow down for direction change
        {
            speed_tgt = 0;
            iacc = 0;
        }
    }

    int32_t error = (int32_t)speed_tgt - (int32_t)filtered_rpm; // have headroom of 15 bits until overflow

    if (
        (
            ((iacc > -IACC_MAX) && (iacc < IACC_MAX)) 
            || ((iacc > IACC_MAX) && (error < 0)) 
            || ((iacc < -IACC_MAX) && (error > 0))
        )
    )
    {
        iacc += RAW_2_RPM(error);//convert lsb
    }

    //Adjust Vff to minimize I
    if(abs(error) < RPM_2_RAW(500) && speed_tgt > RPM_2_RAW(500))
    {
        constexpr int16_t max_adjust = Vff_MAX_ADJ_RATIO * Vff_int;
        static uint8_t loops_since_last_adjust = 0;
        if(loops_since_last_adjust == LOOPS_PER_Vff_ADJ)
        {
            loops_since_last_adjust = 0;
            if(iacc>0)
            {
                if(dynamic_Vff<Vff_int+max_adjust)
                {
                    dynamic_Vff++;
                }
            }
            else
            {
                if(dynamic_Vff>Vff_int-max_adjust)
                {
                    dynamic_Vff--;
                }
            }
        }
        loops_since_last_adjust++;
    }


    //Gain-schedule Kp to prevent instability at low speeds
    if(filtered_rpm<Kp_LOW_RPM)
    {
        scheduled_Kp = Kp_Low_int;
    }
    else if(filtered_rpm<Kp_LOW_BP)
    {
        constexpr uint16_t bp_range = Kp_LOW_BP-Kp_LOW_RPM;
        constexpr uint16_t kp_range = Kp_int-Kp_Low_int;
        uint16_t amount_above_base = filtered_rpm-Kp_LOW_RPM;
        scheduled_Kp = Kp_Low_int+((int32_t)amount_above_base)*kp_range/bp_range;
    }
    else
    {
        scheduled_Kp = Kp_int;
    }


    int32_t vff_term = ((int32_t)speed_tgt * dynamic_Vff) >> Vff_COEFF_SHIFT;
    int32_t p_term = (error * scheduled_Kp) >> P_COEFF_SHIFT;
    int32_t i_term = (iacc * Ki_int) >> I_COEFF_SHIFT;
    int32_t pid_rq = vff_term + p_term + i_term;

    if ((pid_rq > 0)&&(speed_tgt!=0))
    {
        if (pid_rq <= 1000)
        {
            throttle = pid_rq;
        }
        else
        {
            throttle = 1000;
        }
    }
    else
    {
        throttle = 0; // could cause problems to command negative duty cycle to active brake because the rpm feedback is unsigned
        // if(pid_rq>=-1000)
        // {
        //     throttle = -pid_rq;
        // }
    }

    logStruct->error = error;
    logStruct->iacc = iacc;
    logStruct->dynamic_Vff = dynamic_Vff;
    logStruct->vff_term = vff_term;
    logStruct->scheduled_kp = scheduled_Kp;
    logStruct->p_term = p_term;
    logStruct->i_term = i_term;
    logStruct->pid_rq = pid_rq;

    *throttle_ptr = throttle;
}
