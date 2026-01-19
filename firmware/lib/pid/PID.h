#ifndef PID_H
#define PID_H

#include "Arduino.h"

typedef float FLOAT;
typedef int INT;
#define MAX_NUMBER 1000000000000

class PID
{
    public:
        PID(FLOAT h, FLOAT u_low, FLOAT u_high, FLOAT kp, FLOAT ki, FLOAT td);
        void init(FLOAT h, FLOAT u_low, FLOAT u_high, FLOAT kp, FLOAT ki, FLOAT td); 
        void reset();
        
        void set_params(FLOAT kp, FLOAT ki, FLOAT td);
        void set_low_high_u(FLOAT low, FLOAT high);
        void set_deadband_comp(FLOAT c_stick_pos, FLOAT c_stick_neg);
       
        FLOAT compute(FLOAT uc, FLOAT y);

    private:
        FLOAT deadband(FLOAT c_wanted );
        void update_states();
    
    private:
// Signals
        FLOAT m_uc;                  /* Input  : Set Point                      */
        FLOAT m_y;                   /* Input  : Measured Variable              */
        FLOAT m_u;                   /* Output : Controller Output              */
        FLOAT m_v;                   /* Output : Limited Controller Output      */
//States
        FLOAT m_I;                   /* Integral Part                           */
        FLOAT m_D;                   /* Derivative Part                         */
        FLOAT m_y_old;               /* Delayed Measured Variable               */ 
//Parameters
        FLOAT m_K;                   /* Controller Gain                          */
        FLOAT m_Ti;                  /* Integral Time                            */
        FLOAT m_Td;                  /* Derivative Time                          */
        FLOAT m_Tt;                  /* Reset Time                               */
        FLOAT m_N;                   /* Maximum Derivative Gain                  */
        FLOAT m_b;                   /* Fraction of Setpoint in Prop. Term       */
        FLOAT m_u_low;               /* Low Output Limit                         */
        FLOAT m_u_high;              /* High Output Limit                        */
        FLOAT m_h;                   /* Sampling Period                          */
        FLOAT m_bi, m_ar, m_bd, m_ad;

        FLOAT m_c_stick_pos;
        FLOAT m_c_stick_neg;
        FLOAT m_pos_scale;
        FLOAT m_neg_scale;
};

#endif
