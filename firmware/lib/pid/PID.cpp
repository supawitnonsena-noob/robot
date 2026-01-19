#include "Arduino.h"
#include "PID.h"

PID::PID(FLOAT h, FLOAT u_low, FLOAT u_high, FLOAT kp, FLOAT ki, FLOAT td)
{
    init(h, u_low, u_high, kp, ki, td);
}

void PID::init(FLOAT h, FLOAT u_low, FLOAT u_high, FLOAT kp, FLOAT ki, FLOAT td)
{
    m_h = h;
    m_u_low = u_low;
    m_u_high = u_high;
    m_K = kp;
    if( ki != 0 )
        m_Ti = 1./ki;
    else
        m_Ti = MAX_NUMBER;
    m_Td = td;

    m_I = 0;
    m_D = 0;
    m_y_old = 0;
    m_Tt = 10;
    m_N = 10;
    m_b = 1;
   
    m_uc = 0;

    m_c_stick_pos = 0.;
    m_c_stick_neg = 0.;
    m_pos_scale = 1.;
    m_neg_scale = 1.;

    if( m_u_low == 0 )
        m_u_low = 0.0000000001;
    if( m_u_high == 0 )
        m_u_high = 0.0000000001;

    m_bi = m_K * m_h / m_Ti;
    m_ar = m_h / m_Tt;
    m_bd = m_K * m_N * m_Td / (m_Td + m_N * m_h);
    m_ad = m_Td / (m_Td + m_N * m_h);
}

void PID::set_deadband_comp(FLOAT c_stick_pos, FLOAT c_stick_neg)
{
    m_c_stick_pos = c_stick_pos;
    m_c_stick_neg = c_stick_neg;
    m_pos_scale = ( m_u_high - m_c_stick_pos ) / m_u_high;
    m_neg_scale = ( m_u_low - m_c_stick_neg ) / m_u_low; 
}

void PID::reset()
{
    m_I = 0.;
    m_D = 0.;
    m_y_old = 0.;
    m_u = 0.;
    m_v = 0.;

    m_c_stick_pos = 0.;
    m_c_stick_neg = 0.;
    m_pos_scale = 1.;
    m_neg_scale = 1.;
}

FLOAT PID::compute(FLOAT uc, FLOAT y)
{
    m_u = uc;
    m_y = y;

    if( fabs(m_y - m_uc) < 0.0001 )
    {
        m_u = 0;
        return m_u;
    }
    /* Proportional Part */
    FLOAT P = m_K * (m_b * m_uc - m_y);

    /* Derivative Part */
    m_D = m_ad * m_D - m_bd * (m_y - m_y_old);

    /* Calculate Control Signal */
    m_v = P + m_I + m_D;

    /* Handle Actuator Limitations */
    m_u = deadband( m_v ); 
    /*
    if (m_v < m_u_low)
        m_u = m_u_low;
    else if (m_v > m_u_high)
        m_u = m_u_high;
    else
        m_u = m_v;
    */
    update_states();
    return m_u;
}

void PID::update_states()
{
    /* Integral Part */
    m_y_old = m_y;
    
    if( fabs(m_y - m_uc) < 0.0001 )
        return;
    if( fabs(m_u - m_u_low) < 0.001 || fabs(m_u - m_u_high) < 0.001 )
        return;
    m_I = m_I + m_bi * (m_uc - m_y) + m_ar * (m_u - m_v);
}

FLOAT PID::deadband(FLOAT c_wanted )
{
    FLOAT c_adjusted;
    if( c_wanted == 0 )
        c_adjusted = 0;
    else if( c_wanted > 0 )
    {
        c_adjusted = m_c_stick_pos + m_pos_scale * c_wanted;
        if( c_adjusted > m_u_high )
            c_adjusted = m_u_high;
    }
    else
    {
        c_adjusted = m_c_stick_neg + m_neg_scale * c_wanted;
        if( c_adjusted  < m_u_low )
            c_adjusted = m_u_low;	
    }
    return c_adjusted;
}

void PID::set_params(FLOAT kp, FLOAT ki, FLOAT td)
{
    m_K = kp;
    if( ki != 0 )
        m_Ti = 1./ki;
    else
        m_Ti = MAX_NUMBER;
    m_Td = td;

    m_bi = m_K * m_h / m_Ti;
    m_ar = m_h / m_Tt;
    m_bd = m_K * m_N * m_Td / (m_Td + m_N * m_h);
    m_ad = m_Td / (m_Td + m_N * m_h);
}
