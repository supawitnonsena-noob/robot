#ifndef PPM_Signal_h_
#define PPM_Signal_h_

#if defined(ARDUINO) && ARDUINO >= 100
#include "Arduino.h"
#elif defined(WIRING)
#include "Wiring.h"
#else
#include "WProgram.h"
#include "pins_arduino.h"
#endif

typedef struct {
    uint64_t    cur_tick, prv_tick, chg_tick;
	int32_t     chg_ticks[15], chg_tick_kept[15], channels[7], idx_count;
} PPM_Signal_internal_state_t;

class PPM_Signal
{
public:
	PPM_Signal(uint8_t pin) {
		pinMode(pin, INPUT);
	    static_ppm_signal = &ppm_signal;	
        delayMicroseconds(2000);
        attachInterrupt(digitalPinToInterrupt(pin), isr, FALLING);
	}

    inline int32_t * read_rc() 
    {
        int i, j = 0, k = 0;
        for (k = 14; k > -1; k--) 
        {
            if (ppm_signal.chg_tick_kept[k] > 5000) 
                j = k; //detecting separation space 10000us in that another array
        }
        for (i = 1; i <= 6; i++) 
            ppm_signal.channels[i] = (ppm_signal.chg_tick_kept[i + j] - 1000); //assign 6 channel values after separation space
        return ppm_signal.channels; 
    }
    
    static PPM_Signal_internal_state_t * static_ppm_signal;
private:
    PPM_Signal_internal_state_t ppm_signal;

    static void read_me(PPM_Signal_internal_state_t * arg)
    {
  //this code reads value from RC reciever from PPM pin (Pin 2 or 3)
  //this code gives channel values from 0-1000 values
  //    -: ABHILASH :-                  //
        arg->cur_tick = micros();            //store time value a when pin value falling
        arg->chg_tick = arg->cur_tick - arg->prv_tick; //calculating time inbetween two peaks
        arg->prv_tick = arg->cur_tick;            //
        arg->chg_ticks[arg->idx_count] = arg->chg_tick;         //storing 15 value in array
        arg->idx_count = arg->idx_count + 1;
        if (arg->idx_count == 15) 
        {
            for (int j = 0; j < 15; j++) 
                arg->chg_tick_kept[j] = arg->chg_ticks[j];
            arg->idx_count = 0;
        }
    }//copy store all values from temporary array another array after 15 reading
    
    static void isr(void)
    {
        read_me( static_ppm_signal );
    }

};

#endif
