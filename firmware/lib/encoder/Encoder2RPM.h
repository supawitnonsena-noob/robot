/* Encoder Library, for measuring quadrature encoded signals
 * http://www.pjrc.com/teensy/td_libs_Encoder.html
 * Copyright (c) 2011,2013 PJRC.COM, LLC - Paul Stoffregen <paul@pjrc.com>
 *
 * Version 1.2 - fix -2 bug in C-only code
 * Version 1.1 - expand to support boards with up to 60 interrupts
 * Version 1.0 - initial release
 * 
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 * 
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 * 
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */


#ifndef Encoder2RPM_h_
#define Encoder2RPM_h_

#if defined(ARDUINO) && ARDUINO >= 100
    #include "Arduino.h"
#endif
// FILTER_SAMPLES must be odd number only.
#define FILTER_SAMPLES 7
// All the data needed by interrupts is consolidated into this ugly struct
// to facilitate assembly language optimizing of the speed critical update.
// The assembly code uses auto-incrementing addressing modes, so the struct
// must remain in exactly this order.

class Encoder2RPM
{
public:
	Encoder2RPM(int counts_per_rev) {
		counts_per_rev_ = counts_per_rev;
	}

	int32_t digitalSmooth(int32_t rawIn)
	{
		int32_t j = 0, k = 0, temp = 0, top = 0, bottom = 0;
		long total = 0;
		static int32_t i;
		static int32_t sorted[FILTER_SAMPLES];
		boolean done = 0;

		i = (i+1)%FILTER_SAMPLES;
		sensSmoothArray[i] = rawIn;
		for( j=0; j < FILTER_SAMPLES; j++ )
			sorted[j] = sensSmoothArray[j];
		while( done != 1 )
		{
			done = 1;
			for( j=0; j < (FILTER_SAMPLES - 1); j++ )
			{
				if( sorted[j] > sorted[j + 1] )
				{
					temp = sorted[j+1];
					sorted[j+1] = sorted[j];
					sorted[j] = temp;
					done = 0;
				}
			}
		}
		bottom = max(((FILTER_SAMPLES * 15) / 100), 1);
		top = min((((FILTER_SAMPLES * 85)/100) + 1), (FILTER_SAMPLES - 1));
		for( j = bottom; j < top; j++ )
		{
			total += sorted[j];
			k++;
		}
		return total/k;	
	}

	double getRPM(int raw_ticks){
		long encoder_ticks = digitalSmooth(raw_ticks);
		//this function calculates the motor's RPM based on encoder ticks and delta time
		unsigned long current_time = millis();
		unsigned long dt = current_time - prev_update_time_;

		//convert the time from milliseconds to minutes
		double dtm = (double)dt / 60000.;
		double delta_ticks = encoder_ticks - prev_encoder_ticks_;

		//calculate wheel's speed (RPM)

		prev_update_time_ = current_time;
		prev_encoder_ticks_ = encoder_ticks;
		
		return (delta_ticks / counts_per_rev_) / dtm;
	}

private:
	int counts_per_rev_;
	unsigned long prev_update_time_;
    long prev_encoder_ticks_;
 	int32_t sensSmoothArray[FILTER_SAMPLES];
};

#endif
