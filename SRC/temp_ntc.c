#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "temp_ntc.h"
#include "v_temp_table.h"
#include "main.h"

void temp_ntc(void);
volatile int32_t 	ntc_v = 0;
volatile int32_t 	ntc_temp = 0;

int64_t ntc_cnt_to_kvolt(float x)
{
	float b = 0.0;
	float r = 0.0, s = 0.0, t = 0.0;

	b = x / 1000;

	if (x > 25453.0) { /* -20 ~ -10 °C */
		r = -310.321505;
		s = 13455.044939;
		t = -145350.855627;
	} else if (x > 23569.0) { /* -10 ~ 0 °C */
		r = -133.104909;
		s = 4442.79709;
		t = -30772.80565;
	} else if (x > 21230.0) { /* 0 ~ 10 °C */
		r = -62.424366;
		s = 1103.090411;
		t = 8677.857417;
	} else if (x > 18600.0) { /* 10 ~ 20 °C */
		r = -92.839005;
		s = 2170.401137;
		t = -272.879032;
	} else if (x > 15715.0) { /* 20 ~ 30 °C */
		r = -5.367378;
		s = -1221.710964;
		t = 32558.722102;
	} else if (x > 12896.0) { /* 30 ~ 40 °C */
		r = 6.760457;
		s = -1644.292549;
		t = 36204.486569;
	} else if (x > 10356.0) { /* 40 ~ 50 °C */
		r = 56.188752;
		s = -2926.185907;
		t = 44515.520973;
	} else if (x > 8214.0) { /* 50 ~ 60 °C */
		r = 94.489155;
		s = -3683.701896;
		t = 48252.763342;
	} else if (x > 6464.0) { /* 60 ~ 70 °C */
		r = 42.166462;
		s = -2986.347902;
		t = 46054.899073;
	}

	if (x <= 6464.0) { /* 70 ~ 80 °C */
		r = 270.884304;
		s = -6032.962319;
		t = 56191.629366;
	}

	return (int64_t)(r * b * b + s * b + t);
}

void temp_ntc(void)
{
	int32_t ntc_count = 0;

	/* 配合table將值放大10倍 */
	ntc_count = adc_read(10, 32, ADC_CH_0_MASK);	
	ntc_v = (int32_t)ntc_cnt_to_kvolt((float)ntc_count);
	ntc_temp = v_temp_fix(ntc_v);
}
