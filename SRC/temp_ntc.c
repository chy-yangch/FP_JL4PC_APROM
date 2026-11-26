#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "temp_ntc.h"
#include "main.h"

void temp_ntc(void);
volatile int32_t 	ntc_v = 0;
volatile int32_t 	ntc_temp = 0;

//void temp_ntc(void)
//{
//	int32_t ntc_count = 0;

//	/* 配合table將值放大10倍 */
//	ntc_count = adc_read(10, 32, ADC_CH_0_MASK);	
//	ntc_v = (int32_t)ntc_cnt_to_kvolt((float)ntc_count);
//	ntc_temp = v_temp_fix(ntc_v);
//}
