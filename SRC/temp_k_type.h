
#include "Nano1X2Series.h"

#ifndef __TEMP_K_TYPE_H__
#define __TEMP_K_TYPE_H__

#ifdef  __cplusplus
extern "C"
{
#endif

extern volatile float value[7];
extern volatile int8_t cali_flag,adj_up,adj_cont;
extern void temp_K(void);
extern void uart_function(void);

#ifdef  __cplusplus
}
#endif


#endif 
