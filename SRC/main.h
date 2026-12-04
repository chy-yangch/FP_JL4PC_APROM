/******************************************************************************
 * @file     LCD.h
 * @brief    NANO1x2 LCD driver header file
 * @version  1.0.1
 * @date     04, September, 2013
 *
 * @note
 * Copyright (C) 2013 Nuvoton Technology Corp. All rights reserved.
 ******************************************************************************/
#ifndef __RF1200_H__
#define __RF1200_H__
#include "Nano1X2Series.h"

#ifdef __cplusplus
extern "C"
{
#endif
#define KEY_PWR		PA3
#define PWR_WAKE 	BIT3
#define VB_EN	 		PB12

#define ADJ1     		PC2
#define LED_G1_EN     	PC1
#define LED_R1_EN	 	PD10
#define LED_B1_EN     	PD9


#define LED_G2_EN    	PC14
#define LED_R2_EN	PD15
#define LED_B2_EN     	PD13

#define TSL	PA5
#define FCS	PA6

#define BATT_100		416
#define BATT_80		392
#define BATT_60		369
#define BATT_40		345
#define BATT_20		322

#define APO_TIME    	72000

#define BEEP_HZ		2660
#define BEEP_DUTY	50

#define MCU_DATA_FLASH_ADDR	0x7E00

struct saved_info {
	uint8_t sn[4];
	uint8_t cal_date[4];
	uint8_t hw_ver[2];
	uint8_t apo;
	uint8_t r_b;
	uint8_t reserved[2];
	uint16_t cs;
};


void power_sub(void);                         ///< POWER ???
void apo_io(void);
void Device_Init(void);


/*******************************************************************************
  UP PDMA,AD相關參數定義
*******************************************************************************/
#define ADC_BUF_COUNT 	32
#define PDMA_CH            	1

#define clamp_open_cont		-50000
#define clamp_close_check_cont	200

extern volatile uint32_t adc_buf[ADC_BUF_COUNT];
void PDMA_Init(void);
extern int32_t adc_read(uint16_t x, uint16_t y, uint32_t start_ch);

void temp(void);
void chk_cf(void);

/*******************************************************************************
  校正相關參數定義
*******************************************************************************/

void cali_sub(void);

/*******************************************************************************
  UART相關參數定義
*******************************************************************************/
extern volatile int8_t rxd_data[32];
extern volatile int8_t txd_data[32];
extern volatile int8_t txd_cont;
extern volatile int8_t rxd_cont;
extern volatile int8_t uart0_rxd_flag;

#define SAMPLE_CNT 32
static uint8_t volatile cap_index;
void BLED_PWM(void);
void RLED_PWM(void);
void LED_OFF(void);
void LED_SUB(void);




void apo_func(void);
/* Log_Data 相關參數定義 */

#define Log_Apo_Sec 1

void Devie_Default(void);
void ClearFlag(void);


/* RTC相關變數 */
#define RTC_TICK_TEST    0
void Set_default_value(void);

void read_RTC(void);
void Rtc_Alarm_Set(void);
void Rtc_Set(void);


/* LOG相關變數 */
#define DL_Address    2080639      //Data log空間多預留1個Page 256 Bytes包含檔頭32 Bytes, OTA儲存檔案空間為32K
							 // (4M - (32K + 256 Bytes))/2 Bytes =  [[(4*1024*1024) - ((32 * 1024) + 256)] / 2] - 1 = 2080639

void Log_Data(void);
void ReDevice_Init(void);

extern volatile uint32_t _OUT_Setting[6];
extern volatile uint32_t _Pin_Setting[11];
extern volatile uint32_t _PullUp_Setting[6];
extern volatile uint32_t _PMD_Setting[6];
extern volatile uint32_t _OFFD_Setting[6];

extern volatile uint32_t cali_value_st[15];
extern __IO uint8_t data_flash_reg[128][4];

int32_t Dew_Point(int32_t, int16_t);
int32_t Web_Bulb(int32_t);  //void Dew2T(void)
//volatile int32_t Dew_T1 = 0;

void write_fmc1(uint8_t x, uint8_t y, uint32_t addr);  	//x=1 y=1 write s/n cali date,x=0 write offset(y==0) or cali value(y==1)
void read_fmc1(uint8_t x, uint8_t y, uint32_t addr);		//x=1 y=1 read s/n cali date,x=0 read offset(y==0) or cali value(y==1)


//--------------------------------------------------------------------------------------------------------------------------
//------------------battery percentage-----------------
#define Batt_Magnification 0.6818181818   // 300/440
#define Batt_Life_Min 15660   // 261(H)*60(M)

float Batt_Percentage(float); 

extern void internal_data_flash(uint8_t *internal_data_ram, uint32_t buffer_size,uint8_t item_index, uint32_t *data);
extern __IO uint8_t internal_data_flash_ram[128] [4];

enum internal_data_flash_id {
	MCU_ID_SN,
	MCU_ID_CAL_DATE,
	MCU_ID_HW_VER,
	MCU_ID_K_CAL_0,
	MCU_ID_K_CAL_1,
	MCU_ID_K_CAL_2,
	MCU_ID_K_CAL_3,
	MCU_ID_K_CAL_4,
	MCU_ID_K_CAL_5,
};

//------------------------------------------------------

#endif



#ifdef __cplusplus
}
#endif


/*** (C) COPYRIGHT 2013 Nuvoton Technology Corp. ***/


