#include "Nano1X2Series.h"
#include "temp_k_type.h"
#include "v_temp_table.h"
#include "temp_ntc.h"
#include "main.h"

#define tcv_cali_value 10000.0  //1.0

volatile int32_t Ktype_check_Cont = 0;
volatile int8_t cali_flag = 0,adj_up = 0,adj_cont = 0;
volatile int32_t 	Ktype_V = 0,Ktype_Cont = 0,disp_value = 0;
volatile int32_t 	ClampT_Value = 0;

volatile float float_value[7];

/*  移動平均 */
int32_t main_avg(int32_t x);
void main_avg_clr(void);	// 將讀值平均暫存器清除
#define MAIN_QC 20		// 穩定讀值用的 移動平均用的堆疊次數
volatile int64_t 	main_avg_que[MAIN_QC];		// 穩定讀值用的 Queue
volatile uint8_t 	main_avg_qc=0;                 	// 參考電壓 queue的計數器
volatile uint8_t 	main_avg_qf=0;                 	// 參考電壓 queue的旗標,當=1,表示此queue都有資料了
volatile int64_t 	main_lcd_last;
volatile uint8_t 	main_lcd_clr=0;
volatile uint8_t 	man_avg_time_flag = 0;

void main_avg_clr(void)
{
	main_avg_qc = 0;
	main_avg_qf = 0;
}

int32_t main_avg(int32_t x)    //void main_avg(void)
{
	uint32_t i, j;
	uint8_t flag = 0;
	int64_t reg;

	if (man_avg_time_flag && !cali_flag ) {
		man_avg_time_flag = 0;
		if (x < 0) {
			x *= -1;
			flag = 1;
		} else {
			flag = 0;
		}

		if (ol_chk != 0) {
			main_avg_clr();
		} else {
			reg = main_lcd_last - x;
			if (reg < 0)
				reg *= -1;
			if (reg >= 2) {
				if (main_lcd_clr <= 1) {
					main_lcd_clr++;
					x = main_lcd_last;
				}
			} else {
				main_lcd_clr = 0;
			}
			if (reg > 6) {
				main_lcd_clr = 2;
				main_avg_clr();
			}
			main_avg_que[main_avg_qc] = x;
			if (main_avg_qc >= MAIN_QC - 1) {
				main_avg_qc = 0;
				main_avg_qf = 1;
			} else {
				main_avg_qc++;
			}

			reg = 0;
			j = (main_avg_qf) ? MAIN_QC : main_avg_qc ;

			for (i = 0; i < j; i++)
				reg += main_avg_que[i];

			x = reg / i;
			main_lcd_last = x ;
		}
		if (flag == 1)
			x *= -1;
	}
	return x;
}

void temp_K(void)
{

	int32_t res = 0;
	volatile int32_t Ktype_Cont0 = 0;

	res = adc_read(160, 512, ADC_CH_2_MASK);
	Ktype_check_Cont = res;

//	if (cali_flag ) {
//		switch (adj_cont) {
//		case (1): /* 0mV */
//			if (((rxd_data[0] == 'O') && (rxd_data[5] == 'E')) ||
//			    CaliCont == adj_cont) { //adj_up == 1
//				rxd_data[0] = 0;
//				rxd_data[5] = 0;
//				adj_up = 0;
//				adj_cont++;
//				float_value[0] = (float)res;  /* 0mv offset  */
//				value_check[0] = (float)res;
//			}
//			Ktype_Cont = res * 10;
//			break;
//		case (2): /* 0-1mv */
//			if (((rxd_data[0] == 'O') && (rxd_data[5] == 'E')) ||
//			    CaliCont == adj_cont) {//adj_up == 1
//				rxd_data[0] = 0;
//				rxd_data[5] = 0;
//				adj_up = 0;
//				adj_cont++;
//				float_value[4] = (float)res ;  /* 1mv offset  */
//				float_value[5] = tcv_cali_value / ((float)Ktype_Cont / 10.0);
//				value_check[4] = (float)res ;  /* 1mv offset  */
//				value_check[5] = tcv_cali_value / ((float)Ktype_Cont / 10.0);

//			}
//			Ktype_Cont = (int32_t)((res - value[0]) * 10);
//			break;
//		case (3): /* 1mv-5mv */
//			if (((rxd_data[0] == 'O') && (rxd_data[5] == 'E')) ||
//			    CaliCont == adj_cont) {//adj_up == 1
//				rxd_data[0] = 0;
//				rxd_data[5] = 0;
//				adj_up = 0;
//				adj_cont++;
//				float_value[1] = (50000.0 - tcv_cali_value) / ((float)Ktype_Cont / 10.0);
//				value_check[1] = (50000.0 - tcv_cali_value) / ((float)Ktype_Cont / 10.0);
//			}
//			Ktype_Cont = (int32_t)((res - value[4]) * 10);
//			break;
//		case (4): /* 0C (1mv offset & slope)*/
//			if (((rxd_data[0] == 'O') && (rxd_data[5] == 'E')) ||
//			    CaliCont == adj_cont) {//adj_up == 1
//				rxd_data[0] = 0;
//				rxd_data[5] = 0;
//				adj_up = 0;
//				adj_cont++;
//				float_value[2] = ((((float)Ktype_Cont) / 10.0) * -38.6);
//				value_check[2] = ((((float)Ktype_Cont) / 10.0) * -38.6);
//			}
//			Ktype_Cont0 = (int32_t)(((float)res - value[0]) * value[5]);

//			Ktype_Cont = (int32_t)(v_temp_fix(Ktype_Cont0 + ntc_v));
//			break;
////		case(4): /* 0C 5mV*/
////			if (((rxd_data[0]=='O')&&(rxd_data[5]=='E'))||adj_up==1) {
////				rxd_data[0]=0;
////				rxd_data[5]=0;
////				adj_up=0;
////				adj_cont++;
////				float_value[6]=((((float)Ktype_Cont)/10.0)* -38.6);
////			}
////			Ktype_Cont0=(int32_t)(((float)res-value[4])*value[1]+6000);
////			Ktype_Cont=(int32_t)(v_temp_fix(Ktype_Cont0+k2859_v));
////			break;
//		case (5):
//			if (((rxd_data[0] == 'O') && (rxd_data[5] == 'E')) ||
//			    CaliCont == adj_cont) {//adj_up == 1
//				rxd_data[0] = 0;
//				rxd_data[5] = 0;
//				adj_up = 0;
//				CaliCont = 0;
//				adj_cont = 0;
//				BLE_Cali_Flag = 0;
//				float_value[3] = ADC->CALWORD;
//				value_check[3] = ADC->CALWORD;
//				/*
//				 * float_value[0]=8035;
//				 * float_value[1]=14.4047737;
//				 * float_value[2]=-579;
//				 */
//				cali_value_st[14] = 1;
//				write_fmc1(0, 0, 0x7E00); //CALI_VALUE
//				CLK_SysTickDelay(1000);
//				read_fmc1(0, 1, 0x7E00);
//				if (float_value[0] == value_check[0] &&
//				    float_value[1] == value_check[1] &&
//				    float_value[2] == value_check[2] &&
//				    float_value[3] == value_check[3] &&
//				    float_value[4] == value_check[4] &&
//				    float_value[5] == value_check[5])
//					apo_io();


//				//write_fmc1(0,1,0x7EFF); //new version flag


//			}
//			Ktype_Cont = (int32_t)((float)(res - value[0]) * float_value[1]);

//			Ktype_V = (int32_t)(v_temp_fix(Ktype_Cont + ntc_v + (int32_t)
//						       float_value[2])); //  // ?? + ?? + 0?

//			break;
//		}
//	}

	if (cali_flag == 0) {
		if (Ktype_check_Cont > clamp_close_check_cont) {
			if (cali_value_st[14] == 1) {
				if ((res - float_value[4]) < 0)
					Ktype_Cont = (int32_t)((float)(res - float_value[0]) * float_value[5]);
				else
					Ktype_Cont = (int32_t)((float)(res - float_value[4]) * float_value[1] + tcv_cali_value);
			} else
				Ktype_Cont = (int32_t)((float)(res - float_value[0]) * float_value[1]);
		} else {
			Ktype_Cont = clamp_open_cont;
		}


		Ktype_V = v_temp_fix(Ktype_Cont + ntc_v + (int32_t)float_value[2]);
	
		disp_value = main_avg(Ktype_V / 1);
		//disp_value=Ktype_V;
		ClampT_Value = (int16_t)((float)disp_value * 1.8 + 3200);
		if (ClampT_Value < 0)
			ClampT_Value = (ClampT_Value - 5) / 10;
		else
			ClampT_Value = (ClampT_Value + 5) / 10;

		/*if(TC_cali_flag==0)
			ClampT_Value = ClampT_Value+Temp_offset_data;*/

	}
}

