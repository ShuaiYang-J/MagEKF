/*
	By     : Forsense
	Date   : 2020
*/
#ifndef _MAG_EKF_H
#define _MAG_EKF_H
#include <string.h>
#include "sensor.h"

#define P0_0 0
#define P1_1 P0_0+12
#define P2_2 P1_1+11
#define P3_3 P2_2+10
#define P4_4 P3_3+9
#define P5_5 P4_4+8
#define P6_6 P5_5+7
#define P7_7 P6_6+6
#define P8_8 P7_7+5
#define P9_9 P8_8+4
#define P10_10 P9_9+3
#define P11_11 P10_10+2

class MAGEKF {
	public:
		MAGEKF(SENSOR_STRUCT &SENSOR):
			sensor(SENSOR) {
		//
				running_cnt = 0;
				init_flag = false;
				finish_flag= 0;
				save_last_flag = 0;
				memset(w_cal_last,0,sizeof(w_cal_last));
				memset(last_data,0,sizeof(last_data));
		//
		}
		uint32_t running_cnt;
		bool init_flag;
		uint8_t finish_flag;
		uint8_t save_last_flag;
		uint32_t last_ekf_time;
		//三类P阵
		float P_pre[78];
		float P[78];
		float P_now[78];
		//
		float K[12][3];
		float X_pre[12];
		////////
		float mrw;   //磁力计噪音
		//磁力计数据 uT
		float mag_now[3]; //当前数据
		float mag_last[3];//上一帧数据
		float mag_ekf_data[3]; //滤波后输出的磁力计数据
		//陀螺仪数据 rad/s
		float w_cal_last[3];//陀螺数据需要为历史帧数据
		float wrw; //陀螺仪噪声标准差
		//
		float phi; //比例系数
		float V[3]; //硬磁矩阵
		float W[6]; //软磁矩阵，上三角
		//
		float last_data[6];//磁力计和陀螺上一帧数据保存
		//
		float hk1_1,hk1_2,hk1_3,hk1_4,hk1_7,hk1_8,hk1_10;
		float hk2_1,hk2_2,hk2_3,hk2_5,hk2_7,hk2_9,hk2_11;
		float hk3_1,hk3_2,hk3_3,hk3_6,hk3_8,hk3_9,hk3_12;
		//
		float gx,gy,gz,dt;
		//
		float magheading;
		//
		void MAGEKFInit();
		void MAGEKFUpdate();
		void MAGEKFPup();
		float MAGHEADING();
////////////////////////////////////////////////
	private:
		SENSOR_STRUCT &sensor;
};

extern MAGEKF mag_ekf;
#endif

