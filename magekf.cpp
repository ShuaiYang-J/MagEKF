#include "AP_AHRS.h"
#include "sensor.h"
#include "mag_ekf.h"
//磁力计的滤波函数
//初始化
void MAGEKF::MAGEKFInit()
{
	//
	Vector3f gyro=get_gyro(IMU_NUM);//
//	if(fabsf(gyro.x)>5 || fabsf(gyro.y)>5 || fabsf(gyro.z)>5)
	{
	mrw=0.5;//磁力计噪音
	wrw=0.01*D2R;//陀螺噪音
	phi = 100;//比例系数
	//
	for (int i = 0; i < 3; i++) {
		mag_last[i] = 0.0; //历史数据
		mag_now[i] = 0.0; //当前数据
		w_cal_last[i] = 0.0;//陀螺仪数据
		V[i] = 0.0;
	}
	for (int i = 0; i < 6; i++) {
		W[i] = 0.0;
	}
		W[0] = 1.0;
		W[3] = 1.0;
		W[5] = 1.0;

	for (int i = 0; i < 78; i++) {
		P[i] =0.0;
	}
		P[P0_0] =500.0;
		P[P1_1] =500.0;
		P[P2_2] =500.0;
		P[P3_3] =0.0001;
		P[P4_4] =0.0001;
		P[P5_5] =0.0001;
		P[P6_6] =0.0001;
		P[P7_7] =0.0001;
		P[P8_8] =0.0001;
		P[P9_9] =500.0;
		P[P10_10] =500.0;
		P[P11_11] =500.0;
	//
	init_flag =1;
	//
	finish_flag = 0;
	}

}
float test;
//更新主函数
void MAGEKF::MAGEKFUpdate()
{
	running_cnt++;
	if(running_cnt>5 && !init_flag)MAGEKFInit();

	if(!init_flag) return;
	//数据赋值
	float w_cal_now[3];
	Vector3f gyro=get_gyro(IMU_NUM);//
	w_cal_now[0]=gyro.x*D2R;
	w_cal_now[1]=gyro.y*D2R;
	w_cal_now[2]=gyro.z*D2R;
	for(int i=0;i<3;i++) mag_now[i]   =magData_uT[i];  //当前磁力计uT
	
	if(is_equal(mag_now[0],last_data[0])&&is_equal(mag_now[1],last_data[1])&&is_equal(mag_now[2],last_data[2]))
	{
		return;
	}
	//
	if(isnan(mag_ekf_data[0]) || isnan(mag_ekf_data[1]) || isnan(mag_ekf_data[2]) || fabsf(V[2])>100 || fabsf(W[0])<0.5 || fabsf(W[3])<0.5 || fabsf(W[5])<0.5)
	{
		init_flag = 0;//重新初始化
	}
	//
	
	if(is_equal(last_data[0],0)&&is_equal(last_data[1],0)&&is_equal(last_data[2],0))
	{
		for(int i=0;i<3;i++)
		{
			mag_ekf.last_data[i]=mag_now[i];
			mag_ekf.last_data[3+i]=w_cal_now[i];
		}
		init_flag = 0;
		return;
	}

	for(int i=0;i<3;i++)
	{
			if(!finish_flag)
			{
				mag_last[i]  =last_data[i];      //上一时刻磁力计uT
				w_cal_last[i]=last_data[i+3];     //上一时刻陀螺 rad/s
			}else
			{
				mag_last[i]  =mag_ekf_data[i]; //开始滤波后导入上一次的滤波结果
				w_cal_last[i]=last_data[i+3];     //上一时刻陀螺 rad/s
			}
	}
	//
	//
	//if(qekf.zupt) return;
	float parameter;
	uint32_t time_now=timerMicros();
	dt = constrain_float((float)(time_now - last_ekf_time) * 0.000001f, 0, 1.0f);
	last_ekf_time=time_now ;
	//dt = 0.01;
	//
	//parameter = dt*phi;
	//
	float h_p_last[3] = {mag_last[0], mag_last[1], mag_last[2]};
	float h_p_now[3] = {mag_now[0], mag_now[1], mag_now[2]};
	float h_p_pre[3];
	h_p_pre[0]=h_p_last[0] + h_p_last[1]*dt*w_cal_last[2] - h_p_last[2]*dt*w_cal_last[1];
	h_p_pre[1]=h_p_last[1] - h_p_last[0]*dt*w_cal_last[2] + h_p_last[2]*dt*w_cal_last[0];
	h_p_pre[2]=h_p_last[2] + h_p_last[0]*dt*w_cal_last[1] - h_p_last[1]*dt*w_cal_last[0];
	//
	float W_last[6];
	for (int i = 0; i < 6; i++) {
					W_last[i] = W[i];
	}
	float b_last[3] = {V[0], V[1], V[2]};
	X_pre[0]=h_p_pre[0];
	X_pre[1]=h_p_pre[1];
	X_pre[2]=h_p_pre[2];
	//W的存储
	X_pre[3]=W_last[0];
	X_pre[4]=W_last[3];
	X_pre[5]=W_last[5];
	X_pre[6]=W_last[1];
	X_pre[7]=W_last[2];
	X_pre[8]=W_last[4];

	X_pre[9]=b_last[0];
	X_pre[10]=b_last[1];
	X_pre[11]=b_last[2];
	//
	float Q0,Q1,Q2;
	Q0=( dt* phi* wrw)*( dt* phi* wrw)*(h_p_last[1] + h_p_last[2])*(h_p_last[1] + h_p_last[2]);
	Q1=( dt* phi* wrw)*( dt* phi* wrw)*(h_p_last[0] + h_p_last[2])*(h_p_last[0] + h_p_last[2]);
	Q2=( dt* phi* wrw)*( dt* phi* wrw)*(h_p_last[0] + h_p_last[1])*(h_p_last[0] + h_p_last[1]);
	//

	gx = w_cal_last[0];
	gy = w_cal_last[1];
	gz = w_cal_last[2];
	//
	P_pre[0] = P[0] + Q0 - P[2]*dt*gy + P[1]*dt*gz - dt*gy*(P[2] - P[23]*dt*gy + P[13]*dt*gz) + dt*gz*(P[1] - P[13]*dt*gy + P[12]*dt*gz);
	P_pre[1] = P[1] + (P[2]*dt*gx)/2 - (P[13]*dt*gy)/2 - (P[0]*dt*gz)/2 + (P[12]*dt*gz)/2 + (dt*gx*(P[2] - P[23]*dt*gy + P[13]*dt*gz))/2 - (dt*gy*(P[13] + P[23]*dt*gx - P[2]*dt*gz))/2 + (dt*gz*(P[12] + P[13]*dt*gx - P[1]*dt*gz))/2 - (dt*gz*(P[0] - P[2]*dt*gy + P[1]*dt*gz))/2;
	P_pre[2] = P[2] - (P[1]*dt*gx)/2 + (P[0]*dt*gy)/2 - (P[23]*dt*gy)/2 + (P[13]*dt*gz)/2 - (dt*gy*(P[23] - P[13]*dt*gx + P[2]*dt*gy))/2 - (dt*gx*(P[1] - P[13]*dt*gy + P[12]*dt*gz))/2 + (dt*gz*(P[13] - P[12]*dt*gx + P[1]*dt*gy))/2 + (dt*gy*(P[0] - P[2]*dt*gy + P[1]*dt*gz))/2;
	P_pre[3] = P[3] - P[24]*dt*gy + P[14]*dt*gz;
	P_pre[4] = P[4] - P[25]*dt*gy + P[15]*dt*gz;
	P_pre[5] = P[5] - P[26]*dt*gy + P[16]*dt*gz;
	P_pre[6] = P[6] - P[27]*dt*gy + P[17]*dt*gz;
	P_pre[7] = P[7] - P[28]*dt*gy + P[18]*dt*gz;
	P_pre[8] = P[8] - P[29]*dt*gy + P[19]*dt*gz;
	P_pre[9] = P[9] - P[30]*dt*gy + P[20]*dt*gz;
	P_pre[10] = P[10] - P[31]*dt*gy + P[21]*dt*gz;
	P_pre[11] = P[11] - P[32]*dt*gy + P[22]*dt*gz;
	P_pre[12] = P[12] + Q1 + P[13]*dt*gx - P[1]*dt*gz + dt*gx*(P[13] + P[23]*dt*gx - P[2]*dt*gz) - dt*gz*(P[1] + P[2]*dt*gx - P[0]*dt*gz);
	P_pre[13] = P[13] - (P[12]*dt*gx)/2 + (P[23]*dt*gx)/2 + (P[1]*dt*gy)/2 - (P[2]*dt*gz)/2 + (dt*gx*(P[23] - P[13]*dt*gx + P[2]*dt*gy))/2 - (dt*gx*(P[12] + P[13]*dt*gx - P[1]*dt*gz))/2 + (dt*gy*(P[1] + P[2]*dt*gx - P[0]*dt*gz))/2 - (dt*gz*(P[2] - P[1]*dt*gx + P[0]*dt*gy))/2;
	P_pre[14] = P[14] + P[24]*dt*gx - P[3]*dt*gz;
	P_pre[15] = P[15] + P[25]*dt*gx - P[4]*dt*gz;
	P_pre[16] = P[16] + P[26]*dt*gx - P[5]*dt*gz;
	P_pre[17] = P[17] + P[27]*dt*gx - P[6]*dt*gz;
	P_pre[18] = P[18] + P[28]*dt*gx - P[7]*dt*gz;
	P_pre[19] = P[19] + P[29]*dt*gx - P[8]*dt*gz;
	P_pre[20] = P[20] + P[30]*dt*gx - P[9]*dt*gz;
	P_pre[21] = P[21] + P[31]*dt*gx - P[10]*dt*gz;
	P_pre[22] = P[22] + P[32]*dt*gx - P[11]*dt*gz;
	P_pre[23] = P[23] + Q2 - P[13]*dt*gx + P[2]*dt*gy - dt*gx*(P[13] - P[12]*dt*gx + P[1]*dt*gy) + dt*gy*(P[2] - P[1]*dt*gx + P[0]*dt*gy);
	P_pre[24] = P[24] - P[14]*dt*gx + P[3]*dt*gy;
	P_pre[25] = P[25] - P[15]*dt*gx + P[4]*dt*gy;
	P_pre[26] = P[26] - P[16]*dt*gx + P[5]*dt*gy;
	P_pre[27] = P[27] - P[17]*dt*gx + P[6]*dt*gy;
	P_pre[28] = P[28] - P[18]*dt*gx + P[7]*dt*gy;
	P_pre[29] = P[29] - P[19]*dt*gx + P[8]*dt*gy;
	P_pre[30] = P[30] - P[20]*dt*gx + P[9]*dt*gy;
	P_pre[31] = P[31] - P[21]*dt*gx + P[10]*dt*gy;
	P_pre[32] = P[32] - P[22]*dt*gx + P[11]*dt*gy;
	P_pre[33] = P[33];
	P_pre[34] = P[34];
	P_pre[35] = P[35];
	P_pre[36] = P[36];
	P_pre[37] = P[37];
	P_pre[38] = P[38];
	P_pre[39] = P[39];
	P_pre[40] = P[40];
	P_pre[41] = P[41];
	P_pre[42] = P[42];
	P_pre[43] = P[43];
	P_pre[44] = P[44];
	P_pre[45] = P[45];
	P_pre[46] = P[46];
	P_pre[47] = P[47];
	P_pre[48] = P[48];
	P_pre[49] = P[49];
	P_pre[50] = P[50];
	P_pre[51] = P[51];
	P_pre[52] = P[52];
	P_pre[53] = P[53];
	P_pre[54] = P[54];
	P_pre[55] = P[55];
	P_pre[56] = P[56];
	P_pre[57] = P[57];
	P_pre[58] = P[58];
	P_pre[59] = P[59];
	P_pre[60] = P[60];
	P_pre[61] = P[61];
	P_pre[62] = P[62];
	P_pre[63] = P[63];
	P_pre[64] = P[64];
	P_pre[65] = P[65];
	P_pre[66] = P[66];
	P_pre[67] = P[67];
	P_pre[68] = P[68];
	P_pre[69] = P[69];
	P_pre[70] = P[70];
	P_pre[71] = P[71];
	P_pre[72] = P[72];
	P_pre[73] = P[73];
	P_pre[74] = P[74];
	P_pre[75] = P[75];
	P_pre[76] = P[76];
	P_pre[77] = P[77];
	//
	float yk[3];
	float W_1_1,W_2_2,W_3_3,W_1_2,W_1_3,W_2_3;
	float bx_now,by_now,bz_now,b_1_1,b_2_2,b_3_3;
	float bx_last,by_last,bz_last;
	//
	W_1_1 = W_last[0];
	W_2_2 = W_last[3];
	W_3_3 = W_last[5];
	W_1_2 = W_last[1];
	W_1_3 = W_last[2];
	W_2_3 = W_last[4];
	//
	bx_now=h_p_now[0];
	by_now=h_p_now[1];
	bz_now=h_p_now[2];

	bx_last=h_p_last[0];
	by_last=h_p_last[1];
	bz_last=h_p_last[2];
	//
	b_1_1=b_last[0];
	b_2_2=b_last[1];
	b_3_3=b_last[2];
	//
	yk[0]=bx_now - b_1_1 - W_1_3*(bz_last + bx_last*dt*gy - by_last*dt*gx) - W_1_2*(by_last - bx_last*dt*gz + bz_last*dt*gx) - W_1_1*(bx_last + by_last*dt*gz - bz_last*dt*gy);
	yk[1]=by_now - b_2_2 - W_2_3*(bz_last + bx_last*dt*gy - by_last*dt*gx) - W_2_2*(by_last - bx_last*dt*gz + bz_last*dt*gx) - W_1_2*(bx_last + by_last*dt*gz - bz_last*dt*gy);
	yk[2]=bz_now - b_3_3 - W_3_3*(bz_last + bx_last*dt*gy - by_last*dt*gx) - W_2_3*(by_last - bx_last*dt*gz + bz_last*dt*gx) - W_1_3*(bx_last + by_last*dt*gz - bz_last*dt*gy);
	//hk赋值
//	float hk1_1,hk1_2,hk1_3,hk1_4,hk1_7,hk1_8,hk1_10;
//	float hk2_1,hk2_2,hk2_3,hk2_5,hk2_7,hk2_9,hk2_11;
//	float hk3_1,hk3_2,hk3_3,hk3_6,hk3_8,hk3_9,hk3_12;

	hk1_1=W_1_1;
	hk1_2=W_1_2;
	hk1_3=W_1_3;
	hk2_1=W_1_2;
	hk2_2=W_2_2;
	hk2_3=W_2_3;
	hk3_1=W_1_3;
	hk3_2=W_2_3;
	hk3_3=W_3_3;
	//
	hk1_4=h_p_pre[0];
	hk1_7=h_p_pre[1];
	hk1_8=h_p_pre[2];
	hk1_10=1;
//
	hk2_5=h_p_pre[1];
	hk2_7=h_p_pre[0];
	hk2_9=h_p_pre[2];
	hk2_11=1;
	//
	hk3_6=h_p_pre[2];
	hk3_8=h_p_pre[0];
	hk3_9=h_p_pre[1];
	hk3_12=1;
	//
	float Re[9];			//Innovation matrix
	float invRe[9];		//Inverse of the innovation matrix
	float rx,ry,rz;
	rx=mrw*mrw;
	ry=mrw*mrw;
	rz=mrw*mrw;
    //
	Re[0] =rx + hk1_3*(hk1_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_4*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_10*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk1_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_2*(hk1_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_4*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_10*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk1_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_1*(hk1_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk1_4*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz) + hk1_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk1_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk1_10*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz) + hk1_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk1_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_4*(P_pre[33]*hk1_4 + P_pre[36]*hk1_7 + P_pre[37]*hk1_8 + P_pre[39]*hk1_10 + hk1_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + hk1_7*(P_pre[36]*hk1_4 + P_pre[57]*hk1_7 + P_pre[58]*hk1_8 + P_pre[60]*hk1_10 + hk1_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + hk1_8*(P_pre[37]*hk1_4 + P_pre[58]*hk1_7 + P_pre[63]*hk1_8 + P_pre[65]*hk1_10 + hk1_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + hk1_10*(P_pre[39]*hk1_4 + P_pre[60]*hk1_7 + P_pre[65]*hk1_8 + P_pre[72]*hk1_10 + hk1_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz));
	Re[1] = hk2_3*(hk1_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_4*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_10*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk1_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_2*(hk1_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_4*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_10*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk1_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_1*(hk1_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk1_4*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz) + hk1_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk1_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk1_10*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz) + hk1_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk1_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_5*(P_pre[34]*hk1_4 + P_pre[44]*hk1_7 + P_pre[45]*hk1_8 + P_pre[47]*hk1_10 + hk1_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk1_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk1_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + hk2_7*(P_pre[36]*hk1_4 + P_pre[57]*hk1_7 + P_pre[58]*hk1_8 + P_pre[60]*hk1_10 + hk1_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + hk2_9*(P_pre[38]*hk1_4 + P_pre[59]*hk1_7 + P_pre[64]*hk1_8 + P_pre[69]*hk1_10 + hk1_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk1_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk1_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + hk2_11*(P_pre[40]*hk1_4 + P_pre[61]*hk1_7 + P_pre[66]*hk1_8 + P_pre[73]*hk1_10 + hk1_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk1_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk1_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz));
	Re[2] = hk3_3*(hk1_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_4*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_10*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk1_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_2*(hk1_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_4*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_10*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk1_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_1*(hk1_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk1_4*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz) + hk1_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk1_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk1_10*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz) + hk1_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk1_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_6*(P_pre[35]*hk1_4 + P_pre[51]*hk1_7 + P_pre[52]*hk1_8 + P_pre[54]*hk1_10 + hk1_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk1_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk1_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + hk3_8*(P_pre[37]*hk1_4 + P_pre[58]*hk1_7 + P_pre[63]*hk1_8 + P_pre[65]*hk1_10 + hk1_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + hk3_9*(P_pre[38]*hk1_4 + P_pre[59]*hk1_7 + P_pre[64]*hk1_8 + P_pre[69]*hk1_10 + hk1_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk1_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk1_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + hk3_12*(P_pre[41]*hk1_4 + P_pre[62]*hk1_7 + P_pre[67]*hk1_8 + P_pre[74]*hk1_10 + hk1_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk1_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk1_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	Re[3] = hk1_3*(hk2_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_5*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_11*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk2_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_2*(hk2_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_5*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_11*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk2_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_1*(hk2_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk2_5*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz) + hk2_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk2_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk2_11*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz) + hk2_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk2_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_4*(P_pre[34]*hk2_5 + P_pre[36]*hk2_7 + P_pre[38]*hk2_9 + P_pre[40]*hk2_11 + hk2_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk2_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk2_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + hk1_7*(P_pre[44]*hk2_5 + P_pre[57]*hk2_7 + P_pre[59]*hk2_9 + P_pre[61]*hk2_11 + hk2_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + hk1_8*(P_pre[45]*hk2_5 + P_pre[58]*hk2_7 + P_pre[64]*hk2_9 + P_pre[66]*hk2_11 + hk2_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk2_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk2_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + hk1_10*(P_pre[47]*hk2_5 + P_pre[60]*hk2_7 + P_pre[69]*hk2_9 + P_pre[73]*hk2_11 + hk2_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk2_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk2_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz));
	Re[4] = ry + hk2_3*(hk2_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_5*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_11*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk2_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_2*(hk2_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_5*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_11*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk2_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_1*(hk2_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk2_5*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz) + hk2_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk2_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk2_11*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz) + hk2_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk2_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_5*(P_pre[42]*hk2_5 + P_pre[44]*hk2_7 + P_pre[46]*hk2_9 + P_pre[48]*hk2_11 + hk2_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + hk2_7*(P_pre[44]*hk2_5 + P_pre[57]*hk2_7 + P_pre[59]*hk2_9 + P_pre[61]*hk2_11 + hk2_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + hk2_9*(P_pre[46]*hk2_5 + P_pre[59]*hk2_7 + P_pre[68]*hk2_9 + P_pre[70]*hk2_11 + hk2_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + hk2_11*(P_pre[48]*hk2_5 + P_pre[61]*hk2_7 + P_pre[70]*hk2_9 + P_pre[75]*hk2_11 + hk2_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz));
	Re[5] =  hk3_3*(hk2_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_5*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_11*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk2_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_2*(hk2_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_5*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_11*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk2_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_1*(hk2_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk2_5*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz) + hk2_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk2_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk2_11*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz) + hk2_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk2_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_6*(P_pre[43]*hk2_5 + P_pre[51]*hk2_7 + P_pre[53]*hk2_9 + P_pre[55]*hk2_11 + hk2_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk2_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk2_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + hk3_8*(P_pre[45]*hk2_5 + P_pre[58]*hk2_7 + P_pre[64]*hk2_9 + P_pre[66]*hk2_11 + hk2_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk2_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk2_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + hk3_9*(P_pre[46]*hk2_5 + P_pre[59]*hk2_7 + P_pre[68]*hk2_9 + P_pre[70]*hk2_11 + hk2_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + hk3_12*(P_pre[49]*hk2_5 + P_pre[62]*hk2_7 + P_pre[71]*hk2_9 + P_pre[76]*hk2_11 + hk2_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk2_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk2_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	Re[6] =hk1_3*(hk3_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_6*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_12*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk3_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_2*(hk3_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_6*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_12*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk3_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_1*(hk3_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk3_6*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz) + hk3_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk3_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk3_12*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz) + hk3_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk3_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk1_4*(P_pre[35]*hk3_6 + P_pre[37]*hk3_8 + P_pre[38]*hk3_9 + P_pre[41]*hk3_12 + hk3_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk3_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk3_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + hk1_7*(P_pre[51]*hk3_6 + P_pre[58]*hk3_8 + P_pre[59]*hk3_9 + P_pre[62]*hk3_12 + hk3_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk3_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk3_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + hk1_8*(P_pre[52]*hk3_6 + P_pre[63]*hk3_8 + P_pre[64]*hk3_9 + P_pre[67]*hk3_12 + hk3_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + hk1_10*(P_pre[54]*hk3_6 + P_pre[65]*hk3_8 + P_pre[69]*hk3_9 + P_pre[74]*hk3_12 + hk3_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk3_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk3_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz));
	Re[7] = hk2_3*(hk3_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_6*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_12*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk3_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_2*(hk3_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_6*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_12*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk3_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_1*(hk3_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk3_6*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz) + hk3_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk3_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk3_12*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz) + hk3_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk3_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk2_5*(P_pre[43]*hk3_6 + P_pre[45]*hk3_8 + P_pre[46]*hk3_9 + P_pre[49]*hk3_12 + hk3_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk3_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk3_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + hk2_7*(P_pre[51]*hk3_6 + P_pre[58]*hk3_8 + P_pre[59]*hk3_9 + P_pre[62]*hk3_12 + hk3_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk3_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk3_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + hk2_9*(P_pre[53]*hk3_6 + P_pre[64]*hk3_8 + P_pre[68]*hk3_9 + P_pre[71]*hk3_12 + hk3_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + hk2_11*(P_pre[55]*hk3_6 + P_pre[66]*hk3_8 + P_pre[70]*hk3_9 + P_pre[76]*hk3_12 + hk3_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk3_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk3_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz));
	Re[8] = rz + hk3_3*(hk3_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_6*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_12*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk3_1*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_2*(hk3_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_6*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_12*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_3*(P_pre[13] - (P_pre[12]*dt*gx)/2 + (P_pre[23]*dt*gx)/2 + (P_pre[1]*dt*gy)/2 - (P_pre[2]*dt*gz)/2 + (dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 + (dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz))/2 - (dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy))/2) + hk3_1*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_1*(hk3_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk3_6*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz) + hk3_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk3_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk3_12*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz) + hk3_3*(P_pre[2] - (P_pre[1]*dt*gx)/2 + (P_pre[0]*dt*gy)/2 - (P_pre[23]*dt*gy)/2 + (P_pre[13]*dt*gz)/2 - (dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy))/2 - (dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz))/2 + (dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy))/2 + (dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2) + hk3_2*(P_pre[1] + (P_pre[2]*dt*gx)/2 - (P_pre[13]*dt*gy)/2 - (P_pre[0]*dt*gz)/2 + (P_pre[12]*dt*gz)/2 + (dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz))/2 - (dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz))/2 + (dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz))/2 - (dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz))/2)) + hk3_6*(P_pre[50]*hk3_6 + P_pre[52]*hk3_8 + P_pre[53]*hk3_9 + P_pre[56]*hk3_12 + hk3_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + hk3_8*(P_pre[52]*hk3_6 + P_pre[63]*hk3_8 + P_pre[64]*hk3_9 + P_pre[67]*hk3_12 + hk3_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + hk3_9*(P_pre[53]*hk3_6 + P_pre[64]*hk3_8 + P_pre[68]*hk3_9 + P_pre[71]*hk3_12 + hk3_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + hk3_12*(P_pre[56]*hk3_6 + P_pre[67]*hk3_8 + P_pre[71]*hk3_9 + P_pre[77]*hk3_12 + hk3_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));


//
	invert3x3(Re, invRe);
	//
	float inov1_1, inov1_2, inov1_3, inov2_1, inov2_2, inov2_3, inov3_1, inov3_2, inov3_3;
	inov1_1 = invRe[0];
	inov1_2 = invRe[1];
	inov1_3 = invRe[2];
	inov2_1 = invRe[3];
	inov2_2 = invRe[4];
	inov2_3 = invRe[5];
	inov3_1 = invRe[6];
	inov3_2 = invRe[7];
	inov3_3 = invRe[8];
	//		//
	K[0][0] = inov1_1*(hk1_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk1_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk1_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk1_4*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz) + hk1_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk1_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk1_10*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov2_1*(hk2_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk2_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk2_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk2_5*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz) + hk2_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk2_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk2_11*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov3_1*(hk3_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk3_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk3_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk3_6*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz) + hk3_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk3_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk3_12*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	K[0][1] = inov1_2*(hk1_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk1_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk1_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk1_4*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz) + hk1_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk1_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk1_10*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov2_2*(hk2_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk2_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk2_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk2_5*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz) + hk2_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk2_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk2_11*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov3_2*(hk3_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk3_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk3_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk3_6*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz) + hk3_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk3_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk3_12*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	K[0][2] = inov1_3*(hk1_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk1_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk1_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk1_4*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz) + hk1_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk1_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk1_10*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov2_3*(hk2_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk2_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk2_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk2_5*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz) + hk2_7*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz) + hk2_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk2_11*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov3_3*(hk3_3*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz - dt*gx*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz) + dt*gy*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk3_2*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz + dt*gx*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) - dt*gz*(P_pre[0] - P_pre[2]*dt*gy + P_pre[1]*dt*gz)) + hk3_1*(P_pre[0] + Q0 - P_pre[2]*dt*gy + P_pre[1]*dt*gz - dt*gy*(P_pre[2] - P_pre[23]*dt*gy + P_pre[13]*dt*gz) + dt*gz*(P_pre[1] - P_pre[13]*dt*gy + P_pre[12]*dt*gz)) + hk3_6*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz) + hk3_8*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz) + hk3_9*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz) + hk3_12*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	K[1][0] = inov1_1*(hk1_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk1_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_4*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_10*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz)) + inov2_1*(hk2_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk2_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_5*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_11*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz)) + inov3_1*(hk3_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk3_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_6*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_12*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz));
	K[1][1] = inov1_2*(hk1_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk1_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_4*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_10*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz)) + inov2_2*(hk2_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk2_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_5*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_11*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz)) + inov3_2*(hk3_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk3_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_6*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_12*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz));
	K[1][2] = inov1_3*(hk1_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk1_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk1_4*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_10*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz)) + inov2_3*(hk2_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk2_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk2_5*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_7*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_11*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz)) + inov3_3*(hk3_3*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz - dt*gx*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz) + dt*gy*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_1*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz - dt*gy*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) + dt*gz*(P_pre[12] + P_pre[13]*dt*gx - P_pre[1]*dt*gz)) + hk3_2*(P_pre[12] + Q1 + P_pre[13]*dt*gx - P_pre[1]*dt*gz + dt*gx*(P_pre[13] + P_pre[23]*dt*gx - P_pre[2]*dt*gz) - dt*gz*(P_pre[1] + P_pre[2]*dt*gx - P_pre[0]*dt*gz)) + hk3_6*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_8*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_9*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_12*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz));
	K[2][0] = inov1_1*(hk1_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk1_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_4*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_10*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy)) + inov2_1*(hk2_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk2_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_5*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_11*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy)) + inov3_1*(hk3_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk3_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_6*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_12*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy));
	K[2][1] = inov1_2*(hk1_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk1_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_4*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_10*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy)) + inov2_2*(hk2_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk2_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_5*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_11*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy)) + inov3_2*(hk3_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk3_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_6*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_12*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy));
	K[2][2] = inov1_3*(hk1_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk1_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk1_4*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_10*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy)) + inov2_3*(hk2_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk2_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk2_5*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_7*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_11*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy)) + inov3_3*(hk3_2*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy + dt*gx*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) - dt*gz*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_1*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy - dt*gy*(P_pre[23] - P_pre[13]*dt*gx + P_pre[2]*dt*gy) + dt*gz*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy)) + hk3_3*(P_pre[23] + Q2 - P_pre[13]*dt*gx + P_pre[2]*dt*gy - dt*gx*(P_pre[13] - P_pre[12]*dt*gx + P_pre[1]*dt*gy) + dt*gy*(P_pre[2] - P_pre[1]*dt*gx + P_pre[0]*dt*gy)) + hk3_6*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_8*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_9*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_12*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy));
	K[3][0] = inov1_1*(P_pre[33]*hk1_4 + P_pre[36]*hk1_7 + P_pre[37]*hk1_8 + P_pre[39]*hk1_10 + hk1_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + inov2_1*(P_pre[34]*hk2_5 + P_pre[36]*hk2_7 + P_pre[38]*hk2_9 + P_pre[40]*hk2_11 + hk2_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk2_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk2_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + inov3_1*(P_pre[35]*hk3_6 + P_pre[37]*hk3_8 + P_pre[38]*hk3_9 + P_pre[41]*hk3_12 + hk3_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk3_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk3_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz));
	K[3][1] = inov1_2*(P_pre[33]*hk1_4 + P_pre[36]*hk1_7 + P_pre[37]*hk1_8 + P_pre[39]*hk1_10 + hk1_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + inov2_2*(P_pre[34]*hk2_5 + P_pre[36]*hk2_7 + P_pre[38]*hk2_9 + P_pre[40]*hk2_11 + hk2_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk2_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk2_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + inov3_2*(P_pre[35]*hk3_6 + P_pre[37]*hk3_8 + P_pre[38]*hk3_9 + P_pre[41]*hk3_12 + hk3_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk3_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk3_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz));
	K[3][2] = inov1_3*(P_pre[33]*hk1_4 + P_pre[36]*hk1_7 + P_pre[37]*hk1_8 + P_pre[39]*hk1_10 + hk1_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk1_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk1_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + inov2_3*(P_pre[34]*hk2_5 + P_pre[36]*hk2_7 + P_pre[38]*hk2_9 + P_pre[40]*hk2_11 + hk2_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk2_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk2_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz)) + inov3_3*(P_pre[35]*hk3_6 + P_pre[37]*hk3_8 + P_pre[38]*hk3_9 + P_pre[41]*hk3_12 + hk3_3*(P_pre[24] - P_pre[14]*dt*gx + P_pre[3]*dt*gy) + hk3_2*(P_pre[14] + P_pre[24]*dt*gx - P_pre[3]*dt*gz) + hk3_1*(P_pre[3] - P_pre[24]*dt*gy + P_pre[14]*dt*gz));
	K[4][0] = inov1_1*(P_pre[34]*hk1_4 + P_pre[44]*hk1_7 + P_pre[45]*hk1_8 + P_pre[47]*hk1_10 + hk1_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk1_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk1_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + inov2_1*(P_pre[42]*hk2_5 + P_pre[44]*hk2_7 + P_pre[46]*hk2_9 + P_pre[48]*hk2_11 + hk2_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + inov3_1*(P_pre[43]*hk3_6 + P_pre[45]*hk3_8 + P_pre[46]*hk3_9 + P_pre[49]*hk3_12 + hk3_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk3_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk3_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz));
	K[4][1] = inov1_2*(P_pre[34]*hk1_4 + P_pre[44]*hk1_7 + P_pre[45]*hk1_8 + P_pre[47]*hk1_10 + hk1_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk1_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk1_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + inov2_2*(P_pre[42]*hk2_5 + P_pre[44]*hk2_7 + P_pre[46]*hk2_9 + P_pre[48]*hk2_11 + hk2_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + inov3_2*(P_pre[43]*hk3_6 + P_pre[45]*hk3_8 + P_pre[46]*hk3_9 + P_pre[49]*hk3_12 + hk3_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk3_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk3_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz));
	K[4][2] = inov1_3*(P_pre[34]*hk1_4 + P_pre[44]*hk1_7 + P_pre[45]*hk1_8 + P_pre[47]*hk1_10 + hk1_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk1_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk1_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + inov2_3*(P_pre[42]*hk2_5 + P_pre[44]*hk2_7 + P_pre[46]*hk2_9 + P_pre[48]*hk2_11 + hk2_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk2_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk2_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz)) + inov3_3*(P_pre[43]*hk3_6 + P_pre[45]*hk3_8 + P_pre[46]*hk3_9 + P_pre[49]*hk3_12 + hk3_3*(P_pre[25] - P_pre[15]*dt*gx + P_pre[4]*dt*gy) + hk3_2*(P_pre[15] + P_pre[25]*dt*gx - P_pre[4]*dt*gz) + hk3_1*(P_pre[4] - P_pre[25]*dt*gy + P_pre[15]*dt*gz));
	K[5][0] = inov1_1*(P_pre[35]*hk1_4 + P_pre[51]*hk1_7 + P_pre[52]*hk1_8 + P_pre[54]*hk1_10 + hk1_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk1_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk1_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + inov2_1*(P_pre[43]*hk2_5 + P_pre[51]*hk2_7 + P_pre[53]*hk2_9 + P_pre[55]*hk2_11 + hk2_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk2_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk2_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + inov3_1*(P_pre[50]*hk3_6 + P_pre[52]*hk3_8 + P_pre[53]*hk3_9 + P_pre[56]*hk3_12 + hk3_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz));
	K[5][1] = inov1_2*(P_pre[35]*hk1_4 + P_pre[51]*hk1_7 + P_pre[52]*hk1_8 + P_pre[54]*hk1_10 + hk1_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk1_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk1_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + inov2_2*(P_pre[43]*hk2_5 + P_pre[51]*hk2_7 + P_pre[53]*hk2_9 + P_pre[55]*hk2_11 + hk2_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk2_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk2_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + inov3_2*(P_pre[50]*hk3_6 + P_pre[52]*hk3_8 + P_pre[53]*hk3_9 + P_pre[56]*hk3_12 + hk3_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz));
	K[5][2] = inov1_3*(P_pre[35]*hk1_4 + P_pre[51]*hk1_7 + P_pre[52]*hk1_8 + P_pre[54]*hk1_10 + hk1_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk1_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk1_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + inov2_3*(P_pre[43]*hk2_5 + P_pre[51]*hk2_7 + P_pre[53]*hk2_9 + P_pre[55]*hk2_11 + hk2_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk2_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk2_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz)) + inov3_3*(P_pre[50]*hk3_6 + P_pre[52]*hk3_8 + P_pre[53]*hk3_9 + P_pre[56]*hk3_12 + hk3_3*(P_pre[26] - P_pre[16]*dt*gx + P_pre[5]*dt*gy) + hk3_2*(P_pre[16] + P_pre[26]*dt*gx - P_pre[5]*dt*gz) + hk3_1*(P_pre[5] - P_pre[26]*dt*gy + P_pre[16]*dt*gz));
	K[6][0] = inov1_1*(P_pre[36]*hk1_4 + P_pre[57]*hk1_7 + P_pre[58]*hk1_8 + P_pre[60]*hk1_10 + hk1_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + inov2_1*(P_pre[44]*hk2_5 + P_pre[57]*hk2_7 + P_pre[59]*hk2_9 + P_pre[61]*hk2_11 + hk2_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + inov3_1*(P_pre[51]*hk3_6 + P_pre[58]*hk3_8 + P_pre[59]*hk3_9 + P_pre[62]*hk3_12 + hk3_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk3_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk3_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz));
	K[6][1] = inov1_2*(P_pre[36]*hk1_4 + P_pre[57]*hk1_7 + P_pre[58]*hk1_8 + P_pre[60]*hk1_10 + hk1_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + inov2_2*(P_pre[44]*hk2_5 + P_pre[57]*hk2_7 + P_pre[59]*hk2_9 + P_pre[61]*hk2_11 + hk2_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + inov3_2*(P_pre[51]*hk3_6 + P_pre[58]*hk3_8 + P_pre[59]*hk3_9 + P_pre[62]*hk3_12 + hk3_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk3_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk3_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz));
	K[6][2] = inov1_3*(P_pre[36]*hk1_4 + P_pre[57]*hk1_7 + P_pre[58]*hk1_8 + P_pre[60]*hk1_10 + hk1_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk1_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk1_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + inov2_3*(P_pre[44]*hk2_5 + P_pre[57]*hk2_7 + P_pre[59]*hk2_9 + P_pre[61]*hk2_11 + hk2_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk2_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk2_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz)) + inov3_3*(P_pre[51]*hk3_6 + P_pre[58]*hk3_8 + P_pre[59]*hk3_9 + P_pre[62]*hk3_12 + hk3_3*(P_pre[27] - P_pre[17]*dt*gx + P_pre[6]*dt*gy) + hk3_2*(P_pre[17] + P_pre[27]*dt*gx - P_pre[6]*dt*gz) + hk3_1*(P_pre[6] - P_pre[27]*dt*gy + P_pre[17]*dt*gz));
	K[7][0] = inov1_1*(P_pre[37]*hk1_4 + P_pre[58]*hk1_7 + P_pre[63]*hk1_8 + P_pre[65]*hk1_10 + hk1_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + inov2_1*(P_pre[45]*hk2_5 + P_pre[58]*hk2_7 + P_pre[64]*hk2_9 + P_pre[66]*hk2_11 + hk2_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk2_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk2_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + inov3_1*(P_pre[52]*hk3_6 + P_pre[63]*hk3_8 + P_pre[64]*hk3_9 + P_pre[67]*hk3_12 + hk3_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz));
	K[7][1] = inov1_2*(P_pre[37]*hk1_4 + P_pre[58]*hk1_7 + P_pre[63]*hk1_8 + P_pre[65]*hk1_10 + hk1_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + inov2_2*(P_pre[45]*hk2_5 + P_pre[58]*hk2_7 + P_pre[64]*hk2_9 + P_pre[66]*hk2_11 + hk2_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk2_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk2_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + inov3_2*(P_pre[52]*hk3_6 + P_pre[63]*hk3_8 + P_pre[64]*hk3_9 + P_pre[67]*hk3_12 + hk3_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz));
	K[7][2] = inov1_3*(P_pre[37]*hk1_4 + P_pre[58]*hk1_7 + P_pre[63]*hk1_8 + P_pre[65]*hk1_10 + hk1_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk1_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk1_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + inov2_3*(P_pre[45]*hk2_5 + P_pre[58]*hk2_7 + P_pre[64]*hk2_9 + P_pre[66]*hk2_11 + hk2_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk2_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk2_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz)) + inov3_3*(P_pre[52]*hk3_6 + P_pre[63]*hk3_8 + P_pre[64]*hk3_9 + P_pre[67]*hk3_12 + hk3_3*(P_pre[28] - P_pre[18]*dt*gx + P_pre[7]*dt*gy) + hk3_2*(P_pre[18] + P_pre[28]*dt*gx - P_pre[7]*dt*gz) + hk3_1*(P_pre[7] - P_pre[28]*dt*gy + P_pre[18]*dt*gz));
	K[8][0] = inov1_1*(P_pre[38]*hk1_4 + P_pre[59]*hk1_7 + P_pre[64]*hk1_8 + P_pre[69]*hk1_10 + hk1_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk1_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk1_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + inov2_1*(P_pre[46]*hk2_5 + P_pre[59]*hk2_7 + P_pre[68]*hk2_9 + P_pre[70]*hk2_11 + hk2_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + inov3_1*(P_pre[53]*hk3_6 + P_pre[64]*hk3_8 + P_pre[68]*hk3_9 + P_pre[71]*hk3_12 + hk3_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz));
	K[8][1] = inov1_2*(P_pre[38]*hk1_4 + P_pre[59]*hk1_7 + P_pre[64]*hk1_8 + P_pre[69]*hk1_10 + hk1_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk1_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk1_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + inov2_2*(P_pre[46]*hk2_5 + P_pre[59]*hk2_7 + P_pre[68]*hk2_9 + P_pre[70]*hk2_11 + hk2_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + inov3_2*(P_pre[53]*hk3_6 + P_pre[64]*hk3_8 + P_pre[68]*hk3_9 + P_pre[71]*hk3_12 + hk3_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz));
	K[8][2] = inov1_3*(P_pre[38]*hk1_4 + P_pre[59]*hk1_7 + P_pre[64]*hk1_8 + P_pre[69]*hk1_10 + hk1_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk1_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk1_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + inov2_3*(P_pre[46]*hk2_5 + P_pre[59]*hk2_7 + P_pre[68]*hk2_9 + P_pre[70]*hk2_11 + hk2_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk2_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk2_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz)) + inov3_3*(P_pre[53]*hk3_6 + P_pre[64]*hk3_8 + P_pre[68]*hk3_9 + P_pre[71]*hk3_12 + hk3_3*(P_pre[29] - P_pre[19]*dt*gx + P_pre[8]*dt*gy) + hk3_2*(P_pre[19] + P_pre[29]*dt*gx - P_pre[8]*dt*gz) + hk3_1*(P_pre[8] - P_pre[29]*dt*gy + P_pre[19]*dt*gz));
	K[9][0] = inov1_1*(P_pre[39]*hk1_4 + P_pre[60]*hk1_7 + P_pre[65]*hk1_8 + P_pre[72]*hk1_10 + hk1_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov2_1*(P_pre[47]*hk2_5 + P_pre[60]*hk2_7 + P_pre[69]*hk2_9 + P_pre[73]*hk2_11 + hk2_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk2_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk2_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov3_1*(P_pre[54]*hk3_6 + P_pre[65]*hk3_8 + P_pre[69]*hk3_9 + P_pre[74]*hk3_12 + hk3_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk3_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk3_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz));
	K[9][1] = inov1_2*(P_pre[39]*hk1_4 + P_pre[60]*hk1_7 + P_pre[65]*hk1_8 + P_pre[72]*hk1_10 + hk1_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov2_2*(P_pre[47]*hk2_5 + P_pre[60]*hk2_7 + P_pre[69]*hk2_9 + P_pre[73]*hk2_11 + hk2_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk2_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk2_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov3_2*(P_pre[54]*hk3_6 + P_pre[65]*hk3_8 + P_pre[69]*hk3_9 + P_pre[74]*hk3_12 + hk3_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk3_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk3_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz));
	K[9][2] = inov1_3*(P_pre[39]*hk1_4 + P_pre[60]*hk1_7 + P_pre[65]*hk1_8 + P_pre[72]*hk1_10 + hk1_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk1_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk1_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov2_3*(P_pre[47]*hk2_5 + P_pre[60]*hk2_7 + P_pre[69]*hk2_9 + P_pre[73]*hk2_11 + hk2_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk2_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk2_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz)) + inov3_3*(P_pre[54]*hk3_6 + P_pre[65]*hk3_8 + P_pre[69]*hk3_9 + P_pre[74]*hk3_12 + hk3_3*(P_pre[30] - P_pre[20]*dt*gx + P_pre[9]*dt*gy) + hk3_2*(P_pre[20] + P_pre[30]*dt*gx - P_pre[9]*dt*gz) + hk3_1*(P_pre[9] - P_pre[30]*dt*gy + P_pre[20]*dt*gz));
	K[10][0] = inov1_1*(P_pre[40]*hk1_4 + P_pre[61]*hk1_7 + P_pre[66]*hk1_8 + P_pre[73]*hk1_10 + hk1_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk1_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk1_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov2_1*(P_pre[48]*hk2_5 + P_pre[61]*hk2_7 + P_pre[70]*hk2_9 + P_pre[75]*hk2_11 + hk2_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov3_1*(P_pre[55]*hk3_6 + P_pre[66]*hk3_8 + P_pre[70]*hk3_9 + P_pre[76]*hk3_12 + hk3_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk3_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk3_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz));
	K[10][1] = inov1_2*(P_pre[40]*hk1_4 + P_pre[61]*hk1_7 + P_pre[66]*hk1_8 + P_pre[73]*hk1_10 + hk1_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk1_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk1_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov2_2*(P_pre[48]*hk2_5 + P_pre[61]*hk2_7 + P_pre[70]*hk2_9 + P_pre[75]*hk2_11 + hk2_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov3_2*(P_pre[55]*hk3_6 + P_pre[66]*hk3_8 + P_pre[70]*hk3_9 + P_pre[76]*hk3_12 + hk3_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk3_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk3_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz));
	K[10][2] = inov1_3*(P_pre[40]*hk1_4 + P_pre[61]*hk1_7 + P_pre[66]*hk1_8 + P_pre[73]*hk1_10 + hk1_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk1_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk1_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov2_3*(P_pre[48]*hk2_5 + P_pre[61]*hk2_7 + P_pre[70]*hk2_9 + P_pre[75]*hk2_11 + hk2_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk2_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk2_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz)) + inov3_3*(P_pre[55]*hk3_6 + P_pre[66]*hk3_8 + P_pre[70]*hk3_9 + P_pre[76]*hk3_12 + hk3_3*(P_pre[31] - P_pre[21]*dt*gx + P_pre[10]*dt*gy) + hk3_2*(P_pre[21] + P_pre[31]*dt*gx - P_pre[10]*dt*gz) + hk3_1*(P_pre[10] - P_pre[31]*dt*gy + P_pre[21]*dt*gz));
	K[11][0] = inov1_1*(P_pre[41]*hk1_4 + P_pre[62]*hk1_7 + P_pre[67]*hk1_8 + P_pre[74]*hk1_10 + hk1_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk1_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk1_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz)) + inov2_1*(P_pre[49]*hk2_5 + P_pre[62]*hk2_7 + P_pre[71]*hk2_9 + P_pre[76]*hk2_11 + hk2_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk2_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk2_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz)) + inov3_1*(P_pre[56]*hk3_6 + P_pre[67]*hk3_8 + P_pre[71]*hk3_9 + P_pre[77]*hk3_12 + hk3_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	K[11][1] = inov1_2*(P_pre[41]*hk1_4 + P_pre[62]*hk1_7 + P_pre[67]*hk1_8 + P_pre[74]*hk1_10 + hk1_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk1_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk1_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz)) + inov2_2*(P_pre[49]*hk2_5 + P_pre[62]*hk2_7 + P_pre[71]*hk2_9 + P_pre[76]*hk2_11 + hk2_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk2_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk2_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz)) + inov3_2*(P_pre[56]*hk3_6 + P_pre[67]*hk3_8 + P_pre[71]*hk3_9 + P_pre[77]*hk3_12 + hk3_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));
	K[11][2] = inov1_3*(P_pre[41]*hk1_4 + P_pre[62]*hk1_7 + P_pre[67]*hk1_8 + P_pre[74]*hk1_10 + hk1_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk1_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk1_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz)) + inov2_3*(P_pre[49]*hk2_5 + P_pre[62]*hk2_7 + P_pre[71]*hk2_9 + P_pre[76]*hk2_11 + hk2_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk2_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk2_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz)) + inov3_3*(P_pre[56]*hk3_6 + P_pre[67]*hk3_8 + P_pre[71]*hk3_9 + P_pre[77]*hk3_12 + hk3_3*(P_pre[32] - P_pre[22]*dt*gx + P_pre[11]*dt*gy) + hk3_2*(P_pre[22] + P_pre[32]*dt*gx - P_pre[11]*dt*gz) + hk3_1*(P_pre[11] - P_pre[32]*dt*gy + P_pre[22]*dt*gz));


	//
	float X_now[12];
	X_now[0]=X_pre[0] + K[0][0]*yk[0] + K[0][1]*yk[1] + K[0][2]*yk[2];
	X_now[1]=X_pre[1] + K[1][0]*yk[0] + K[1][1]*yk[1] + K[1][2]*yk[2];
	X_now[2]=X_pre[2] + K[2][0]*yk[0] + K[2][1]*yk[1] + K[2][2]*yk[2];
	W[0]=X_pre[3] + K[3][0]*yk[0] + K[3][1]*yk[1] + K[3][2]*yk[2];
	W[3]=X_pre[4] + K[4][0]*yk[0] + K[4][1]*yk[1] + K[4][2]*yk[2];
	W[5]=X_pre[5] + K[5][0]*yk[0] + K[5][1]*yk[1] + K[5][2]*yk[2];
	W[1]=X_pre[6] + K[6][0]*yk[0] + K[6][1]*yk[1] + K[6][2]*yk[2];
	W[2]=X_pre[7] + K[7][0]*yk[0] + K[7][1]*yk[1] + K[7][2]*yk[2];
	W[4]=X_pre[8] + K[8][0]*yk[0] + K[8][1]*yk[1] + K[8][2]*yk[2];
	V[0]=X_pre[9] + K[9][0]*yk[0] + K[9][1]*yk[1] + K[9][2]*yk[2];
	V[1]=X_pre[10] + K[10][0]*yk[0] + K[10][1]*yk[1] + K[10][2]*yk[2];
	V[2]=X_pre[11] + K[11][0]*yk[0] + K[11][1]*yk[1] + K[11][2]*yk[2];
	//
	mag_ekf_data[0]=X_now[0];
	mag_ekf_data[1]=X_now[1];
	mag_ekf_data[2]=X_now[2];
	//
	MAGEKFPup();
	//
	float balance;
	balance = pow(fabs(W[0] * W[3] * W[5]),(1/3));
	for (int i = 0; i < 6; i++) {
      W[i] =  W[i]/balance;
	}
	for (int i = 0; i < 3; i++) {
        mag_ekf_data[i] = mag_ekf_data[i]*balance;
	}
	//
	finish_flag = 1;
	//
	test=MAGHEADING();
	//保存当前帧数据
	for(int i=0;i<3;i++)
	{
		mag_ekf.last_data[i]=mag_now[i];
		mag_ekf.last_data[3+i]=w_cal_now[i];
	}


}

float MAGEKF::MAGHEADING()
{
	Matrix3f cnb;
	Quaternion qnb_new;
//	qekf.qnb.rotation_matrix(cnb);
	//
	float att_tmp[3];
	qekf.qnb.to_euler(att_tmp[0],att_tmp[1],att_tmp[2]);
	att_tmp[2]=0;
	qnb_new.from_euler(att_tmp[0],att_tmp[1],att_tmp[2]);
	qnb_new.rotation_matrix(cnb);
	//
	Vector3f new_mag_data =cnb * Vector3f(mag_ekf_data[0], mag_ekf_data[1], mag_ekf_data[2]);
	//
	magheading = atan2(-new_mag_data.y,new_mag_data.x)*R2D;
	if(magheading<0)magheading+=360;
	if(magheading>360)magheading-=360;
	
	
	return magheading;
}

void MAGEKF::MAGEKFPup()
{
    //这里不是对角阵-
	//无法展开 使用矩阵形式进行计算 P_now     = (eye(12) - K * hk) * nextP;
	//  P_now     = P_ * nextP;
	float P_[143];
    P_[0] = 1 - K[0][1]*hk2_1 - K[0][2]*hk3_1 - K[0][0]*hk1_1;
    P_[1] = - K[0][0]*hk1_2 - K[0][1]*hk2_2 - K[0][2]*hk3_2;
    P_[2] = - K[0][0]*hk1_3 - K[0][1]*hk2_3 - K[0][2]*hk3_3;
    P_[3] = -K[0][0]*hk1_4;
    P_[4] = -K[0][1]*hk2_5;
    P_[5] = -K[0][2]*hk3_6;
    P_[6] = - K[0][0]*hk1_7 - K[0][1]*hk2_7;
    P_[7] = - K[0][0]*hk1_8 - K[0][2]*hk3_8;
    P_[8] = - K[0][1]*hk2_9 - K[0][2]*hk3_9;
    P_[9] = -K[0][0]*hk1_10;
    P_[10] = -K[0][1]*hk2_11;
    P_[11] = -K[0][2]*hk3_12;
    P_[12] = - K[1][0]*hk1_1 - K[1][1]*hk2_1 - K[1][2]*hk3_1;
    P_[13] = 1 - K[1][1]*hk2_2 - K[1][2]*hk3_2 - K[1][0]*hk1_2;
    P_[14] = - K[1][0]*hk1_3 - K[1][1]*hk2_3 - K[1][2]*hk3_3;
    P_[15] = -K[1][0]*hk1_4;
    P_[16] = -K[1][1]*hk2_5;
    P_[17] = -K[1][2]*hk3_6;
    P_[18] = - K[1][0]*hk1_7 - K[1][1]*hk2_7;
    P_[19] = - K[1][0]*hk1_8 - K[1][2]*hk3_8;
    P_[20] = - K[1][1]*hk2_9 - K[1][2]*hk3_9;
    P_[21] = -K[1][0]*hk1_10;
    P_[22] = -K[1][1]*hk2_11;
    P_[23] = -K[1][2]*hk3_12;
    P_[24] = - K[2][0]*hk1_1 - K[2][1]*hk2_1 - K[2][2]*hk3_1;
    P_[25] = - K[2][0]*hk1_2 - K[2][1]*hk2_2 - K[2][2]*hk3_2;
    P_[26] = 1 - K[2][1]*hk2_3 - K[2][2]*hk3_3 - K[2][0]*hk1_3;
    P_[27] = -K[2][0]*hk1_4;
    P_[28] = -K[2][1]*hk2_5;
    P_[29] = -K[2][2]*hk3_6;
    P_[30] = - K[2][0]*hk1_7 - K[2][1]*hk2_7;
    P_[31] = - K[2][0]*hk1_8 - K[2][2]*hk3_8;
    P_[32] = - K[2][1]*hk2_9 - K[2][2]*hk3_9;
    P_[33] = -K[2][0]*hk1_10;
    P_[34] = -K[2][1]*hk2_11;
    P_[35] = -K[2][2]*hk3_12;
    P_[36] = - K[3][0]*hk1_1 - K[3][1]*hk2_1 - K[3][2]*hk3_1;
    P_[37] = - K[3][0]*hk1_2 - K[3][1]*hk2_2 - K[3][2]*hk3_2;
    P_[38] = - K[3][0]*hk1_3 - K[3][1]*hk2_3 - K[3][2]*hk3_3;
    P_[39] = 1 - K[3][0]*hk1_4;
    P_[40] = -K[3][1]*hk2_5;
    P_[41] = -K[3][2]*hk3_6;
    P_[42] = - K[3][0]*hk1_7 - K[3][1]*hk2_7;
    P_[43] = - K[3][0]*hk1_8 - K[3][2]*hk3_8;
    P_[44] = - K[3][1]*hk2_9 - K[3][2]*hk3_9;
    P_[45] = -K[3][0]*hk1_10;
    P_[46] = -K[3][1]*hk2_11;
    P_[47] = -K[3][2]*hk3_12;
    P_[48] = - K[4][0]*hk1_1 - K[4][1]*hk2_1 - K[4][2]*hk3_1;
    P_[49] = - K[4][0]*hk1_2 - K[4][1]*hk2_2 - K[4][2]*hk3_2;
    P_[50] = - K[4][0]*hk1_3 - K[4][1]*hk2_3 - K[4][2]*hk3_3;
    P_[51] = -K[4][0]*hk1_4;
    P_[52] = 1 - K[4][1]*hk2_5;
    P_[53] = -K[4][2]*hk3_6;
    P_[54] = - K[4][0]*hk1_7 - K[4][1]*hk2_7;
    P_[55] = - K[4][0]*hk1_8 - K[4][2]*hk3_8;
    P_[56] = - K[4][1]*hk2_9 - K[4][2]*hk3_9;
    P_[57] = -K[4][0]*hk1_10;
    P_[58] = -K[4][1]*hk2_11;
    P_[59] = -K[4][2]*hk3_12;
    P_[60] = - K[5][0]*hk1_1 - K[5][1]*hk2_1 - K[5][2]*hk3_1;
    P_[61] = - K[5][0]*hk1_2 - K[5][1]*hk2_2 - K[5][2]*hk3_2;
    P_[62] = - K[5][0]*hk1_3 - K[5][1]*hk2_3 - K[5][2]*hk3_3;
    P_[63] = -K[5][0]*hk1_4;
    P_[64] = -K[5][1]*hk2_5;
    P_[65] = 1 - K[5][2]*hk3_6;
    P_[66] = - K[5][0]*hk1_7 - K[5][1]*hk2_7;
    P_[67] = - K[5][0]*hk1_8 - K[5][2]*hk3_8;
    P_[68] = - K[5][1]*hk2_9 - K[5][2]*hk3_9;
    P_[69] = -K[5][0]*hk1_10;
    P_[70] = -K[5][1]*hk2_11;
    P_[71] = -K[5][2]*hk3_12;
    P_[72] = - K[6][0]*hk1_1 - K[6][1]*hk2_1 - K[6][2]*hk3_1;
    P_[73] = - K[6][0]*hk1_2 - K[6][1]*hk2_2 - K[6][2]*hk3_2;
    P_[74] = - K[6][0]*hk1_3 - K[6][1]*hk2_3 - K[6][2]*hk3_3;
    P_[75] = -K[6][0]*hk1_4;
    P_[76] = -K[6][1]*hk2_5;
    P_[77] = -K[6][2]*hk3_6;
    P_[78] = 1 - K[6][1]*hk2_7 - K[6][0]*hk1_7;
    P_[79] = - K[6][0]*hk1_8 - K[6][2]*hk3_8;
    P_[80] = - K[6][1]*hk2_9 - K[6][2]*hk3_9;
    P_[81] = -K[6][0]*hk1_10;
    P_[82] = -K[6][1]*hk2_11;
    P_[83] = -K[6][2]*hk3_12;
    P_[84] = - K[7][0]*hk1_1 - K[7][1]*hk2_1 - K[7][2]*hk3_1;
    P_[85] = - K[7][0]*hk1_2 - K[7][1]*hk2_2 - K[7][2]*hk3_2;
    P_[86] = - K[7][0]*hk1_3 - K[7][1]*hk2_3 - K[7][2]*hk3_3;
    P_[87] = -K[7][0]*hk1_4;
    P_[88] = -K[7][1]*hk2_5;
    P_[89] = -K[7][2]*hk3_6;
    P_[90] = - K[7][0]*hk1_7 - K[7][1]*hk2_7;
    P_[91] = 1 - K[7][2]*hk3_8 - K[7][0]*hk1_8;
    P_[92] = - K[7][1]*hk2_9 - K[7][2]*hk3_9;
    P_[93] = -K[7][0]*hk1_10;
    P_[94] = -K[7][1]*hk2_11;
    P_[95] = -K[7][2]*hk3_12;
    P_[96] = - K[8][0]*hk1_1 - K[8][1]*hk2_1 - K[8][2]*hk3_1;
    P_[97] = - K[8][0]*hk1_2 - K[8][1]*hk2_2 - K[8][2]*hk3_2;
    P_[98] = - K[8][0]*hk1_3 - K[8][1]*hk2_3 - K[8][2]*hk3_3;
    P_[99] = -K[8][0]*hk1_4;
    P_[100] = -K[8][1]*hk2_5;
    P_[101] = -K[8][2]*hk3_6;
    P_[102] = - K[8][0]*hk1_7 - K[8][1]*hk2_7;
    P_[103] = - K[8][0]*hk1_8 - K[8][2]*hk3_8;
    P_[104] = 1 - K[8][2]*hk3_9 - K[8][1]*hk2_9;
    P_[105] = -K[8][0]*hk1_10;
    P_[106] = -K[8][1]*hk2_11;
    P_[107] = -K[8][2]*hk3_12;
    P_[108] = - K[9][0]*hk1_1 - K[9][1]*hk2_1 - K[9][2]*hk3_1;
    P_[109] = - K[9][0]*hk1_2 - K[9][1]*hk2_2 - K[9][2]*hk3_2;
    P_[110] = - K[9][0]*hk1_3 - K[9][1]*hk2_3 - K[9][2]*hk3_3;
    P_[111] = -K[9][0]*hk1_4;
    P_[112] = -K[9][1]*hk2_5;
    P_[113] = -K[9][2]*hk3_6;
    P_[114] = - K[9][0]*hk1_7 - K[9][1]*hk2_7;
    P_[115] = - K[9][0]*hk1_8 - K[9][2]*hk3_8;
    P_[116] = - K[9][1]*hk2_9 - K[9][2]*hk3_9;
    P_[117] = 1 - K[9][0]*hk1_10;
    P_[118] = -K[9][1]*hk2_11;
    P_[119] = -K[9][2]*hk3_12;
    P_[120] = - K[10][0]*hk1_1 - K[10][1]*hk2_1 - K[10][2]*hk3_1;
    P_[121] = - K[10][0]*hk1_2 - K[10][1]*hk2_2 - K[10][2]*hk3_2;
    P_[122] = - K[10][0]*hk1_3 - K[10][1]*hk2_3 - K[10][2]*hk3_3;
    P_[123] = -K[10][0]*hk1_4;
    P_[124] = -K[10][1]*hk2_5;
    P_[125] = -K[10][2]*hk3_6;
    P_[126] = - K[10][0]*hk1_7 - K[10][1]*hk2_7;
    P_[127] = - K[10][0]*hk1_8 - K[10][2]*hk3_8;
    P_[128] = - K[10][1]*hk2_9 - K[10][2]*hk3_9;
    P_[129] = -K[10][0]*hk1_10;
    P_[130] = 1 - K[10][1]*hk2_11;
    P_[131] = -K[10][2]*hk3_12;
    P_[132] = - K[11][0]*hk1_1 - K[11][1]*hk2_1 - K[11][2]*hk3_1;
    P_[133] = - K[11][0]*hk1_2 - K[11][1]*hk2_2 - K[11][2]*hk3_2;
    P_[134] = - K[11][0]*hk1_3 - K[11][1]*hk2_3 - K[11][2]*hk3_3;
    P_[135] = -K[11][0]*hk1_4;
    P_[136] = -K[11][1]*hk2_5;
    P_[137] = -K[11][2]*hk3_6;
    P_[138] = - K[11][0]*hk1_7 - K[11][1]*hk2_7;
    P_[139] = - K[11][0]*hk1_8 - K[11][2]*hk3_8;
    P_[140] = - K[11][1]*hk2_9 - K[11][2]*hk3_9;
    P_[141] = -K[11][0]*hk1_10;
    P_[142] = -K[11][1]*hk2_11;
    P_[143] = 1 - K[11][2]*hk3_12;
	////  P_now     = P_ * nextP; 12*12 *12*12的矩阵
	//上三角转换为12*12
	float P_ALL[12][12],New_P[12][12],Result_P[12][12];
	//
	int tmp=0;
	for(int i=0;i<12;i++)
	{
	for(int j=0;j<12;j++)
	{
		 P_ALL[i][j]=P_[tmp];
		 tmp++;
	}
	}
	//
	tmp =0;
	for(int i=0;i<12;i++)
	{
	for(int j=i;j<12;j++)
	{
		 New_P[i][j]=P_pre[tmp];
		 tmp++;
	}
	}
	for(int i=0;i<12;i++)
	{
	for(int j=0;j<i;j++)
	{
		 New_P[i][j]=New_P[j][i];
	}
	}
	//矩阵乘法
	float sum=0;
	for (int i = 0; i <12; i++)
	{
	for (int j = 0; j < 12; j++)
	{
	sum = 0;
	for (int k = 0; k < 12; k++)
	{
	sum +=P_ALL[i][k] * New_P[k][j];
	}
	Result_P[i][j] = sum;
	}
	}
	//
	tmp= 0;
	for (int i = 0; i <12; i++)
	{
	for (int j = i; j < 12; j++)
	{
	P[tmp] = (Result_P[i][j]+Result_P[j][i])/2;
	tmp++;
	}
	}

}

