#ifndef Butterworth_Filter_H
#define Butterworth_Filter_H

typedef struct
{
	float Fc;
	float Ts;
	float Wc;
	float Dp;
	float b0;
	float a0;
	float a1;
	float a2;
	float Xin[3];
	float Yout[3];
} Butter_worth_Filter_t;

extern void Butter_worth_Filter_init(Butter_worth_Filter_t *Filter, float Fc, float Ts);
extern float Butter_worth_Filter_calc(Butter_worth_Filter_t *Filter, float xin);

#endif
