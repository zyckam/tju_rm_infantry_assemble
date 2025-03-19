#ifndef TD_H
#define TD_H

typedef struct
{
	float h;
	float h0;
	float N0;
	float r;
	float fhan;
	float ddx;
	float dx;
	float x;
} TD_t;

extern void TD_init(TD_t *td, float r, float N0, float h, float x);
extern float TD_calc(TD_t *td, float v);
#endif
