#include "my_klm_lib.h"
#include "Matrix_drive.h"

Second_order_sys Horizon_E_klm,Horizon_N_klm;

 Second_order_sys   Sys_test1 , Sys_test2 , Sys_test3 ;


void Sec_Order_sys_Init(Second_order_sys * sys)
{	
	Matrix_Init_eye((float *)&(sys->A_matrix) ,2,2);
	//sys->A_matrix[0][1] = 1;       ////////////////////////
	Matrix_Init_eye((float *)&(sys->p_variance) ,2,2);
	//Matrix_Mul_dot((float *)&(sys->p_variance),100 ,2,2,(float *)&(sys->p_variance));
	
	sys->R_variance[0][0] = 0.01;
	sys->R_variance[1][1] = 0.01;
	
	sys->Q_variance[0][0]=0.001;
	sys->Q_variance[1][1]=0.001;
	
}


void klm_structure_Init()
{
	Sec_Order_sys_Init(&Horizon_E_klm);
	Sec_Order_sys_Init(&Horizon_N_klm);

}

