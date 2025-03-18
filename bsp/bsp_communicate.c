#include "bsp_communicate.h"
#include "can.h"
#include "remote_control.h"
static CAN_TxHeaderTypeDef  rc_tx_message;
static uint8_t              rc_can_send_data[8];

void can_rc_send(volatile const uint8_t *sbus_buf)
{
		uint32_t send_mail_box1;
		uint32_t send_mail_box2;
		uint32_t send_mail_box3;
    rc_tx_message.StdId = 0x401;		//这是标识符，相当于一个数据包的名字
    rc_tx_message.IDE = CAN_ID_STD;		//帧类型为标准帧
    rc_tx_message.RTR = CAN_RTR_DATA;	//帧格式为DATA格式
    rc_tx_message.DLC = 0x08;			//表示数据段的长度为8字节（我猜的）
    rc_can_send_data[0] = sbus_buf[0];
    rc_can_send_data[1] = sbus_buf[1];
    rc_can_send_data[2] = sbus_buf[2];
    rc_can_send_data[3] = sbus_buf[3];
    rc_can_send_data[4] = sbus_buf[4];
    rc_can_send_data[5] = sbus_buf[5];
    rc_can_send_data[6] = sbus_buf[6];
    rc_can_send_data[7] = sbus_buf[7];
    HAL_CAN_AddTxMessage(&RC_CAN, &rc_tx_message, rc_can_send_data, &send_mail_box1);
		//发送9-16字节
		rc_tx_message.StdId = 0x402;
		rc_can_send_data[0] = sbus_buf[8];
    rc_can_send_data[1] = sbus_buf[9];
    rc_can_send_data[2] = sbus_buf[10];
    rc_can_send_data[3] = sbus_buf[11];
    rc_can_send_data[4] = sbus_buf[12];
    rc_can_send_data[5] = sbus_buf[13];
    rc_can_send_data[6] = sbus_buf[14];
    rc_can_send_data[7] = sbus_buf[15];
		HAL_CAN_AddTxMessage(&RC_CAN, &rc_tx_message, rc_can_send_data, &send_mail_box2);
		//发送最后两个字节
		rc_tx_message.StdId = 0x403;
		rc_can_send_data[0] = sbus_buf[16];
    rc_can_send_data[1] = sbus_buf[17];
		rc_can_send_data[2] = 0;
    rc_can_send_data[3] = 0;
    rc_can_send_data[4] = 0;
    rc_can_send_data[5] = 0;
    rc_can_send_data[6] = 0;
    rc_can_send_data[7] = 0;
		HAL_CAN_AddTxMessage(&RC_CAN, &rc_tx_message, rc_can_send_data, &send_mail_box3);
}
//将接收到的遥控器数据解包，解包方法由ROBOMASTER官方规定。具体方法参照遥控器通信协议
void can_rc_receieve(uint8_t *rx_data,int offset)
{
	if(rx_data == NULL)
        return;
	if(offset ==0)
	{
		rc_ctrl.rc.ch[0] = (rx_data[0] | (rx_data[1] << 8)) & 0x07ff;       //!< Channel 0
		rc_ctrl.rc.ch[1] = ((rx_data[1] >> 3) | (rx_data[2] << 5)) & 0x07ff;//!< Channel 1
		rc_ctrl.rc.ch[2] = ((rx_data[2] >> 6) | (rx_data[3] << 2) |         //!< Channel 2
							(rx_data[4] << 10)) &0x07ff;
		rc_ctrl.rc.ch[3] = ((rx_data[4] >> 1) | (rx_data[5] << 7)) & 0x07ff;//!< Channel 3
		rc_ctrl.rc.s[0] = ((rx_data[5] >> 4) & 0x0003);                  	//!< Switch left
		rc_ctrl.rc.s[1] = ((rx_data[5] >> 4) & 0x000C) >> 2;               	//!< Switch right
		rc_ctrl.mouse.x = rx_data[6] | (rx_data[7] << 8);                   //!< Mouse X axis
		rc_ctrl.rc.ch[0] -= RC_CH_VALUE_OFFSET;
		rc_ctrl.rc.ch[1] -= RC_CH_VALUE_OFFSET;
		rc_ctrl.rc.ch[2] -= RC_CH_VALUE_OFFSET;
		rc_ctrl.rc.ch[3] -= RC_CH_VALUE_OFFSET;
	}
	else if(offset == 1)
	{
		rc_ctrl.mouse.y = rx_data[0] | (rx_data[1] << 8);                 	//!< Mouse Y axis
		rc_ctrl.mouse.z = rx_data[2] | (rx_data[3] << 8);                  	//!< Mouse Z axis
		rc_ctrl.mouse.press_l = rx_data[5];                                 //!< Mouse Left Is Press
		rc_ctrl.mouse.press_r = rx_data[6];                                 //!< Mouse Right Is Press
		rc_ctrl.key.v = rx_data[6] | (rx_data[7] << 8);                    	//!< KeyBoard value
	}
	else if(offset == 2)
	{
		rc_ctrl.rc.ch[4] = rx_data[0] | (rx_data[1] << 8);                 	//NULL
		rc_ctrl.rc.ch[4] -= RC_CH_VALUE_OFFSET;
	}
}
