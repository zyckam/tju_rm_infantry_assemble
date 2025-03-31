/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_remote_handler.h
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_REMOTE_HANDLER_H
#define __BSP_REMOTE_HANDLER_H

/************************************头文件*******************************************/
#include "DR16/bsp_DR16_driver.h"
#include "USART/bsp_usart_driver.h"
#include "cmsis_os.h"

/************************************宏定义*******************************************/
#define REMOTE_HUART     &huart3

#define REMOTE_QUEUE_MAX 16

#define KEYMOUSE_AMOUNT                                                        \
    22 // 键盘鼠标总和：18个键 + 遥控器拨轮 2个 + 左边拨杆2个。
#define TIME_KeyMouse_Press     2 // 超过该时间视为 按下
////时间处于两者之间，为单击。
#define TIME_KeyMouse_LongPress 1000 // 超过该时间视为 长按

/***********************************接口数据声明**************************************/
// 遥控拨杆位置选项,s1、s2均适用。
typedef enum {
    RemotePole_UP   = 1, // 上
    RemotePole_MID  = 3, // 中
    RemotePole_DOWN = 2  // 下
} RemotePole_e;
typedef enum {
    // 与DR16_Export_data.KeyMouse 的flag位一一对应
    KEY_W = 0,
    KEY_S = 1,
    KEY_A,
    KEY_D,
    KEY_SHIFT,   // 小陀螺(舵步：按着 全向：开关)
    KEY_CTRL,    // 对角模式（全向：按着）
    KEY_Q,       // 开启摩擦轮(点击)
    KEY_E,       // 关闭摩擦轮(点击)
    KEY_R,       // 空
    KEY_F,       // 开电容(全向：按着)
    KEY_G,       // 飞坡（开关，默认开电容）
    KEY_Z,       // 重绘UI（点击）
    KEY_X,       // 掉头（点击）
    KEY_C,       // 切换前哨站（按着）
    KEY_V,       // 开电容（舵步：按着）
    KEY_B,       // 切换打符（按着，按下会拨弹盘会复位一次，尽量不要松开）
    MOUSE_Left,  // 发子弹（按着）
    MOUSE_Right, // 自瞄模式 （按着）
    DialWheel_Up,
    DialWheel_Down,
    polelLeft_Up,
    polelLeft_Down,
} KeyList_e;

typedef enum {

    KeyAction_PRESS,
    KeyAction_SHORT_PRESS,
    KeyAction_LONG_PRESS,
    KeyAction_CLICK,
    KeyAction_SWITCH,
} KeyAction_e; // 鼠标键盘（键）事件类型。

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 离线故障标志
} remote_check_t;
typedef struct {
    DR16_t DR16;
    struct {
        uint32_t Press_Flag;                 // 键鼠按下标志
        uint32_t Short_Press_Flag;           // 键鼠短按标志
        uint32_t Long_Press_Flag;            // 键鼠长按标志
        uint32_t Switch_Flag;                // 键鼠开关标志
        uint32_t Click_Flag;                 // 键鼠点击标志
        uint32_t PressTime[KEYMOUSE_AMOUNT]; // 键鼠按下持续时间
    } KeyMouse;

} remote_useData_t; // 供其他文件使用的输出数据。

typedef struct {
    // 线程是否初始化的标志位
    uint8_t initFlag;
    // 堆栈内存历史最小值
    UBaseType_t RAM_rxThread1;
    UBaseType_t RAM_rxThread2;
    // 任务运行的时间

    float runTime_rxThread1;
    float runTime_rxThread2;
    // 用到的全局变量
    remote_useData_t remote_UseData;
    remote_check_t remote_check;
    // 线程锁
    QueueHandle_t lock;

    // 所用消息队列
    uint32_t rxQueneLen_do;
    uint32_t rxQueneLen_use;
    QueueHandle_t rxQueueHandle;
    // 任务句柄

    TaskHandle_t rxThreadHandle;
    // 子线程的任务句柄

} bsp_remote_handler_t;

extern bsp_remote_handler_t remote_handler;

/***********************************接口函数声明**************************************/
extern int8_t bsp_remote_handler_init(void);
extern int8_t bsp_remote_hanlder_IRQHandler(void);
extern bool GetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);
extern bool SetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);
extern bool CleanKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);
extern bool GetPoleAction(uint8_t Pole_postion, RemotePole_e Pole_value);
extern void bsp_remote_handler_onlineCheck(void);
extern void
bsp_remote_handler_updateRemoteFromGimbal(RemoteCommandTypeDef* gimbalRemote);
void bsp_remote_handler_enGyroSwitch(void);
/*************************************************************************************/

#endif // __BSP_REMOTE_HANDLER_H
