/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_remote_handler.c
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

/************************************头文件*******************************************/
#include "bsp_dwt.h"
#include "bsp_remote_handler.h"

/************************************宏定义*******************************************/
/***********************************数据声明******************************************/
static DR16_rx_array_t RemoteRxbuf[2];
static bsp_usart_driver_t remote_usartDriver;
static bsp_DR16_driver_t bsp_remote_driver;
static uint32_t DWT_CNT_txThread1;

/***********************************函数声明******************************************/
int8_t bsp_usart_driver_send(uint8_t *pData);
int8_t bsp_remote_driver_usartInit(void);
int8_t bsp_remote_driver_usartDeInit(void);
int8_t bsp_remote_handler_init(void);
int8_t bsp_remote_hanlder_IRQHandler(void);

static void Remote_rxThread(void *argument);

bool GetKeyMouseAction(uint8_t KeyMouse, KeyAction_e Action);
bool GetPoleAction(uint8_t Pole_postion, RemotePole_e Pole_value);
static void KeyMouseFlag_Update(remote_useData_t *remoteData);
bool CleanKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);
uint8_t DR16_DataCheck(DR16_t *DR16);
void bsp_remote_handler_onlineCheck(void);
/***********************************全局变量******************************************/
bsp_remote_handler_t remote_handler = {
    .initFlag = false,
    .lock = NULL,
    .rxQueueHandle = NULL,
    .rxThreadHandle = NULL,
};

/***********************************函数定义******************************************/

/**
 * @brief  遥控器处理初始化
 * @param  void
 * @retval 0 初始化成功
 */
int8_t bsp_remote_handler_init(void)
{
    if (false != remote_handler.initFlag)
    {
        return 0;
    }
    /* 1,Init  mutex                            */
    remote_handler.lock = xSemaphoreCreateMutex();
    if (!remote_handler.lock)
    {
        // can't create mutex
        return 0;
    }
    /* 2,Init  queue                            */

    remote_handler.rxQueueHandle = xQueueCreate(REMOTE_QUEUE_MAX, sizeof(DR16_rx_array_t));

    if (!remote_handler.rxQueueHandle)
    {
        // can't create handler_queue

        vSemaphoreDelete(remote_handler.lock);
        remote_handler.lock = NULL;
        return 0;
    }
    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)Remote_rxThread, "remote_txThreadhandle", REMOTE_STK_SIZE_RX,
                              &remote_handler, REMOTE_TASK_PRIO_RX, &remote_handler.rxThreadHandle)

    )
    {
        xSemaphoreGive(remote_handler.lock);
        vSemaphoreDelete(remote_handler.lock);
        remote_handler.lock = NULL;

        vQueueDelete(remote_handler.rxQueueHandle);
        return 0;
    }

    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&remote_usartDriver, bsp_usart_driver_send);
    // 5,2 bsp_cap_drice
    bsp_DR16_driver_init(&bsp_remote_driver, bsp_remote_driver_usartInit, bsp_remote_driver_usartDeInit);
    remote_handler.initFlag = true;
    return 0;
}

/**
 *@brief 遥控器处理任务
 *
 * @param argument
 */
static void Remote_rxThread(void *argument)
{
    BaseType_t xResult;
    bsp_remote_handler_t *handler = (bsp_remote_handler_t *)argument;
    DR16_rx_array_t remote_rxArray;
    while (1)
    {
        // 获取消息队列
        xResult = xQueueReceive(handler->rxQueueHandle, &remote_rxArray,
                                portMAX_DELAY); // 挂起
        if (pdPASS == xResult)
        {
            // 对消息进行处理
            //            xSemaphoreGive(handler->lock);
            //            if ( xSemaphoreTake( handler->lock, (TickType_t) 0 ) )
            //            {
            bsp_remote_driver.pf_read(remote_rxArray, &remote_handler.remote_UseData.DR16);
            DR16_DataCheck(&remote_handler.remote_UseData.DR16);
            KeyMouseFlag_Update(&remote_handler.remote_UseData);
            //            }
            //            xSemaphoreGive( handler->lock );
            // 帧率统计，数据更新标志位
            handler->remote_check.InfoUpdateFrame++;
            handler->remote_check.InfoUpdateFlag = 1;
            handler->rxQueneLen_do = uxQueueMessagesWaiting(handler->rxQueueHandle);
            handler->rxQueneLen_use = uxQueueSpacesAvailable(handler->rxQueueHandle);
            handler->RAM_rxThread1 = uxTaskGetStackHighWaterMark(NULL);
            handler->runTime_rxThread1 = DWT_GetDeltaT((void *)&DWT_CNT_txThread1);
        }
    }
}

/**
 *@brief 云台数据遥控器处理
 *
 * @param argument
 */
void bsp_remote_handler_updateRemoteFromGimbal(RemoteCommandTypeDef *gimbalRemote)
{
    bsp_remote_driver.pf_updateFromGimbal(&remote_handler.remote_UseData.DR16, gimbalRemote);
    KeyMouseFlag_Update(&remote_handler.remote_UseData);
    remote_handler.remote_check.InfoUpdateFrame++;
    remote_handler.remote_check.InfoUpdateFlag = 1;
}
/**
 *@brief
 *
 * @param remoteValue
 * @param remoteMaxValue
 * @param remoteMinValue
 * @param upFlag
 * @param downFlag
 */
void remoteValueTokeyMouseFlag(int16_t remoteValue, int16_t remoteMaxValue, int16_t remoteMinValue, uint8_t *upFlag,
                               uint8_t *downFlag)
{
    if (remoteValue > remoteMaxValue)
    {
        *upFlag = 1;
        *downFlag = 0;
    }
    else if (remoteValue < remoteMinValue)
    {
        *upFlag = 0;
        *downFlag = 1;
    }
    else
    {
        *upFlag = 0;
        *downFlag = 0;
    }
}

/**
 * @Data    2021/3/30
 * @brief   键盘标志位更新
 * @param   void
 * @retval  void
 */
static void KeyMouseFlag_Update(remote_useData_t *remoteData)
{
    uint8_t dialWheelUp = 0;
    uint8_t dialWheelDown = 0;
    uint8_t polelLeftUp = GetPoleAction(remoteData->DR16.rc.PoleLeft, RemotePole_UP);
    uint8_t polelLeftDown = GetPoleAction(remoteData->DR16.rc.PoleLeft, RemotePole_DOWN);

    remoteValueTokeyMouseFlag(remoteData->DR16.rc.Dial_Wheel, 200, -200, &dialWheelUp, &dialWheelDown);

    uint32_t KeyMouse = (uint32_t)remoteData->DR16.keyBoard.key_code | remoteData->DR16.mouse.keyLeft << 16 |
                        remoteData->DR16.mouse.keyRight << 17 | dialWheelUp << 18 | dialWheelDown << 19 |
                        polelLeftUp << 20 | polelLeftDown << 21; // 把键盘鼠标的标志位合并。

    for (int Index = 0; Index < KEYMOUSE_AMOUNT; Index++) // 遍历全部键位，更新他们的状态。
    {
        if (1 == (bool)(KeyMouse & (1 << Index))) // 判断第index位是否为1。
        {
            remoteData->KeyMouse.PressTime[Index]++;
            if (remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_Press) // 满足按下的时间，视为按下
            {
                remoteData->KeyMouse.Press_Flag |= 1 << Index; // 设置该键的标志位为1
            }
            if (remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_Press &&
                remoteData->KeyMouse.PressTime[Index] < TIME_KeyMouse_LongPress) // 长按判断
            {

                remoteData->KeyMouse.Short_Press_Flag |= 1 << Index; // 设置长按标志位
            }
            if (remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_LongPress) // 长按判断
            {

                remoteData->KeyMouse.Long_Press_Flag |= 1 << Index; // 设置长按标志位
            }
        }
        else
        {
            if ((remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_Press) &&
                (remoteData->KeyMouse.PressTime[Index] < TIME_KeyMouse_LongPress)) // 时间处于两者之间，为单击。
            {
                /*此时已按下，通过判断SWITCH标志位的状态来进行操作*/
                /*1.取SWITCH标志位*/
                uint32_t switchFlag = remoteData->KeyMouse.Switch_Flag & (1 << Index);
                /*2.如果SWITCH标志位已经存在（开）则清除（关闭）*/
                if (switchFlag == (1 << Index))
                {
                    remoteData->KeyMouse.Switch_Flag &= ~(1 << Index);
                }
                else
                {
                    remoteData->KeyMouse.Switch_Flag |= 1 << Index;
                }
                remoteData->KeyMouse.Click_Flag |= 1 << Index; // 设置短按标志位
            }

            // 已经松开，将按下标志位置空。
            remoteData->KeyMouse.Press_Flag &= ~(1 << Index);
            remoteData->KeyMouse.Short_Press_Flag &= ~(1 << Index);
            remoteData->KeyMouse.Long_Press_Flag &= ~(1 << Index);
            remoteData->KeyMouse.PressTime[Index] = 0;
        }
    }
}

/**
 *@brief
 *
 * @param pData
 * @return int8_t
 */
int8_t bsp_usart_driver_send(uint8_t *pData)
{
    if (remote_handler.initFlag == false)
    {

        // 打印

        return 0;
    }
    if (remote_handler.rxQueueHandle != NULL)
    {

        if (pdPASS != xQueueSendToBackFromISR(remote_handler.rxQueueHandle, (void *)pData, 0))
        {

            return 0;
        }
    }
    return 1;
}
int8_t bsp_remote_driver_usartInit(void)
{
    remote_usartDriver.pf_readFullDoubleInit(REMOTE_HUART, RemoteRxbuf[0], RemoteRxbuf[1], DR16_RX_BUF_NUM);
    return 0;
}
int8_t bsp_remote_hanlder_IRQHandler(void)
{
    remote_usartDriver.pf_fulldoubleIRQHandler(&remote_usartDriver, REMOTE_HUART, RemoteRxbuf[0], RemoteRxbuf[1],
                                               DR16_RX_BUF_NUM, Remote_RXMessLen);
    return 0;
}
int8_t bsp_remote_driver_usartDeInit(void) { return 0; }
bool SetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action)
{
    switch (Action)
    {

    case KeyAction_PRESS: // 按下

        remote_handler.remote_UseData.KeyMouse.Press_Flag |= 1 << keyMouse;
        break;
    case KeyAction_SHORT_PRESS: // 短按
        remote_handler.remote_UseData.KeyMouse.Short_Press_Flag |= 1 << keyMouse;
        break;
    case KeyAction_LONG_PRESS: // 长按
        remote_handler.remote_UseData.KeyMouse.Long_Press_Flag |= 1 << keyMouse;
        break;
    case KeyAction_SWITCH: // 开关
        remote_handler.remote_UseData.KeyMouse.Switch_Flag |= 1 << keyMouse;
        ;
        break;
    case KeyAction_CLICK: // 开关
        remote_handler.remote_UseData.KeyMouse.Click_Flag |= 1 << keyMouse;

        break;
    default:
        break;
    }
    return 0;
}

bool CleanKeyMouseAction(uint8_t keyMouse, KeyAction_e Action)
{
    switch (Action)
    {

    case KeyAction_PRESS: // 按下
        remote_handler.remote_UseData.KeyMouse.Press_Flag &= ~(1 << keyMouse);
        break;
    case KeyAction_SHORT_PRESS: // 短按
        remote_handler.remote_UseData.KeyMouse.Short_Press_Flag &= ~(1 << keyMouse);
        break;
    case KeyAction_LONG_PRESS: // 长按
        remote_handler.remote_UseData.KeyMouse.Long_Press_Flag &= ~(1 << keyMouse);
        break;
    case KeyAction_SWITCH: // 开关
        remote_handler.remote_UseData.KeyMouse.Switch_Flag &= ~(1 << keyMouse);
        break;
    case KeyAction_CLICK: // 开关
        remote_handler.remote_UseData.KeyMouse.Click_Flag &= ~(1 << keyMouse);

        break;
    default:
        break;
    }
    return 0;
}
/**
 * @brief  获取鼠标键盘某个键当前的动作
 * @param	键值  动作
 * @retval 返回键鼠动作状态  0 没有该动作 1 有该动作
 */
bool GetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action)
{
    uint8_t action = 0;
    switch (Action)
    {

    case KeyAction_PRESS: // 按下
        action = ((remote_handler.remote_UseData.KeyMouse.Press_Flag >> keyMouse) & 1);
        break;
    case KeyAction_SHORT_PRESS: // 短按

        action = ((remote_handler.remote_UseData.KeyMouse.Short_Press_Flag >> keyMouse) & 1);
        break;
    case KeyAction_LONG_PRESS: // 长按
        action = ((remote_handler.remote_UseData.KeyMouse.Long_Press_Flag >> keyMouse) & 1);
        break;
    case KeyAction_SWITCH: // 开关
        action = ((remote_handler.remote_UseData.KeyMouse.Switch_Flag >> keyMouse) & 1);
        break;
    case KeyAction_CLICK:
    { // 按下
        action = ((remote_handler.remote_UseData.KeyMouse.Click_Flag >> keyMouse) & 1);
        // 按下标志位只需要识别一次，为了防止识别到了点击后，标志位还存在，造成再次识别，故使用后清楚其标志位
        CleanKeyMouseAction(keyMouse, KeyAction_CLICK);
        break;
    }
    default:
        action = 0;
        break;
    }
    return action;
}
bool GetPoleAction(uint8_t Pole_postion, RemotePole_e Pole_value) { return (Pole_postion == Pole_value) ? 1 : 0; }
void bsp_remote_handler_onlineCheck(void)
{
    if (remote_handler.remote_check.InfoUpdateFrame < 1)
    {
        remote_handler.remote_check.OffLineFlag = 1;
    }
    else
    {
        remote_handler.remote_check.OffLineFlag = 0;
    }
    remote_handler.remote_check.InfoUpdateFrame = 0;
}
/*在线检测*/
uint8_t DR16_DataCheck(DR16_t *DR16)
{
    if (DR16->rc.PoleLeft != RemotePole_UP && DR16->rc.PoleLeft != RemotePole_MID &&
        DR16->rc.PoleLeft != RemotePole_DOWN) /* 左拨杆 */
    {
        DR16->rc.PoleLeft = RemotePole_MID;
    }
    if (DR16->rc.PoleRight != RemotePole_UP && DR16->rc.PoleRight != RemotePole_MID &&
        DR16->rc.PoleRight != RemotePole_DOWN) /* 右拨杆 */
    {
        DR16->rc.PoleRight = RemotePole_DOWN;
    }
    if (DR16->rc.LeftX > 660 || DR16->rc.LeftX < -660)
    { /* 通道0 */
        DR16->rc.LeftX = 0;
    }
    if (DR16->rc.LeftY > 660 || DR16->rc.LeftY < -660)
    { /* 通道1 */
        DR16->rc.LeftY = 0;
    }
    if (DR16->rc.RightX > 660 || DR16->rc.RightX < -660)
    { /* 通道2 */

        DR16->rc.LeftY = 0;
    }
    if (DR16->rc.RightY > 660 || DR16->rc.RightY < -660)
    { /* 通道3 */
        DR16->rc.RightY = 0;
    }
    if (DR16->rc.Dial_Wheel > 660 || DR16->rc.Dial_Wheel < -660)
    { /* 波轮 */

        DR16->rc.Dial_Wheel = 0;
    }
    return 0;
}

void bsp_remote_handler_enGyroSwitch(void)
{
    remote_handler.remote_UseData.KeyMouse.Switch_Flag |= 1 << KEY_SHIFT;
}
