#ifndef __MYCAN_H__
#define __MYCAN_H__

#include "main.h"
#include "fdcan.h"

typedef struct My_Can_rx My_Can_rx;
typedef void (*MyCanRxCallback_t)(const My_Can_rx *my_can);//函数指针

struct My_Can_rx
{
	uint8_t can_rx[8];
	FDCAN_RxHeaderTypeDef rx_header;
	MyCanRxCallback_t my_rx_cb_handler;
};

void MyCanInit(FDCAN_HandleTypeDef *hcan);   //配滤波器、放行规则、启动、开接收中断
void MyCanSetRxCallback(MyCanRxCallback_t my_rx_cb_handler); /* 注册解析函数（本工程由 motor 层注册） */
uint8_t MyCanSend(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data); /* 发 8 字节标准帧；1=已排队，0=失败 */

#endif
