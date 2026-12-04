#include "my_can.h"

static My_Can_rx my_can_rx;//存最近收到的一帧，几个can不会互相抢占，都是同一优先级，全工程共用这一份
uint16_t lost_cnt = 0u;//丢帧计数器，调试用
#define MY_HFDCAN1_FILTER_NUM  2u

void MyCanInit(FDCAN_HandleTypeDef *hcan)
{
	if(hcan == &hfdcan1)
	{
		static const uint16_t f[MY_HFDCAN1_FILTER_NUM][2] = { { 0x201u, 0x204u }, { 0x011u, 0x011u } };
		FDCAN_FilterTypeDef flt = {0};  //滤波器配置结构体为0把没用到的字段全清0,避免脏值
		
		flt.IdType = FDCAN_STANDARD_ID;   //帧类型：标准帧（11位ID）。扩展帧是29位，电机都用标准帧
		flt.FilterType = FDCAN_FILTER_RANGE;//匹配方式：区间匹配，直接给区间；还有一种是掩码匹配，1是必须得一样，0是不检查
		flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;//命中的帧放进接收FIFO0（我只开了FIFO0）

		for(uint8_t i=0; i<MY_HFDCAN1_FILTER_NUM; i++)
		{
			flt.FilterIndex = i;/* 元素编号 0、1；必须小于 CubeMX 里填的 Std Filters Nbr(=2) */
			flt.FilterID1 = f[i][0];//区间模式下：ID1填下限
			flt.FilterID2 = f[i][1];//区间模式下：ID2填上限
			HAL_FDCAN_ConfigFilter(hcan, &flt); //把这张表写进硬件滤波器，返回值不用管
		}
		/* 没命中任何滤波器的帧怎么办：前两个参数分别是标准帧、扩展帧的处理方式
		* 设成 REJECT = 直接丢弃，否则无关帧也会进 FIFO，前面的滤波器就白配了
		* 后两个参数是远程帧（不带数据的帧）的处理方式，电机不发远程帧，同样拒绝 */
		HAL_FDCAN_ConfigGlobalFilter(hcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
		HAL_FDCAN_Start(hcan);               /* 退出初始化模式、正式接入总线。CubeMX 不生成这句，漏了就永远收不到 */
		/* 打开 FIFO0 有新消息时的中断：第 2 个参数是要开哪个中断源，第 3 个参数固定 0 
		FDCAN_IT_RX_FIFO0_NEW_MESSAGE	0x01	FIFO0 收到新帧
		FDCAN_IT_RX_FIFO0_WATERMARK	0x02	FIFO0 到达水位线（比如装了一半）
		FDCAN_IT_RX_FIFO0_FULL	0x04	FIFO0 满了
		FDCAN_IT_RX_FIFO0_MESSAGE_LOST	0x08	有帧因为 FIFO 满被丢弃*/
		HAL_FDCAN_ActivateNotification(hcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0);
	}
	// else if(hcan == &hfdcan2)
	// {
	// 	// 配置 hfdcan2 的滤波器
	// }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if(hfdcan == &hfdcan1)
	{
		if(RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)
		{
			//一次中断可能已经排了好几帧，必须循环取空；只取一帧会让 FIFO 堆满后再也收不到
			while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u) //看FIFO0里现在压了几帧
			{
				/* 取出一帧：帧头写进 my_can_rx.rx_header（含 Identifier 和 DLC），8 字节数据写进 my_can_rx.can_rx
				* 取失败（比如 FIFO 已空）就跳出，防止死循环 */
				if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &my_can_rx.rx_header, my_can_rx.can_rx) != HAL_OK) break;
				my_can_rx.my_rx_cb_handler(&my_can_rx);//执行函数指针对应的函数
			}
		}
		//我用来记一下丢帧的次数
		if(RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST){lost_cnt++;}
	}
	// else if(hfdcan == &hfdcan2)
	// {
	// 	// 处理 hfdcan2 的接收中断
	// }
}

// 注册函数指针（没人改他的话rx.my_rx_cb_handler会一直存着）
void MyCanSetRxCallback(MyCanRxCallback_t cb_handler)
{
	my_can_rx.my_rx_cb_handler = cb_handler;
}

uint8_t MyCanSend(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data)
{
	FDCAN_TxHeaderTypeDef tx = {0};
	tx.Identifier = id;               /* 11 位标准 ID：3508 填 0x200，4310 填它的 CAN_ID */
	tx.IdType = FDCAN_STANDARD_ID;     /* 帧类型：标准帧（11 位 ID），扩展帧是 29 位，电机都用标准帧 */
	tx.TxFrameType = FDCAN_DATA_FRAME;  /* 帧类型：数据帧，远程帧是没有数据的帧，电机不发远程帧 */
	tx.DataLength = FDCAN_DLC_BYTES_8; /* 数据长度：这里要填“长度编码”而不是数字 8，写 8 会发不出去 */
	tx.FDFormat = FDCAN_CLASSIC_CAN;  /* 经典 CAN 帧。选 FD 帧的话电机不认 */

	/* 把帧塞进发送 FIFO，硬件自己找时机发出去
	 * 返回 HAL_OK 表示已排队成功（不代表已经发到总线上）；FIFO 满了会返回失败 */
	return HAL_FDCAN_AddMessageToTxFifoQ(hcan, &tx, data) == HAL_OK;//把（1/0）返回给调用者
}
