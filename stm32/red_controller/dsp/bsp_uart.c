#include "bsp_uart.h"
#include "main.h"
#include "usart.h"
#include "stdio.h"

/**************************************************************************
 * 模块1：串口发送封装
 *
 * 这个函数是对 HAL_UART_Transmit() 的简单封装。
 * 调用时传入具体串口句柄、待发送数据地址和数据长度即可。
 **************************************************************************/
void uart_send(UART_HandleTypeDef *huart,const uint8_t *pData, uint16_t Size)
{
    /* 阻塞式发送：函数会一直等到数据发送完成，HAL_MAX_DELAY 表示无限等待。 */
    HAL_UART_Transmit(huart, pData, Size, HAL_MAX_DELAY);
}

/**************************************************************************
 * 模块2：K230串口接收相关变量
 **************************************************************************/

/* USART2 每次中断只接收1个字节，这个变量保存当前刚收到的字节。 */
static uint8_t RxData = 0;     

/* 接收缓冲区，用来临时保存一个完整数据包。最大包长目前按40字节预留。 */
static uint8_t RxBuffer[40];      

/* 红色/绿色点坐标变量，当前文件中暂未实际使用，可能是早期视觉方案预留。 */
uint8_t Red_x,Red_y,Green_x,Green_y;

/*
 * flag 用来记录已经收到第几个 0xA3 小包。
 * 当前逻辑中：
 *   第1个 0xA3 包 -> 左上角；
 *   第2个 0xA3 包 -> 右上角；
 *   第3个 0xA3 包 -> 左下角；
 *   第4个 0xA3 包 -> 右下角。
 */
uint16_t flag = 0;

/* 当前激光点坐标，由 K230 发送的坐标包实时更新。 */
volatile uint16_t current_x,current_y;//激光当前的坐标
volatile uint16_t current_xy_seq;

/*
 * W：外框四个角点坐标。
 * L：内框四个角点坐标。
 *
 * 数组含义：
 *   W[0][i] / L[0][i] 表示第 i 个点的 x 坐标；
 *   W[1][i] / L[1][i] 表示第 i 个点的 y 坐标；
 *   i = 0,1,2,3 通常对应 A、B、C、D 四个角点。
 */
uint32_t W[2][4],L[2][4] = {0};//电工胶布外边框坐标与内边框坐标

/* 接收到 0xB3 大包后置1，用来表示内外框坐标已经更新过。 */
uint16_t f;

/**************************************************************************
 * 模块3：初始化 K230 串口接收
 *
 * K230 通过 USART2 给 STM32 发送视觉识别坐标。
 * 这里先启动一次“接收1个字节”的中断接收。
 * 每次收到1个字节后，会进入 HAL_UART_RxCpltCallback()，
 * 回调函数末尾会再次启动下一字节接收，形成连续接收。
 **************************************************************************/
void K230_UART2_Init(void) 
{
    /* 开启 USART2 接收中断，一次只接收1字节到 RxData。 */
    HAL_UART_Receive_IT(&huart2, &RxData, 1);
}

/**************************************************************************
 * 模块4：串口接收完成回调函数
 *
 * HAL_UART_Receive_IT() 每收到1个字节后，HAL库会自动调用这个函数。
 * 本工程主要在这里解析 K230 发来的坐标数据包。
 *
 * 当前支持两种数据包：
 *
 * 1. 0xA3 小包，长度6字节：
 *    [0] 包头 0xA3
 *    [1] x高8位
 *    [2] x低8位
 *    [3] y高8位
 *    [4] y低8位
 *    [5] 包尾 0xC3
 *
 *    这个包用于更新当前点坐标，也按接收顺序依次填入四个角点。
 *
 * 2. 0xB3 大包，当前按34字节处理：
 *    [0] 包头 0xB3
 *    [1]~[16]  外框 A/B/C/D 四点坐标
 *    [17]~[32] 内框 A/B/C/D 四点坐标
 *    [33] 当前代码没有校验，收到34字节后直接解析。
 **************************************************************************/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) 
{

    /* Rx_Cnt 记录当前已经收到多少个字节。static 保证每次中断进来时数值不丢失。 */
    static uint16_t Rx_Cnt = 0;

    /* 只处理 USART2 的接收数据，避免其他串口误进入 K230 协议解析。 */
    if (huart->Instance == USART2) 
    {
        /* 把当前收到的1个字节放进接收缓冲区。 */
        RxBuffer[Rx_Cnt] = RxData;

        // 检查数据头
        /*
         * 第0个字节必须是 0xA3 或 0xB3。
         * 如果包头不对，说明数据不同步或收到无效数据，直接清零重新等下一个包。
         */
        if (RxBuffer[0] != 0xA3 && RxBuffer[0] != 0xB3) 
        {
            Rx_Cnt = 0;

            /* 重新开启下一字节接收，否则串口中断只会触发一次。 */
            HAL_UART_Receive_IT(&huart2, &RxData, 1);
            return;
        }

        /* 包头合法，本次字节计入当前包长度。 */
        Rx_Cnt++;

        /******************************************************************
         * 模块4.1：解析 0xA3 小包
         *
         * 小包长度为6字节，用来传一个 x/y 坐标。
         * 当前代码还会用 flag 判断这是第几个角点。
         ******************************************************************/
        if (Rx_Cnt == 6) 
        {
            /* 只有包头为 0xA3 时，才按小包格式解析。 */
            if(RxBuffer[0] == 0xA3)
            {
                /* 第6个字节必须是包尾 0xC3，防止错误数据被当成坐标。 */
                if(RxBuffer[5] == 0xC3)
                {
                    /* 一个小包解析完成，计数器清零，准备接收下一个包。 */
                    Rx_Cnt = 0;

                    /* 记录这是第几个 0xA3 坐标包。 */
                    flag ++;

                    /*
                     * 将两个8位字节合成为一个16位坐标：
                     *   高8位左移8位，再和低8位按位或。
                     */
                    current_x = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];
                    current_y = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];
                    current_xy_seq++;

                    /*
                     * 按接收顺序保存四个角点。
                     * 这些全局变量在 main.c 中用于计算中心点并显示到 OLED。
                     */
                    switch (flag)
                    {
                    case 1:
                        /* 第1个点：左上角。 */
                        Top_Left_X = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];
                        Top_Left_Y = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];
                        break;
                    case 2:
                        /* 第2个点：右上角。 */
                        Top_Right_X = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];
                        Top_Right_Y = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];
                        break;
                    case 3:
                        /* 第3个点：左下角。 */
                        Lower_Left_X = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];
                        Lower_Left_Y = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];
                        break;
                    case 4:
                        /* 第4个点：右下角。 */
                        Lower_Right_X = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];
                        Lower_Right_Y = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];
                        break;
                    // case 5:
                    //     Midpiont_X = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];
                    //     Midpiont_Y = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];
                    //     break;
                default:
                    /*
                     * 超过4个 0xA3 包时，当前代码不再更新四角点。
                     * 如果后续需要循环刷新四角点，可以考虑在外部重置 flag。
                     */
                    break;
                    }
                }
            }
        }

        /******************************************************************
         * 模块4.2：解析 0xB3 大包
         *
         * 0xB3 包一次性发送内外两个矩形框的四个角点。
         * task.c 中的 Task3 / Task5 会使用 W 和 L 来拟合中线矩形路径。
         ******************************************************************/
        if(Rx_Cnt == 34)
        {
            /* 只有包头为 0xB3 时，才按大包格式解析。 */
            if(RxBuffer[0] == 0xB3)
            {
                /* 标记已经收到过一帧内外框坐标。 */
                f = 1;

                //外框
                /*
                 * 外框 W：
                 *   W[0][0..3] 保存 A/B/C/D 四点的 x；
                 *   W[1][0..3] 保存 A/B/C/D 四点的 y。
                 */
                W[0][0] = (uint16_t)RxBuffer[1] << 8 | RxBuffer[2];//A点的x坐标
                W[1][0] = (uint16_t)RxBuffer[3] << 8 | RxBuffer[4];//A点的y坐标
                W[0][1] = (uint16_t)RxBuffer[5] << 8 | RxBuffer[6];//B点的x坐标
                W[1][1] = (uint16_t)RxBuffer[7] << 8 | RxBuffer[8];//B点的y坐标
                W[0][2] = (uint16_t)RxBuffer[9] << 8 | RxBuffer[10];//C点的x坐标
                W[1][2] = (uint16_t)RxBuffer[11] << 8 | RxBuffer[12];//C点的y坐标
                W[0][3] = (uint16_t)RxBuffer[13] << 8 | RxBuffer[14];//D点的x坐标
                W[1][3] = (uint16_t)RxBuffer[15] << 8 | RxBuffer[16];//D点的y坐标

                //内框
                /*
                 * 内框 L：
                 *   L[0][0..3] 保存 A/B/C/D 四点的 x；
                 *   L[1][0..3] 保存 A/B/C/D 四点的 y。
                 */
                L[0][0] = (uint16_t)RxBuffer[17] << 8 | RxBuffer[18];//A点的x坐标
                L[1][0] = (uint16_t)RxBuffer[19] << 8 | RxBuffer[20];//A点的y坐标
                L[0][1] = (uint16_t)RxBuffer[21] << 8 | RxBuffer[22];//B点的x坐标
                L[1][1] = (uint16_t)RxBuffer[23] << 8 | RxBuffer[24];//B点的y坐标
                L[0][2] = (uint16_t)RxBuffer[25] << 8 | RxBuffer[26];//C点的x坐标
                L[1][2] = (uint16_t)RxBuffer[27] << 8 | RxBuffer[28];//C点的y坐标
                L[0][3] = (uint16_t)RxBuffer[29] << 8 | RxBuffer[30];//D点的x坐标
                L[1][3] = (uint16_t)RxBuffer[31] << 8 | RxBuffer[32];//D点的y坐标
            }

            /* 大包处理完成后，清零计数器，准备接收下一帧。 */
            Rx_Cnt = 0; // 重置计数器
        }
     }

    // 重新启用接收中断
    /*
     * 非常关键：
     * HAL_UART_Receive_IT() 只启动一次接收。
     * 如果这里不重新调用，下一字节就不会再进入中断回调。
     */
    HAL_UART_Receive_IT(&huart2, &RxData, 1);
}


/**************************************************************************
 * 模块5：旧版 USART1 接收解析代码
 *
 * 下面这一大段已经被整体注释掉，不参与编译。
 * 从内容看，它曾经尝试用 USART1 接收 0xA3 数据包，
 * 后来工程改成使用 USART2 接收 K230 坐标，所以保留为历史参考。
 **************************************************************************/
//     if (huart->Instance == USART1) 
//     {
//         static uint16_t RxState = 0;
// 	    static uint16_t pRxPacket = 0;
//         if(RxState == 0)
//         {
//             if(RxData == 0xA3)
//             {
//                 flag = 1;
//                 RxState = 1;
//                 pRxPacket = 0;
//                 Rx_Cnt ++;
//             }
//         }
//         if(RxState == 1)
//         {
//             RxBuffer[pRxPacket] = RxData;
//             pRxPacket++;
//                 Top_Left_X = RxBuffer[0] << 8 | RxBuffer[1];
//                 Top_Left_Y = RxBuffer[2] << 8 | RxBuffer[3];
   
//             if(RxBuffer[pRxPacket] == 0xC3)
//             {
//                 RxState = 2;
//             }
//         }
//         if(RxState == 2)
//         {
//             RxState = 0;
//         }
//         HAL_UART_Receive_IT(&huart1, &RxData, 1);
//     }
// }


 
/**************************************************************************
 * 模块6：printf / scanf 串口重定向
 *
 * Keil 工程中实现 fputc() 后，printf() 输出的字符会通过这里发出去。
 * 当前使用 USART1，所以 printf 调试信息会从 USART1_TX 输出。
 **************************************************************************/
int fputc(int ch,FILE *f)
{
    /* 采用轮询方式发送1字节数据，超时时间为1000ms。 */
    HAL_UART_Transmit(&huart1,(uint8_t *)&ch,1,1000);
    return ch;
}

/**************************************************************************
 * 模块7：串口输入重定向
 *
 * 如果代码中使用 getchar() 或 scanf()，最终会通过 fgetc() 接收数据。
 * 当前从 USART1_RX 读取1个字节。
 **************************************************************************/
int fgetc(FILE *f)
{
    uint8_t ch;

    /* 采用轮询方式接收1字节数据，超时时间为1000ms。 */
    HAL_UART_Receive( &huart1,(uint8_t*)&ch,1, 1000 );
    return ch;
}
