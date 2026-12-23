#include "app_rc.h"
#include "app_pitch.h"
#include "app_pose.h"
#include "app_line.h"
#include "app_telemetry.h"
#include "string.h"
#include "stdio.h"
#include "app_control.h"
//配置缓冲区
// 接收缓冲区，用于存储接收到的数据
// 传递缓冲区，用于存储需要发送的数据
// 进程缓冲区，用于存储需要处理的数据
#define BUF_SIZE 64 
    
static char intBuf[BUF_SIZE];
static char txBuf[BUF_SIZE];
static char procBuf[BUF_SIZE];

static volatile uint8_t lineReceived = 0; // 标志位，表示是否接收到完整的一行数据

// 对遥控器模块进行初始化
// USART3 中断接收数据
// tx  PB10
// rx  PB11
void App_Rc_init(void)
{
    // 开启 USART3 与 PB10、PB11 的时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10; // TX
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; // 复用推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11; // RX
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; // 输入上拉
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    USART_InitTypeDef USART_InitStructure = {0};
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; // 接收和发送模式
    USART_InitStructure.USART_BaudRate = 9600 ; // 波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; // 8位数据位
    USART_InitStructure.USART_StopBits = USART_StopBits_1; // 1位停止位
    USART_InitStructure.USART_Parity = USART_Parity_No; // 无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; // 无硬件流控
    USART_Init(USART3, &USART_InitStructure);
    
    // 配置中断
    // 开启NVIC中断控制器对USART3的中断请求
    NVIC_InitTypeDef NVIC_InitStructure = {0};
    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0; // 抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2; // 子优先级
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; // 使能中断
    NVIC_Init(&NVIC_InitStructure);
    // 使能USART3接收中断
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    // 使能USART3
    USART_Cmd(USART3, ENABLE);
}
void App_Rc_proc(void)
{
    if (lineReceived == 1)
    {
        // 关闭中断，防止在处理数据时接收到新的数据
        __disable_irq();
        strcpy(procBuf, txBuf); // 将接收到的数据复制到处理缓冲区
        lineReceived = 0;
        // 开启中断
        __enable_irq();
        // L 为定距请求，K 为实验心跳，P 为手画路线的点。遥控、切换模式和重设原点都先退出自动行驶。
        if(procBuf[0]=='L' || procBuf[0]=='K' || procBuf[0]=='P'){Line_Command(procBuf);return;}
        Line_Stop();
        // 仅重置里程计的坐标系，不改变遥控和电机状态。
        if(strcmp(procBuf,"pose zero")==0){Line_Clear();Pose_Zero();return;}
        // “pitch A”到“pitch D”请求切换平衡反馈源。车端检查停机和预热状态。
        // 是否生效由下一帧俯仰数据中的 active 确认。切换本身不会启动电机。
        if (strncmp(procBuf,"pitch ",6)==0 && procBuf[6]>='A' && procBuf[6]<='D' && procBuf[7]=='\0'){
            Pitch_Select((uint8_t)(procBuf[6]-'A'));
            return;
        }
        // “telem pitch”只选择回传格式，不会改变正在参与平衡控制的算法。
        if (strncmp(procBuf, "telem ", 6) == 0)
        {
            if (strcmp(procBuf + 6, "line")==0) App_Telemetry_SetFast(7);
            else if (strcmp(procBuf + 6, "pose")==0) App_Telemetry_SetFast(6);
            else if (strcmp(procBuf + 6, "pitch")==0) App_Telemetry_SetFast(5);
            else if (strcmp(procBuf + 6, "fast") == 0) App_Telemetry_SetFast(1);
            else if (strcmp(procBuf + 6, "yaw") == 0) App_Telemetry_SetFast(4);
            else if (strcmp(procBuf + 6, "track") == 0) App_Telemetry_SetFast(3);
            else if (strcmp(procBuf + 6, "wheel") == 0) App_Telemetry_SetFast(2);
            else if (strcmp(procBuf + 6, "full") == 0) App_Telemetry_SetFast(0);
            return;
        }
        // 解析指令,提取出遥控器的各个通道的值
        // 指令格式 move turnspeed movespeed
        if (strncmp(procBuf, "move ", 5) == 0)
        {
            // 提取出turnspeed和movespeed的值
            int turnspeed, movespeed;
            if (sscanf(procBuf + 5, "%d %d", &turnspeed, &movespeed) == 2)
            {
                // 根据turnspeed和movespeed的值来控制小车的运动 
                // 将movespeed映射到小车的移动速度范围（0.7m/s ~ -0.7m/s）
                float SetMoveSpeed = (float)movespeed / 100.0f * 0.7f;
                App_Control_SetMoveSpeed(-SetMoveSpeed);
                // 将turnspeed映射到小车的转向速度范围（15rad/s ~ -15rad/s）
                float SetTurnSpeed = (float)turnspeed / 100.0f * 15.0f;
                App_Control_SetTurnSpeed(-SetTurnSpeed);
            }
        }
    }
}

static uint16_t bufcursor = 0; // 缓冲区指针
// 中断响应函数
void USART3_IRQHandler(void)
{
    // 判断是否是rxne中断
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        // 清除中断标志位
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
        // 读取接收到的数据
        char data = USART_ReceiveData(USART3);
        // 判断是否是指令结尾 '\n'
        if (data != '\n')
        {
            intBuf[bufcursor] = data;
            bufcursor = (bufcursor + 1) % BUF_SIZE; // 缓冲区指针循环使用
        }
        else{
            intBuf[bufcursor] = '\0'; // 以'\0'结尾，形成字符串
            strcpy(txBuf, intBuf); // 将接收到的数据复制到发送缓冲区
            bufcursor = 0; // 重置缓冲区指针
            lineReceived = 1; // 设置标志位，表示接收到完整的一行数据
        }
    }
    else
    {
        /* code */
    }
    
}

