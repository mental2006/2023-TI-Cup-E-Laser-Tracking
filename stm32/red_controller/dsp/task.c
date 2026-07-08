#include "main.h"
#include "usart.h"
#include "step.h"
#include "servo.h"
#include "bsp_uart.h"
#include "pid_step.h"
#include "math.h"
#include "oled.h"
#include "key.h"
#include "tim.h"
#include "timer.h"

/**************************************************************************
 * 模块1：任务控制相关变量
 *
 * task.c 主要负责“运动路线规划”：
 *   1. 根据视觉坐标计算要移动的距离；
 *   2. 调用 Move_Angle_X() / Move_Angle_Y() 驱动 X/Y 轴；
 *   3. 完成不同题目或不同模式的运动路径。
 **************************************************************************/

/* Task1 中使用的状态变量，用来按步骤执行一圈矩形路线。 */
static uint16_t state = 0;
static void Task4_ClosedLoopRectangle(void);

/* dx/dy 表示当前激光点与目标中心点之间的坐标误差。 */
int32_t dx,dy;//

/* Homing parameters. Tune X/Y_PIXEL_PER_DEG if the spot consistently stops short or overshoots. */
#define HOMING_X_PIXEL_PER_DEG      0.84f
#define HOMING_Y_PIXEL_PER_DEG      1.10f
#define HOMING_PIXEL_TOLERANCE      4
#define HOMING_MAX_ATTEMPTS         5
#define HOMING_SPEED_HZ             160

/* Direction mapping for the current red gimbal:
 * X dir 0 moves spot right, X dir 1 moves spot left.
 * Y dir 0 moves spot down,  Y dir 1 moves spot up.
 */
#define HOMING_X_RIGHT_DIR          0
#define HOMING_X_LEFT_DIR           1
#define HOMING_Y_DOWN_DIR           0
#define HOMING_Y_UP_DIR             1

static int32_t Abs_Int32(int32_t value)
{
        return (value >= 0) ? value : -value;
}

static void Wait_Homing_Motor_Stop(void)
{
        while ((step_count_x < step_target_x) || (step_count_y < step_target_y))
        {
                HAL_Delay(1);
        }
        HAL_Delay(150);
}

void Reset_To_Origin(void)
{
        uint8_t attempt;
        int32_t abs_dx;
        int32_t abs_dy;
        uint8_t moved;

        for (attempt = 0; attempt < HOMING_MAX_ATTEMPTS; attempt++)
        {
                current_x1 = current_x;
                current_y1 = current_y;

                /*
                 * Cast before subtraction. current_x1/current_y1 are unsigned;
                 * subtracting directly can underflow when the spot is left/above center.
                 */
                dx = (int32_t)current_x1 - (int32_t)Midpiont_X;
                dy = (int32_t)current_y1 - (int32_t)Midpiont_Y;

                abs_dx = Abs_Int32(dx);
                abs_dy = Abs_Int32(dy);
                moved = 0;

                if (abs_dx <= HOMING_PIXEL_TOLERANCE && abs_dy <= HOMING_PIXEL_TOLERANCE)
                {
                        break;
                }

                if (abs_dx > HOMING_PIXEL_TOLERANCE)
                {
                        if (dx > 0)
                        {
                                Move_Angle_X(HOMING_X_LEFT_DIR, (float)abs_dx / HOMING_X_PIXEL_PER_DEG, HOMING_SPEED_HZ);
                        }
                        else
                        {
                                Move_Angle_X(HOMING_X_RIGHT_DIR, (float)abs_dx / HOMING_X_PIXEL_PER_DEG, HOMING_SPEED_HZ);
                        }
                        moved = 1;
                }

                if (abs_dy > HOMING_PIXEL_TOLERANCE)
                {
                        if (dy > 0)
                        {
                                Move_Angle_Y(HOMING_Y_UP_DIR, (float)abs_dy / HOMING_Y_PIXEL_PER_DEG, HOMING_SPEED_HZ);
                        }
                        else
                        {
                                Move_Angle_Y(HOMING_Y_DOWN_DIR, (float)abs_dy / HOMING_Y_PIXEL_PER_DEG, HOMING_SPEED_HZ);
                        }
                        moved = 1;
                }

                if (!moved)
                {
                        break;
                }

                Wait_Homing_Motor_Stop();
        }
}

/**************************************************************************
 * 模块2：求两个数中的较大值
 *
 * 当前文件里暂时没有看到这个函数被实际调用，可能是早期用于计算
 * 两轴同步运动时间或最大位移的辅助函数。
 **************************************************************************/
int32_t max(uint32_t x,uint32_t y)
{
        if(x >= y)
        {
                return x;
        }
        else
        {
                return y;
        }
}

//第一问，回原点
/**************************************************************************
 * 模块3：回到中心点 Reset_To_Origin()
 *
 * 功能：
 *   根据当前激光点坐标 current_x1/current_y1 和矩形中心点
 *   Midpiont_X/Midpiont_Y 的偏差，控制 X/Y 轴步进电机移动，
 *   让激光点回到目标中心。
 *
 * 坐标来源：
 *   current_x1/current_y1 在 key.c 的外部中断里保存；
 *   Midpiont_X/Midpiont_Y 在 main.c 中由四个角点计算得到。
 *
 * 换算关系：
 *   代码中使用 0.84 作为“像素坐标变化量 / 电机角度”的经验系数。
 *   因此 dx / 0.84、dy / 0.84 就是在把像素误差换算成电机转动角度。
 **************************************************************************/
#if 0
static void Reset_To_Origin_Old(void)
{
        //计算误差值
        /*
         * dx > 0：当前点在中心点右侧；
         * dx < 0：当前点在中心点左侧；
         * dy > 0：当前点在中心点下方；
         * dy < 0：当前点在中心点上方。
         */
        dx = current_x1 - Midpiont_X;
        dy = current_y1 - Midpiont_Y;

        //步进电机x轴移动1°，对应摄像头像素坐标位移0.84；
        //       y轴移动1°，对应摄像头像素坐标位移0.84;

        /*
         * 根据 dx/dy 的正负判断当前点落在哪个象限，
         * 再选择 X/Y 轴的移动方向，把点拉回中心。
         */
        if(dx >= 0 && dy >= 0)//右下角
        {
                //x轴电机向左走，y轴电机向向上走
                Move_Angle_X(1,dx / 0.84,200);
                Move_Angle_Y(1,dy / 0.84,200);
        }
        if(dx >= 0 && dy < 0)//右上角
        {
                //x轴电机向左走，y轴电机向向下走
                Move_Angle_X(1,dx / 0.84,200);
                Move_Angle_Y(0,dy / 0.84,200);

        }
        if(dx < 0 && dy >= 0)//左下角
        {
                //x轴电机向右走，y轴电机向向上走
                Move_Angle_X(0,dx / 0.84,200);
                Move_Angle_Y(1,dy / 0.84,200);

        }
        if(dx < 0 && dy < 0)//左上角
        {
                //x轴电机向右走，y轴电机向向下走
                Move_Angle_X(0,dx / 0.84,200);
                Move_Angle_Y(0,dy / 0.84,200);
        }

}

//第二问沿着黑线行走
/**************************************************************************
 * 模块4：Task1 固定参数沿黑线走一圈
 *
 * 功能：
 *   按固定角度和固定速度控制 X/Y 两轴，依次走矩形四条边。
 *
 * 运动顺序：
 *   左上角 -> 右上角 -> 右下角 -> 左下角 -> 左上角
 *
 * 参数说明：
 *   Move_Angle_X(dir, angle, freq)
 *   Move_Angle_Y(dir, angle, freq)
 *   dir   ：方向，具体含义在 step.c 的 Set_Dir_X/Y 中定义；
 *   angle ：目标转动角度；
 *   freq  ：PWM频率，可理解为运动速度。
 **************************************************************************/
#endif
#if 0
void Task1()
{
        //从左上角走到右上角 x = 216; y = 291;

        /*
         * 每次执行 Task1 都从 state=0 开始，
         * 后面通过 state++ 按顺序执行四段运动。
         */
        state = 0;
        if(state == 0)
        {
                /* 第一段：X轴向右走，完成上边。 */
                Move_Angle_X(0,390,400);

                /* 等待上一段运动基本完成，再执行下一段。 */
                HAL_Delay(2000);
                state ++;
        }
        //从右上角走到右下角
        if(state == 1)
        {
                /* 第二段：Y轴向下走，完成右边。 */
                Move_Angle_Y(1,383,400);

                /* 小延时后补一点X轴偏移，用于修正实际轨迹。 */
                HAL_Delay(800);
                Move_Angle_X(0,2,180);
                HAL_Delay(1500);
                state ++;
        }
        //从右下角走到左下角
        if(state == 2)
        {
                /* 第三段：X轴向左走，完成下边。 */
                Move_Angle_X(1,390,400);
                HAL_Delay(2000);
                state++;
        }
        // //从左下角走到左上角
        if(state == 3)
        {
                /* 第四段：Y轴向上走，回到左上角附近。 */
                Move_Angle_Y(0,386,400);
                HAL_Delay(700);

                /* 最后补一点X轴微调。 */
                Move_Angle_X(1,1,200);
        }    
}
#endif


/**************************************************************************
 * 模块5：Task2 固定小矩形路径
 *
 * 功能：
 *   和 Task1 类似，也是按固定参数走矩形四条边；
 *   但角度参数更小，像是在走另一个尺寸的矩形框。
 **************************************************************************/
void Task2()
{
        //从左上角走到右上角
        Move_Angle_X(0,219,400);
        HAL_Delay(1000);
        //从右上角走到右下角
        Move_Angle_Y(1,151,400);
        HAL_Delay(1000);
        //从右下角走到左下角
        Move_Angle_X(1,220,400);
        HAL_Delay(1000);
        //从左下角走到左上角
        Move_Angle_Y(0,151,400);
        HAL_Delay(1000);
}

/**************************************************************************
 * 模块6：视觉拟合路径数组
 *
 * arr 用来保存根据外框 W 和内框 L 计算出的“中线矩形”四个角点。
 *
 * 数据含义：
 *   arr[0][0..3]：A/B/C/D 四点的 x 坐标；
 *   arr[1][0..3]：A/B/C/D 四点的 y 坐标。
 *
 * W/L 坐标来自 bsp_uart.c 中解析的 0xB3 大包。
 **************************************************************************/
uint32_t arr[2][4] = {0};

/**************************************************************************
 * 模块7：Task3 根据视觉坐标拟合矩形路径
 *
 * 功能：
 *   K230 会识别黑胶布的外框 W 和内框 L。
 *   这里把每个角点的外框坐标和内框坐标取平均，
 *   得到黑胶布中线上的 A/B/C/D 四个点，
 *   然后控制 X/Y 轴沿 A -> B -> C -> D -> A 运动。
 *
 * 与 Task1/Task2 的区别：
 *   Task1/Task2 使用固定角度；
 *   Task3 使用视觉识别出来的坐标动态计算运动距离。
 **************************************************************************/
#if 0
void Task3()
{
        /* 清屏后显示 f，f=1 通常表示已经收到 0xB3 大包坐标。 */
        OLED_Clear();
        OLED_ShowNum(1,1,f,3);

        //计算黑胶布中心的各点坐标
        //拟合一条矩形框
        /*
         * 对每个角点取外框和内框的平均值：
         *   中线点 = (外框点 + 内框点) / 2
         * 这样可以让轨迹走在黑胶布宽度的中间。
         */
        arr[0][0] = (W[0][0] + L[0][0]) / 2;//A点的x坐标
        arr[1][0] = (W[1][0] + L[1][0]) / 2;//A点的y坐标
        arr[0][1] = (W[0][1] + L[0][1]) / 2;//B点的x坐标
        arr[1][1] = (W[1][1] + L[1][1]) / 2;//B点的y坐标      
        arr[0][2] = (W[0][2] + L[0][2]) / 2;//C点的x坐标
        arr[1][2] = (W[1][2] + L[1][2]) / 2;//C点的y坐标       
        arr[0][3] = (W[0][3] + L[0][3]) / 2;//D点的x坐标
        arr[1][3] = (W[1][3] + L[1][3]) / 2;//D点的y坐标
        //A点为起始点  A ——> B ——> C ——> D

        /*
         * dx1/dy1 表示 A -> B 的坐标差；
         * dx2/dy2 表示 B -> C 的坐标差；
         * dx3/dy3 表示 C -> D 的坐标差；
         * dx4/dy4 表示 D -> A 的坐标差。
         */
        double dx1,dy1,dx2,dy2,dx3,dy3,dx4,dy4 = 0;

        //A ——> B
        /* 第一段：从 A 点走到 B 点。 */
        dx1 = arr[0][1] - arr[0][0];
        dy1 = arr[1][1] - arr[1][0];

        /* OLED显示本段的 dx/dy，方便调试视觉数据是否正确。 */
        OLED_ShowNum(2,1,dx1,3);
        OLED_ShowNum(2,5,dy1,3);

        /*
         * 将像素距离换算为电机角度：
         *   angle = 像素差 / 0.84
         * 频率部分使用 dx/dy 的比例，尝试让 X/Y 两轴按路径斜率同步。
         */
        Move_Angle_X(0,(dx1 + 3) / 0.84,300.0  * (double)(dx1 / dy1));//向右走dx1的距离
        Move_Angle_Y(1,(dy1 + 3) / 0.84,300.0);//向下走dy1的距离
        HAL_Delay(2000);

        //B ——> C
        /* 第二段：从 B 点走到 C 点。 */
        dx2 = arr[0][1] - arr[0][2];
        dy2 = arr[1][2] - arr[1][1];
        OLED_ShowNum(2,9,dx2,3);
        OLED_ShowNum(2,13,dy2,3);

        /*
         * 如果 dy2 为0，说明这一段在图像中几乎是水平线，
         * 为避免后面 dx2 / dy2 除以0，只移动X轴。
         */
        if(dy2 == 0)
        {
                Move_Angle_X(1,(dx2 + 4) / 0.84,300.0);//向左走dx2的距离
        }
        else
        {
                /* 非水平线时，X/Y 两轴同时运动。 */
                Move_Angle_X(1,dx2 / 0.84,300.0  * (double)(dx2 / dy2));//向左走dx2的距离
                Move_Angle_Y(1,dy2 / 0.84,300.0);//向下走dy2的距离
        }
        HAL_Delay(2000);

        //C ——> D
        /* 第三段：从 C 点走到 D 点。 */
        dx3 = arr[0][2] - arr[0][3];
        dy3 = arr[1][2] - arr[1][3];
        Move_Angle_X(1,(dx3 + 3) / 0.84,300.0  * (double)(dx3 / dy3));//向左走dx3的距离
        Move_Angle_Y(0,(dy3 + 3) / 0.84,300.0);//向上走dy3的距离
        HAL_Delay(2000);

        //D ——> A
        /* 第四段：从 D 点回到 A 点。 */
        dx4 = arr[0][0] - arr[0][3];
        dy4 = arr[1][3] - arr[1][0];

        /* 同样处理水平线，避免 dx4 / dy4 除以0。 */
        if(dy4 == 0)
        {
                Move_Angle_X(0,dx4 / 0.84,300.0);//向右走dx4的距离
        }
        else
        {
                Move_Angle_X(0,dx4 / 0.84,300.0  * (double)(dx4 / dy4));//向右走dx4的距离
                Move_Angle_Y(0,dy4 / 0.84,300.0);//向上走dy4的距离
        }
        HAL_Delay(1000);
}


/**************************************************************************
 * 模块8：Task4 低速固定矩形路径
 *
 * 功能：
 *   路径尺寸和 Task2 类似，但速度参数 freq 更低。
 *   可以理解为“慢速版本”的固定矩形运动。
 **************************************************************************/
#endif

void Task4()
{
        Task4_ClosedLoopRectangle();
}
/**************************************************************************
 * 模块9：Task5 根据视觉坐标拟合矩形路径，低速/按距离延时版本
 *
 * 功能：
 *   Task5 和 Task3 的核心思路一样：
 *   先由 W/L 计算中线矩形 arr，再沿 A -> B -> C -> D -> A 运动。
 *
 * 与 Task3 的区别：
 *   1. 运动频率更低，整体更慢；
 *   2. HAL_Delay() 不再全部固定为 2000ms，
 *      而是根据 dy1/dy2/dy3 乘经验系数来估算等待时间。
 **************************************************************************/
#if 0
void Task5()
{
        //计算黑胶布中心的各点坐标
        //拟合一条矩形框
        /*
         * 仍然取外框和内框的平均值，得到黑胶布中线上的四个点。
         */
        arr[0][0] = (W[0][0] + L[0][0]) / 2;//A点的x坐标
        arr[1][0] = (W[1][0] + L[1][0]) / 2;//A点的y坐标
        arr[0][1] = (W[0][1] + L[0][1]) / 2;//B点的x坐标
        arr[1][1] = (W[1][1] + L[1][1]) / 2;//B点的y坐标      
        arr[0][2] = (W[0][2] + L[0][2]) / 2;//C点的x坐标
        arr[1][2] = (W[1][2] + L[1][2]) / 2;//C点的y坐标       
        arr[0][3] = (W[0][3] + L[0][3]) / 2;//D点的x坐标
        arr[1][3] = (W[1][3] + L[1][3]) / 2;//D点的y坐标
        //A点为起始点  A ——> B ——> C ——> D
        double dx1,dy1,dx2,dy2,dx3,dy3,dx4,dy4 = 0;

        //A ——> B
        /* 第一段：A -> B。 */
        dx1 = arr[0][1] - arr[0][0];
        dy1 = arr[1][1] - arr[1][0];
        OLED_ShowNum(2,1,dx1,3);
        OLED_ShowNum(2,5,dy1,3);
        Move_Angle_X(0,(dx1 + 3) / 0.84,80.0  * (double)(dx1 / dy1));//向右走dx1的距离
        Move_Angle_Y(1,(dy1 + 3) / 0.84,80.0);//向下走dy1的距离

        /* 根据 y 方向像素距离估算等待时间，让电机有足够时间走完。 */
        HAL_Delay(dy1 * 16.8);

        //B ——> C
        /* 第二段：B -> C。 */
        dx2 = arr[0][1] - arr[0][2];
        dy2 = arr[1][2] - arr[1][1];
        OLED_ShowNum(2,9,dx2,3);
        OLED_ShowNum(2,13,dy2,3);

        /* 水平线时只动X轴，避免除以0。 */
        if(dy2 == 0)
        {
                Move_Angle_X(1,(dx2 + 4) / 0.84,200.0);//向左走dx2的距离
        }
        else
        {
                Move_Angle_X(1,dx2 / 0.84,80.0  * (double)(dx2 / dy2));//向左走dx2的距离
                Move_Angle_Y(1,dy2 / 0.84,80.0);//向下走dy2的距离
        }
        HAL_Delay(dy2 * 17);

        //C ——> D
        /* 第三段：C -> D。 */
        dx3 = arr[0][2] - arr[0][3];
        dy3 = arr[1][2] - arr[1][3];
        Move_Angle_X(1,(dx3 + 3) / 0.84,80.0  * (double)(dx3 / dy3));//向左走dx3的距离
        Move_Angle_Y(0,(dy3 + 3) / 0.84,80.0);//向上走dy3的距离
        HAL_Delay(dy3 * 16.8);

        //D ——> A
        /* 第四段：D -> A。 */
        dx4 = arr[0][0] - arr[0][3];
        dy4 = arr[1][3] - arr[1][0];

        /* 水平线时只动X轴，避免除以0。 */
        if(dy4 == 0)
        {
                Move_Angle_X(0,dx4 / 0.84,80.0);//向右走dx4的距离
        }
        else
        {
                Move_Angle_X(0,dx4 / 0.84,80.0  * (double)(dx4 / dy4));//向右走dx4的距离
                Move_Angle_Y(0,dy4 / 0.84,80.0);//向上走dy4的距离
        }

}

#endif

#define TASK5_X_PIXEL_PER_DEG      0.84f
/* Y was overshooting on the new driver board, so use a larger pixel/degree
 * value to reduce the commanded Y angle. Tune this number if needed.
 */
#define TASK5_Y_PIXEL_PER_DEG      1.10f
#define TASK5_BASE_SPEED_HZ        45U
#define TASK5_MIN_SPEED_HZ         15U
#define TASK5_SEGMENT_PAUSE_MS     700U
#define TASK5_VISION_WIDTH         640U
#define TASK5_VISION_HEIGHT        480U
#define TASK5_START_TOLERANCE      4U
#define TASK5_START_MAX_ATTEMPTS   6U
#define TASK5_START_FINE_PIXEL     20.0f
#define TASK5_START_FINE_GAIN      0.70f
#define TASK5_START_UPDATE_TIMEOUT_MS 350U

#define TASK5_X_RIGHT_DIR          0U
#define TASK5_X_LEFT_DIR           1U

/* New driver board reverses the Y axis compared with the old Task5 code. */
#define TASK5_Y_DOWN_DIR           0U
#define TASK5_Y_UP_DIR             1U

static float Task5_AbsFloat(float value)
{
        return (value < 0.0f) ? -value : value;
}

static uint32_t Task5_ScaledSpeed(float distance, float max_distance)
{
        uint32_t speed;

        if (max_distance <= 0.5f)
        {
                return TASK5_BASE_SPEED_HZ;
        }

        speed = (uint32_t)((float)TASK5_BASE_SPEED_HZ * distance / max_distance + 0.5f);
        if (speed < TASK5_MIN_SPEED_HZ)
        {
                speed = TASK5_MIN_SPEED_HZ;
        }

        return speed;
}

static void Task5_MoveSegment(float dx_pixel, float dy_pixel)
{
        float abs_dx;
        float abs_dy;
        float max_distance;

        abs_dx = Task5_AbsFloat(dx_pixel);
        abs_dy = Task5_AbsFloat(dy_pixel);
        max_distance = (abs_dx > abs_dy) ? abs_dx : abs_dy;

        if (abs_dx > 1.0f)
        {
                Move_Angle_X((dx_pixel >= 0.0f) ? TASK5_X_RIGHT_DIR : TASK5_X_LEFT_DIR,
                             abs_dx / TASK5_X_PIXEL_PER_DEG,
                             Task5_ScaledSpeed(abs_dx, max_distance));
        }

        if (abs_dy > 1.0f)
        {
                Move_Angle_Y((dy_pixel >= 0.0f) ? TASK5_Y_DOWN_DIR : TASK5_Y_UP_DIR,
                             abs_dy / TASK5_Y_PIXEL_PER_DEG,
                             Task5_ScaledSpeed(abs_dy, max_distance));
        }

        Wait_Homing_Motor_Stop();
        HAL_Delay(TASK5_SEGMENT_PAUSE_MS);
}

static uint8_t Task5_WaitForNewLaserPoint(uint16_t old_seq)
{
        uint16_t elapsed_ms = 0;

        while (current_xy_seq == old_seq && elapsed_ms < TASK5_START_UPDATE_TIMEOUT_MS)
        {
                HAL_Delay(10);
                elapsed_ms += 10;
        }

        return (current_xy_seq != old_seq);
}

static void Task5_ShowVisionPoint(uint32_t target_x, uint32_t target_y, float dx_pixel, float dy_pixel, uint8_t attempt)
{
        OLED_Clear();
        OLED_ShowString(1, 1, "X:");
        OLED_ShowNum(1, 3, current_x, 3);
        OLED_ShowString(1, 7, "TX:");
        OLED_ShowNum(1, 10, target_x, 3);
        OLED_ShowString(2, 1, "Y:");
        OLED_ShowNum(2, 3, current_y, 3);
        OLED_ShowString(2, 7, "TY:");
        OLED_ShowNum(2, 10, target_y, 3);
        OLED_ShowString(3, 1, "EX:");
        OLED_ShowNum(3, 4, (uint32_t)Task5_AbsFloat(dx_pixel), 3);
        OLED_ShowString(3, 9, "EY:");
        OLED_ShowNum(3, 12, (uint32_t)Task5_AbsFloat(dy_pixel), 3);
        OLED_ShowString(4, 1, "P:");
        OLED_ShowNum(4, 3, attempt, 1);
        OLED_ShowString(4, 7, "S:");
        OLED_ShowNum(4, 9, current_xy_seq, 3);
}

static uint8_t Task5_MoveToVisionPoint(uint32_t target_x, uint32_t target_y)
{
        uint8_t attempt;
        uint16_t seq_after_move;
        float dx_start;
        float dy_start;
        float max_error;
        float gain;

        if (current_xy_seq == 0U ||
            (current_x == 0U && current_y == 0U) ||
            current_x > TASK5_VISION_WIDTH ||
            current_y > TASK5_VISION_HEIGHT ||
            target_x > TASK5_VISION_WIDTH ||
            target_y > TASK5_VISION_HEIGHT)
        {
                return 0U;
        }

        if (!Task5_WaitForNewLaserPoint(current_xy_seq))
        {
                return 0U;
        }

        for (attempt = 0U; attempt < TASK5_START_MAX_ATTEMPTS; attempt++)
        {
                if (current_x > TASK5_VISION_WIDTH || current_y > TASK5_VISION_HEIGHT)
                {
                        return 0U;
                }

                dx_start = (float)target_x - (float)current_x;
                dy_start = (float)target_y - (float)current_y;
                Task5_ShowVisionPoint(target_x, target_y, dx_start, dy_start, attempt + 1U);
                max_error = Task5_AbsFloat(dx_start);
                if (Task5_AbsFloat(dy_start) > max_error)
                {
                        max_error = Task5_AbsFloat(dy_start);
                }

                if (Task5_AbsFloat(dx_start) <= TASK5_START_TOLERANCE &&
                    Task5_AbsFloat(dy_start) <= TASK5_START_TOLERANCE)
                {
                        return 1U;
                }

                gain = (max_error <= TASK5_START_FINE_PIXEL) ? TASK5_START_FINE_GAIN : 1.0f;

                Task5_MoveSegment(dx_start * gain, dy_start * gain);
                seq_after_move = current_xy_seq;

                if (!Task5_WaitForNewLaserPoint(seq_after_move))
                {
                        return 0U;
                }
        }

        return 0U;
}

#define TASK1_CORNER_TOLERANCE      5U
#define TASK1_CORNER_MAX_ATTEMPTS   5U
#define TASK1_CORNER_FINE_PIXEL     18.0f
#define TASK1_CORNER_FINE_GAIN      0.65f
#define TASK1_CORNER_MAX_STEP_PIXEL 180.0f
#define TASK1_LINE_BASE_SPEED_HZ    125U
#define TASK1_LINE_MIN_SPEED_HZ     12U
#define TASK1_SEGMENT_SETTLE_MS     80U
#define TASK1_OLED_REFRESH_MS       150U
#define TASK1_STABLE_DELTA_PIXEL    18U
#define TASK1_STABLE_SAMPLE_COUNT   2U
#define TASK1_STABLE_TIMEOUT_MS     350U

static uint16_t Task1_AbsDiffU16(uint16_t a, uint16_t b)
{
        return (a > b) ? (a - b) : (b - a);
}

static uint32_t Task1_LineSpeed(float angle, float max_angle)
{
        uint32_t speed;

        if (max_angle <= 0.5f)
        {
                return TASK1_LINE_BASE_SPEED_HZ;
        }

        speed = (uint32_t)((float)TASK1_LINE_BASE_SPEED_HZ * angle / max_angle + 0.5f);
        if (speed < TASK1_LINE_MIN_SPEED_HZ)
        {
                speed = TASK1_LINE_MIN_SPEED_HZ;
        }

        return speed;
}

static void Task1_ShowStatus(uint32_t target_x, uint32_t target_y, uint8_t point_index)
{
        OLED_ShowChar(1, 1, 'R');
        OLED_ShowNum(1, 2, current_x, 3);
        OLED_ShowChar(1, 5, ' ');
        OLED_ShowNum(1, 6, current_y, 3);
        OLED_ShowChar(1, 10, 'A');

        OLED_ShowChar(2, 1, 'T');
        OLED_ShowNum(2, 2, Top_Left_X, 3);
        OLED_ShowNum(2, 5, Top_Left_Y, 3);
        OLED_ShowChar(2, 8, ' ');
        OLED_ShowNum(2, 9, Top_Right_X, 3);
        OLED_ShowNum(2, 12, Top_Right_Y, 3);

        OLED_ShowChar(3, 1, 'B');
        OLED_ShowNum(3, 2, Lower_Right_X, 3);
        OLED_ShowNum(3, 5, Lower_Right_Y, 3);
        OLED_ShowChar(3, 8, ' ');
        OLED_ShowNum(3, 9, Lower_Left_X, 3);
        OLED_ShowNum(3, 12, Lower_Left_Y, 3);

        OLED_ShowChar(4, 1, 'G');
        OLED_ShowNum(4, 2, target_x, 3);
        OLED_ShowChar(4, 5, ' ');
        OLED_ShowNum(4, 6, target_y, 3);
        OLED_ShowChar(4, 10, 'N');
        OLED_ShowNum(4, 11, point_index, 1);
}

static void Task1_WaitMotorStopWithDisplay(uint32_t target_x, uint32_t target_y, uint8_t point_index)
{
        uint16_t refresh_ms = 0U;

        Task1_ShowStatus(target_x, target_y, point_index);
        while ((step_count_x < step_target_x) || (step_count_y < step_target_y))
        {
                HAL_Delay(10);
                refresh_ms += 10U;
                if (refresh_ms >= TASK1_OLED_REFRESH_MS)
                {
                        refresh_ms = 0U;
                        Task1_ShowStatus(target_x, target_y, point_index);
                }
        }

        Task1_ShowStatus(target_x, target_y, point_index);
        HAL_Delay(TASK1_SEGMENT_SETTLE_MS);
}

static void Task1_MoveSegmentFast(float dx_pixel, float dy_pixel, uint32_t target_x, uint32_t target_y, uint8_t point_index)
{
        float abs_dx;
        float abs_dy;
        float angle_x;
        float angle_y;
        float max_angle;
        uint8_t moved = 0U;

        abs_dx = Task5_AbsFloat(dx_pixel);
        abs_dy = Task5_AbsFloat(dy_pixel);
        angle_x = abs_dx / TASK5_X_PIXEL_PER_DEG;
        angle_y = abs_dy / TASK5_Y_PIXEL_PER_DEG;
        max_angle = (angle_x > angle_y) ? angle_x : angle_y;

        if (angle_x > 0.5f)
        {
                Move_Angle_X((dx_pixel >= 0.0f) ? TASK5_X_RIGHT_DIR : TASK5_X_LEFT_DIR,
                             angle_x,
                             Task1_LineSpeed(angle_x, max_angle));
                moved = 1U;
        }

        if (angle_y > 0.5f)
        {
                Move_Angle_Y((dy_pixel >= 0.0f) ? TASK5_Y_DOWN_DIR : TASK5_Y_UP_DIR,
                             angle_y,
                             Task1_LineSpeed(angle_y, max_angle));
                moved = 1U;
        }

        if (moved)
        {
                Task1_WaitMotorStopWithDisplay(target_x, target_y, point_index);
        }
}

static uint8_t Task1_WaitForStableLaserPoint(uint16_t old_seq)
{
        uint16_t elapsed_ms = 0U;
        uint16_t last_seq = old_seq;
        uint16_t last_x = 0U;
        uint16_t last_y = 0U;
        uint8_t stable_count = 0U;

        while (elapsed_ms < TASK1_STABLE_TIMEOUT_MS)
        {
                if (current_xy_seq != last_seq)
                {
                        if ((current_x == 0U && current_y == 0U) ||
                            current_x > TASK5_VISION_WIDTH ||
                            current_y > TASK5_VISION_HEIGHT)
                        {
                                return 0U;
                        }

                        if (stable_count == 0U ||
                            (Task1_AbsDiffU16(current_x, last_x) <= TASK1_STABLE_DELTA_PIXEL &&
                             Task1_AbsDiffU16(current_y, last_y) <= TASK1_STABLE_DELTA_PIXEL))
                        {
                                stable_count++;
                        }
                        else
                        {
                                stable_count = 1U;
                        }

                        last_x = current_x;
                        last_y = current_y;
                        last_seq = current_xy_seq;

                        if (stable_count >= TASK1_STABLE_SAMPLE_COUNT)
                        {
                                return 1U;
                        }
                }

                HAL_Delay(10);
                elapsed_ms += 10U;
        }

        return 0U;
}

static uint8_t Task1_MoveToVisionPoint(uint32_t target_x, uint32_t target_y, uint8_t point_index)
{
        uint8_t attempt;
        uint16_t seq_after_move;
        float dx_start;
        float dy_start;
        float max_error;
        float gain;

        if (current_xy_seq == 0U ||
            target_x > TASK5_VISION_WIDTH ||
            target_y > TASK5_VISION_HEIGHT)
        {
                return 0U;
        }

        if (!Task1_WaitForStableLaserPoint(current_xy_seq))
        {
                return 0U;
        }

        for (attempt = 0U; attempt < TASK1_CORNER_MAX_ATTEMPTS; attempt++)
        {
                dx_start = (float)target_x - (float)current_x;
                dy_start = (float)target_y - (float)current_y;
                Task1_ShowStatus(target_x, target_y, point_index);

                if (Task5_AbsFloat(dx_start) <= TASK1_CORNER_TOLERANCE &&
                    Task5_AbsFloat(dy_start) <= TASK1_CORNER_TOLERANCE)
                {
                        return 1U;
                }

                max_error = Task5_AbsFloat(dx_start);
                if (Task5_AbsFloat(dy_start) > max_error)
                {
                        max_error = Task5_AbsFloat(dy_start);
                }

                gain = (max_error <= TASK1_CORNER_FINE_PIXEL) ? TASK1_CORNER_FINE_GAIN : 1.0f;
                if ((max_error * gain) > TASK1_CORNER_MAX_STEP_PIXEL)
                {
                        gain = TASK1_CORNER_MAX_STEP_PIXEL / max_error;
                }

                Task1_MoveSegmentFast(dx_start * gain, dy_start * gain, target_x, target_y, point_index);
                seq_after_move = current_xy_seq;

                if (!Task1_WaitForStableLaserPoint(seq_after_move))
                {
                        return 0U;
                }
        }

        return 0U;
}

void Task5()
{
        float dx1, dy1;
        float dx2, dy2;
        uint32_t target_x[8];
        uint32_t target_y[8];
        uint8_t i;

        arr[0][0] = (W[0][0] + L[0][0]) / 2;
        arr[1][0] = (W[1][0] + L[1][0]) / 2;
        arr[0][1] = (W[0][1] + L[0][1]) / 2;
        arr[1][1] = (W[1][1] + L[1][1]) / 2;
        arr[0][2] = (W[0][2] + L[0][2]) / 2;
        arr[1][2] = (W[1][2] + L[1][2]) / 2;
        arr[0][3] = (W[0][3] + L[0][3]) / 2;
        arr[1][3] = (W[1][3] + L[1][3]) / 2;

        /* A -> B -> C -> D -> A. Signed deltas choose direction from
         * vision coordinates and avoid negative angles becoming huge values.
         */
        dx1 = (float)arr[0][1] - (float)arr[0][0];
        dy1 = (float)arr[1][1] - (float)arr[1][0];
        dx2 = (float)arr[0][2] - (float)arr[0][1];
        dy2 = (float)arr[1][2] - (float)arr[1][1];

        OLED_Clear();
        OLED_ShowNum(1, 1, f, 1);
        OLED_ShowNum(2, 1, (uint32_t)Task5_AbsFloat(dx1), 3);
        OLED_ShowNum(2, 5, (uint32_t)Task5_AbsFloat(dy1), 3);
        OLED_ShowNum(3, 1, (uint32_t)Task5_AbsFloat(dx2), 3);
        OLED_ShowNum(3, 5, (uint32_t)Task5_AbsFloat(dy2), 3);

        target_x[0] = (arr[0][0] + arr[0][1]) / 2U;
        target_y[0] = (arr[1][0] + arr[1][1]) / 2U;
        target_x[1] = arr[0][1];
        target_y[1] = arr[1][1];
        target_x[2] = (arr[0][1] + arr[0][2]) / 2U;
        target_y[2] = (arr[1][1] + arr[1][2]) / 2U;
        target_x[3] = arr[0][2];
        target_y[3] = arr[1][2];
        target_x[4] = (arr[0][2] + arr[0][3]) / 2U;
        target_y[4] = (arr[1][2] + arr[1][3]) / 2U;
        target_x[5] = arr[0][3];
        target_y[5] = arr[1][3];
        target_x[6] = (arr[0][3] + arr[0][0]) / 2U;
        target_y[6] = (arr[1][3] + arr[1][0]) / 2U;
        target_x[7] = arr[0][0];
        target_y[7] = arr[1][0];

        if (!Task5_MoveToVisionPoint(arr[0][0], arr[1][0]))
        {
                return;
        }

        for (i = 0U; i < 8U; i++)
        {
                if (!Task5_MoveToVisionPoint(target_x[i], target_y[i]))
                {
                        return;
                }
        }
}

void Task1()
{
        uint32_t point_x[7];
        uint32_t point_y[7];

        /*
         * Task1 now uses the four pencil-frame points recorded by K230 mode1.
         * K230 must be in red-dot tracking mode before this task starts, so
         * current_x/current_y keep refreshing while each corner is corrected.
         *
         * Path:
         *   top-left -> upper 1/3 -> upper 2/3 -> top-right
         *   -> lower-right -> lower-left -> top-left.
         * The two upper intermediate points are interpolated from the pencil
         * frame, so a tilted upper edge is corrected before it drifts too far.
         */
        if ((Top_Left_X == 0U && Top_Left_Y == 0U) ||
            (Top_Right_X == 0U && Top_Right_Y == 0U) ||
            (Lower_Right_X == 0U && Lower_Right_Y == 0U) ||
            (Lower_Left_X == 0U && Lower_Left_Y == 0U))
        {
                return;
        }

        point_x[0] = Top_Left_X;
        point_y[0] = Top_Left_Y;
        point_x[1] = (Top_Left_X * 2U + Top_Right_X) / 3U;
        point_y[1] = (Top_Left_Y * 2U + Top_Right_Y) / 3U;
        point_x[2] = (Top_Left_X + Top_Right_X * 2U) / 3U;
        point_y[2] = (Top_Left_Y + Top_Right_Y * 2U) / 3U;
        point_x[3] = Top_Right_X;
        point_y[3] = Top_Right_Y;
        /*
         * The received lower two points are opposite to their variable names
         * on the current K230/STM32 setup. Use the actual observed order here:
         * top-left -> top-right -> physical lower-right -> physical lower-left.
         */
        point_x[4] = Lower_Left_X;
        point_y[4] = Lower_Left_Y;
        point_x[5] = Lower_Right_X;
        point_y[5] = Lower_Right_Y;
        point_x[6] = Top_Left_X;
        point_y[6] = Top_Left_Y;

        OLED_Clear();
        for (state = 0U; state < 7U; state++)
        {
                if (!Task1_MoveToVisionPoint(point_x[state], point_y[state], (uint8_t)state))
                {
                        return;
                }
        }
}

#define TASK3_EDGE_DIVISIONS      11U
#define TASK3_BASE_SPEED_HZ       75U
#define TASK3_MIN_SPEED_HZ        5U
#define TASK3_SEGMENT_PAUSE_MS    120U
#define TASK3_TOLERANCE_PIXEL     5U
#define TASK3_MAX_ATTEMPTS        5U
#define TASK3_FINE_PIXEL          18.0f
#define TASK3_FINE_GAIN           0.65f
#define TASK3_MAX_STEP_PIXEL      120.0f
#define TASK3_UPDATE_TIMEOUT_MS   500U
#define TASK3_SAME_POINT_DELTA    2U
#define TASK3_RECOVER_MAX_JUMP    90.0f

static float task3_est_x = 0.0f;
static float task3_est_y = 0.0f;
static uint8_t task3_est_valid = 0U;
static uint8_t task3_using_estimate = 0U;
static uint16_t task3_est_seq = 0U;

static uint32_t Task3_ScaledSpeed(float angle, float max_angle)
{
        uint32_t speed;

        if (max_angle <= 0.5f)
        {
                return TASK3_BASE_SPEED_HZ;
        }

        speed = (uint32_t)((float)TASK3_BASE_SPEED_HZ * angle / max_angle + 0.5f);
        if (speed < TASK3_MIN_SPEED_HZ)
        {
                speed = TASK3_MIN_SPEED_HZ;
        }

        return speed;
}

static uint8_t Task3_IsValidLaserPoint(void)
{
        return !((current_x == 0U && current_y == 0U) ||
                 current_x > TASK5_VISION_WIDTH ||
                 current_y > TASK5_VISION_HEIGHT);
}

static uint8_t Task3_PointChangedFrom(uint16_t ref_x, uint16_t ref_y)
{
        return (Task1_AbsDiffU16(current_x, ref_x) > TASK3_SAME_POINT_DELTA ||
                Task1_AbsDiffU16(current_y, ref_y) > TASK3_SAME_POINT_DELTA);
}

static void Task3_ResetEstimate(void)
{
        task3_est_x = 0.0f;
        task3_est_y = 0.0f;
        task3_est_valid = 0U;
        task3_using_estimate = 0U;
        task3_est_seq = current_xy_seq;
}

static float Task3_ClampFloat(float value, float low, float high)
{
        if (value < low)
        {
                return low;
        }

        if (value > high)
        {
                return high;
        }

        return value;
}

static uint16_t Task3_FloatToU16(float value)
{
        if (value <= 0.0f)
        {
                return 0U;
        }

        if (value >= 65535.0f)
        {
                return 65535U;
        }

        return (uint16_t)(value + 0.5f);
}

static void Task3_SetEstimate(float x, float y)
{
        task3_est_x = Task3_ClampFloat(x, 0.0f, (float)TASK5_VISION_WIDTH);
        task3_est_y = Task3_ClampFloat(y, 0.0f, (float)TASK5_VISION_HEIGHT);
        task3_est_valid = 1U;
        task3_est_seq = current_xy_seq;
}

static uint8_t Task3_VisionCloseToEstimate(void)
{
        float diff_x;
        float diff_y;

        if (!task3_est_valid)
        {
                return 1U;
        }

        diff_x = Task5_AbsFloat((float)current_x - task3_est_x);
        diff_y = Task5_AbsFloat((float)current_y - task3_est_y);

        return (diff_x <= TASK3_RECOVER_MAX_JUMP &&
                diff_y <= TASK3_RECOVER_MAX_JUMP);
}

static uint8_t Task3_GetActivePoint(float *x, float *y, uint8_t *using_estimate)
{
        if (Task3_IsValidLaserPoint())
        {
                if (task3_using_estimate)
                {
                        if (current_xy_seq == task3_est_seq)
                        {
                                *x = task3_est_x;
                                *y = task3_est_y;
                                *using_estimate = 1U;
                                return 1U;
                        }

                        if (!Task3_VisionCloseToEstimate())
                        {
                                *x = task3_est_x;
                                *y = task3_est_y;
                                *using_estimate = 1U;
                                return 1U;
                        }
                }

                Task3_SetEstimate((float)current_x, (float)current_y);
                task3_using_estimate = 0U;
                *x = task3_est_x;
                *y = task3_est_y;
                *using_estimate = 0U;
                return 1U;
        }

        if (task3_est_valid)
        {
                *x = task3_est_x;
                *y = task3_est_y;
                *using_estimate = 1U;
                return 1U;
        }

        return 0U;
}

static void Task3_AdvanceEstimate(float base_x, float base_y, float move_x, float move_y)
{
        Task3_SetEstimate(base_x + move_x, base_y + move_y);
        task3_using_estimate = 1U;
}

static uint8_t Task3_WaitForNewLaserPoint(uint16_t old_seq)
{
        uint16_t elapsed_ms = 0U;

        while (current_xy_seq == old_seq && elapsed_ms < TASK3_UPDATE_TIMEOUT_MS)
        {
                HAL_Delay(10);
                elapsed_ms += 10U;
        }

        return (current_xy_seq != old_seq && Task3_IsValidLaserPoint());
}

static uint8_t Task3_WaitForMovedLaserPoint(uint16_t old_seq, uint16_t ref_x, uint16_t ref_y)
{
        uint16_t elapsed_ms = 0U;
        uint16_t last_seq = old_seq;

        while (elapsed_ms < TASK3_UPDATE_TIMEOUT_MS)
        {
                if (current_xy_seq != last_seq)
                {
                        if (!Task3_IsValidLaserPoint())
                        {
                                return 0U;
                        }

                        if (Task3_PointChangedFrom(ref_x, ref_y))
                        {
                                return 1U;
                        }

                        last_seq = current_xy_seq;
                }

                HAL_Delay(10);
                elapsed_ms += 10U;
        }

        return 0U;
}

static void Task3_MoveSegment(float dx_pixel, float dy_pixel)
{
        float abs_dx;
        float abs_dy;
        float angle_x;
        float angle_y;
        float max_angle;
        uint8_t moved = 0U;

        abs_dx = Task5_AbsFloat(dx_pixel);
        abs_dy = Task5_AbsFloat(dy_pixel);
        angle_x = abs_dx / TASK5_X_PIXEL_PER_DEG;
        angle_y = abs_dy / TASK5_Y_PIXEL_PER_DEG;
        max_angle = (angle_x > angle_y) ? angle_x : angle_y;

        if (angle_x > 0.5f)
        {
                Move_Angle_X((dx_pixel >= 0.0f) ? TASK5_X_RIGHT_DIR : TASK5_X_LEFT_DIR,
                             angle_x,
                             Task3_ScaledSpeed(angle_x, max_angle));
                moved = 1U;
        }

        if (angle_y > 0.5f)
        {
                Move_Angle_Y((dy_pixel >= 0.0f) ? TASK5_Y_DOWN_DIR : TASK5_Y_UP_DIR,
                             angle_y,
                             Task3_ScaledSpeed(angle_y, max_angle));
                moved = 1U;
        }

        if (moved)
        {
                Wait_Homing_Motor_Stop();
                HAL_Delay(TASK3_SEGMENT_PAUSE_MS);
        }
}

static void Task3_ShowTarget(uint32_t target_x,
                             uint32_t target_y,
                             uint8_t edge,
                             uint8_t step,
                             uint16_t active_x,
                             uint16_t active_y,
                             uint8_t using_estimate)
{
        OLED_Clear();
        OLED_ShowString(1, 1, "X:");
        OLED_ShowNum(1, 3, active_x, 3);
        OLED_ShowString(1, 7, "TX:");
        OLED_ShowNum(1, 10, target_x, 3);
        OLED_ShowString(2, 1, "Y:");
        OLED_ShowNum(2, 3, active_y, 3);
        OLED_ShowString(2, 7, "TY:");
        OLED_ShowNum(2, 10, target_y, 3);
        OLED_ShowString(3, 1, "E:");
        OLED_ShowNum(3, 3, edge, 1);
        OLED_ShowString(3, 6, "P:");
        OLED_ShowNum(3, 8, step, 1);
        OLED_ShowString(4, 1, "S:");
        OLED_ShowNum(4, 3, current_xy_seq, 3);
        OLED_ShowString(4, 8, "M:");
        OLED_ShowChar(4, 10, using_estimate ? 'E' : 'V');
}

static uint8_t Task3_MoveToVisionPoint(uint32_t target_x, uint32_t target_y, uint8_t edge, uint8_t step)
{
        uint8_t attempt;
        uint16_t seq_before_move;
        uint16_t x_before_move;
        uint16_t y_before_move;
        uint8_t using_estimate;
        float active_x;
        float active_y;
        float dx_start;
        float dy_start;
        float move_x;
        float move_y;
        float max_error;
        float gain;

        if (target_x > TASK5_VISION_WIDTH ||
            target_y > TASK5_VISION_HEIGHT)
        {
                return 0U;
        }

        if (!Task3_GetActivePoint(&active_x, &active_y, &using_estimate))
        {
                if (!Task3_WaitForNewLaserPoint(current_xy_seq))
                {
                        return 0U;
                }

                if (!Task3_GetActivePoint(&active_x, &active_y, &using_estimate))
                {
                        return 0U;
                }
        }

        for (attempt = 0U; attempt < TASK3_MAX_ATTEMPTS; attempt++)
        {
                if (!Task3_GetActivePoint(&active_x, &active_y, &using_estimate))
                {
                        return 0U;
                }

                dx_start = (float)target_x - active_x;
                dy_start = (float)target_y - active_y;
                Task3_ShowTarget(target_x,
                                 target_y,
                                 edge,
                                 step,
                                 Task3_FloatToU16(active_x),
                                 Task3_FloatToU16(active_y),
                                 using_estimate);

                if (Task5_AbsFloat(dx_start) <= TASK3_TOLERANCE_PIXEL &&
                    Task5_AbsFloat(dy_start) <= TASK3_TOLERANCE_PIXEL)
                {
                        return 1U;
                }

                max_error = Task5_AbsFloat(dx_start);
                if (Task5_AbsFloat(dy_start) > max_error)
                {
                        max_error = Task5_AbsFloat(dy_start);
                }

                gain = (max_error <= TASK3_FINE_PIXEL) ? TASK3_FINE_GAIN : 1.0f;
                if ((max_error * gain) > TASK3_MAX_STEP_PIXEL)
                {
                        gain = TASK3_MAX_STEP_PIXEL / max_error;
                }

                seq_before_move = current_xy_seq;
                x_before_move = current_x;
                y_before_move = current_y;
                move_x = dx_start * gain;
                move_y = dy_start * gain;

                Task3_MoveSegment(move_x, move_y);

                if (!Task3_WaitForMovedLaserPoint(seq_before_move, x_before_move, y_before_move))
                {
                        Task3_AdvanceEstimate(active_x, active_y, move_x, move_y);
                }
                else
                {
                        Task3_GetActivePoint(&active_x, &active_y, &using_estimate);
                }
        }

        return 0U;
}

static void Task3_SortCorners(uint32_t rect_x[4], uint32_t rect_y[4])
{
        uint8_t idx[4] = {0U, 1U, 2U, 3U};
        uint8_t i;
        uint8_t j;
        uint8_t temp;
        uint8_t top_left;
        uint8_t top_right;
        uint8_t lower_left;
        uint8_t lower_right;

        for (i = 0U; i < 3U; i++)
        {
                for (j = (uint8_t)(i + 1U); j < 4U; j++)
                {
                        if (arr[1][idx[j]] < arr[1][idx[i]])
                        {
                                temp = idx[i];
                                idx[i] = idx[j];
                                idx[j] = temp;
                        }
                }
        }

        if (arr[0][idx[0]] <= arr[0][idx[1]])
        {
                top_left = idx[0];
                top_right = idx[1];
        }
        else
        {
                top_left = idx[1];
                top_right = idx[0];
        }

        if (arr[0][idx[2]] <= arr[0][idx[3]])
        {
                lower_left = idx[2];
                lower_right = idx[3];
        }
        else
        {
                lower_left = idx[3];
                lower_right = idx[2];
        }

        rect_x[0] = arr[0][top_left];
        rect_y[0] = arr[1][top_left];
        rect_x[1] = arr[0][top_right];
        rect_y[1] = arr[1][top_right];
        rect_x[2] = arr[0][lower_right];
        rect_y[2] = arr[1][lower_right];
        rect_x[3] = arr[0][lower_left];
        rect_y[3] = arr[1][lower_left];
}

void Task3()
{
        uint32_t rect_x[4];
        uint32_t rect_y[4];
        uint32_t target_x;
        uint32_t target_y;
        uint8_t edge;
        uint8_t step;
        uint8_t next;

        Task3_ResetEstimate();

        arr[0][0] = (W[0][0] + L[0][0]) / 2U;
        arr[1][0] = (W[1][0] + L[1][0]) / 2U;
        arr[0][1] = (W[0][1] + L[0][1]) / 2U;
        arr[1][1] = (W[1][1] + L[1][1]) / 2U;
        arr[0][2] = (W[0][2] + L[0][2]) / 2U;
        arr[1][2] = (W[1][2] + L[1][2]) / 2U;
        arr[0][3] = (W[0][3] + L[0][3]) / 2U;
        arr[1][3] = (W[1][3] + L[1][3]) / 2U;

        if ((arr[0][0] == 0U && arr[1][0] == 0U) ||
            (arr[0][1] == 0U && arr[1][1] == 0U) ||
            (arr[0][2] == 0U && arr[1][2] == 0U) ||
            (arr[0][3] == 0U && arr[1][3] == 0U))
        {
                return;
        }

        Task3_SortCorners(rect_x, rect_y);

        OLED_Clear();
        if (!Task3_MoveToVisionPoint(rect_x[0], rect_y[0], 0U, 0U))
        {
                return;
        }

        for (edge = 0U; edge < 4U; edge++)
        {
                next = (edge == 3U) ? 0U : (uint8_t)(edge + 1U);
                for (step = 1U; step <= TASK3_EDGE_DIVISIONS; step++)
                {
                        target_x = (rect_x[edge] * (TASK3_EDGE_DIVISIONS - step) +
                                    rect_x[next] * step) / TASK3_EDGE_DIVISIONS;
                        target_y = (rect_y[edge] * (TASK3_EDGE_DIVISIONS - step) +
                                    rect_y[next] * step) / TASK3_EDGE_DIVISIONS;

                        if (!Task3_MoveToVisionPoint(target_x, target_y, (uint8_t)(edge + 1U), step))
                        {
                                return;
                        }
                }
        }
}

static uint8_t Task4_MoveToVisionPoint(uint32_t target_x, uint32_t target_y, uint8_t edge, uint8_t step)
{
        uint8_t attempt;
        uint16_t seq_before_move;
        uint16_t x_before_move;
        uint16_t y_before_move;
        float dx_start;
        float dy_start;
        float max_error;
        float gain;

        if (target_x > TASK5_VISION_WIDTH ||
            target_y > TASK5_VISION_HEIGHT)
        {
                return 0U;
        }

        if (current_xy_seq == 0U || !Task3_IsValidLaserPoint())
        {
                if (!Task3_WaitForNewLaserPoint(current_xy_seq))
                {
                        return 0U;
                }
        }

        for (attempt = 0U; attempt < TASK3_MAX_ATTEMPTS; attempt++)
        {
                dx_start = (float)target_x - (float)current_x;
                dy_start = (float)target_y - (float)current_y;
                Task3_ShowTarget(target_x,
                                 target_y,
                                 edge,
                                 step,
                                 current_x,
                                 current_y,
                                 0U);

                if (Task5_AbsFloat(dx_start) <= TASK3_TOLERANCE_PIXEL &&
                    Task5_AbsFloat(dy_start) <= TASK3_TOLERANCE_PIXEL)
                {
                        return 1U;
                }

                max_error = Task5_AbsFloat(dx_start);
                if (Task5_AbsFloat(dy_start) > max_error)
                {
                        max_error = Task5_AbsFloat(dy_start);
                }

                gain = (max_error <= TASK3_FINE_PIXEL) ? TASK3_FINE_GAIN : 1.0f;
                if ((max_error * gain) > TASK3_MAX_STEP_PIXEL)
                {
                        gain = TASK3_MAX_STEP_PIXEL / max_error;
                }

                seq_before_move = current_xy_seq;
                x_before_move = current_x;
                y_before_move = current_y;

                Task3_MoveSegment(dx_start * gain, dy_start * gain);

                if (!Task3_WaitForMovedLaserPoint(seq_before_move, x_before_move, y_before_move))
                {
                        return 0U;
                }
        }

        return 0U;
}

static void Task4_ClosedLoopRectangle(void)
{
        uint32_t rect_x[4];
        uint32_t rect_y[4];
        uint32_t target_x;
        uint32_t target_y;
        uint8_t edge;
        uint8_t step;
        uint8_t next;

        arr[0][0] = (W[0][0] + L[0][0]) / 2U;
        arr[1][0] = (W[1][0] + L[1][0]) / 2U;
        arr[0][1] = (W[0][1] + L[0][1]) / 2U;
        arr[1][1] = (W[1][1] + L[1][1]) / 2U;
        arr[0][2] = (W[0][2] + L[0][2]) / 2U;
        arr[1][2] = (W[1][2] + L[1][2]) / 2U;
        arr[0][3] = (W[0][3] + L[0][3]) / 2U;
        arr[1][3] = (W[1][3] + L[1][3]) / 2U;

        if ((arr[0][0] == 0U && arr[1][0] == 0U) ||
            (arr[0][1] == 0U && arr[1][1] == 0U) ||
            (arr[0][2] == 0U && arr[1][2] == 0U) ||
            (arr[0][3] == 0U && arr[1][3] == 0U))
        {
                return;
        }

        Task3_SortCorners(rect_x, rect_y);

        OLED_Clear();
        if (!Task4_MoveToVisionPoint(rect_x[0], rect_y[0], 0U, 0U))
        {
                return;
        }

        for (edge = 0U; edge < 4U; edge++)
        {
                next = (edge == 3U) ? 0U : (uint8_t)(edge + 1U);
                for (step = 1U; step <= TASK3_EDGE_DIVISIONS; step++)
                {
                        target_x = (rect_x[edge] * (TASK3_EDGE_DIVISIONS - step) +
                                    rect_x[next] * step) / TASK3_EDGE_DIVISIONS;
                        target_y = (rect_y[edge] * (TASK3_EDGE_DIVISIONS - step) +
                                    rect_y[next] * step) / TASK3_EDGE_DIVISIONS;

                        if (!Task4_MoveToVisionPoint(target_x, target_y, (uint8_t)(edge + 1U), step))
                        {
                                return;
                        }
                }
        }
}
