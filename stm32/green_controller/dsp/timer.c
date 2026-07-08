#include "main.h"
#include "tim.h"
#include "timer.h"
#include "key.h"
#include "task.h"

volatile uint32_t step_count_y = 0;
volatile uint32_t step_target_y = 0;
volatile uint32_t step_count_x = 0;
volatile uint32_t step_target_x = 0;
volatile uint8_t track_update_request = 0;

void Timer_Init()
{
    HAL_TIM_Base_Start_IT(&htim6);
}

uint16_t t = 0;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim6)
    {
        if (Track_Flag == 1)
        {
            track_update_request = 1;
        }
        else
        {
            track_update_request = 0;
        }
    }

    if (htim->Instance == TIM2)
    {
        if (step_count_x < step_target_x)
        {
            step_count_x++;
            if (step_count_x >= step_target_x)
            {
                HAL_TIM_PWM_Stop_IT(&htim2, TIM_CHANNEL_2);
            }
        }
        else
        {
            HAL_TIM_PWM_Stop_IT(&htim2, TIM_CHANNEL_2);
        }
    }

    if (htim->Instance == TIM5)
    {
        if (step_count_y < step_target_y)
        {
            step_count_y++;
            if (step_count_y >= step_target_y)
            {
                HAL_TIM_PWM_Stop_IT(&htim5, TIM_CHANNEL_1);
            }
        }
        else
        {
            HAL_TIM_PWM_Stop_IT(&htim5, TIM_CHANNEL_1);
        }
    }
}
