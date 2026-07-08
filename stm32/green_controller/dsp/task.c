#include "main.h"
#include "step.h"
#include "servo.h"
#include "bsp_uart.h"
#include "pid_step.h"
#include "math.h"
#include "oled.h"
#include "key.h"
#include "timer.h"
#include "tim.h"

/* Green laser tracking.
 * This control layer now follows the same movement convention used by the
 * red Task3/Task5 code: signed vision error chooses the motor direction,
 * and each correction is capped to a small segment before the next vision
 * update is used.
 */
#define TRACK_X_PIXEL_PER_DEG      1.56f
#define TRACK_Y_PIXEL_PER_DEG      1.43f

/* Direction mapping for the green gimbal.
 * The close-range tracking has already been verified on this hardware, so keep
 * the original polarity and only change the movement strategy to red Task3's
 * small-step closed-loop style.
 *
 * X dir 0 moves spot left,  X dir 1 moves spot right.
 * Y dir 0 moves spot down,  Y dir 1 moves spot up.
 */
#define TRACK_X_LEFT_DIR           0U
#define TRACK_X_RIGHT_DIR          1U
#define TRACK_Y_DOWN_DIR           0U
#define TRACK_Y_UP_DIR             1U

/* Set to 1 when the measured movement is opposite to the commanded direction.
 * Current bench observation: X needs inversion, Y keeps the original polarity.
 */
#define TRACK_INVERT_X             1U
#define TRACK_INVERT_Y             0U

#define TRACK_LOCK_PIXEL           4.0f
#define TRACK_REARM_PIXEL          22.0f
#define TRACK_DONE_STABLE_COUNT    3
#define TRACK_FILTER_ALPHA         0.25f
#define TRACK_NEAR_PIXEL           40.0f
#define TRACK_FINE_PIXEL           60.0f
#define TRACK_FINE_GAIN            0.62f
#define TRACK_MAX_STEP_PIXEL       56.0f
#define TRACK_BASE_SPEED_HZ        165U
#define TRACK_MIN_SPEED_HZ         5U
#define TRACK_FINAL_PIXEL          12.0f
#define TRACK_FINAL_GAIN           0.45f
#define TRACK_FINAL_MAX_STEP_PIXEL 10.0f
#define TRACK_FINAL_SPEED_HZ       70U
#define TRACK_SAME_POINT_DELTA     2U

#define TRACK_MODE_LOCK            1U
#define TRACK_MODE_FOLLOW          2U
#define TRACK_MODE_OPEN_LOOP       3U
#define TRACK_MODE_RECT            4U

#define FOLLOW_DEADBAND_PIXEL      12.0f
#define FOLLOW_NEAR_PIXEL          35.0f
#define FOLLOW_FINE_PIXEL          70.0f
#define FOLLOW_FINE_GAIN           0.55f
#define FOLLOW_MAX_STEP_PIXEL      28.0f
#define FOLLOW_BASE_SPEED_HZ       75U
#define FOLLOW_LEAD_GAIN           0.45f
#define FOLLOW_LEAD_MAX_PIXEL      16.0f

#define OPEN_LOOP_DEADBAND_PIXEL   3.0f
#define OPEN_LOOP_GAIN             1.00f
#define OPEN_LOOP_SPEED_HZ         260U
#define OPEN_LOOP_MIN_ANGLE        0.5f

#define RECT_STAGE_LOCK            0U
#define RECT_STAGE_RUN             1U
#define RECT_START_DELAY_MS        1800U
#define RECT_EDGE_DIVISIONS        11U
#define RECT_DEADBAND_PIXEL        5.0f
#define RECT_FINE_PIXEL            18.0f
#define RECT_FINE_GAIN             0.65f
#define RECT_MAX_STEP_PIXEL        120.0f
#define RECT_BASE_SPEED_HZ         75U
#define RECT_SEGMENT_PAUSE_MS      120U
#define RECT_MAX_ATTEMPTS          5U
#define RECT_UPDATE_TIMEOUT_MS     500U
#define RECT_SAME_POINT_DELTA      2U
#define RECT_RECOVER_MAX_JUMP      90.0f
#define RECT_VISION_WIDTH          640U
#define RECT_VISION_HEIGHT         480U

double dx, dy = 0;
volatile uint16_t Track_Flag = 0;
int count_t = 0;
static uint8_t track_mode = TRACK_MODE_LOCK;
static uint8_t lock_target_valid = 0U;
static uint16_t lock_target_red_x = 0U;
static uint16_t lock_target_red_y = 0U;
static uint8_t wait_lock_target_frame = 0U;
static uint16_t lock_target_start_seq = 0U;
static uint8_t wait_new_xy_after_move = 0U;
static uint8_t wait_new_xy_from_start = 0U;
static uint16_t move_start_xy_seq = 0U;
static uint16_t move_ref_green_x = 0U;
static uint16_t move_ref_green_y = 0U;
static uint8_t move_done_seq_ready = 0U;
static uint16_t move_done_xy_seq = 0U;
static uint8_t follow_history_ready = 0U;
static uint16_t follow_last_xy_seq = 0U;
static float follow_last_red_x = 0.0f;
static float follow_last_red_y = 0.0f;
static float follow_red_step_x = 0.0f;
static float follow_red_step_y = 0.0f;
static uint8_t open_loop_move_started = 0U;
static uint16_t open_loop_green_x = 0U;
static uint16_t open_loop_green_y = 0U;
static uint8_t rect_stage = RECT_STAGE_LOCK;
static uint8_t rect_path_valid = 0U;
static uint8_t rect_edge = 0U;
static uint8_t rect_step = 0U;
static uint32_t rect_path_x[4] = {0U};
static uint32_t rect_path_y[4] = {0U};
static uint8_t rect_est_valid = 0U;
static uint8_t rect_using_estimate = 0U;
static float rect_est_x = 0.0f;
static float rect_est_y = 0.0f;
static uint16_t rect_est_seq = 0U;

static float Track_AbsFloat(float value)
{
        return (value >= 0.0f) ? value : -value;
}

static uint8_t Track_HasValidPoint(void)
{
        return !((Red_X == 0U && Red_Y == 0U) ||
                 (Green_X == 0U && Green_Y == 0U));
}

static uint8_t Track_HasValidRed(void)
{
        return !(Red_X == 0U && Red_Y == 0U);
}

static uint8_t Track_HasValidGreen(void)
{
        return !(Green_X == 0U && Green_Y == 0U);
}

static void Track_CaptureLockTarget(void)
{
        if (Track_HasValidRed())
        {
                lock_target_red_x = Red_X;
                lock_target_red_y = Red_Y;
                lock_target_valid = 1U;
        }
}

static uint8_t Track_MotorBusy(void)
{
        return ((step_count_x < step_target_x) || (step_count_y < step_target_y));
}

static uint8_t Track_ErrorInside(float err_x, float err_y, float limit)
{
        return ((Track_AbsFloat(err_x) <= limit) &&
                (Track_AbsFloat(err_y) <= limit));
}

static uint16_t Track_AbsDiffU16(uint16_t a, uint16_t b)
{
        return (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

static uint8_t Track_GreenChangedFrom(uint16_t ref_x, uint16_t ref_y)
{
        return (Track_AbsDiffU16(Green_X, ref_x) > TRACK_SAME_POINT_DELTA ||
                Track_AbsDiffU16(Green_Y, ref_y) > TRACK_SAME_POINT_DELTA);
}

static uint8_t Track_LockErrorInsideCurrent(float limit)
{
        float err_x;
        float err_y;

        if (!lock_target_valid || !Track_HasValidGreen())
        {
                return 0U;
        }

        err_x = (float)lock_target_red_x - (float)Green_X;
        err_y = (float)lock_target_red_y - (float)Green_Y;

        return Track_ErrorInside(err_x, err_y, limit);
}

static float Track_MaxError(float err_x, float err_y)
{
        float abs_x = Track_AbsFloat(err_x);
        float abs_y = Track_AbsFloat(err_y);

        return (abs_x > abs_y) ? abs_x : abs_y;
}

static float Track_LimitFloat(float value, float limit)
{
        if (value > limit)
        {
                return limit;
        }

        if (value < -limit)
        {
                return -limit;
        }

        return value;
}

static void Track_ResetFilter(void)
{
        wait_lock_target_frame = 0U;
        wait_new_xy_after_move = 0U;
        wait_new_xy_from_start = 0U;
        move_done_seq_ready = 0U;
        follow_history_ready = 0U;
        follow_red_step_x = 0.0f;
        follow_red_step_y = 0.0f;
        open_loop_move_started = 0U;
}

static void Track_StopMotors(void)
{
        HAL_TIM_PWM_Stop_IT(&htim2, TIM_CHANNEL_2);
        HAL_TIM_PWM_Stop_IT(&htim5, TIM_CHANNEL_1);
        step_count_x = step_target_x;
        step_count_y = step_target_y;
}

static void Track_NotifyOnce(void)
{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        HAL_Delay(120);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
}

static void Track_SetDone(void)
{
        Track_StopMotors();
        count_t = TRACK_DONE_STABLE_COUNT;
        wait_lock_target_frame = 0U;
        wait_new_xy_after_move = 0U;
        wait_new_xy_from_start = 0U;
        move_done_seq_ready = 0U;
        track_update_request = 0U;
        Track_Flag = 2;
        Track_NotifyOnce();
}

static void Track_CalcFollowError(float *err_x, float *err_y)
{
        float target_x = (float)Red_X;
        float target_y = (float)Red_Y;

        if (!follow_history_ready)
        {
                follow_last_red_x = target_x;
                follow_last_red_y = target_y;
                follow_last_xy_seq = k230_xy_seq;
                follow_history_ready = 1U;
        }
        else if (follow_last_xy_seq != k230_xy_seq)
        {
                follow_red_step_x = target_x - follow_last_red_x;
                follow_red_step_y = target_y - follow_last_red_y;
                follow_last_red_x = target_x;
                follow_last_red_y = target_y;
                follow_last_xy_seq = k230_xy_seq;
        }

        target_x += Track_LimitFloat(follow_red_step_x * FOLLOW_LEAD_GAIN,
                                     FOLLOW_LEAD_MAX_PIXEL);
        target_y += Track_LimitFloat(follow_red_step_y * FOLLOW_LEAD_GAIN,
                                     FOLLOW_LEAD_MAX_PIXEL);

        *err_x = target_x - (float)Green_X;
        *err_y = target_y - (float)Green_Y;
}

static uint32_t Track_ScaledSpeed(float angle, float max_angle, uint32_t base_speed)
{
        uint32_t speed;

        if (max_angle <= 0.5f)
        {
                return base_speed;
        }

        speed = (uint32_t)((float)base_speed * angle / max_angle + 0.5f);
        if (speed < TRACK_MIN_SPEED_HZ)
        {
                speed = TRACK_MIN_SPEED_HZ;
        }

        return speed;
}

static uint8_t Track_XDirection(float err_x)
{
        uint8_t dir = (err_x >= 0.0f) ? TRACK_X_RIGHT_DIR : TRACK_X_LEFT_DIR;

#if TRACK_INVERT_X
        dir = (dir == TRACK_X_RIGHT_DIR) ? TRACK_X_LEFT_DIR : TRACK_X_RIGHT_DIR;
#endif

        return dir;
}

static uint8_t Track_YDirection(float err_y)
{
        uint8_t dir = (err_y >= 0.0f) ? TRACK_Y_DOWN_DIR : TRACK_Y_UP_DIR;

#if TRACK_INVERT_Y
        dir = (dir == TRACK_Y_DOWN_DIR) ? TRACK_Y_UP_DIR : TRACK_Y_DOWN_DIR;
#endif

        return dir;
}

static uint8_t Track_WaitForMotionAndFreshPoint(void)
{
        if (Track_MotorBusy())
        {
                return 1U;
        }

        if (!wait_new_xy_after_move)
        {
                return 0U;
        }

        if (wait_new_xy_from_start)
        {
                if (k230_xy_seq == move_start_xy_seq)
                {
                        return 1U;
                }

                wait_new_xy_after_move = 0U;
                wait_new_xy_from_start = 0U;
                return 0U;
        }

        if (!move_done_seq_ready)
        {
                move_done_xy_seq = k230_xy_seq;
                move_done_seq_ready = 1U;
                return 1U;
        }

        if (k230_xy_seq == move_done_xy_seq)
        {
                return 1U;
        }

        if ((track_mode == TRACK_MODE_LOCK) &&
            !Track_GreenChangedFrom(move_ref_green_x, move_ref_green_y) &&
            !Track_LockErrorInsideCurrent(TRACK_LOCK_PIXEL))
        {
                move_done_xy_seq = k230_xy_seq;
                return 1U;
        }

        wait_new_xy_after_move = 0U;
        move_done_seq_ready = 0U;
        return 0U;
}

static uint8_t Track_MoveSegment(float err_x,
                                 float err_y,
                                 float deadband_pixel,
                                 float fine_pixel,
                                 float fine_gain,
                                 float max_step_pixel,
                                 uint32_t base_speed)
{
        float abs_x;
        float abs_y;
        float max_error;
        float gain;
        float angle_x;
        float angle_y;
        float max_angle;
        uint8_t moved = 0U;

        abs_x = Track_AbsFloat(err_x);
        abs_y = Track_AbsFloat(err_y);
        max_error = (abs_x > abs_y) ? abs_x : abs_y;

        if (max_error <= deadband_pixel)
        {
                return 0U;
        }

        gain = (max_error <= fine_pixel) ? fine_gain : 1.0f;
        if ((max_error * gain) > max_step_pixel)
        {
                gain = max_step_pixel / max_error;
        }

        err_x *= gain;
        err_y *= gain;
        abs_x = Track_AbsFloat(err_x);
        abs_y = Track_AbsFloat(err_y);

        angle_x = abs_x / TRACK_X_PIXEL_PER_DEG;
        angle_y = abs_y / TRACK_Y_PIXEL_PER_DEG;
        max_angle = (angle_x > angle_y) ? angle_x : angle_y;

        if (angle_x > 0.5f)
        {
                Move_Angle_X(Track_XDirection(err_x),
                             angle_x,
                             Track_ScaledSpeed(angle_x, max_angle, base_speed));
                moved = 1U;
        }

        if (angle_y > 0.5f)
        {
                Move_Angle_Y(Track_YDirection(err_y),
                             angle_y,
                             Track_ScaledSpeed(angle_y, max_angle, base_speed));
                moved = 1U;
        }

        return moved;
}

static uint8_t Track_MoveOpenLoop(float err_x, float err_y)
{
        float abs_x;
        float abs_y;
        float angle_x;
        float angle_y;
        float max_angle;
        uint8_t moved = 0U;

        abs_x = Track_AbsFloat(err_x);
        abs_y = Track_AbsFloat(err_y);

        if ((abs_x <= OPEN_LOOP_DEADBAND_PIXEL) &&
            (abs_y <= OPEN_LOOP_DEADBAND_PIXEL))
        {
                return 0U;
        }

        angle_x = (abs_x * OPEN_LOOP_GAIN) / TRACK_X_PIXEL_PER_DEG;
        angle_y = (abs_y * OPEN_LOOP_GAIN) / TRACK_Y_PIXEL_PER_DEG;
        max_angle = (angle_x > angle_y) ? angle_x : angle_y;

        if (angle_x > OPEN_LOOP_MIN_ANGLE)
        {
                Move_Angle_X(Track_XDirection(err_x),
                             angle_x,
                             Track_ScaledSpeed(angle_x, max_angle, OPEN_LOOP_SPEED_HZ));
                moved = 1U;
        }

        if (angle_y > OPEN_LOOP_MIN_ANGLE)
        {
                Move_Angle_Y(Track_YDirection(err_y),
                             angle_y,
                             Track_ScaledSpeed(angle_y, max_angle, OPEN_LOOP_SPEED_HZ));
                moved = 1U;
        }

        return moved;
}

static void Track_OpenLoop(void)
{
        float err_x;
        float err_y;

        if (open_loop_move_started)
        {
                if (Track_MotorBusy())
                {
                        return;
                }

                Track_SetDone();
                return;
        }

        if (wait_lock_target_frame)
        {
                if (k230_xy_seq == lock_target_start_seq)
                {
                        return;
                }

                wait_lock_target_frame = 0U;
        }

        if (!Track_HasValidPoint())
        {
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                return;
        }

        lock_target_red_x = Red_X;
        lock_target_red_y = Red_Y;
        open_loop_green_x = Green_X;
        open_loop_green_y = Green_Y;
        lock_target_valid = 1U;

        err_x = (float)lock_target_red_x - (float)open_loop_green_x;
        err_y = (float)lock_target_red_y - (float)open_loop_green_y;
        dx = (double)err_x;
        dy = (double)err_y;

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        if (Track_MoveOpenLoop(err_x, err_y))
        {
                open_loop_move_started = 1U;
        }
        else
        {
                Track_SetDone();
        }
}

static uint32_t Track_RectDistance2(uint32_t x, uint32_t y, uint32_t ref_x, uint32_t ref_y)
{
        int32_t dx_i;
        int32_t dy_i;

        dx_i = (int32_t)x - (int32_t)ref_x;
        dy_i = (int32_t)y - (int32_t)ref_y;
        return (uint32_t)(dx_i * dx_i + dy_i * dy_i);
}

static uint8_t Track_RectPreparePath(void)
{
        uint32_t raw_x[4];
        uint32_t raw_y[4];
        uint8_t idx[4] = {0U, 1U, 2U, 3U};
        uint8_t i;
        uint8_t j;
        uint8_t temp;
        uint8_t top_left;
        uint8_t top_right;
        uint8_t lower_left;
        uint8_t lower_right;

        if (f == 0U)
        {
                return 0U;
        }

        __disable_irq();
        for (i = 0U; i < 4U; i++)
        {
                raw_x[i] = (W[0][i] + L[0][i]) / 2U;
                raw_y[i] = (W[1][i] + L[1][i]) / 2U;
        }
        __enable_irq();

        for (i = 0U; i < 4U; i++)
        {
                if ((raw_x[i] == 0U && raw_y[i] == 0U) ||
                    raw_x[i] > 640U ||
                    raw_y[i] > 480U)
                {
                        return 0U;
                }
        }

        for (i = 0U; i < 3U; i++)
        {
                for (j = (uint8_t)(i + 1U); j < 4U; j++)
                {
                        if (raw_y[idx[j]] < raw_y[idx[i]])
                        {
                                temp = idx[i];
                                idx[i] = idx[j];
                                idx[j] = temp;
                        }
                }
        }

        if (raw_x[idx[0]] <= raw_x[idx[1]])
        {
                top_left = idx[0];
                top_right = idx[1];
        }
        else
        {
                top_left = idx[1];
                top_right = idx[0];
        }

        if (raw_x[idx[2]] <= raw_x[idx[3]])
        {
                lower_left = idx[2];
                lower_right = idx[3];
        }
        else
        {
                lower_left = idx[3];
                lower_right = idx[2];
        }

        rect_path_x[0] = raw_x[top_left];
        rect_path_y[0] = raw_y[top_left];
        rect_path_x[1] = raw_x[top_right];
        rect_path_y[1] = raw_y[top_right];
        rect_path_x[2] = raw_x[lower_right];
        rect_path_y[2] = raw_y[lower_right];
        rect_path_x[3] = raw_x[lower_left];
        rect_path_y[3] = raw_y[lower_left];
        rect_path_valid = 1U;

        return 1U;
}

static void Track_RectPointOnEdge(uint8_t edge, uint8_t step, uint32_t *target_x, uint32_t *target_y)
{
        uint8_t next;
        uint32_t div;
        uint32_t s;

        if (step > RECT_EDGE_DIVISIONS)
        {
                step = RECT_EDGE_DIVISIONS;
        }

        next = (edge == 3U) ? 0U : (uint8_t)(edge + 1U);
        div = RECT_EDGE_DIVISIONS;
        s = step;

        *target_x = (rect_path_x[edge] * (div - s) + rect_path_x[next] * s) / div;
        *target_y = (rect_path_y[edge] * (div - s) + rect_path_y[next] * s) / div;
}

static uint8_t Track_RectAdvanceTarget(void)
{
        if (rect_step < RECT_EDGE_DIVISIONS)
        {
                rect_step++;
                return 1U;
        }

        if (rect_edge >= 3U)
        {
                return 0U;
        }

        rect_edge++;
        rect_step = 1U;
        return 1U;
}

static void Track_RectSelectNearestStart(void)
{
        uint8_t edge;
        uint8_t step;
        uint8_t best_edge = 0U;
        uint8_t best_step = 0U;
        uint32_t target_x;
        uint32_t target_y;
        uint32_t dist;
        uint32_t best_dist = 0xFFFFFFFFU;

        for (edge = 0U; edge < 4U; edge++)
        {
                for (step = 0U; step < RECT_EDGE_DIVISIONS; step++)
                {
                        Track_RectPointOnEdge(edge, step, &target_x, &target_y);
                        dist = Track_RectDistance2(target_x, target_y, Green_X, Green_Y);
                        if (dist < best_dist)
                        {
                                best_dist = dist;
                                best_edge = edge;
                                best_step = step;
                        }
                }
        }

        rect_edge = best_edge;
        rect_step = best_step;
        (void)Track_RectAdvanceTarget();
}

static void Track_RectResetEstimate(void)
{
        rect_est_valid = 0U;
        rect_using_estimate = 0U;
        rect_est_x = 0.0f;
        rect_est_y = 0.0f;
        rect_est_seq = 0U;
}

static uint8_t Track_RectIsValidGreenPoint(void)
{
        return !((Green_X == 0U && Green_Y == 0U) ||
                 Green_X > RECT_VISION_WIDTH ||
                 Green_Y > RECT_VISION_HEIGHT);
}

static void Track_RectSetEstimate(float x, float y)
{
        if (x < 0.0f)
        {
                x = 0.0f;
        }
        else if (x > (float)RECT_VISION_WIDTH)
        {
                x = (float)RECT_VISION_WIDTH;
        }

        if (y < 0.0f)
        {
                y = 0.0f;
        }
        else if (y > (float)RECT_VISION_HEIGHT)
        {
                y = (float)RECT_VISION_HEIGHT;
        }

        rect_est_x = x;
        rect_est_y = y;
        rect_est_seq = k230_xy_seq;
        rect_est_valid = 1U;
}

static uint16_t Track_RectFloatToU16(float value)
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

static uint8_t Track_RectVisionCloseToEstimate(void)
{
        float diff_x;
        float diff_y;

        if (!rect_est_valid)
        {
                return 1U;
        }

        diff_x = Track_AbsFloat((float)Green_X - rect_est_x);
        diff_y = Track_AbsFloat((float)Green_Y - rect_est_y);

        return (diff_x <= RECT_RECOVER_MAX_JUMP &&
                diff_y <= RECT_RECOVER_MAX_JUMP);
}

static uint8_t Track_RectGetActivePoint(float *x, float *y, uint8_t *using_estimate)
{
        if (Track_RectIsValidGreenPoint())
        {
                if (rect_using_estimate)
                {
                        if (k230_xy_seq == rect_est_seq || !Track_RectVisionCloseToEstimate())
                        {
                                *x = rect_est_x;
                                *y = rect_est_y;
                                *using_estimate = 1U;
                                return 1U;
                        }
                }

                Track_RectSetEstimate((float)Green_X, (float)Green_Y);
                rect_using_estimate = 0U;
                *x = rect_est_x;
                *y = rect_est_y;
                *using_estimate = 0U;
                return 1U;
        }

        if (rect_est_valid)
        {
                *x = rect_est_x;
                *y = rect_est_y;
                *using_estimate = 1U;
                return 1U;
        }

        return 0U;
}

static void Track_RectAdvanceEstimate(float base_x, float base_y, float move_x, float move_y)
{
        Track_RectSetEstimate(base_x + move_x, base_y + move_y);
        rect_using_estimate = 1U;
}

static uint8_t Track_RectPointChangedFrom(uint16_t ref_x, uint16_t ref_y)
{
        return (Track_AbsDiffU16(Green_X, ref_x) > RECT_SAME_POINT_DELTA ||
                Track_AbsDiffU16(Green_Y, ref_y) > RECT_SAME_POINT_DELTA);
}

static uint8_t Track_RectWaitForNewGreenPoint(uint16_t old_seq)
{
        uint16_t elapsed_ms = 0U;

        while (k230_xy_seq == old_seq && elapsed_ms < RECT_UPDATE_TIMEOUT_MS)
        {
                HAL_Delay(10);
                elapsed_ms += 10U;
        }

        return (k230_xy_seq != old_seq && Track_RectIsValidGreenPoint());
}

static uint8_t Track_RectWaitForMovedGreenPoint(uint16_t old_seq,
                                                uint16_t ref_x,
                                                uint16_t ref_y)
{
        uint16_t elapsed_ms = 0U;
        uint16_t last_seq = old_seq;

        while (elapsed_ms < RECT_UPDATE_TIMEOUT_MS)
        {
                if (k230_xy_seq != last_seq)
                {
                        if (!Track_RectIsValidGreenPoint())
                        {
                                return 0U;
                        }

                        if (Track_RectPointChangedFrom(ref_x, ref_y))
                        {
                                return 1U;
                        }

                        last_seq = k230_xy_seq;
                }

                HAL_Delay(10);
                elapsed_ms += 10U;
        }

        return 0U;
}

static void Track_RectMoveSegmentBlocking(float move_x, float move_y)
{
        float abs_x;
        float abs_y;
        float angle_x;
        float angle_y;
        float max_angle;
        uint8_t moved = 0U;

        abs_x = Track_AbsFloat(move_x);
        abs_y = Track_AbsFloat(move_y);
        angle_x = abs_x / TRACK_X_PIXEL_PER_DEG;
        angle_y = abs_y / TRACK_Y_PIXEL_PER_DEG;
        max_angle = (angle_x > angle_y) ? angle_x : angle_y;

        if (angle_x > 0.5f)
        {
                Move_Angle_X(Track_XDirection(move_x),
                             angle_x,
                             Track_ScaledSpeed(angle_x, max_angle, RECT_BASE_SPEED_HZ));
                moved = 1U;
        }

        if (angle_y > 0.5f)
        {
                Move_Angle_Y(Track_YDirection(move_y),
                             angle_y,
                             Track_ScaledSpeed(angle_y, max_angle, RECT_BASE_SPEED_HZ));
                moved = 1U;
        }

        if (moved)
        {
                while (Track_MotorBusy())
                {
                        HAL_Delay(1);
                }
                HAL_Delay(RECT_SEGMENT_PAUSE_MS);
        }
}

static void Track_RectShowTarget(uint32_t target_x,
                                 uint32_t target_y,
                                 uint8_t edge,
                                 uint8_t step,
                                 uint16_t active_x,
                                 uint16_t active_y,
                                 uint8_t using_estimate)
{
        OLED_Clear();
        OLED_ShowString(1, 1, "GX:");
        OLED_ShowNum(1, 4, active_x, 3);
        OLED_ShowString(1, 8, "TX:");
        OLED_ShowNum(1, 11, target_x, 3);
        OLED_ShowString(2, 1, "GY:");
        OLED_ShowNum(2, 4, active_y, 3);
        OLED_ShowString(2, 8, "TY:");
        OLED_ShowNum(2, 11, target_y, 3);
        OLED_ShowString(3, 1, "E:");
        OLED_ShowNum(3, 3, edge, 1);
        OLED_ShowString(3, 6, "P:");
        OLED_ShowNum(3, 8, step, 2);
        OLED_ShowString(4, 1, using_estimate ? "RECT EST" : "RECT VIS");
}

static uint8_t Track_RectWaitForPath(uint32_t timeout_ms)
{
        uint32_t start_tick = HAL_GetTick();

        while ((HAL_GetTick() - start_tick) < timeout_ms)
        {
                if (Track_RectPreparePath())
                {
                        return 1U;
                }

                OLED_ShowString(4, 1, "NO RECT ");
                HAL_Delay(20);
        }

        return 0U;
}

static uint8_t Track_RectMoveToVisionPoint(uint32_t target_x,
                                           uint32_t target_y,
                                           uint8_t edge,
                                           uint8_t step)
{
        uint8_t attempt;
        uint16_t seq_before_move;
        uint16_t x_before_move;
        uint16_t y_before_move;
        uint8_t using_estimate;
        float active_x;
        float active_y;
        float err_x;
        float err_y;
        float move_x;
        float move_y;
        float max_error;
        float gain;

        if (target_x > RECT_VISION_WIDTH || target_y > RECT_VISION_HEIGHT)
        {
                return 0U;
        }

        if (!Track_RectGetActivePoint(&active_x, &active_y, &using_estimate))
        {
                if (!Track_RectWaitForNewGreenPoint(k230_xy_seq))
                {
                        return 0U;
                }

                if (!Track_RectGetActivePoint(&active_x, &active_y, &using_estimate))
                {
                        return 0U;
                }
        }

        for (attempt = 0U; attempt < RECT_MAX_ATTEMPTS; attempt++)
        {
                if (!Track_RectGetActivePoint(&active_x, &active_y, &using_estimate))
                {
                        return 0U;
                }

                err_x = (float)target_x - active_x;
                err_y = (float)target_y - active_y;
                dx = (double)err_x;
                dy = (double)err_y;
                Track_RectShowTarget(target_x,
                                     target_y,
                                     edge,
                                     step,
                                     Track_RectFloatToU16(active_x),
                                     Track_RectFloatToU16(active_y),
                                     using_estimate);

                if (Track_AbsFloat(err_x) <= RECT_DEADBAND_PIXEL &&
                    Track_AbsFloat(err_y) <= RECT_DEADBAND_PIXEL)
                {
                        return 1U;
                }

                max_error = Track_MaxError(err_x, err_y);
                gain = (max_error <= RECT_FINE_PIXEL) ? RECT_FINE_GAIN : 1.0f;
                if ((max_error * gain) > RECT_MAX_STEP_PIXEL)
                {
                        gain = RECT_MAX_STEP_PIXEL / max_error;
                }

                move_x = err_x * gain;
                move_y = err_y * gain;
                seq_before_move = k230_xy_seq;
                x_before_move = Green_X;
                y_before_move = Green_Y;

                Track_RectMoveSegmentBlocking(move_x, move_y);

                if (!Track_RectWaitForMovedGreenPoint(seq_before_move, x_before_move, y_before_move))
                {
                        Track_RectAdvanceEstimate(active_x, active_y, move_x, move_y);
                }
                else
                {
                        (void)Track_RectGetActivePoint(&active_x, &active_y, &using_estimate);
                }
        }

        return 0U;
}

static uint8_t Track_RectRunBlocking(void)
{
        uint32_t target_x;
        uint32_t target_y;
        uint8_t edge;
        uint8_t step;
        uint8_t next;

        Track_RectResetEstimate();
        OLED_Clear();
        if (!Track_RectMoveToVisionPoint(rect_path_x[0], rect_path_y[0], 0U, 0U))
        {
                return 0U;
        }

        for (edge = 0U; edge < 4U; edge++)
        {
                next = (edge == 3U) ? 0U : (uint8_t)(edge + 1U);
                for (step = 1U; step <= RECT_EDGE_DIVISIONS; step++)
                {
                        rect_edge = edge;
                        rect_step = step;
                        target_x = (rect_path_x[edge] * (RECT_EDGE_DIVISIONS - step) +
                                    rect_path_x[next] * step) / RECT_EDGE_DIVISIONS;
                        target_y = (rect_path_y[edge] * (RECT_EDGE_DIVISIONS - step) +
                                    rect_path_y[next] * step) / RECT_EDGE_DIVISIONS;

                        if (!Track_RectMoveToVisionPoint(target_x, target_y, (uint8_t)(edge + 1U), step))
                        {
                                return 0U;
                        }
                }
        }

        return 1U;
}

static void Track_RectTask(void)
{
        float err_x;
        float err_y;
        float max_error;
        uint16_t seq_before_move;
        uint32_t target_x;
        uint32_t target_y;

        if (Track_WaitForMotionAndFreshPoint())
        {
                return;
        }

        if (rect_stage == RECT_STAGE_LOCK)
        {
                if (!Track_HasValidGreen())
                {
                        count_t = 0U;
                        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                        return;
                }

                if (!lock_target_valid)
                {
                        if (wait_lock_target_frame)
                        {
                                if (k230_xy_seq == lock_target_start_seq)
                                {
                                        return;
                                }
                                wait_lock_target_frame = 0U;
                        }

                        Track_CaptureLockTarget();
                        if (!lock_target_valid)
                        {
                                count_t = 0U;
                                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                                return;
                        }
                }

                err_x = (float)lock_target_red_x - (float)Green_X;
                err_y = (float)lock_target_red_y - (float)Green_Y;
                dx = (double)err_x;
                dy = (double)err_y;

                if (Track_ErrorInside(err_x, err_y, TRACK_LOCK_PIXEL))
                {
                        count_t++;
                        if (count_t >= TRACK_DONE_STABLE_COUNT)
                        {
                                if (!Track_RectPreparePath())
                                {
                                        OLED_ShowString(4, 1, "NO RECT ");
                                        count_t = TRACK_DONE_STABLE_COUNT;
                                        return;
                                }

                                Track_NotifyOnce();
                                Track_RectSelectNearestStart();
                                rect_stage = RECT_STAGE_RUN;
                                count_t = 0U;
                        }
                        return;
                }

                count_t = 0U;
                max_error = Track_MaxError(err_x, err_y);
                move_ref_green_x = Green_X;
                move_ref_green_y = Green_Y;

                if (max_error <= TRACK_FINAL_PIXEL)
                {
                        if (Track_MoveSegment(err_x,
                                              err_y,
                                              TRACK_LOCK_PIXEL,
                                              TRACK_FINAL_PIXEL,
                                              TRACK_FINAL_GAIN,
                                              TRACK_FINAL_MAX_STEP_PIXEL,
                                              TRACK_FINAL_SPEED_HZ))
                        {
                                wait_new_xy_after_move = 1U;
                                wait_new_xy_from_start = 0U;
                                move_done_seq_ready = 0U;
                        }
                        return;
                }

                seq_before_move = k230_xy_seq;
                if (Track_MoveSegment(err_x,
                                      err_y,
                                      TRACK_LOCK_PIXEL,
                                      TRACK_FINE_PIXEL,
                                      TRACK_FINE_GAIN,
                                      TRACK_MAX_STEP_PIXEL,
                                      TRACK_BASE_SPEED_HZ))
                {
                        move_start_xy_seq = seq_before_move;
                        wait_new_xy_after_move = 1U;
                        wait_new_xy_from_start = 1U;
                        move_done_seq_ready = 0U;
                }
                return;
        }

        if (!rect_path_valid)
        {
                if (!Track_RectPreparePath())
                {
                        OLED_ShowString(4, 1, "NO RECT ");
                        return;
                }
        }

        if (!Track_HasValidGreen())
        {
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                return;
        }

        Track_RectPointOnEdge(rect_edge, rect_step, &target_x, &target_y);
        err_x = (float)target_x - (float)Green_X;
        err_y = (float)target_y - (float)Green_Y;
        dx = (double)err_x;
        dy = (double)err_y;

        OLED_ShowString(4, 1, "RECT    ");
        OLED_ShowNum(3, 1, (uint32_t)(rect_edge + 1U), 1);
        OLED_ShowNum(3, 3, rect_step, 2);

        if (Track_ErrorInside(err_x, err_y, RECT_DEADBAND_PIXEL))
        {
                if (!Track_RectAdvanceTarget())
                {
                        Track_SetDone();
                }
                return;
        }

        seq_before_move = k230_xy_seq;
        move_ref_green_x = Green_X;
        move_ref_green_y = Green_Y;
        if (Track_MoveSegment(err_x,
                              err_y,
                              RECT_DEADBAND_PIXEL,
                              RECT_FINE_PIXEL,
                              RECT_FINE_GAIN,
                              RECT_MAX_STEP_PIXEL,
                              RECT_BASE_SPEED_HZ))
        {
                move_start_xy_seq = seq_before_move;
                wait_new_xy_after_move = 1U;
                wait_new_xy_from_start = 1U;
                move_done_seq_ready = 0U;
        }
}

void Track_Red(void)
{
        float err_x;
        float err_y;
        float max_error;
        uint16_t seq_before_move;

        if (track_mode == TRACK_MODE_OPEN_LOOP)
        {
                Track_OpenLoop();
                return;
        }

        if (track_mode == TRACK_MODE_RECT)
        {
                Track_RectTask();
                return;
        }

        if (Track_WaitForMotionAndFreshPoint())
        {
                return;
        }

        if (track_mode == TRACK_MODE_LOCK)
        {
                if (!Track_HasValidGreen())
                {
                        count_t = 0;
                        Track_ResetFilter();
                        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                        return;
                }

                if (!lock_target_valid)
                {
                        if (wait_lock_target_frame)
                        {
                                if (k230_xy_seq == lock_target_start_seq)
                                {
                                        return;
                                }
                                wait_lock_target_frame = 0U;
                        }

                        Track_CaptureLockTarget();
                        if (!lock_target_valid)
                        {
                                count_t = 0;
                                Track_ResetFilter();
                                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                                return;
                        }
                }
        }
        else if (!Track_HasValidPoint())
        {
                count_t = 0;
                Track_ResetFilter();
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                return;
        }

        if (track_mode == TRACK_MODE_LOCK)
        {
                err_x = (float)lock_target_red_x - (float)Green_X;
                err_y = (float)lock_target_red_y - (float)Green_Y;
        }
        else
        {
                Track_CalcFollowError(&err_x, &err_y);
        }
        dx = (double)err_x;
        dy = (double)err_y;

        if (track_mode == TRACK_MODE_FOLLOW)
        {
                Track_Flag = 1;
                count_t = 0;

                if (Track_ErrorInside(err_x, err_y, FOLLOW_DEADBAND_PIXEL))
                {
                        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                        return;
                }

                if ((Track_AbsFloat(err_x) >= FOLLOW_NEAR_PIXEL) ||
                    (Track_AbsFloat(err_y) >= FOLLOW_NEAR_PIXEL))
                {
                        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
                }

                seq_before_move = k230_xy_seq;
                if (Track_MoveSegment(err_x,
                                      err_y,
                                      FOLLOW_DEADBAND_PIXEL,
                                      FOLLOW_FINE_PIXEL,
                                      FOLLOW_FINE_GAIN,
                                      FOLLOW_MAX_STEP_PIXEL,
                                      FOLLOW_BASE_SPEED_HZ))
                {
                        move_start_xy_seq = seq_before_move;
                        wait_new_xy_after_move = 1U;
                        wait_new_xy_from_start = 1U;
                        move_done_seq_ready = 0U;
                }
                return;
        }

        if (Track_Flag == 2)
        {
                Track_SetDone();
                return;
        }

        if (Track_ErrorInside(err_x, err_y, TRACK_LOCK_PIXEL))
        {
                count_t++;
                if (count_t >= TRACK_DONE_STABLE_COUNT)
                {
                        Track_SetDone();
                }
                return;
        }

        count_t = 0;
        max_error = Track_MaxError(err_x, err_y);

        if ((Track_AbsFloat(err_x) >= TRACK_NEAR_PIXEL) ||
            (Track_AbsFloat(err_y) >= TRACK_NEAR_PIXEL))
        {
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        }

        if (max_error <= TRACK_FINAL_PIXEL)
        {
                move_ref_green_x = Green_X;
                move_ref_green_y = Green_Y;
                if (Track_MoveSegment(err_x,
                                      err_y,
                                      TRACK_LOCK_PIXEL,
                                      TRACK_FINAL_PIXEL,
                                      TRACK_FINAL_GAIN,
                                      TRACK_FINAL_MAX_STEP_PIXEL,
                                      TRACK_FINAL_SPEED_HZ))
                {
                        wait_new_xy_after_move = 1U;
                        wait_new_xy_from_start = 0U;
                        move_done_seq_ready = 0U;
                }
                return;
        }

        move_ref_green_x = Green_X;
        move_ref_green_y = Green_Y;
        if (Track_MoveSegment(err_x,
                              err_y,
                              TRACK_LOCK_PIXEL,
                              TRACK_FINE_PIXEL,
                              TRACK_FINE_GAIN,
                              TRACK_MAX_STEP_PIXEL,
                              TRACK_BASE_SPEED_HZ))
        {
                wait_new_xy_after_move = 1U;
                wait_new_xy_from_start = 0U;
                move_done_seq_ready = 0U;
        }
}

void Task1(void)
{
        count_t = 0;
        track_mode = TRACK_MODE_LOCK;
        lock_target_valid = 0U;
        Track_ResetFilter();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        lock_target_start_seq = k230_xy_seq;
        wait_lock_target_frame = 1U;
        track_update_request = 0;
        Track_Flag = 1;
}

void Task2(void)
{
        count_t = 0;
        track_mode = TRACK_MODE_FOLLOW;
        lock_target_valid = 0U;
        Track_ResetFilter();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        track_update_request = 0;
        Track_Flag = 1;
}

void Task3(void)
{
        count_t = 0;
        track_mode = TRACK_MODE_OPEN_LOOP;
        lock_target_valid = 0U;
        Track_ResetFilter();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        lock_target_start_seq = k230_xy_seq;
        wait_lock_target_frame = 1U;
        track_update_request = 0;
        Track_Flag = 1;
}

void Task4(void)
{
        count_t = 0;
        track_mode = TRACK_MODE_RECT;
        lock_target_valid = 0U;
        rect_stage = RECT_STAGE_RUN;
        rect_path_valid = 0U;
        rect_edge = 0U;
        rect_step = 0U;
        Track_ResetFilter();
        Track_RectResetEstimate();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        track_update_request = 0;
        f = 0U;
        Track_Flag = 1;

        OLED_ShowString(4, 1, "WAIT    ");
        HAL_Delay(RECT_START_DELAY_MS);
        Track_NotifyOnce();

        if (!Track_RectWaitForPath(2500U))
        {
                Track_StopMotors();
                Track_Flag = 0;
                OLED_ShowString(4, 1, "NO RECT ");
                HAL_Delay(500);
                return;
        }

        if (!Track_RectRunBlocking())
        {
                Track_StopMotors();
                Track_Flag = 0;
                OLED_ShowString(4, 1, "RECT ERR");
                HAL_Delay(500);
                return;
        }

        Track_StopMotors();
        track_update_request = 0;
        Track_Flag = 2;
        OLED_ShowString(4, 1, "DONE    ");
}
