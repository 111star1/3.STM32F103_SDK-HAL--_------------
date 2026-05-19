#include "steping_motor.h"

extern UART_HandleTypeDef huart1;

#define CHASSIS_DEFAULT_SPEED_RPM          300
#define CHASSIS_DEFAULT_ACCEL              8
#define CHASSIS_DEFAULT_MODE               0
#define CHASSIS_DEFAULT_SYNC_DELAY_MS      1

#define CHASSIS_LEFT_FRONT_ID              1
#define CHASSIS_RIGHT_FRONT_ID             2
#define CHASSIS_LEFT_REAR_ID               3
#define CHASSIS_RIGHT_REAR_ID              4
#define CHASSIS_SYNC_TRIGGER_ID            0

#define CHASSIS_DIR_LEFT_FRONT_FORWARD     0
#define CHASSIS_DIR_RIGHT_FRONT_FORWARD    1
#define CHASSIS_DIR_LEFT_REAR_FORWARD      0
#define CHASSIS_DIR_RIGHT_REAR_FORWARD     1

static ChassisMotionConfig g_chassis_motion_config =
{
    CHASSIS_DEFAULT_SPEED_RPM,
    CHASSIS_DEFAULT_ACCEL,
    CHASSIS_DEFAULT_MODE,
    CHASSIS_DEFAULT_SYNC_DELAY_MS
};

static uint16_t LimitMotorRpm(uint16_t rpm)
{
    if (rpm > 5000U)
    {
        return 5000U;
    }

    return rpm;
}

static uint32_t ConvertAngleToPulse(float angle)
{
    if (angle < 0.0f)
    {
        angle = -angle;
    }

    return (uint32_t)((angle * 3200.0f / 360.0f) + 0.5f);
}

static uint8_t GetOppositeDirection(uint8_t dir)
{
    return (dir == 0U) ? 1U : 0U;
}

static void SendPositionCommand(uint16_t id, uint32_t pulse_count, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode, uint8_t sync_flag)
{
    uint16_t real_rpm;
    uint8_t cmd[13];

    real_rpm = LimitMotorRpm(speed_rpm);

    cmd[0] = (uint8_t)(id & 0xFFU);
    cmd[1] = 0xFD;
    cmd[2] = (uint8_t)(dir & 0x01U);
    cmd[3] = (uint8_t)((real_rpm >> 8) & 0xFFU);
    cmd[4] = (uint8_t)(real_rpm & 0xFFU);
    cmd[5] = accel;
    cmd[6] = (uint8_t)((pulse_count >> 24) & 0xFFUL);
    cmd[7] = (uint8_t)((pulse_count >> 16) & 0xFFUL);
    cmd[8] = (uint8_t)((pulse_count >> 8) & 0xFFUL);
    cmd[9] = (uint8_t)(pulse_count & 0xFFUL);
    cmd[10] = (mode == 0U) ? 0x00 : 0x01;
    cmd[11] = (sync_flag == 0U) ? 0x00 : 0x01;
    cmd[12] = 0x6B;

    HAL_UART_Transmit(&huart1, cmd, 13, 100);
}

void chassis_set_motion_config(const ChassisMotionConfig *config)
{
    if (config == NULL)
    {
        return;
    }

    g_chassis_motion_config.speed_rpm = LimitMotorRpm(config->speed_rpm);
    g_chassis_motion_config.accel = config->accel;
    g_chassis_motion_config.mode = config->mode;
    g_chassis_motion_config.sync_delay_ms = config->sync_delay_ms;
}

void motor_enable(uint16_t id, uint8_t enable_state, uint8_t sync_flag)
{
    uint8_t cmd[6];

    cmd[0] = (uint8_t)(id & 0xFFU);
    cmd[1] = 0xF3;
    cmd[2] = 0xAB;
    cmd[3] = (enable_state == 0U) ? 0x00 : 0x01;
    cmd[4] = (sync_flag == 0U) ? 0x00 : 0x01;
    cmd[5] = 0x6B;

    HAL_UART_Transmit(&huart1, cmd, 6, 100);
}

void motor_reset_current_position(uint16_t id)
{
    uint8_t cmd[4];

    cmd[0] = (uint8_t)(id & 0xFFU);
    cmd[1] = 0x0A;
    cmd[2] = 0x6D;
    cmd[3] = 0x6B;

    HAL_UART_Transmit(&huart1, cmd, 4, 100);
}

void motor_move_to_pulse(uint16_t id, uint32_t pulse_count, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode)
{
    SendPositionCommand(id, pulse_count, speed_rpm, accel, dir, mode, 0);
}

void motor_move_to_pulse_sync(uint16_t id, uint32_t pulse_count, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode)
{
    SendPositionCommand(id, pulse_count, speed_rpm, accel, dir, mode, 1);
}

void motor_rotate_fixed_angle(uint16_t id, float angle, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode)
{
    motor_move_to_pulse(id, ConvertAngleToPulse(angle), speed_rpm, accel, dir, mode);
}

void motor_rotate_fixed_angle_sync(uint16_t id, float angle, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode)
{
    motor_move_to_pulse_sync(id, ConvertAngleToPulse(angle), speed_rpm, accel, dir, mode);
}

void motor_rotate_fixed_speed(uint16_t id, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode)
{
    uint16_t real_rpm;
    uint8_t cmd[8];

    (void)mode;
    real_rpm = LimitMotorRpm(speed_rpm);

    cmd[0] = (uint8_t)(id & 0xFFU);
    cmd[1] = 0xF6;
    cmd[2] = (uint8_t)(dir & 0x01U);
    cmd[3] = (uint8_t)((real_rpm >> 8) & 0xFFU);
    cmd[4] = (uint8_t)(real_rpm & 0xFFU);
    cmd[5] = accel;
    cmd[6] = 0x00;
    cmd[7] = 0x6B;

    HAL_UART_Transmit(&huart1, cmd, 8, 100);
}

void motor_run_synchronous_motion(uint16_t id)
{
    uint8_t cmd[4];

    cmd[0] = (uint8_t)(id & 0xFFU);
    cmd[1] = 0xFF;
    cmd[2] = 0x66;
    cmd[3] = 0x6B;

    HAL_UART_Transmit(&huart1, cmd, 4, 100);
}

void chassis_prepare(void)
{
    motor_enable(CHASSIS_LEFT_FRONT_ID, 1, 0);
    HAL_Delay(2);
    motor_enable(CHASSIS_RIGHT_FRONT_ID, 1, 0);
    HAL_Delay(2);
    motor_enable(CHASSIS_LEFT_REAR_ID, 1, 0);
    HAL_Delay(2);
    motor_enable(CHASSIS_RIGHT_REAR_ID, 1, 0);
    HAL_Delay(10);

    motor_reset_current_position(CHASSIS_LEFT_FRONT_ID);
    HAL_Delay(2);
    motor_reset_current_position(CHASSIS_RIGHT_FRONT_ID);
    HAL_Delay(2);
    motor_reset_current_position(CHASSIS_LEFT_REAR_ID);
    HAL_Delay(2);
    motor_reset_current_position(CHASSIS_RIGHT_REAR_ID);
    HAL_Delay(10);
}

void chassis_move_forward(uint32_t pulse_count, uint32_t finish_wait_ms)
{
    motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_FRONT_FORWARD, g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_FRONT_FORWARD, g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_REAR_FORWARD, g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_REAR_FORWARD, g_chassis_motion_config.mode);

    HAL_Delay(g_chassis_motion_config.sync_delay_ms);
    motor_run_synchronous_motion(CHASSIS_SYNC_TRIGGER_ID);
    HAL_Delay(finish_wait_ms);
}

void chassis_move_backward(uint32_t pulse_count, uint32_t finish_wait_ms)
{
    motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_LEFT_FRONT_FORWARD), g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_RIGHT_FRONT_FORWARD), g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_LEFT_REAR_FORWARD), g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_RIGHT_REAR_FORWARD), g_chassis_motion_config.mode);

    HAL_Delay(g_chassis_motion_config.sync_delay_ms);
    motor_run_synchronous_motion(CHASSIS_SYNC_TRIGGER_ID);
    HAL_Delay(finish_wait_ms);
}

void chassis_turn_left(uint32_t pulse_count, uint32_t finish_wait_ms)
{
    motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_LEFT_FRONT_FORWARD), g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_FRONT_FORWARD, g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_LEFT_REAR_FORWARD), g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_REAR_FORWARD, g_chassis_motion_config.mode);

    HAL_Delay(g_chassis_motion_config.sync_delay_ms);
    motor_run_synchronous_motion(CHASSIS_SYNC_TRIGGER_ID);
    HAL_Delay(finish_wait_ms);
}

void chassis_turn_right(uint32_t pulse_count, uint32_t finish_wait_ms)
{
    motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_FRONT_FORWARD, g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_RIGHT_FRONT_FORWARD), g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_REAR_FORWARD, g_chassis_motion_config.mode);
    HAL_Delay(1);
    motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, GetOppositeDirection(CHASSIS_DIR_RIGHT_REAR_FORWARD), g_chassis_motion_config.mode);

    HAL_Delay(g_chassis_motion_config.sync_delay_ms);
    motor_run_synchronous_motion(CHASSIS_SYNC_TRIGGER_ID);
    HAL_Delay(finish_wait_ms);
}

void chassis_run_debug_test(uint8_t test_mode, uint32_t pulse_count, uint32_t finish_wait_ms)
{
    chassis_prepare();

    if (test_mode == 4U)
    {
        motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_FRONT_FORWARD, g_chassis_motion_config.mode);
    }
    else if (test_mode == 5U)
    {
        motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_FRONT_FORWARD, g_chassis_motion_config.mode);
    }
    else if (test_mode == 6U)
    {
        motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_REAR_FORWARD, g_chassis_motion_config.mode);
    }
    else if (test_mode == 7U)
    {
        motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_REAR_FORWARD, g_chassis_motion_config.mode);
    }
    else if (test_mode == 8U)
    {
        motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_FRONT_FORWARD, g_chassis_motion_config.mode);
        HAL_Delay(1);
        motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_REAR_FORWARD, g_chassis_motion_config.mode);
    }
    else if (test_mode == 9U)
    {
        motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_FRONT_FORWARD, g_chassis_motion_config.mode);
        HAL_Delay(1);
        motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_REAR_FORWARD, g_chassis_motion_config.mode);
    }
    else if (test_mode == 10U)
    {
        motor_move_to_pulse_sync(CHASSIS_LEFT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_FRONT_FORWARD, g_chassis_motion_config.mode);
        HAL_Delay(1);
        motor_move_to_pulse_sync(CHASSIS_RIGHT_FRONT_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_FRONT_FORWARD, g_chassis_motion_config.mode);
    }
    else
    {
        motor_move_to_pulse_sync(CHASSIS_LEFT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_LEFT_REAR_FORWARD, g_chassis_motion_config.mode);
        HAL_Delay(1);
        motor_move_to_pulse_sync(CHASSIS_RIGHT_REAR_ID, pulse_count, g_chassis_motion_config.speed_rpm, g_chassis_motion_config.accel, CHASSIS_DIR_RIGHT_REAR_FORWARD, g_chassis_motion_config.mode);
    }

    HAL_Delay(g_chassis_motion_config.sync_delay_ms);
    motor_run_synchronous_motion(CHASSIS_SYNC_TRIGGER_ID);
    HAL_Delay(finish_wait_ms);
}
