#ifndef STEPING_MOTOR_H
#define STEPING_MOTOR_H

#include "stm32f1xx_hal.h"

typedef struct
{
    uint16_t speed_rpm;
    uint8_t accel;
    uint8_t mode;
    uint32_t sync_delay_ms;
} ChassisMotionConfig;

/* Basic motor protocol helpers. */
void motor_enable(uint16_t id, uint8_t enable_state, uint8_t sync_flag);
void motor_reset_current_position(uint16_t id);
void motor_move_to_pulse(uint16_t id, uint32_t pulse_count, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode);
void motor_move_to_pulse_sync(uint16_t id, uint32_t pulse_count, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode);
void motor_rotate_fixed_angle(uint16_t id, float angle, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode);
void motor_rotate_fixed_angle_sync(uint16_t id, float angle, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode);
void motor_rotate_fixed_speed(uint16_t id, uint16_t speed_rpm, uint8_t accel, uint8_t dir, uint8_t mode);
void motor_run_synchronous_motion(uint16_t id);

/* Chassis helpers. */
void chassis_set_motion_config(const ChassisMotionConfig *config);
void chassis_prepare(void);
void chassis_move_forward(uint32_t pulse_count, uint32_t finish_wait_ms);
void chassis_move_backward(uint32_t pulse_count, uint32_t finish_wait_ms);
void chassis_turn_left(uint32_t pulse_count, uint32_t finish_wait_ms);
void chassis_turn_right(uint32_t pulse_count, uint32_t finish_wait_ms);
void chassis_run_debug_test(uint8_t test_mode, uint32_t pulse_count, uint32_t finish_wait_ms);

#endif
