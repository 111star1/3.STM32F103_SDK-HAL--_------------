#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H
#include "stm32f1xx_hal.h"
//#include "stm32f4xx_hal.h"  // 根据实际STM32系列修改（如stm32f1xx_hal.h）
// -------------------------- 机械臂结构参数（必须按硬件修改）--------------------------
#define L1          22.0f    // 大臂长度(mm)：J1→J2
#define L2          12.0f    // 小臂长度(mm)：J2→J3
#define H           34.0f    // J2关节Z高度(mm)：固定Z坐标
// -------------------------- 关节限位参数（按机械臂物理限位修改）--------------------------
#define J1_MIN      0.0f      // J1最小角度(°)
#define J1_MAX      340.0f    // J1最大角度(°)
#define J2_MIN      -60.0f    // J2最小角度(°)（向下）
#define J2_MAX      60.0f     // J2最大角度(°)（向上）
#define J3_MIN      -90.0f      // J3最小角度(°)
#define J3_MAX      90.0f    // J3最大角度(°)
// -------------------------- 舵机硬件配置（按实际引脚/TIM通道修改）--------------------------
#define SERVO_TIM               &htim1          // 舵机控制TIM外设
#define SERVO_J1_CHANNEL        TIM_CHANNEL_1   // J1舵机TIM通道
#define SERVO_J2_CHANNEL        TIM_CHANNEL_2   // J2舵机TIM通道
#define SERVO_J3_CHANNEL        TIM_CHANNEL_3   // J3舵机TIM通道
// -------------------------- 舵机参数校准（按舵机 datasheet 修改）--------------------------
#define SERVO_MIN_PULSE         5000    // 0°对应脉冲宽度(0.1us单位)：0.5ms=5000×0.1us
#define SERVO_MAX_PULSE         25000   // 180°对应脉冲宽度：2.5ms=25000×0.1us
#define SERVO_J2_OFFSET         90.0f   // J2舵机角度偏移（机械基准与舵机0°不一致时调整）
// -------------------------- 通用常量 --------------------------
#define PI          3.1415926535f  // 圆周率
#define RAD_TO_DEG  (180.0f / PI)  // 弧度→角度
#define DEG_TO_RAD  (PI / 180.0f)  // 角度→弧度
#endif // ARM_CONFIG_H
