#ifndef ARM_KINEMATICS_H
#define ARM_KINEMATICS_H

#include "arm_config.h"
#include <math.h>
  // -------------------------- 数据结构定义 --------------------------
  // 末端坐标结构体（单位：mm）
  typedef struct {
  float X;
  float Y;
  float Z;
  } Coordinate_t;
  // 关节角度结构体（单位：°）
  typedef struct {
  float J1;
  float J2;
  float J3;
  } JointAngle_t;
  // 逆解状态枚举（返回结果）
  typedef enum {
  INVERSE_SUCCESS = 0,    // 逆解成功
  INVERSE_NO_SOLUTION,    // 无逆解（超出工作空间）
  INVERSE_ANGLE_LIMIT     // 角度超限位
  } InverseStatus_t;
  // -------------------------- 函数声明 --------------------------
  /** * @brief  三轴机械臂逆解计算（核心函数） * @param  target: 目标末端坐标 * @param  angle: 输出关节角度 * @return 逆解状态 */
 InverseStatus_t InverseKinematics(Coordinate_t target, JointAngle_t *angle);
  /** * @brief  正解验证（反推末端坐标，校验逆解正确性） * @param  angle: 关节角度 * @param  coord: 输出末端坐标 */
  void ForwardKinematics(JointAngle_t angle, Coordinate_t *coord);
  /** * @brief  计算两点间3D距离（辅助函数） * @param  p1: 点1坐标 * @param  p2: 点2坐标 * @return 距离（mm） */
  float Calc3DDistance(Coordinate_t p1, Coordinate_t p2);
  #endif // ARM_KINEMATICS_H
	
	