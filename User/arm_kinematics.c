#include "arm_kinematics.h"
// -------------------------- 辅助函数：计算3D距离 --------------------------
float Calc3DDistance(Coordinate_t p1, Coordinate_t p2) {
return sqrtf( powf(p1.X-p2.X,2) + powf(p1.Y-p2.Y,2) + powf(p1.Z-p2.Z,2) );
}
// -------------------------- 正解验证实现 --------------------------
//void ForwardKinematics(JointAngle_t angle, Coordinate_t *coord) {
//float J1_rad = angle.J1 * DEG_TO_RAD;
//float J2_rad = angle.J2 * DEG_TO_RAD;
//float J3_rad = angle.J3 * DEG_TO_RAD;
//// 1. 计算J2坐标（大臂末端）
//float J2_X = L1 * cosf(J2_rad);
//float J2_Z = H + L1 * sinf(J2_rad);
//// 2. 小臂绝对角度（相对于基座X轴）
//float arm2_angle = J2_rad + J3_rad;
//// 3. 小臂位移增量
//float delta_X = L2 * cosf(arm2_angle);
//float delta_Z = L2 * sinf(arm2_angle);
//// 4. 末端坐标（J1旋转影响XY平面）
//float end_X = J2_X + delta_X;
//float end_Z = J2_Z + delta_Z;
//coord->X = end_X * cosf(J1_rad) - 0 * sinf(J1_rad);  // Y方向无偏移
//coord->Y = end_X * sinf(J1_rad) + 0 * cosf(J1_rad);
//coord->Z = end_Z;
//}

// -------------------------- 逆解核心算法实现 --------------------------
InverseStatus_t InverseKinematics(Coordinate_t target, JointAngle_t *angle) {
float l2, l1, l3;
float theta1, theta2;
float J1, J2, J3;
// Step 1: 计算J1（底盘旋转角）
J1 = atan2f(target.Y, target.X) * RAD_TO_DEG;  // 范围(-180°,180°)
//if (J1 < 0) J1 += 360.0f;  // 转换为0°~360°
// Step 2: 计算辅助参数（l1/l2/l3）
l2 = sqrtf( powf(target.X,2) + powf(target.Y,2) );  // XY平面水平距离
l1 = target.Z - H;                                  // Z轴差值
l3 = sqrtf( powf(l2,2) + powf(l1,2) );              // J2→目标点直线距离
// Step 3: 判断解的存在性（XY平面：三角形边长关系）
if (l3 > (L1 + L2) || l3 < fabsf(L1 - L2)) {
return INVERSE_NO_SOLUTION;
}
// Step 4: 判断Z轴可达性（结合J2限位）
float Z_max = H + L1 + L2;                          // 最大高度
float Z_min = H - L1*sinf(fabsf(J2_MIN)*DEG_TO_RAD) - L2;  // 最小高度
if (target.Z < Z_min || target.Z > Z_max) {
  return INVERSE_NO_SOLUTION;
  }
  // Step 5: 计算J2（大臂摆动角）
  float cos_theta1 = (powf(L1,2) + powf(l3,2) - powf(L2,2)) / (2 * L1 * l3);
  // 限制cos值范围（避免浮点误差）
  cos_theta1 = (cos_theta1 > 1.0f) ? 1.0f : (cos_theta1 < -1.0f ? -1.0f : cos_theta1);
  theta1 = acosf(cos_theta1) * RAD_TO_DEG;  // 0°~180°
  theta2 = atan2f(fabsf(l1),l2) * RAD_TO_DEG;  // l3与水平方向夹角（0°~90°）
  J2 = -theta1 - theta2+90.0f;                // 通式计算J2
  // Step 6: 计算J3（小臂摆动角）
  float cos_J3_supplement = (powf(L1,2) + powf(L2,2) - powf(l3,2)) / (2 * L1 * L2);
  cos_J3_supplement = (cos_J3_supplement > 1.0f) ? 1.0f : (cos_J3_supplement < -1.0f ? -1.0f : cos_J3_supplement);
  float J3_supplement = acosf(cos_J3_supplement) * RAD_TO_DEG;  // J3补角
  J3 = 180.0f - J3_supplement;                                  // J3实际角度
  // Step 7: 限位检查
  if (J1 < J1_MIN || J1 > J1_MAX ||
    J2 < J2_MIN || J2 > J2_MAX ||
      J3 < J3_MIN || J3 > J3_MAX) {
        return INVERSE_ANGLE_LIMIT;
        }
        // Step 8: 输出结果
        angle->J1 = J1;
        angle->J2 = J2;
        angle->J3 = J3;
        return INVERSE_SUCCESS;
}








