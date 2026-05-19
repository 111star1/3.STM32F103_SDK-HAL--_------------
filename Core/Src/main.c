/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <string.h>
#include "fashion_star_uart_servo.h"
#include "user_uart.h"
#include "steping_motor.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/*
 * ArmPose 表示机械臂的一个固定姿态。
 * 一个姿态里保存 4 个舵机目标角度：
 * angle1 对应 1 号舵机，angle2 对应 2 号舵机，依此类推。
 * 这样主流程里只需要写“去哪个姿态”，不需要每次分别写 4 个角度。
 */
typedef struct
{
  float angle1;
  float angle2;
  float angle3;
  float angle4;
} ArmPose;

/* 当前正在处理右侧植物还是左侧植物。 */
typedef enum
{
  RIGHT_PLANT = 0,
  LEFT_PLANT = 1
} PlantSide;

/*
 * 一张卡纸上 3 朵花的处理顺序。
 * 当前项目固定按“高花 -> 中花 -> 低花”的顺序处理。
 */
typedef enum
{
  HIGH_FLOWER = 0,
  MIDDLE_FLOWER = 1,
  LOW_FLOWER = 2
} FlowerLevel;

/*
 * 花朵性别最终来源。
 * 调试时通过这个枚举，可以直接判断：
 * 1. 是视觉稳定结果
 * 2. 是视觉超时后采用了最后一帧有效结果
 * 3. 还是回退到了写死表
 */
typedef enum
{
  FLOWER_SOURCE_STATIC_TABLE = 0,
  FLOWER_SOURCE_VISION_STABLE = 1,
  FLOWER_SOURCE_VISION_TIMEOUT_VALID = 2,
  FLOWER_SOURCE_VISION_TIMEOUT_EMPTY = 3,
  FLOWER_SOURCE_VISION_TIMEOUT_CONFLICT = 4
} FlowerGenderSource;

/*
 * 单帧视觉结果状态。
 * 这里只描述“这一帧看到了什么”，不负责判稳。
 */
typedef enum
{
  CAMERA_FRAME_NONE = 0,
  CAMERA_FRAME_MALE_ONLY = 1,
  CAMERA_FRAME_FEMALE_ONLY = 2,
  CAMERA_FRAME_CONFLICT = 3
} CameraFrameState;

/* 一次花朵识别后的最终决策。 */
typedef struct
{
  uint8_t gender;
  uint8_t source;
} FlowerGenderDecision;

/*
 * A 区底盘参数集中配置。
 * 现场调脉冲、速度、等待时间时只改这里。
 */
typedef struct
{
  uint16_t speed_rpm;
  uint8_t accel;
  uint8_t mode;
  uint32_t sync_delay_ms;
  uint32_t start_pulse_step;
  uint32_t move_pulse_step;
  uint32_t start_finish_wait_ms;
  uint32_t move_finish_wait_ms;
} AreaACarConfig;

/*
 * 固定看花位调试模式的刷新状态。
 * 主循环会根据这里的配置持续刷新视觉快照。
 */
typedef enum
{
  VISION_PARSE_MODE_AREA_A = 0,
  VISION_PARSE_MODE_AREA_B = 1
} VisionParseMode;

/*
 * 一次视觉识别过程的调试快照。
 * 这个结构主要给调试器看，用来记录：
 * 1. 当前识别的是哪一侧、哪一朵花
 * 2. 最终使用了什么性别、来源是什么
 * 3. 最后一帧状态是什么
 * 4. 稳定帧累计了多少
 * 5. 雄花/雌花坐标快照是多少
 * 6. 等待了多久、收了多少帧
 */
typedef struct
{
  PlantSide plant_side;
  FlowerLevel flower_level;
  uint8_t fallback_gender;
  uint8_t decided_gender;
  uint8_t decision_source;
  uint8_t last_frame_state;
  uint8_t stable_frame_count;
  uint8_t male_valid;
  uint8_t female_valid;
  uint32_t frame_count_before;
  uint32_t frame_count_after;
  uint32_t waited_ms;
  int male_x;
  int male_y;
  int female_x;
  int female_y;
} VisionDebugInfo;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FLOWER_MALE                     0
#define FLOWER_FEMALE                   1

#define AREA_A_GROUP_COUNT              3
#define FLOWER_COUNT_PER_PLANT          3

/*
 * 当前保留的 PROGRAM_MODE 说明：
 * 0  A 区完整授粉。
 *    按正式流程运行 A 区，包含底盘移动、每组植物识别、播报、授粉。
 *
 * 1  语音播报测试。
 *    依次播报雌花、雄花语音，不执行机械臂和底盘动作。
 *
 * 2  第 1 组植物授粉。
 *    只跑 A 区第 1 组植物，便于单组联调。
 *
 * 3  A 区空跑。
 *    只跑 A 区移动和流程，不执行实际授粉动作。
 *
 * 12 右侧高花看花位调试。
 * 13 右侧中花看花位调试。
 * 14 右侧低花看花位调试。
 * 15 左侧高花看花位调试。
 * 16 左侧中花看花位调试。
 * 17 左侧低花看花位调试。
 *    以上模式只执行“复位 -> 指定看花位”，用于调相机看花姿态。
 *
 * 24 第 1 组只识别不授粉。
 *    只做识别和语音播报，不执行碰花动作。
 *
 * 25 右侧高花授粉补偿计算调试。
 * 26 右侧中花授粉补偿计算调试。
 * 27 右侧低花授粉补偿计算调试。
 * 28 左侧高花授粉补偿计算调试。
 * 29 左侧中花授粉补偿计算调试。
 * 30 左侧低花授粉补偿计算调试。
 *    以上模式用于看视觉识别结果、补偿量和最终授粉角度，不做完整授粉流程。
 *
 * 31 右侧高花授粉补偿动作调试。
 * 32 右侧中花授粉补偿动作调试。
 * 33 右侧低花授粉补偿动作调试。
 * 34 左侧高花授粉补偿动作调试。
 * 35 左侧中花授粉补偿动作调试。
 * 36 左侧低花授粉补偿动作调试。
 *    以上模式用于调试看花位到授粉位的动作过程，包含补偿后的授粉动作。
 *
 * 39 B 区视觉授粉流程。
 *    运行 B 区正式流程，按视觉结果决定播报和授粉，未识别时回退写死表防卡死。
 *
 * 40 B 区正向面视觉调试。
 * 41 B 区反向面视觉调试。
 *    以上模式只停在 B 区看花位并输出识别结果，便于调视觉。
 *
 * 42 3 号舵机单独往返测试。
 * 43 2 号舵机单独往返测试。
 *    以上模式只测试单个舵机是否能正常查询、转动、回位。
 *
 * 44 3 号舵机按模式 12 路径单独测试。
 * 45 2/3 号舵机按模式 12 路径联动测试。
 * 46 按模式 12 的完整四舵机路径精简测试。
 *    以上模式用于排查模式 12 类路径里舵机联动问题。
 *
 * 47 右侧高花纯动作授粉调试。
 * 48 右侧中花纯动作授粉调试。
 * 49 右侧低花纯动作授粉调试。
 * 50 左侧高花纯动作授粉调试。
 * 51 左侧中花纯动作授粉调试。
 * 52 左侧低花纯动作授粉调试。
 *    以上模式不依赖视觉，只执行“复位 -> 看花位 -> 授粉位 -> 复位”。
 *
 * 53 右侧高花视觉补偿动作调试。
 *    先到右侧高花看花位，再读取视觉结果计算补偿授粉姿态，最后执行授粉和回位。
 *
 * 54 右侧高花先做 X 校准再视觉补偿动作调试。
 *    在模式 53 的基础上，先用底盘步进按视觉 X 坐标做校准，再执行右侧高花视觉补偿授粉。
 *
 * 57 右侧中花先做 X 校准再视觉补偿动作调试。
 *    先复位，再到右侧中花看花位做底盘 X 校准，
 *    然后读取视觉结果，计算右侧中花补偿授粉姿态，执行授粉并回位。
 *
 * 58 右侧低花先做 X 校准再视觉补偿动作调试。
 *    先复位，再到右侧低花看花位做底盘 X 校准，
 *    然后读取视觉结果，计算右侧低花补偿授粉姿态，执行授粉并回位。
 *
 * 59 B 区正向左看花位调试。
 *    只到 B 区正向左看花姿态，方便调机械臂姿态和相机画面。
 *
 * 60 B 区正向右看花位调试。
 *    只到 B 区正向右看花姿态，方便调机械臂姿态和相机画面。
 *
 * 55 底盘前进测试。
 *    只测试底盘步进前进，不执行视觉和机械臂动作。
 *
 * 56 底盘后退测试。
 *    只测试底盘步进后退，不执行视觉和机械臂动作。
 *
 * 61 B 区 3 株完整固定授粉流程。
 *    连续处理 3 株植物，每株都按“正向三朵 -> 走位 -> 反向三朵”的顺序执行，
 *    对应 B 区一株植物正反两面共 6 朵花。
 *
 * 62 C 区 9 朵花固定流程。
 *    C 区共 3 株植物，每株 3 朵花，共 9 朵。
 *    每朵花都按“复位 -> 看花 -> 识别播报 -> 必要时授粉 -> 安全回复位 -> 底盘前进”的顺序执行。
 *    第 3、6、9 朵执行完后底盘前进 20000 脉冲，其余花朵前进 4000 脉冲。
 *
 * 63 C 区单朵花调试。
 *    只执行 1 朵花的“复位 -> 看花 -> 识别播报 -> 必要时授粉 -> 安全回复位”，
 *    不执行底盘前进，方便单独调试 C 区机械臂动作和视觉识别。
 *
 * 64 C 区看花位调试。
 *    只执行“复位 -> C区看花位”，不识别、不授粉、不走底盘，
 *    方便单独调试 C 区相机画面和机械臂看花姿态。
 */
/* Added chassis path debug modes:
 * 65 = chassis forward 45000 pulses, then left turn 25000 pulses.
 * 66 = chassis forward 45000 pulses, right turn 25000 pulses,
 *      forward 65000 pulses, right turn 25000 pulses,
 *      forward 22500 pulses.
 * 67 = run full Area A, then run mode 66 route, then run full Area B.
 * 68 = run Area A chassis path, then mode 66 route, then Area B chassis path only.
 * This mode does not run vision or arm actions.
 */
#define PROGRAM_MODE                    67
/* 舵机运动速度参数。 */
#define SERVO_MOVE_SPEED                300.0f
#define SERVO_ACCEL_TIME_MS             150
#define SERVO_DECEL_TIME_MS             150
#define SERVO_MOVE_POWER_MW             1000U

/* 机械臂各动作阶段的等待时间。 */
#define ARM_RESET_WAIT_MS               1800
#define FLOWER_LOOK_WAIT_MS             1500
#define FLOWER_TOUCH_WAIT_MS            2200
#define VOICE_WAIT_MS                   800
#define PLANT_STOP_WAIT_MS              3000
#define VISION_RESULT_HOLD_MS           1200
#define SERVO4_CHANGE_WAIT_MS           800
#define BASE_SERVO_SMALL_TURN_WAIT_MS   1500
#define BASE_SERVO_MID_TURN_WAIT_MS     2500
#define BASE_SERVO_BIG_TURN_WAIT_MS     4500

/* 浮点角度比较容差，避免直接比较浮点数是否完全相等。 */
#define ARM_ANGLE_COMPARE_EPSILON       0.05f

/* 视觉等待与判稳参数。 */
#define VISION_WAIT_TIMEOUT_MS          1800
#define VISION_STABLE_FRAME_COUNT       2
#define VISION_POLL_PERIOD_MS           20
#define VISION_DEBUG_REFRESH_MS         200
#define VISION_TARGET_Y_PIXEL           150
#define VISION_Y_DEADBAND_PIXEL         3
#define VISION_TARGET_X_PIXEL           150
#define VISION_X_P_DEADBAND_PIXEL       8
#define VISION_X_P_GAIN                 20.0f
#define VISION_X_P_MIN_PULSE            100U
#define VISION_X_P_MAX_PULSE            2000U
#define VISION_X_P_TIMEOUT_MS           4000
#define VISION_X_P_POLL_PERIOD_MS       50
#define VISION_X_P_SETTLE_MS            300
#define VISION_X_P_CHASSIS_SPEED_RPM    220U
#define VISION_X_P_CHASSIS_ACCEL        8U
#define VISION_X_P_CHASSIS_MODE         0U
#define VISION_X_P_CHASSIS_SYNC_MS      1U
#define AREA_B_VISION_X_COMP_FORWARD_GAIN  -0.1f
#define AREA_B_VISION_X_COMP_REVERSE_GAIN   -0.1f
#define AREA_B_VISION_X_COMP_LIMIT         18.0f
#define AREA_B_FORWARD_LEFT_TARGET_X       140
#define AREA_B_FORWARD_CENTER_TARGET_X     140
#define AREA_B_FORWARD_RIGHT_TARGET_X      140
#define AREA_B_REVERSE_LEFT_TARGET_X       140
#define AREA_B_REVERSE_CENTER_TARGET_X     140
#define AREA_B_REVERSE_RIGHT_TARGET_X      140
#define VISION_Y_COMP_SERVO2_GAIN       0.0f
#define VISION_Y_COMP_SERVO3_GAIN       1.2f
#define VISION_Y_COMP_SERVO2_LIMIT      6.0f
#define VISION_Y_COMP_SERVO3_LIMIT      12.0f
#define POLLINATE_DEBUG_TOUCH_WAIT_MS   1200
#define POLLINATE_DEBUG_RETURN_WAIT_MS  800
#define POLLINATE_DEBUG_STAGE_WAIT_MS   1500
#define AREA_B_MOVE_PULSE_STEP          45000U
#define AREA_B_MOVE_FINISH_WAIT_MS      5000U
#define AREA_B_TOUCH_CENTER_PULSE_STEP  6500U
#define AREA_B_TOUCH_SIDE_PULSE_STEP    8000U
#define AREA_B_TOUCH_FINISH_WAIT_MS     1000U
#define AREA_C_FLOWER_MOVE_PULSE_STEP   8000U
#define AREA_C_PLANT_MOVE_PULSE_STEP    25000U
#define AREA_C_MOVE_FINISH_WAIT_MS      3000U
#define AREA_C_VISION_TARGET_X_PIXEL    140
#define AREA_C_VISION_X_DEADBAND_PIXEL  10
#define AREA_C_VISION_X_GAIN            20.0f
#define AREA_C_VISION_X_MIN_PULSE       100U
#define AREA_C_VISION_X_MAX_PULSE       2000U
#define AREA_C_VISION_X_TIMEOUT_MS      4000
#define AREA_C_VISION_X_POLL_PERIOD_MS  50
#define AREA_C_VISION_X_SETTLE_MS       300
#define AREA_C_VISION_X_CHASSIS_SPEED_RPM 220U
#define AREA_C_VISION_X_CHASSIS_ACCEL   8U
#define AREA_C_VISION_X_CHASSIS_MODE    0U
#define AREA_C_VISION_X_CHASSIS_SYNC_MS 1U
#define AREA_C_VISION_TARGET_Y_PIXEL    115
#define AREA_C_VISION_Y_DEADBAND_PIXEL  10
#define AREA_C_VISION_Y_SERVO4_GAIN     -0.6f
#define AREA_C_VISION_Y_SERVO4_LIMIT    20.0f
#define AREA_C_RESET_SERVO3_WAIT_MS     1500U
#define AREA_C_RESET_SERVO2_WAIT_MS     2000U
#define AREA_C_PULLBACK_SERVO2_WAIT_MS  2000U
#define AREA_B_VISION_DEBUG_MODE        40
#define AREA_B_VISION_DEBUG_REVERSE_MODE 41
#define CHASSIS_DEBUG_TEST_PULSE        4000U
#define CHASSIS_DEBUG_TEST_WAIT_MS      1500U
#define CHASSIS_PATH_DEBUG_FORWARD_PULSE 45000U
#define CHASSIS_PATH_DEBUG_TURN_PULSE   25000U
#define CHASSIS_PATH_DEBUG_FORWARD_WAIT_MS 5000U
#define CHASSIS_PATH_DEBUG_TURN_WAIT_MS 1500U
#define CHASSIS_MODE66_FORWARD1_PULSE   45000U
#define CHASSIS_MODE66_TURN1_PULSE      24000U
#define CHASSIS_MODE66_FORWARD2_PULSE   65000U
#define CHASSIS_MODE66_TURN2_PULSE      24000U
#define CHASSIS_MODE66_FORWARD3_PULSE   25000U
#define CHASSIS_MODE66_FORWARD1_WAIT_MS 5000U
#define CHASSIS_MODE66_TURN1_WAIT_MS    3000U
#define CHASSIS_MODE66_FORWARD2_WAIT_MS 7000U
#define CHASSIS_MODE66_TURN2_WAIT_MS    3000U
#define CHASSIS_MODE66_FORWARD3_WAIT_MS 3000U

/* 摄像头串口接收缓冲区大小。 */
#define CAMERA_PACKET_TEXT_MAX_LEN      80
#define CAMERA_DMA_RX_BUFFER_SIZE       128
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/*
 * 右侧和左侧授粉姿态。
 * reset_pose  表示开始处理该侧植物前的复位姿态。
 * high pose   表示该侧高花授粉姿态。
 * middle pose 表示该侧中花授粉姿态。
 * low pose    表示该侧低花授粉姿态。
 */
static const ArmPose right_reset_pose = {-14.0f, -185.0f, -100.0f, -85.0f};
static const ArmPose right_high_flower_pose = {-14.0f, -210.0f, -175.0f, -72.0f};
static const ArmPose right_middle_flower_pose = {-14.0f, -210.0f, -188.0f, -72.0f};
static const ArmPose right_low_flower_pose = {-14.0f, 153.0f, -205.0f, -65.0f};

static const ArmPose left_reset_pose = {173.0f, -185.0f, -100.0f, -85.0f};
static const ArmPose left_high_flower_pose = {173.0f, -210.0f, -175.0f, -72.0f};
static const ArmPose left_middle_flower_pose = {173.0f, -210.0f, -188.0f, -72.0f};
static const ArmPose left_low_flower_pose = {173.0f, 153.0f, -205.0f, -65.0f};

/*
 * 原来的统一看花姿态。
 * 当前正式流程没有直接使用这 3 个姿态，仍然保留是为了后续统一看花位调试方便。
 */

/*
 * 摄像头看花姿态。
 * 右侧识别时使用 right_camera_*。
 * 左侧识别时使用 left_camera_*。
 * 这样可以避免右侧识别时跑到左侧基座角度。
 */
//static const ArmPose right_camera_high_pose = {80.0f, 160.0f, -145.0f, 30.0f};
//static const ArmPose right_camera_middle_pose = {80.0f, 160.0f, -160.0f, 30.0f};
//static const ArmPose right_camera_low_pose = {80.0f, 160.0f, -173.0f, 30.0f};
//static const ArmPose left_camera_high_pose = {-100.0f, 160.0f, -145.0f, 30.0f};
//static const ArmPose left_camera_middle_pose = {-100.0f, 160.0f, -160.0f, 30.0f};
//static const ArmPose left_camera_low_pose = {-100.0f, 160.0f, -173.0f, 30.0f};

static const ArmPose right_camera_high_pose = {-14.0f, -200.0f, -175.0f, -55.0f};
static const ArmPose right_camera_middle_pose = {-14.0f, -195.0f, -188.0f, -55.0f};
static const ArmPose right_camera_low_pose = {-14.0f, -195.0f, -200.0f, -55.0f};
static const ArmPose left_camera_high_pose = {173.0f, -200.0f, -175.0f, -55.0f};
static const ArmPose left_camera_middle_pose = {173.0f, -195.0f, -188.0f, -55.0f};
static const ArmPose left_camera_low_pose = {173.0f, -195.0f, -200.0f, -55.0f};


/* 语音模块固定播报数据。 */
static const uint8_t voice_male_data[] = {0xFD, 0x00, 0x07, 0x01, 0x01, 0xD0, 0xDB, 0xBB, 0xA8, 0xE2};
static const uint8_t voice_female_data[] = {0xFD, 0x00, 0x07, 0x01, 0x01, 0xB4, 0xC6, 0xBB, 0xA8, 0x9B};
static const ArmPose area_b_forward_center_pollinate_pose = {-100.0f, -175.0f, -123.0f, -50.0f};
static const ArmPose area_b_forward_center_look_pose = {-100.0f, -175.0f, -123.0f, -40.0f};//
static const ArmPose area_b_forward_left_look_pose = {-135.0f, -175.0f, -123.0f, -40.0f};
static const ArmPose area_b_forward_right_look_pose = {-68.0f, -175.0f, -123.0f, -40.0f};
static const ArmPose area_b_forward_left_pollinate_pose = {-147.0f, -175.0f, -123.0f, -50.0f};
static const ArmPose area_b_forward_right_pollinate_pose = {-53.0f, -175.0f, -123.0f, -50.0f};
static const ArmPose area_b_reverse_center_pollinate_pose = {-278.0f, -175.0f, -123.0f, -50.0f};
static const ArmPose area_b_reverse_center_look_pose = {-278.0f, -175.0f, -123.0f, -40.0f};
static const ArmPose area_b_reverse_left_look_pose = {-306.0f, -175.0f, -123.0f, -40.0f};
static const ArmPose area_b_reverse_right_look_pose = {-250.0f, -175.0f, -123.0f, -40.0f};
static const ArmPose area_b_reverse_left_pollinate_pose = {-310.0f, -175.0f, -123.0f, -50.0f};
static const ArmPose area_b_reverse_right_pollinate_pose = {-233.0f, -175.0f, -123.0f, -50.0f};
static const ArmPose area_b_travel_pose = {-100.0f, -139.0f, 143.0f, -31.0f};
static const uint8_t area_b_forward_gender_order[3] = {FLOWER_MALE, FLOWER_MALE, FLOWER_FEMALE};
static const uint8_t area_b_reverse_gender_order[3] = {FLOWER_MALE, FLOWER_FEMALE, FLOWER_MALE};
static const uint8_t area_c_gender_order[9] =
{
  FLOWER_MALE, FLOWER_MALE, FLOWER_FEMALE,
  FLOWER_MALE, FLOWER_FEMALE, FLOWER_MALE,
  FLOWER_FEMALE, FLOWER_FEMALE, FLOWER_MALE
};
static const ArmPose area_c_reset_pose ={-15.0f, -184.0f, -93.0f, -105.0f};
static const ArmPose area_c_look_pose ={-15.0f, -140.0f, -40.0f, -140.0f};
static const ArmPose area_c_pollinate_pose = {-15.0f, -100.0f, -94.0f, -191.0f};
static const ArmPose area_c_pullback_pose = {-15.0f, -184.0f, -235.0f, -105.0f};

/*
 * A 区固定花朵性别表。
 * 每 6 个数据表示一组位置，顺序固定为：
 * 右高，右中，右低，左高，左中，左低
 * 0 表示雄花，1 表示雌花。
 */
static const uint8_t area_a_flower_gender[18] =
{
  0, 0, 1,  0, 1, 0,
  0, 1, 0,  1, 0, 1,
  1, 0, 1,  0, 1, 1
};

/*
 * 记录机械臂当前状态。
 * 用于减少重复发角度命令，并给大角度动作补足等待时间。
 */
static uint8_t arm_pose_initialized = 0;
static float current_servo1_angle = 80.0f;
static float current_servo2_angle = 175.0f;
static float current_servo3_angle = -100.0f;
static float current_servo4_angle = 0.0f;

/*
 * 串口 3 摄像头接收变量。
 * 视觉发来的数据格式约定为：
 * $雄花x,雄花y,雌花x,雌花y,-1,-1,-1,-1#
 * 主循环会把一帧完整文本解析到下面 4 个核心坐标变量里。
 */
static volatile uint8_t camera_packet_started = 0;
static volatile uint8_t camera_packet_ready = 0;
static volatile uint8_t camera_packet_index = 0;
static volatile uint8_t camera_frame_sequence = 0;
static uint16_t camera_dma_last_pos = 0;
volatile uint32_t camera_packet_count = 0;
static uint8_t camera_dma_rx_buffer[CAMERA_DMA_RX_BUFFER_SIZE];
static char camera_packet_buffer[CAMERA_PACKET_TEXT_MAX_LEN];
char camera_packet_text[CAMERA_PACKET_TEXT_MAX_LEN];
volatile int camera_male_x = -1;
volatile int camera_male_y = -1;
volatile int camera_female_x = -1;
volatile int camera_female_y = -1;
volatile int camera_yaw_cdeg = -32768;
volatile uint8_t g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;

/* A 区底盘统一配置。 */
static const AreaACarConfig area_a_car_config =
{
  300U,
  8U,
  0U,
  1U,
  55000U,
  45000U,
  6000U,
  5000U
};

/* 固定看花位调试模式的刷新状态。 */
static struct
{
  uint8_t enabled;
  PlantSide plant_side;
  FlowerLevel flower_level;
  uint32_t refresh_period_ms;
  uint32_t last_refresh_tick;
} pollinate_debug_stream_state = {0U, RIGHT_PLANT, HIGH_FLOWER, VISION_DEBUG_REFRESH_MS, 0U};

/*
 * 以下全局变量专门给调试器观察视觉识别过程。
 * 调试时最常看的是：
 * g_vision_last_decided_gender
 * g_vision_last_decision_source
 * g_vision_last_frame_state
 * g_vision_last_male_x / g_vision_last_female_x 等坐标
 */
volatile uint8_t g_vision_last_frame_state = CAMERA_FRAME_NONE;
volatile uint8_t g_vision_last_decided_gender = FLOWER_MALE;
volatile uint8_t g_vision_last_decision_source = FLOWER_SOURCE_STATIC_TABLE;
volatile uint8_t g_vision_last_stable_frame_count = 0;
volatile uint8_t g_vision_last_male_valid = 0;
volatile uint8_t g_vision_last_female_valid = 0;
volatile uint8_t g_vision_last_plant_side = RIGHT_PLANT;
volatile uint8_t g_vision_last_flower_level = HIGH_FLOWER;
volatile uint32_t g_vision_last_waited_ms = 0;
volatile uint32_t g_vision_last_frame_count_before = 0;
volatile uint32_t g_vision_last_frame_count_after = 0;
volatile int g_vision_last_male_x = -1;
volatile int g_vision_last_male_y = -1;
volatile int g_vision_last_female_x = -1;
volatile int g_vision_last_female_y = -1;
volatile int g_vision_last_yaw_cdeg = -32768;
volatile int g_pollinate_target_y = -1;
volatile int g_pollinate_y_error = 0;
volatile float g_pollinate_comp_angle2 = 0.0f;
volatile float g_pollinate_comp_angle3 = 0.0f;
volatile float g_pollinate_final_angle2 = 0.0f;
volatile float g_pollinate_final_angle3 = 0.0f;
volatile int g_x_pid_target_x = VISION_TARGET_X_PIXEL;
volatile int g_x_pid_current_x = -1;
volatile int g_x_pid_error = 0;
volatile float g_x_pid_output = 0.0f;
volatile int g_x_pid_output_pulse = 0;
volatile int g_x_pid_total_pulse = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float GetAbsoluteFloat(float value);
static int GetAbsoluteInt(int value);
static uint8_t IsFloatDifferent(float value_a, float value_b, float epsilon);
static float NormalizeServoTargetNearCurrent(float current_angle, float target_angle);
static uint8_t ShouldDelayServo4ForAreaBReverseEntry(const ArmPose *target_pose);
static uint8_t ShouldUseAreaBReverseSafeTurnPose(const ArmPose *target_pose);
static uint8_t IsAreaBPose(const ArmPose *target_pose);
static uint8_t IsResetPose(const ArmPose *target_pose);
static uint8_t ShouldUseAreaARetractSafeOrder(const ArmPose *target_pose);
static void MoveArmToPose(const ArmPose *target_pose, uint32_t extra_wait_ms);
static void MoveArmToPollinatePose(const ArmPose *target_pose, uint32_t extra_wait_ms);
static void ServiceBackgroundTasks(void);
static void DelayWithBackground(uint32_t wait_ms);
static void PlayVoiceMessage(const uint8_t *voice_data, uint16_t voice_length);
static const ArmPose* GetLookPose(PlantSide plant_side, FlowerLevel flower_level);
static const ArmPose* GetPollinatePose(PlantSide plant_side, FlowerLevel flower_level);
static uint8_t GetFlowerGender(uint8_t group_index, PlantSide plant_side, FlowerLevel flower_level);
static void StartCameraUartReceive(void);
static void CameraUart_ProcessReceivedBytes(const uint8_t *data_buffer, uint16_t data_length);
static void CameraUart_RxByteHandler(uint8_t rx_byte);
void CameraUart_IdleHandler(void);
static void ParseCameraPacketTextIfReady(void);
static void ParseCameraPacket(char *packet_text);
static uint8_t IsCameraCoordinateValid(int x, int y);
static uint8_t GetCameraFrameStateSnapshot(int male_x, int male_y, int female_x, int female_y);
static void FillVisionDebugInfo(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender, VisionDebugInfo *debug_info);
static FlowerGenderDecision DecideFlowerGenderWithVision(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender, VisionDebugInfo *debug_info);
static void UpdateVisionDebugGlobals(const VisionDebugInfo *debug_info);
static void StartPollinateCompDebugStream(PlantSide plant_side, FlowerLevel flower_level);
static void RefreshPollinateCompDebugStream(void);
static void RunPollinateCompDebugPose(PlantSide plant_side, FlowerLevel flower_level);
static void RunPollinateCompMoveDebugPose(PlantSide plant_side, FlowerLevel flower_level);
static void MoveServo23DirectForDebug(const ArmPose *target_pose, uint32_t wait_ms);
static void MoveCarToFirstPlant(void);
static void MoveCarToNextGroup(void);
static ArmPose BuildCompensatedPollinatePose(PlantSide plant_side, FlowerLevel flower_level, const VisionDebugInfo *debug_info);
static ArmPose BuildAreaBCompensatedPollinatePose(const ArmPose *base_pose, const VisionDebugInfo *debug_info, uint8_t reverse_touch_direction);
static ArmPose BuildAreaCCompensatedPollinatePose(const ArmPose *base_pose, const VisionDebugInfo *debug_info);
static FlowerGenderDecision DecideFlowerGenderWithVisionAreaB(uint8_t fallback_gender, VisionDebugInfo *debug_info);
static void RunAreaBVisionDebug(uint8_t reverse_side);
static void PollinateOneFlower(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender);
static void RecognizeOneFlower(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender);
static void PollinateOnePlant(uint8_t group_index, PlantSide plant_side);
static void RunVisionRecognitionTestForFirstGroup(void);
static void RunAreaAPollination(void);
static void RunAreaBFixedPollination(void);
static void RunAreaBThreePlantFixedPollination(void);
static void MoveArmToAreaCPullbackPose(void);
static void MoveArmToAreaCResetPose(void);
static void MoveArmToAreaCResetPoseFromLookPose(void);
static void CorrectXBeforeAreaCLookPose(void);
static void RunAreaCFixedPollination(void);
static void RunAreaCSingleFlowerDebug(void);
static void RunAreaCLookPoseDebug(void);
static void RunAreaATravelTest(void);
static void RunChassisStepDebugTest(uint8_t move_forward);
static void RunChassisForwardThenLeftTurnTest(void);
static void RunChassisRouteDebugMode66(void);
static void RunAreaAThenMode66ThenAreaB(void);
static void RunAreaAThenMode66ThenAreaBChassisOnly(void);
static void RunServo2SingleTest(void);
static void RunServo3SingleTest(void);
static void RunServo3Mode12PathTest(void);
static void RunServo23Mode12PathTest(void);
static void RunFullMode12PathTest(void);
static void RunProgramByMode(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 计算浮点数绝对值，避免额外引入数学库。 */
static float GetAbsoluteFloat(float value)
{
  if (value < 0.0f)
  {
    return -value;
  }

  return value;
}

static int GetAbsoluteInt(int value)
{
  if (value < 0)
  {
    return -value;
  }

  return value;
}

static float ClampFloatValue(float value, float min_value, float max_value)
{
  if (value < min_value)
  {
    return min_value;
  }

  if (value > max_value)
  {
    return max_value;
  }

  return value;
}

/* 比较两个角度是否真的不同，避免直接比较浮点数相等。 */
static uint8_t IsFloatDifferent(float value_a, float value_b, float epsilon)
{
  if (GetAbsoluteFloat(value_a - value_b) > epsilon)
  {
    return 1U;
  }

  return 0U;
}

static float NormalizeServoTargetNearCurrent(float current_angle, float target_angle)
{
  float normalized_angle;

  normalized_angle = target_angle;

  while ((normalized_angle - current_angle) > 180.0f)
  {
    normalized_angle -= 360.0f;
  }

  while ((normalized_angle - current_angle) < -180.0f)
  {
    normalized_angle += 360.0f;
  }

  return normalized_angle;
}

static uint8_t ShouldDelayServo4ForAreaBReverseEntry(const ArmPose *target_pose)
{
  if (arm_pose_initialized == 0U)
  {
    return 0U;
  }

  if (target_pose != &area_b_reverse_center_pollinate_pose &&
      target_pose != &area_b_reverse_center_look_pose &&
      target_pose != &area_b_reverse_left_look_pose &&
      target_pose != &area_b_reverse_right_look_pose &&
      target_pose != &area_b_reverse_left_pollinate_pose &&
      target_pose != &area_b_reverse_right_pollinate_pose)
  {
    return 0U;
  }

  if (IsFloatDifferent(current_servo1_angle, area_b_travel_pose.angle1, ARM_ANGLE_COMPARE_EPSILON) == 0U &&
      IsFloatDifferent(current_servo2_angle, area_b_travel_pose.angle2, ARM_ANGLE_COMPARE_EPSILON) == 0U &&
      IsFloatDifferent(current_servo3_angle, area_b_travel_pose.angle3, ARM_ANGLE_COMPARE_EPSILON) == 0U)
  {
    return 1U;
  }

  return 0U;
}

static uint8_t ShouldUseAreaBReverseSafeTurnPose(const ArmPose *target_pose)
{
  if (arm_pose_initialized == 0U)
  {
    return 0U;
  }

  if (target_pose != &area_b_reverse_center_look_pose &&
      target_pose != &area_b_reverse_center_pollinate_pose &&
      target_pose != &area_b_reverse_left_look_pose &&
      target_pose != &area_b_reverse_left_pollinate_pose &&
      target_pose != &area_b_reverse_right_look_pose &&
      target_pose != &area_b_reverse_right_pollinate_pose)
  {
    return 0U;
  }

  if (IsFloatDifferent(current_servo1_angle, area_b_travel_pose.angle1, ARM_ANGLE_COMPARE_EPSILON) != 0U)
  {
    return 0U;
  }

  return 1U;
}

static uint8_t IsAreaBPose(const ArmPose *target_pose)
{
  if (target_pose == &area_b_forward_center_pollinate_pose ||
      target_pose == &area_b_forward_center_look_pose ||
      target_pose == &area_b_forward_left_look_pose ||
      target_pose == &area_b_forward_right_look_pose ||
      target_pose == &area_b_forward_left_pollinate_pose ||
      target_pose == &area_b_forward_right_pollinate_pose ||
      target_pose == &area_b_reverse_center_pollinate_pose ||
      target_pose == &area_b_reverse_center_look_pose ||
      target_pose == &area_b_reverse_left_look_pose ||
      target_pose == &area_b_reverse_right_look_pose ||
      target_pose == &area_b_reverse_left_pollinate_pose ||
      target_pose == &area_b_reverse_right_pollinate_pose ||
      target_pose == &area_b_travel_pose)
  {
    return 1U;
  }

  return 0U;
}

static uint8_t IsResetPose(const ArmPose *target_pose)
{
  if (target_pose == &right_reset_pose || target_pose == &left_reset_pose)
  {
    return 1U;
  }

  return 0U;
}

static uint8_t ShouldUseAreaARetractSafeOrder(const ArmPose *target_pose)
{
  if (arm_pose_initialized == 0U)
  {
    return 0U;
  }

  if (IsAreaBPose(target_pose) != 0U)
  {
    return 0U;
  }

  if (target_pose == &right_high_flower_pose ||
      target_pose == &right_middle_flower_pose ||
      target_pose == &right_low_flower_pose ||
      target_pose == &left_high_flower_pose ||
      target_pose == &left_middle_flower_pose ||
      target_pose == &left_low_flower_pose)
  {
    return 0U;
  }

  if (IsFloatDifferent(current_servo4_angle, right_high_flower_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) == 0U ||
      IsFloatDifferent(current_servo4_angle, right_middle_flower_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) == 0U ||
      IsFloatDifferent(current_servo4_angle, right_low_flower_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) == 0U ||
      IsFloatDifferent(current_servo4_angle, left_high_flower_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) == 0U ||
      IsFloatDifferent(current_servo4_angle, left_middle_flower_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) == 0U ||
      IsFloatDifferent(current_servo4_angle, left_low_flower_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) == 0U)
  {
    return 1U;
  }

  return 0U;
}

/*
 * 后台任务服务函数。
 * 目前主要负责在各种等待过程中持续解析视觉串口数据，
 * 防止主流程在 HAL_Delay 期间错过新帧。
 */
static void ServiceBackgroundTasks(void)
{
  ParseCameraPacketTextIfReady();
}

/*
 * 带后台任务处理的延时函数。
 * 和直接 HAL_Delay 不同，这里会在等待期间持续处理视觉串口数据。
 */
static void DelayWithBackground(uint32_t wait_ms)
{
  uint32_t start_tick;

  if (wait_ms == 0U)
  {
    ServiceBackgroundTasks();
    return;
  }

  start_tick = HAL_GetTick();
  while ((HAL_GetTick() - start_tick) < wait_ms)
  {
    ServiceBackgroundTasks();
    HAL_Delay(1);
  }
}

/*
 * 机械臂移动到一个固定姿态。
 * 这里做了 3 个现场优化：
 * 1. 1 号舵机大角度转动时，先单独转，并增加等待时间
 * 2. 4 号舵机只在角度变化时发送命令
 * 3. 2 号和 3 号舵机最后一起动，减少同时动作数量
 */
static void MoveArmToPose(const ArmPose *target_pose, uint32_t extra_wait_ms)
{
  float base_angle_change;
  uint32_t base_wait_ms;
  ArmPose safe_turn_pose;
  float servo1_target;
  float servo2_target;
  float servo3_target;
  float servo4_target;
  uint8_t delay_servo4;
  uint8_t use_area_a_retract_safe_order;

  if ((arm_pose_initialized == 0U) || (IsFloatDifferent(current_servo1_angle, target_pose->angle1, ARM_ANGLE_COMPARE_EPSILON) != 0U))
  {
    if (arm_pose_initialized != 0U)
    {
      base_angle_change = GetAbsoluteFloat(target_pose->angle1 - current_servo1_angle);

      if ((base_angle_change >= 80.0f) &&
          ((ShouldUseAreaBReverseSafeTurnPose(target_pose) != 0U) || (IsResetPose(target_pose) != 0U)))
      {
        if (ShouldUseAreaBReverseSafeTurnPose(target_pose) != 0U)
        {
          safe_turn_pose = area_b_travel_pose;
          safe_turn_pose.angle2 = target_pose->angle2;
          safe_turn_pose.angle3 = target_pose->angle3;
          safe_turn_pose.angle4 = target_pose->angle4;
        }
        else if (current_servo1_angle >= 0.0f)
        {
          safe_turn_pose = right_reset_pose;
        }
        else
        {
          safe_turn_pose = left_reset_pose;
        }

        safe_turn_pose.angle1 = current_servo1_angle;

        if (IsFloatDifferent(current_servo4_angle, safe_turn_pose.angle4, ARM_ANGLE_COMPARE_EPSILON) != 0U)
        {
          servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, safe_turn_pose.angle4);
          FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
          DelayWithBackground(SERVO4_CHANGE_WAIT_MS);
          current_servo4_angle = servo4_target;
        }

        servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, safe_turn_pose.angle2);
        servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, safe_turn_pose.angle3);
        if (ShouldUseAreaBReverseSafeTurnPose(target_pose) != 0U)
        {
          FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
          DelayWithBackground(150U);
          FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
        }
        else
        {
          FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
          DelayWithBackground(150U);
          FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
        }
        current_servo2_angle = servo2_target;
        current_servo3_angle = servo3_target;
        DelayWithBackground(ARM_RESET_WAIT_MS);
      }
    }

    if (arm_pose_initialized == 0U)
    {
      servo1_target = target_pose->angle1;
    }
    else
    {
      servo1_target = NormalizeServoTargetNearCurrent(current_servo1_angle, target_pose->angle1);
    }
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 1, servo1_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);

    if (arm_pose_initialized == 0)
    {
      base_wait_ms = BASE_SERVO_MID_TURN_WAIT_MS;
    }
    else
    {
      base_angle_change = GetAbsoluteFloat(servo1_target - current_servo1_angle);

      if (base_angle_change >= 170.0f)
      {
        base_wait_ms = BASE_SERVO_BIG_TURN_WAIT_MS;
      }
      else if (base_angle_change >= 80.0f)
      {
        base_wait_ms = BASE_SERVO_MID_TURN_WAIT_MS;
      }
      else
      {
        base_wait_ms = BASE_SERVO_SMALL_TURN_WAIT_MS;
      }
    }

    DelayWithBackground(base_wait_ms);
    current_servo1_angle = servo1_target;
  }

  delay_servo4 = ShouldDelayServo4ForAreaBReverseEntry(target_pose);
  use_area_a_retract_safe_order = ShouldUseAreaARetractSafeOrder(target_pose);

  if ((delay_servo4 == 0U) &&
      (use_area_a_retract_safe_order == 0U) &&
      ((arm_pose_initialized == 0U) || (IsFloatDifferent(current_servo4_angle, target_pose->angle4, ARM_ANGLE_COMPARE_EPSILON) != 0U)))
  {
    if (arm_pose_initialized == 0U)
    {
      servo4_target = target_pose->angle4;
    }
    else
    {
      servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, target_pose->angle4);
    }
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(SERVO4_CHANGE_WAIT_MS);
    current_servo4_angle = servo4_target;
  }

  if (arm_pose_initialized == 0U)
  {
    float queried_servo3_angle;

    servo2_target = target_pose->angle2;
    if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 3, &queried_servo3_angle) == FSUS_STATUS_SUCCESS)
    {
      current_servo3_angle = queried_servo3_angle;
    }
    servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, target_pose->angle3);
  }
  else
  {
    servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, target_pose->angle2);
    servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, target_pose->angle3);
  }
  if (delay_servo4 != 0U)
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(150U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  }
  else if (IsAreaBPose(target_pose) != 0U)
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(120U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  }
  else if (use_area_a_retract_safe_order != 0U)
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(150U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  }
  else
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(120U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  }
  current_servo2_angle = servo2_target;
  current_servo3_angle = servo3_target;

  if (((delay_servo4 != 0U) || (use_area_a_retract_safe_order != 0U)) &&
      (IsFloatDifferent(current_servo4_angle, target_pose->angle4, ARM_ANGLE_COMPARE_EPSILON) != 0U))
  {
    servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, target_pose->angle4);
    DelayWithBackground(300U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(SERVO4_CHANGE_WAIT_MS);
    current_servo4_angle = servo4_target;
  }

  DelayWithBackground(extra_wait_ms);
  arm_pose_initialized = 1;
}

static void MoveArmToPollinatePose(const ArmPose *target_pose, uint32_t extra_wait_ms)
{
  float base_angle_change;
  uint32_t base_wait_ms;
  float servo1_target;
  float servo2_target;
  float servo3_target;
  float servo4_target;

  if ((arm_pose_initialized == 0U) || (IsFloatDifferent(current_servo1_angle, target_pose->angle1, ARM_ANGLE_COMPARE_EPSILON) != 0U))
  {
    if (arm_pose_initialized == 0U)
    {
      servo1_target = target_pose->angle1;
    }
    else
    {
      servo1_target = NormalizeServoTargetNearCurrent(current_servo1_angle, target_pose->angle1);
    }
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 1, servo1_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);

    if (arm_pose_initialized == 0)
    {
      base_wait_ms = BASE_SERVO_MID_TURN_WAIT_MS;
    }
    else
    {
      base_angle_change = GetAbsoluteFloat(servo1_target - current_servo1_angle);

      if (base_angle_change >= 170.0f)
      {
        base_wait_ms = BASE_SERVO_BIG_TURN_WAIT_MS;
      }
      else if (base_angle_change >= 80.0f)
      {
        base_wait_ms = BASE_SERVO_MID_TURN_WAIT_MS;
      }
      else
      {
        base_wait_ms = BASE_SERVO_SMALL_TURN_WAIT_MS;
      }
    }

    DelayWithBackground(base_wait_ms);
    current_servo1_angle = servo1_target;
  }

  if ((arm_pose_initialized == 0U) || (IsFloatDifferent(current_servo4_angle, target_pose->angle4, ARM_ANGLE_COMPARE_EPSILON) != 0U))
  {
    if (arm_pose_initialized == 0U)
    {
      servo4_target = target_pose->angle4;
    }
    else
    {
      servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, target_pose->angle4);
    }
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(SERVO4_CHANGE_WAIT_MS);
    current_servo4_angle = servo4_target;
  }

  if (arm_pose_initialized == 0U)
  {
    float queried_servo3_angle;

    if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 3, &queried_servo3_angle) == FSUS_STATUS_SUCCESS)
    {
      current_servo3_angle = queried_servo3_angle;
    }
    servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, target_pose->angle3);
    servo2_target = target_pose->angle2;
  }
  else
  {
    servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, target_pose->angle3);
    servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, target_pose->angle2);
  }
  if (IsAreaBPose(target_pose) != 0U)
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(120U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  }
  else
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(120U);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  }
  current_servo3_angle = servo3_target;
  current_servo2_angle = servo2_target;

  DelayWithBackground(extra_wait_ms);
  arm_pose_initialized = 1;
}

/* 语音模块只占用 USART3 的 TX，当前项目里用它发播报指令。 */
static void MoveServo23DirectForDebug(const ArmPose *target_pose, uint32_t wait_ms)
{
  float queried_servo2_angle;
  float queried_servo3_angle;
  float servo2_target;
  float servo3_target;

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 3, &queried_servo3_angle) == FSUS_STATUS_SUCCESS)
  {
    current_servo3_angle = queried_servo3_angle;
  }

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 2, &queried_servo2_angle) == FSUS_STATUS_SUCCESS)
  {
    current_servo2_angle = queried_servo2_angle;
  }

  servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, target_pose->angle3);
  servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, target_pose->angle2);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(150U);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);

  current_servo3_angle = servo3_target;
  current_servo2_angle = servo2_target;
  DelayWithBackground(wait_ms);
}

static void PlayVoiceMessage(const uint8_t *voice_data, uint16_t voice_length)
{
  HAL_UART_Transmit(&huart3, (uint8_t *)voice_data, voice_length, 100);
  DelayWithBackground(VOICE_WAIT_MS);
}

/* 根据左右侧和高/中/低，返回对应的看花姿态。 */
static const ArmPose* GetLookPose(PlantSide plant_side, FlowerLevel flower_level)
{
  if (plant_side == RIGHT_PLANT)
  {
    if (flower_level == HIGH_FLOWER)
    {
      return &right_camera_high_pose;
    }

    if (flower_level == MIDDLE_FLOWER)
    {
      return &right_camera_middle_pose;
    }

    return &right_camera_low_pose;
  }

  if (flower_level == HIGH_FLOWER)
  {
    return &left_camera_high_pose;
  }

  if (flower_level == MIDDLE_FLOWER)
  {
    return &left_camera_middle_pose;
  }

  return &left_camera_low_pose;
}

/* 根据左右侧和高/中/低，返回对应的授粉姿态。 */
static const ArmPose* GetPollinatePose(PlantSide plant_side, FlowerLevel flower_level)
{
  if (plant_side == RIGHT_PLANT)
  {
    if (flower_level == HIGH_FLOWER)
    {
      return &right_high_flower_pose;
    }

    if (flower_level == MIDDLE_FLOWER)
    {
      return &right_middle_flower_pose;
    }

    return &right_low_flower_pose;
  }

  if (flower_level == HIGH_FLOWER)
  {
    return &left_high_flower_pose;
  }

  if (flower_level == MIDDLE_FLOWER)
  {
    return &left_middle_flower_pose;
  }

  return &left_low_flower_pose;
}

static ArmPose BuildCompensatedPollinatePose(PlantSide plant_side, FlowerLevel flower_level, const VisionDebugInfo *debug_info)
{
  ArmPose pose;
  const ArmPose *base_pose;

  base_pose = GetPollinatePose(plant_side, flower_level);
  pose = *base_pose;

  g_pollinate_target_y = -1;
  g_pollinate_y_error = 0;
  g_pollinate_comp_angle2 = 0.0f;
  g_pollinate_comp_angle3 = 0.0f;
  g_pollinate_final_angle2 = pose.angle2;
  g_pollinate_final_angle3 = pose.angle3;

  return pose;
}

static ArmPose BuildAreaBCompensatedPollinatePose(const ArmPose *base_pose, const VisionDebugInfo *debug_info, uint8_t reverse_touch_direction)
{
  ArmPose pose;
  int target_x;
  int expected_x;
  int x_error;
  float comp_angle1;

  pose = *base_pose;

  if (debug_info == NULL)
  {
    return pose;
  }

  if (debug_info->female_valid != 0U)
  {
    target_x = debug_info->female_x;
  }
  else if (debug_info->male_valid != 0U)
  {
    target_x = debug_info->male_x;
  }
  else
  {
    return pose;
  }

  if (reverse_touch_direction == 0U)
  {
    if (base_pose == &area_b_forward_left_pollinate_pose)
    {
      expected_x = AREA_B_FORWARD_LEFT_TARGET_X;
    }
    else if (base_pose == &area_b_forward_right_pollinate_pose)
    {
      expected_x = AREA_B_FORWARD_RIGHT_TARGET_X;
    }
    else
    {
      expected_x = AREA_B_FORWARD_CENTER_TARGET_X;
    }
  }
  else
  {
    if (base_pose == &area_b_reverse_left_pollinate_pose)
    {
      expected_x = AREA_B_REVERSE_LEFT_TARGET_X;
    }
    else if (base_pose == &area_b_reverse_right_pollinate_pose)
    {
      expected_x = AREA_B_REVERSE_RIGHT_TARGET_X;
    }
    else
    {
      expected_x = AREA_B_REVERSE_CENTER_TARGET_X;
    }
  }

  x_error = target_x - expected_x;
  if (GetAbsoluteInt(x_error) <= VISION_X_P_DEADBAND_PIXEL)
  {
    return pose;
  }

  if (reverse_touch_direction == 0U)
  {
    comp_angle1 = (float)x_error * AREA_B_VISION_X_COMP_FORWARD_GAIN;
  }
  else
  {
    comp_angle1 = (float)x_error * AREA_B_VISION_X_COMP_REVERSE_GAIN;
  }

  comp_angle1 = ClampFloatValue(comp_angle1,
                                -AREA_B_VISION_X_COMP_LIMIT,
                                AREA_B_VISION_X_COMP_LIMIT);
  pose.angle1 += comp_angle1;
  return pose;
}

static ArmPose BuildAreaCCompensatedPollinatePose(const ArmPose *base_pose, const VisionDebugInfo *debug_info)
{
  ArmPose pose;
  int target_y;
  int y_error;
  float comp_angle4;

  pose = *base_pose;

  g_pollinate_target_y = -1;
  g_pollinate_y_error = 0;
  g_pollinate_comp_angle2 = 0.0f;
  g_pollinate_comp_angle3 = 0.0f;
  g_pollinate_final_angle2 = pose.angle2;
  g_pollinate_final_angle3 = pose.angle3;

  if (debug_info == NULL)
  {
    return pose;
  }

  if (debug_info->female_valid != 0U)
  {
    target_y = debug_info->female_y;
  }
  else if (debug_info->male_valid != 0U)
  {
    target_y = debug_info->male_y;
  }
  else
  {
    return pose;
  }

  y_error = target_y - AREA_C_VISION_TARGET_Y_PIXEL;
  g_pollinate_target_y = target_y;
  g_pollinate_y_error = y_error;

  if (GetAbsoluteInt(y_error) <= AREA_C_VISION_Y_DEADBAND_PIXEL)
  {
    return pose;
  }

  comp_angle4 = (float)y_error * AREA_C_VISION_Y_SERVO4_GAIN;
  comp_angle4 = ClampFloatValue(comp_angle4,
                                -AREA_C_VISION_Y_SERVO4_LIMIT,
                                AREA_C_VISION_Y_SERVO4_LIMIT);
  pose.angle4 += comp_angle4;
  return pose;
}

static FlowerGenderDecision DecideFlowerGenderWithVisionAreaB(uint8_t fallback_gender, VisionDebugInfo *debug_info)
{
  FlowerGenderDecision decision;
  uint32_t start_tick;
  uint8_t last_sequence;
  uint8_t last_frame_state;
  uint8_t stable_frame_count;

  decision.gender = fallback_gender;
  decision.source = FLOWER_SOURCE_STATIC_TABLE;
  FillVisionDebugInfo(RIGHT_PLANT, HIGH_FLOWER, fallback_gender, debug_info);

  start_tick = HAL_GetTick();
  last_sequence = camera_frame_sequence;
  last_frame_state = CAMERA_FRAME_NONE;
  stable_frame_count = 0U;

  while ((HAL_GetTick() - start_tick) < VISION_WAIT_TIMEOUT_MS)
  {
    uint8_t current_sequence;
    uint8_t current_state;
    int male_x_snapshot;
    int male_y_snapshot;
    int female_x_snapshot;
    int female_y_snapshot;

    ServiceBackgroundTasks();
    current_sequence = camera_frame_sequence;

    if (current_sequence != last_sequence)
    {
      male_x_snapshot = camera_male_x;
      male_y_snapshot = camera_male_y;
      female_x_snapshot = camera_female_x;
      female_y_snapshot = camera_female_y;
      current_state = GetCameraFrameStateSnapshot(male_x_snapshot, male_y_snapshot, female_x_snapshot, female_y_snapshot);

      if ((current_state == CAMERA_FRAME_MALE_ONLY) || (current_state == CAMERA_FRAME_FEMALE_ONLY))
      {
        stable_frame_count = (current_state == last_frame_state) ? (uint8_t)(stable_frame_count + 1U) : 1U;
      }
      else
      {
        stable_frame_count = 0U;
      }

      last_sequence = current_sequence;
      last_frame_state = current_state;

      if (debug_info != NULL)
      {
        debug_info->last_frame_state = current_state;
        debug_info->stable_frame_count = stable_frame_count;
        debug_info->male_valid = IsCameraCoordinateValid(male_x_snapshot, male_y_snapshot);
        debug_info->female_valid = IsCameraCoordinateValid(female_x_snapshot, female_y_snapshot);
        debug_info->male_x = male_x_snapshot;
        debug_info->male_y = male_y_snapshot;
        debug_info->female_x = female_x_snapshot;
        debug_info->female_y = female_y_snapshot;
        debug_info->frame_count_after = camera_packet_count;
      }

      if (((current_state == CAMERA_FRAME_MALE_ONLY) || (current_state == CAMERA_FRAME_FEMALE_ONLY)) &&
          (stable_frame_count >= VISION_STABLE_FRAME_COUNT))
      {
        decision.gender = (current_state == CAMERA_FRAME_FEMALE_ONLY) ? FLOWER_FEMALE : FLOWER_MALE;
        decision.source = FLOWER_SOURCE_VISION_STABLE;

        if (debug_info != NULL)
        {
          debug_info->decided_gender = decision.gender;
          debug_info->decision_source = decision.source;
          debug_info->waited_ms = HAL_GetTick() - start_tick;
        }

        return decision;
      }
    }

    DelayWithBackground(VISION_POLL_PERIOD_MS);
  }

  if ((debug_info != NULL) && (debug_info->last_frame_state == CAMERA_FRAME_FEMALE_ONLY))
  {
    decision.gender = FLOWER_FEMALE;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_VALID;
  }
  else if ((debug_info != NULL) && (debug_info->last_frame_state == CAMERA_FRAME_MALE_ONLY))
  {
    decision.gender = FLOWER_MALE;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_VALID;
  }
  else if ((debug_info != NULL) && (debug_info->last_frame_state == CAMERA_FRAME_CONFLICT))
  {
    decision.gender = fallback_gender;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_CONFLICT;
  }
  else
  {
    decision.gender = fallback_gender;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_EMPTY;
  }

  if (debug_info != NULL)
  {
    debug_info->decided_gender = decision.gender;
    debug_info->decision_source = decision.source;
    debug_info->waited_ms = HAL_GetTick() - start_tick;
  }

  return decision;
}

/*
 * 从 A 区写死花朵性别表里读取指定花朵的性别。
 * 下标规则：组号 * 6 + 左右侧偏移 + 高中低偏移。
 */
static uint8_t GetFlowerGender(uint8_t group_index, PlantSide plant_side, FlowerLevel flower_level)
{
  uint8_t array_index;

  array_index = (uint8_t)(group_index * 6 + plant_side * FLOWER_COUNT_PER_PLANT + flower_level);
  return area_a_flower_gender[array_index];
}

/* 初始化摄像头 DMA 接收，并打开空闲中断。 */
static void StartCameraUartReceive(void)
{
  camera_dma_last_pos = 0;
  camera_packet_started = 0;
  camera_packet_ready = 0;
  camera_packet_index = 0;
  camera_packet_buffer[0] = '\0';

  HAL_UART_Receive_DMA(&huart3, camera_dma_rx_buffer, CAMERA_DMA_RX_BUFFER_SIZE);
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
}

/*
 * 把 DMA 新收到的一段数据逐字节送入原来的文本解析器。
 * 这样接收方式虽然改成了 DMA，但上层解析逻辑可以保持不变。
 */
static void CameraUart_ProcessReceivedBytes(const uint8_t *data_buffer, uint16_t data_length)
{
  uint16_t index;

  for (index = 0; index < data_length; index++)
  {
    CameraUart_RxByteHandler(data_buffer[index]);
  }
}

/*
 * USART3 空闲中断处理。
 * 作用是把 DMA 环形缓冲区里新到的数据取出来交给上层文本解析器。
 */
void CameraUart_IdleHandler(void)
{
  uint16_t current_pos;

  current_pos = (uint16_t)(CAMERA_DMA_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart3.hdmarx));

  if (current_pos == camera_dma_last_pos)
  {
    return;
  }

  if (current_pos > camera_dma_last_pos)
  {
    CameraUart_ProcessReceivedBytes(&camera_dma_rx_buffer[camera_dma_last_pos], (uint16_t)(current_pos - camera_dma_last_pos));
  }
  else
  {
    CameraUart_ProcessReceivedBytes(&camera_dma_rx_buffer[camera_dma_last_pos], (uint16_t)(CAMERA_DMA_RX_BUFFER_SIZE - camera_dma_last_pos));

    if (current_pos > 0U)
    {
      CameraUart_ProcessReceivedBytes(&camera_dma_rx_buffer[0], current_pos);
    }
  }

  camera_dma_last_pos = current_pos;
}

/*
 * 摄像头串口字节处理。
 * 一帧以 $ 开始，以 # 结束。
 * 中间文本先缓存起来，等一帧完整后再交给主循环解析。
 */
static void CameraUart_RxByteHandler(uint8_t rx_byte)
{
  if (rx_byte == '$')
  {
    camera_packet_started = 1;
    camera_packet_index = 0;
    camera_packet_buffer[0] = '\0';
    return;
  }

  if (camera_packet_started == 0)
  {
    return;
  }

  if ((rx_byte == '\r') || (rx_byte == '\n'))
  {
    return;
  }

  if (rx_byte == '#')
  {
    camera_packet_buffer[camera_packet_index] = '\0';
    strncpy(camera_packet_text, camera_packet_buffer, CAMERA_PACKET_TEXT_MAX_LEN - 1);
    camera_packet_text[CAMERA_PACKET_TEXT_MAX_LEN - 1] = '\0';
    camera_packet_ready = 1;
    camera_packet_started = 0;
    camera_packet_index = 0;
    return;
  }

  if (camera_packet_index < (CAMERA_PACKET_TEXT_MAX_LEN - 1))
  {
    camera_packet_buffer[camera_packet_index] = (char)rx_byte;
    camera_packet_index++;
    camera_packet_buffer[camera_packet_index] = '\0';
  }
  else
  {
    camera_packet_started = 0;
    camera_packet_index = 0;
    camera_packet_buffer[0] = '\0';
  }
}

/*
 * 如果收到了一帧完整文本，就在主循环中解析它。
 * 这里故意把真正解析放在主循环里，而不是中断里，避免中断里做太重的工作。
 */
static void ParseCameraPacketTextIfReady(void)
{
  char packet_copy[CAMERA_PACKET_TEXT_MAX_LEN];

  if (camera_packet_ready == 0)
  {
    return;
  }

  __disable_irq();
  camera_packet_ready = 0;
  strncpy(packet_copy, camera_packet_text, CAMERA_PACKET_TEXT_MAX_LEN - 1);
  packet_copy[CAMERA_PACKET_TEXT_MAX_LEN - 1] = '\0';
  __enable_irq();

  ParseCameraPacket(packet_copy);
  camera_packet_count++;
}

/*
 * 解析一帧视觉文本。
 * 当前只使用前 4 个值：
 * 雄花 x、雄花 y、雌花 x、雌花 y。
 */
static void ParseCameraPacket(char *packet_text)
{
  int values[9] = {-1, -1, -1, -1, -1, -1, -1, -1, -32768};
  int value_index = 0;
  char *token;

  token = strtok(packet_text, ",");
  while ((token != NULL) && (value_index < 9))
  {
    values[value_index] = atoi(token);
    value_index++;
    token = strtok(NULL, ",");
  }

  if (value_index >= 8)
  {
    /* 新协议: $0x,0y,1x,1y,2x,2y,3x,3y#
     * A 区: 0 = 雄花, 1 = 雌花
     * B 区: 2 = 雄花, 3 = 雌花
     */
    if (g_vision_parse_mode == VISION_PARSE_MODE_AREA_B)
    {
      camera_male_x = values[4];
      camera_male_y = values[5];
      camera_female_x = values[6];
      camera_female_y = values[7];
    }
    else
    {
      camera_male_x = values[0];
      camera_male_y = values[1];
      camera_female_x = values[2];
      camera_female_y = values[3];
    }

    if (value_index >= 9)
    {
      camera_yaw_cdeg = values[8];
    }
    else
    {
      camera_yaw_cdeg = -32768;
    }
  }
  else
  {
    /* 兼容旧协议: $male_x,male_y,female_x,female_y# */
    camera_male_x = values[0];
    camera_male_y = values[1];
    camera_female_x = values[2];
    camera_female_y = values[3];
    camera_yaw_cdeg = -32768;
  }

  g_vision_last_yaw_cdeg = camera_yaw_cdeg;
  camera_frame_sequence++;
}

/* 判断一组坐标是否有效。当前规则是 x、y 同时大于等于 0。 */
static uint8_t IsCameraCoordinateValid(int x, int y)
{
  if ((x >= 0) && (y >= 0))
  {
    return 1U;
  }

  return 0U;
}

/* 根据雄花/雌花坐标快照，得到当前这一帧的状态。 */
static uint8_t GetCameraFrameStateSnapshot(int male_x, int male_y, int female_x, int female_y)
{
  uint8_t male_valid;
  uint8_t female_valid;

  male_valid = IsCameraCoordinateValid(male_x, male_y);
  female_valid = IsCameraCoordinateValid(female_x, female_y);

  if ((male_valid != 0U) && (female_valid != 0U))
  {
    return CAMERA_FRAME_CONFLICT;
  }

  if (female_valid != 0U)
  {
    return CAMERA_FRAME_FEMALE_ONLY;
  }

  if (male_valid != 0U)
  {
    return CAMERA_FRAME_MALE_ONLY;
  }

  return CAMERA_FRAME_NONE;
}

/* 初始化一份视觉调试快照结构。 */
static void FillVisionDebugInfo(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender, VisionDebugInfo *debug_info)
{
  if (debug_info == NULL)
  {
    return;
  }

  debug_info->plant_side = plant_side;
  debug_info->flower_level = flower_level;
  debug_info->fallback_gender = fallback_gender;
  debug_info->decided_gender = fallback_gender;
  debug_info->decision_source = FLOWER_SOURCE_STATIC_TABLE;
  debug_info->last_frame_state = CAMERA_FRAME_NONE;
  debug_info->stable_frame_count = 0U;
  debug_info->male_valid = 0U;
  debug_info->female_valid = 0U;
  debug_info->frame_count_before = camera_packet_count;
  debug_info->frame_count_after = camera_packet_count;
  debug_info->waited_ms = 0U;
  debug_info->male_x = camera_male_x;
  debug_info->male_y = camera_male_y;
  debug_info->female_x = camera_female_x;
  debug_info->female_y = camera_female_y;
}

/*
 * 视觉性别判定核心函数。
 * 流程如下：
 * 1. 在超时时间内持续等待新帧
 * 2. 把每一帧归类为：雄花、雌花、空、冲突
 * 3. 如果连续多帧都是同一种有效结果，则判为稳定结果
 * 4. 如果超时，优先使用最后一帧有效视觉结果
 * 5. 如果超时仍为空或冲突，则回退到写死表
 */
static FlowerGenderDecision DecideFlowerGenderWithVision(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender, VisionDebugInfo *debug_info)
{
  FlowerGenderDecision decision;
  uint32_t start_tick;
  uint8_t last_sequence;
  uint8_t last_frame_state;
  uint8_t stable_frame_count;
  
  decision.gender = fallback_gender;
  decision.source = FLOWER_SOURCE_STATIC_TABLE;
  FillVisionDebugInfo(plant_side, flower_level, fallback_gender, debug_info);
  
  start_tick = HAL_GetTick();
  last_sequence = camera_frame_sequence;
  last_frame_state = CAMERA_FRAME_NONE;
  stable_frame_count = 0U;
  
  while ((HAL_GetTick() - start_tick) < VISION_WAIT_TIMEOUT_MS)
  {
    uint8_t current_sequence;
    uint8_t current_state;
    int male_x_snapshot;
    int male_y_snapshot;
    int female_x_snapshot;
    int female_y_snapshot;

    ServiceBackgroundTasks();
    current_sequence = camera_frame_sequence;

    if (current_sequence != last_sequence)
    {
      male_x_snapshot = camera_male_x;
      male_y_snapshot = camera_male_y;
      female_x_snapshot = camera_female_x;
      female_y_snapshot = camera_female_y;
      current_state = GetCameraFrameStateSnapshot(male_x_snapshot, male_y_snapshot, female_x_snapshot, female_y_snapshot);

      if ((current_state == CAMERA_FRAME_MALE_ONLY) || (current_state == CAMERA_FRAME_FEMALE_ONLY))
      {
        if (current_state == last_frame_state)
        {
          stable_frame_count++;
        }
        else
        {
          stable_frame_count = 1U;
        }
      }
      else
      {
        stable_frame_count = 0U;
      }

      last_sequence = current_sequence;
      last_frame_state = current_state;

      if (debug_info != NULL)
      {
        debug_info->last_frame_state = current_state;
        debug_info->stable_frame_count = stable_frame_count;
        debug_info->male_valid = IsCameraCoordinateValid(male_x_snapshot, male_y_snapshot);
        debug_info->female_valid = IsCameraCoordinateValid(female_x_snapshot, female_y_snapshot);
        debug_info->male_x = male_x_snapshot;
        debug_info->male_y = male_y_snapshot;
        debug_info->female_x = female_x_snapshot;
        debug_info->female_y = female_y_snapshot;
        debug_info->frame_count_after = camera_packet_count;
      }

      if ((current_state == CAMERA_FRAME_MALE_ONLY) || (current_state == CAMERA_FRAME_FEMALE_ONLY))
      {
        if (stable_frame_count >= VISION_STABLE_FRAME_COUNT)
        {
          decision.gender = (current_state == CAMERA_FRAME_FEMALE_ONLY) ? FLOWER_FEMALE : FLOWER_MALE;
          decision.source = FLOWER_SOURCE_VISION_STABLE;

          if (debug_info != NULL)
          {
            debug_info->decided_gender = decision.gender;
            debug_info->decision_source = decision.source;
            debug_info->waited_ms = HAL_GetTick() - start_tick;
          }

          return decision;
        }
      }
    }

    DelayWithBackground(VISION_POLL_PERIOD_MS);
  }

  if ((debug_info != NULL) && (debug_info->last_frame_state == CAMERA_FRAME_FEMALE_ONLY))
  {
    decision.gender = FLOWER_FEMALE;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_VALID;
  }
  else if ((debug_info != NULL) && (debug_info->last_frame_state == CAMERA_FRAME_MALE_ONLY))
  {
    decision.gender = FLOWER_MALE;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_VALID;
  }
  else if ((debug_info != NULL) && (debug_info->last_frame_state == CAMERA_FRAME_CONFLICT))
  {
    decision.gender = fallback_gender;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_CONFLICT;
  }
  else
  {
    decision.gender = fallback_gender;
    decision.source = FLOWER_SOURCE_VISION_TIMEOUT_EMPTY;
  }

  if (debug_info != NULL)
  {
    debug_info->decided_gender = decision.gender;
    debug_info->decision_source = decision.source;
    debug_info->waited_ms = HAL_GetTick() - start_tick;
  }

  return decision;
}

/* 把本次识别的调试快照写入全局变量，方便调试器观察。 */
static void UpdateVisionDebugGlobals(const VisionDebugInfo *debug_info)
{
  if (debug_info == NULL)
  {
    return;
  }

  g_vision_last_frame_state = debug_info->last_frame_state;
  g_vision_last_decided_gender = debug_info->decided_gender;
  g_vision_last_decision_source = debug_info->decision_source;
  g_vision_last_stable_frame_count = debug_info->stable_frame_count;
  g_vision_last_male_valid = debug_info->male_valid;
  g_vision_last_female_valid = debug_info->female_valid;
  g_vision_last_plant_side = (uint8_t)debug_info->plant_side;
  g_vision_last_flower_level = (uint8_t)debug_info->flower_level;
  g_vision_last_waited_ms = debug_info->waited_ms;
  g_vision_last_frame_count_before = debug_info->frame_count_before;
  g_vision_last_frame_count_after = debug_info->frame_count_after;
  g_vision_last_male_x = debug_info->male_x;
  g_vision_last_male_y = debug_info->male_y;
  g_vision_last_female_x = debug_info->female_x;
  g_vision_last_female_y = debug_info->female_y;
}

/* 看花位调试入口：停在指定姿态，并开启视觉快照刷新。 */
static void StartPollinateCompDebugStream(PlantSide plant_side, FlowerLevel flower_level)
{
  pollinate_debug_stream_state.enabled = 1U;
  pollinate_debug_stream_state.plant_side = plant_side;
  pollinate_debug_stream_state.flower_level = flower_level;
  pollinate_debug_stream_state.refresh_period_ms = VISION_DEBUG_REFRESH_MS;
  pollinate_debug_stream_state.last_refresh_tick = 0U;
}

static void RefreshPollinateCompDebugStream(void)
{
  VisionDebugInfo debug_info;
  ArmPose compensated_pose;
  uint32_t now_tick;
  int male_x_snapshot;
  int male_y_snapshot;
  int female_x_snapshot;
  int female_y_snapshot;
  uint8_t frame_state;

  if (pollinate_debug_stream_state.enabled == 0U)
  {
    return;
  }

  now_tick = HAL_GetTick();
  if ((pollinate_debug_stream_state.last_refresh_tick != 0U) &&
      ((now_tick - pollinate_debug_stream_state.last_refresh_tick) < pollinate_debug_stream_state.refresh_period_ms))
  {
    return;
  }

  pollinate_debug_stream_state.last_refresh_tick = now_tick;
  FillVisionDebugInfo(pollinate_debug_stream_state.plant_side,
                      pollinate_debug_stream_state.flower_level,
                      FLOWER_FEMALE,
                      &debug_info);

  male_x_snapshot = camera_male_x;
  male_y_snapshot = camera_male_y;
  female_x_snapshot = camera_female_x;
  female_y_snapshot = camera_female_y;
  frame_state = GetCameraFrameStateSnapshot(male_x_snapshot, male_y_snapshot, female_x_snapshot, female_y_snapshot);

  debug_info.last_frame_state = frame_state;
  debug_info.male_valid = IsCameraCoordinateValid(male_x_snapshot, male_y_snapshot);
  debug_info.female_valid = IsCameraCoordinateValid(female_x_snapshot, female_y_snapshot);
  debug_info.male_x = male_x_snapshot;
  debug_info.male_y = male_y_snapshot;
  debug_info.female_x = female_x_snapshot;
  debug_info.female_y = female_y_snapshot;
  debug_info.frame_count_after = camera_packet_count;

  if (frame_state == CAMERA_FRAME_FEMALE_ONLY)
  {
    debug_info.decided_gender = FLOWER_FEMALE;
    debug_info.decision_source = FLOWER_SOURCE_VISION_TIMEOUT_VALID;
  }
  else if (frame_state == CAMERA_FRAME_MALE_ONLY)
  {
    debug_info.decided_gender = FLOWER_MALE;
    debug_info.decision_source = FLOWER_SOURCE_VISION_TIMEOUT_VALID;
  }
  else if (frame_state == CAMERA_FRAME_CONFLICT)
  {
    debug_info.decided_gender = FLOWER_FEMALE;
    debug_info.decision_source = FLOWER_SOURCE_VISION_TIMEOUT_CONFLICT;
  }
  else
  {
    debug_info.decided_gender = FLOWER_FEMALE;
    debug_info.decision_source = FLOWER_SOURCE_VISION_TIMEOUT_EMPTY;
  }

  compensated_pose = BuildCompensatedPollinatePose(pollinate_debug_stream_state.plant_side,
                                                   pollinate_debug_stream_state.flower_level,
                                                   &debug_info);

  g_pollinate_final_angle2 = compensated_pose.angle2;
  g_pollinate_final_angle3 = compensated_pose.angle3;
  UpdateVisionDebugGlobals(&debug_info);
}

static void CorrectXBeforeLookPose(PlantSide plant_side, FlowerLevel flower_level);

static void RunPollinateCompDebugPose(PlantSide plant_side, FlowerLevel flower_level)
{
  g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
  CorrectXBeforeLookPose(plant_side, flower_level);
  StartPollinateCompDebugStream(plant_side, flower_level);
}

static uint8_t GetValidVisionXForCalibration(int *target_x)
{
  uint8_t female_valid;
  uint8_t male_valid;

  female_valid = IsCameraCoordinateValid(camera_female_x, camera_female_y);
  male_valid = IsCameraCoordinateValid(camera_male_x, camera_male_y);

  if (female_valid != 0U)
  {
    *target_x = camera_female_x;
    return 1U;
  }

  if (male_valid != 0U)
  {
    *target_x = camera_male_x;
    return 1U;
  }

  return 0U;
}

/* 从起点走到第 1 组植物前。 */
static void CorrectXBeforeLookPose(PlantSide plant_side, FlowerLevel flower_level)
{
  const ArmPose *base_look_pose;
  uint32_t start_tick;
  uint8_t last_sequence;
  int current_x;
  int x_error;
  float pulse_output;
  int output_pulse;
  int total_pulse;
  float side_direction_gain;
  ChassisMotionConfig x_pid_motion_config;

  base_look_pose = GetLookPose(plant_side, flower_level);

  g_x_pid_target_x = VISION_TARGET_X_PIXEL;
  g_x_pid_current_x = -1;
  g_x_pid_error = 0;
  g_x_pid_output = 0.0f;
  g_x_pid_output_pulse = 0;
  g_x_pid_total_pulse = 0;
  side_direction_gain = VISION_X_P_GAIN;

  if (plant_side == LEFT_PLANT)
  {
    side_direction_gain = -side_direction_gain;
  }

  x_pid_motion_config.speed_rpm = VISION_X_P_CHASSIS_SPEED_RPM;
  x_pid_motion_config.accel = VISION_X_P_CHASSIS_ACCEL;
  x_pid_motion_config.mode = VISION_X_P_CHASSIS_MODE;
  x_pid_motion_config.sync_delay_ms = VISION_X_P_CHASSIS_SYNC_MS;
  chassis_set_motion_config(&x_pid_motion_config);
  chassis_prepare();

  MoveArmToPose(base_look_pose, FLOWER_LOOK_WAIT_MS);

  start_tick = HAL_GetTick();
  last_sequence = camera_frame_sequence;
  total_pulse = 0;

  while ((HAL_GetTick() - start_tick) < VISION_X_P_TIMEOUT_MS)
  {
    ServiceBackgroundTasks();

    if (camera_frame_sequence == last_sequence)
    {
      DelayWithBackground(VISION_X_P_POLL_PERIOD_MS);
      continue;
    }

    last_sequence = camera_frame_sequence;
    if (GetValidVisionXForCalibration(&current_x) == 0U)
    {
      DelayWithBackground(VISION_X_P_POLL_PERIOD_MS);
      continue;
    }

    x_error = current_x - VISION_TARGET_X_PIXEL;
    g_x_pid_current_x = current_x;
    g_x_pid_error = x_error;

    if (GetAbsoluteInt(x_error) <= VISION_X_P_DEADBAND_PIXEL)
    {
      DelayWithBackground(VISION_X_P_SETTLE_MS);
      return;
    }

    pulse_output = (float)x_error * side_direction_gain;
    pulse_output = ClampFloatValue(pulse_output,
                                   -(float)VISION_X_P_MAX_PULSE,
                                   (float)VISION_X_P_MAX_PULSE);
    output_pulse = (int)pulse_output;

    if (output_pulse == 0)
    {
      output_pulse = (x_error > 0) ? (int)VISION_X_P_MIN_PULSE : -(int)VISION_X_P_MIN_PULSE;
    }
    else if (GetAbsoluteInt(output_pulse) < (int)VISION_X_P_MIN_PULSE)
    {
      output_pulse = (output_pulse > 0) ? (int)VISION_X_P_MIN_PULSE : -(int)VISION_X_P_MIN_PULSE;
    }

    g_x_pid_output = pulse_output;
    g_x_pid_output_pulse = output_pulse;
    total_pulse += output_pulse;
    g_x_pid_total_pulse = total_pulse;

    if (output_pulse > 0)
    {
      chassis_move_forward((uint32_t)output_pulse, VISION_X_P_SETTLE_MS);
    }
    else
    {
      chassis_move_backward((uint32_t)(-output_pulse), VISION_X_P_SETTLE_MS);
    }
  }
}

static void RunPollinateCompMoveDebugPose(PlantSide plant_side, FlowerLevel flower_level)
{
  VisionDebugInfo debug_info;
  const ArmPose *look_pose;
  ArmPose reset_pose;
  ArmPose pollinate_pose;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
  arm_pose_initialized = 0U;

  look_pose = GetLookPose(plant_side, flower_level);
  if (plant_side == RIGHT_PLANT)
  {
    reset_pose = right_reset_pose;
  }
  else
  {
    reset_pose = left_reset_pose;
  }

  MoveArmToPose(look_pose, 0U);
  MoveServo23DirectForDebug(look_pose, FLOWER_LOOK_WAIT_MS);
  DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
  FillVisionDebugInfo(plant_side, flower_level, FLOWER_FEMALE, &debug_info);
  debug_info.last_frame_state = GetCameraFrameStateSnapshot(camera_male_x, camera_male_y, camera_female_x, camera_female_y);
  debug_info.male_valid = IsCameraCoordinateValid(camera_male_x, camera_male_y);
  debug_info.female_valid = IsCameraCoordinateValid(camera_female_x, camera_female_y);
  debug_info.male_x = camera_male_x;
  debug_info.male_y = camera_male_y;
  debug_info.female_x = camera_female_x;
  debug_info.female_y = camera_female_y;
  debug_info.frame_count_after = camera_packet_count;
  debug_info.decided_gender = FLOWER_FEMALE;
  debug_info.decision_source = (debug_info.female_valid != 0U) ? FLOWER_SOURCE_VISION_TIMEOUT_VALID : FLOWER_SOURCE_VISION_TIMEOUT_EMPTY;

  pollinate_pose = BuildCompensatedPollinatePose(plant_side, flower_level, &debug_info);
  UpdateVisionDebugGlobals(&debug_info);
  MoveArmToPollinatePose(&pollinate_pose, 0U);
  MoveServo23DirectForDebug(&pollinate_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
  DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);

  MoveArmToPose(&reset_pose, 0U);
  MoveServo23DirectForDebug(&reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);

  pollinate_debug_stream_state.enabled = 0U;
}

static void MoveCarToFirstPlant(void)
{
  chassis_move_forward(area_a_car_config.start_pulse_step, area_a_car_config.start_finish_wait_ms);
}

/* 从当前组移动到下一组。 */
static void MoveCarToNextGroup(void)
{
  chassis_move_forward(area_a_car_config.move_pulse_step, area_a_car_config.move_finish_wait_ms);
}

/*
 * 一朵花的正式授粉流程：
 * 1. 先到看花姿态
 * 2. 等待视觉判定
 * 3. 更新调试快照
 * 4. 如果是雌花，先播报再授粉
 * 5. 如果是雄花，只播报，不碰花
 */
static void PollinateOneFlower(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender)
{
  VisionDebugInfo debug_info;
  FlowerGenderDecision decision;
  ArmPose pollinate_pose;

  MoveArmToPose(GetLookPose(plant_side, flower_level), FLOWER_LOOK_WAIT_MS);
  decision = DecideFlowerGenderWithVision(plant_side, flower_level, fallback_gender, &debug_info);
  UpdateVisionDebugGlobals(&debug_info);

  if (decision.gender == FLOWER_FEMALE)
  {
    pollinate_pose = BuildCompensatedPollinatePose(plant_side, flower_level, &debug_info);
    PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
    if (flower_level == LOW_FLOWER)
    {
      ArmPose touch_pose;

      MoveArmToPollinatePose(&pollinate_pose, 1000U);

      touch_pose = pollinate_pose;
      touch_pose.angle4 = -80.0f;
      MoveArmToPollinatePose(&touch_pose, 500U);

      MoveArmToPollinatePose(&pollinate_pose, 0U);
    }
    else
    {
      MoveArmToPollinatePose(&pollinate_pose, FLOWER_TOUCH_WAIT_MS);
    }
  }
  else
  {
    PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
  }
}

/*
 * 一朵花的纯视觉识别流程。
 * 和正式授粉不同，这里只识别和播报，不执行碰花动作。
 */
static void RecognizeOneFlower(PlantSide plant_side, FlowerLevel flower_level, uint8_t fallback_gender)
{
  VisionDebugInfo debug_info;
  FlowerGenderDecision decision;

  MoveArmToPose(GetLookPose(plant_side, flower_level), FLOWER_LOOK_WAIT_MS);
  decision = DecideFlowerGenderWithVision(plant_side, flower_level, fallback_gender, &debug_info);
  UpdateVisionDebugGlobals(&debug_info);

  if (decision.gender == FLOWER_FEMALE)
  {
    PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
  }
  else
  {
    PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
  }

  DelayWithBackground(VISION_RESULT_HOLD_MS);
}

/*
 * 一株植物的完整处理流程。
 * 先回到该侧复位姿态，再按高 -> 中 -> 低的顺序处理 3 朵花。
 */
static void PollinateOnePlant(uint8_t group_index, PlantSide plant_side)
{
  int flower_index;

  if (plant_side == RIGHT_PLANT)
  {
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
  }
  else
  {
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
  }

  CorrectXBeforeLookPose(plant_side, HIGH_FLOWER);

  for (flower_index = 0; flower_index < FLOWER_COUNT_PER_PLANT; flower_index++)
  {
    PollinateOneFlower(plant_side,
                       (FlowerLevel)flower_index,
                       GetFlowerGender(group_index, plant_side, (FlowerLevel)flower_index));
  }
}

static void PollinateFixedFlower(const ArmPose *look_pose, const ArmPose *pollinate_pose, uint8_t flower_gender, uint8_t reverse_touch_direction)
{
  VisionDebugInfo debug_info;
  FlowerGenderDecision decision;
  ArmPose compensated_pose;
  uint32_t touch_pulse;

  if (pollinate_pose == &area_b_forward_center_pollinate_pose ||
      pollinate_pose == &area_b_reverse_center_pollinate_pose)
  {
    touch_pulse = AREA_B_TOUCH_CENTER_PULSE_STEP;
  }
  else
  {
    touch_pulse = AREA_B_TOUCH_SIDE_PULSE_STEP;
  }

  MoveArmToPose(look_pose, FLOWER_LOOK_WAIT_MS);
  decision = DecideFlowerGenderWithVisionAreaB(flower_gender, &debug_info);
  UpdateVisionDebugGlobals(&debug_info);

  if (decision.gender == FLOWER_FEMALE)
  {
    PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
    compensated_pose = BuildAreaBCompensatedPollinatePose(pollinate_pose, &debug_info, reverse_touch_direction);
    MoveArmToPollinatePose(&compensated_pose, ARM_RESET_WAIT_MS);
    if (reverse_touch_direction == 0U)
    {
      chassis_move_forward(touch_pulse, AREA_B_TOUCH_FINISH_WAIT_MS);
      chassis_move_backward(touch_pulse, AREA_B_TOUCH_FINISH_WAIT_MS);
    }
    else
    {
      chassis_move_backward(touch_pulse, AREA_B_TOUCH_FINISH_WAIT_MS);
      chassis_move_forward(touch_pulse, AREA_B_TOUCH_FINISH_WAIT_MS);
    }
    DelayWithBackground(FLOWER_TOUCH_WAIT_MS);
  }
  else
  {
    PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
  }
}

static void RunAreaBVisionDebug(uint8_t reverse_side)
{
  VisionDebugInfo debug_info;
  FlowerGenderDecision decision;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_B;
  if (reverse_side == 0U)
  {
    MoveArmToPose(&area_b_forward_center_look_pose, FLOWER_LOOK_WAIT_MS);
  }
  else
  {
    MoveArmToPose(&area_b_reverse_center_look_pose, FLOWER_LOOK_WAIT_MS);
  }

  decision = DecideFlowerGenderWithVisionAreaB(FLOWER_MALE, &debug_info);
  UpdateVisionDebugGlobals(&debug_info);

  if (decision.gender == FLOWER_FEMALE)
  {
    PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
  }
  else
  {
    PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
  }

  DelayWithBackground(VISION_RESULT_HOLD_MS);
}

/*
 * 第 1 组植物视觉识别调试。
 * 只做看花、识别、播报，不做碰花动作。
 */
static void RunVisionRecognitionTestForFirstGroup(void)
{
  int flower_index;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
  MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
  for (flower_index = 0; flower_index < FLOWER_COUNT_PER_PLANT; flower_index++)
  {
    RecognizeOneFlower(RIGHT_PLANT, (FlowerLevel)flower_index, GetFlowerGender(0U, RIGHT_PLANT, (FlowerLevel)flower_index));
  }

  MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
  for (flower_index = 0; flower_index < FLOWER_COUNT_PER_PLANT; flower_index++)
  {
    RecognizeOneFlower(LEFT_PLANT, (FlowerLevel)flower_index, GetFlowerGender(0U, LEFT_PLANT, (FlowerLevel)flower_index));
  }
}

/*
 * A 区完整授粉流程：
 * 1. 配置底盘参数并初始化底盘
 * 2. 机械臂回到右侧复位姿态
 * 3. 先走到第 1 组植物前
 * 4. 每组按“右侧 3 朵 -> 左侧 3 朵”的顺序处理
 * 5. 组间前进到下一组
 */
static void RunAreaAPollination(void)
{
  int group_index;
  ChassisMotionConfig chassis_motion_config;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();
  MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
  MoveCarToFirstPlant();

  for (group_index = 0; group_index < AREA_A_GROUP_COUNT; group_index++)
  {
    PollinateOnePlant((uint8_t)group_index, RIGHT_PLANT);
    PollinateOnePlant((uint8_t)group_index, LEFT_PLANT);

    if (group_index < (AREA_A_GROUP_COUNT - 1))
    {
      MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
      MoveCarToNextGroup();
    }
  }

  MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
}

static void RunAreaBFixedPollination(void)
{
  ChassisMotionConfig chassis_motion_config;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_B;
  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  MoveArmToPose(&area_b_forward_center_pollinate_pose, ARM_RESET_WAIT_MS);
  PollinateFixedFlower(&area_b_forward_center_look_pose, &area_b_forward_center_pollinate_pose, area_b_forward_gender_order[0], 0U);
  PollinateFixedFlower(&area_b_forward_left_look_pose, &area_b_forward_left_pollinate_pose, area_b_forward_gender_order[1], 0U);
  PollinateFixedFlower(&area_b_forward_right_look_pose, &area_b_forward_right_pollinate_pose, area_b_forward_gender_order[2], 0U);

  MoveArmToPose(&area_b_travel_pose, ARM_RESET_WAIT_MS);
  chassis_move_forward(AREA_B_MOVE_PULSE_STEP, AREA_B_MOVE_FINISH_WAIT_MS);

  MoveArmToPose(&area_b_reverse_center_look_pose, ARM_RESET_WAIT_MS);
  PollinateFixedFlower(&area_b_reverse_center_look_pose, &area_b_reverse_center_pollinate_pose, area_b_reverse_gender_order[0], 1U);
  PollinateFixedFlower(&area_b_reverse_left_look_pose, &area_b_reverse_left_pollinate_pose, area_b_reverse_gender_order[1], 1U);
  PollinateFixedFlower(&area_b_reverse_right_look_pose, &area_b_reverse_right_pollinate_pose, area_b_reverse_gender_order[2], 1U);
}

static void RunAreaBThreePlantFixedPollination(void)
{
  uint8_t plant_index;
  ChassisMotionConfig chassis_motion_config;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_B;
  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  for (plant_index = 0U; plant_index < 3U; plant_index++)
  {
    MoveArmToPose(&area_b_forward_center_pollinate_pose, ARM_RESET_WAIT_MS);
    PollinateFixedFlower(&area_b_forward_center_look_pose, &area_b_forward_center_pollinate_pose, area_b_forward_gender_order[0], 0U);
    PollinateFixedFlower(&area_b_forward_left_look_pose, &area_b_forward_left_pollinate_pose, area_b_forward_gender_order[1], 0U);
    PollinateFixedFlower(&area_b_forward_right_look_pose, &area_b_forward_right_pollinate_pose, area_b_forward_gender_order[2], 0U);

    MoveArmToPose(&area_b_travel_pose, ARM_RESET_WAIT_MS);
    chassis_move_forward(AREA_B_MOVE_PULSE_STEP, AREA_B_MOVE_FINISH_WAIT_MS);

    MoveArmToPose(&area_b_reverse_center_look_pose, ARM_RESET_WAIT_MS);
    PollinateFixedFlower(&area_b_reverse_center_look_pose, &area_b_reverse_center_pollinate_pose, area_b_reverse_gender_order[0], 1U);
    PollinateFixedFlower(&area_b_reverse_left_look_pose, &area_b_reverse_left_pollinate_pose, area_b_reverse_gender_order[1], 1U);
    PollinateFixedFlower(&area_b_reverse_right_look_pose, &area_b_reverse_right_pollinate_pose, area_b_reverse_gender_order[2], 1U);
  }
}

static void MoveArmToAreaCResetPose(void)
{
  MoveArmToPose(&area_c_reset_pose, ARM_RESET_WAIT_MS);
}

static void MoveArmToAreaCResetPoseFromLookPose(void)
{
  float servo2_target;
  float servo3_target;
  float servo4_target;
  uint8_t servo3_needed;
  uint8_t servo4_needed;
  uint8_t servo2_needed;

  if ((arm_pose_initialized == 0U) || (IsFloatDifferent(current_servo1_angle, area_c_reset_pose.angle1, ARM_ANGLE_COMPARE_EPSILON) != 0U))
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 1, area_c_reset_pose.angle1, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(BASE_SERVO_SMALL_TURN_WAIT_MS);
    current_servo1_angle = area_c_reset_pose.angle1;
  }

  servo3_needed = IsFloatDifferent(current_servo3_angle, area_c_reset_pose.angle3, ARM_ANGLE_COMPARE_EPSILON);
  servo4_needed = IsFloatDifferent(current_servo4_angle, area_c_reset_pose.angle4, ARM_ANGLE_COMPARE_EPSILON);
  servo2_needed = IsFloatDifferent(current_servo2_angle, area_c_reset_pose.angle2, ARM_ANGLE_COMPARE_EPSILON);

  if (servo3_needed != 0U)
  {
    servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, area_c_reset_pose.angle3);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);

    if (servo4_needed != 0U)
    {
      DelayWithBackground(AREA_C_RESET_SERVO3_WAIT_MS / 2U);
      servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, area_c_reset_pose.angle4);
      FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);

      if (servo2_needed != 0U)
      {
        DelayWithBackground(SERVO4_CHANGE_WAIT_MS / 2U);
        servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, area_c_reset_pose.angle2);
        FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
      }
      else
      {
        DelayWithBackground(SERVO4_CHANGE_WAIT_MS / 2U);
      }
    }
    else if (servo2_needed != 0U)
    {
      DelayWithBackground(AREA_C_RESET_SERVO3_WAIT_MS);
      servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, area_c_reset_pose.angle2);
      FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    }
    else
    {
      DelayWithBackground(AREA_C_RESET_SERVO3_WAIT_MS);
    }

    current_servo3_angle = servo3_target;
  }

  if ((servo3_needed == 0U) && (servo4_needed != 0U))
  {
    servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, area_c_reset_pose.angle4);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);

    if (servo2_needed != 0U)
    {
      DelayWithBackground(SERVO4_CHANGE_WAIT_MS / 2U);
      servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, area_c_reset_pose.angle2);
      FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    }

    current_servo4_angle = servo4_target;
  }

  if ((servo3_needed == 0U) && (servo4_needed == 0U) && (servo2_needed != 0U))
  {
    servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, area_c_reset_pose.angle2);
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    current_servo2_angle = servo2_target;
  }

  if (servo4_needed != 0U)
  {
    DelayWithBackground(SERVO4_CHANGE_WAIT_MS);
    current_servo4_angle = servo4_target;
  }

  if (servo2_needed != 0U)
  {
    DelayWithBackground(AREA_C_RESET_SERVO2_WAIT_MS);
    current_servo2_angle = servo2_target;
  }

  DelayWithBackground(ARM_RESET_WAIT_MS);
  arm_pose_initialized = 1U;
}

static void MoveArmToAreaCPullbackPose(void)
{
  float servo2_target;
  float servo3_target;
  float servo4_target;

  if ((arm_pose_initialized == 0U) || (IsFloatDifferent(current_servo1_angle, area_c_pullback_pose.angle1, ARM_ANGLE_COMPARE_EPSILON) != 0U))
  {
    FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 1, area_c_pullback_pose.angle1, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
    DelayWithBackground(BASE_SERVO_SMALL_TURN_WAIT_MS);
    current_servo1_angle = area_c_pullback_pose.angle1;
  }

  servo3_target = NormalizeServoTargetNearCurrent(current_servo3_angle, area_c_pullback_pose.angle3);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, servo3_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(2500U);
  current_servo3_angle = servo3_target;

  servo4_target = NormalizeServoTargetNearCurrent(current_servo4_angle, area_c_pullback_pose.angle4);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 4, servo4_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(SERVO4_CHANGE_WAIT_MS / 2U);
  current_servo4_angle = servo4_target;

  servo2_target = NormalizeServoTargetNearCurrent(current_servo2_angle, area_c_pullback_pose.angle2);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(AREA_C_PULLBACK_SERVO2_WAIT_MS);
  current_servo2_angle = servo2_target;

  arm_pose_initialized = 1U;
}

static void CorrectXBeforeAreaCLookPose(void)
{
  uint32_t start_tick;
  uint8_t last_sequence;
  int current_x;
  int x_error;
  float pulse_output;
  int output_pulse;
  int total_pulse;
  ChassisMotionConfig x_pid_motion_config;

  g_x_pid_target_x = AREA_C_VISION_TARGET_X_PIXEL;
  g_x_pid_current_x = -1;
  g_x_pid_error = 0;
  g_x_pid_output = 0.0f;
  g_x_pid_output_pulse = 0;
  g_x_pid_total_pulse = 0;

  x_pid_motion_config.speed_rpm = AREA_C_VISION_X_CHASSIS_SPEED_RPM;
  x_pid_motion_config.accel = AREA_C_VISION_X_CHASSIS_ACCEL;
  x_pid_motion_config.mode = AREA_C_VISION_X_CHASSIS_MODE;
  x_pid_motion_config.sync_delay_ms = AREA_C_VISION_X_CHASSIS_SYNC_MS;
  chassis_set_motion_config(&x_pid_motion_config);
  chassis_prepare();

  MoveArmToPose(&area_c_look_pose, FLOWER_LOOK_WAIT_MS);

  start_tick = HAL_GetTick();
  last_sequence = camera_frame_sequence;
  total_pulse = 0;

  while ((HAL_GetTick() - start_tick) < AREA_C_VISION_X_TIMEOUT_MS)
  {
    ServiceBackgroundTasks();

    if (camera_frame_sequence == last_sequence)
    {
      DelayWithBackground(AREA_C_VISION_X_POLL_PERIOD_MS);
      continue;
    }

    last_sequence = camera_frame_sequence;
    if (GetValidVisionXForCalibration(&current_x) == 0U)
    {
      DelayWithBackground(AREA_C_VISION_X_POLL_PERIOD_MS);
      continue;
    }

    x_error = current_x - AREA_C_VISION_TARGET_X_PIXEL;
    g_x_pid_current_x = current_x;
    g_x_pid_error = x_error;

    if (GetAbsoluteInt(x_error) <= AREA_C_VISION_X_DEADBAND_PIXEL)
    {
      DelayWithBackground(AREA_C_VISION_X_SETTLE_MS);
      return;
    }

    pulse_output = (float)x_error * AREA_C_VISION_X_GAIN;
    pulse_output = ClampFloatValue(pulse_output,
                                   -(float)AREA_C_VISION_X_MAX_PULSE,
                                   (float)AREA_C_VISION_X_MAX_PULSE);
    output_pulse = (int)pulse_output;

    if (output_pulse == 0)
    {
      output_pulse = (x_error > 0) ? (int)AREA_C_VISION_X_MIN_PULSE : -(int)AREA_C_VISION_X_MIN_PULSE;
    }
    else if (GetAbsoluteInt(output_pulse) < (int)AREA_C_VISION_X_MIN_PULSE)
    {
      output_pulse = (output_pulse > 0) ? (int)AREA_C_VISION_X_MIN_PULSE : -(int)AREA_C_VISION_X_MIN_PULSE;
    }

    g_x_pid_output = pulse_output;
    g_x_pid_output_pulse = output_pulse;
    total_pulse += output_pulse;
    g_x_pid_total_pulse = total_pulse;

    if (output_pulse > 0)
    {
      chassis_move_forward((uint32_t)output_pulse, AREA_C_VISION_X_SETTLE_MS);
    }
    else
    {
      chassis_move_backward((uint32_t)(-output_pulse), AREA_C_VISION_X_SETTLE_MS);
    }
  }
}

static void RunAreaCFixedPollination(void)
{
  uint8_t flower_index;
  uint32_t move_pulse;
  VisionDebugInfo debug_info;
  FlowerGenderDecision decision;
  ArmPose pollinate_pose;
  ChassisMotionConfig chassis_motion_config;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_B;
  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  MoveArmToPose(&area_c_reset_pose, ARM_RESET_WAIT_MS);

  for (flower_index = 0U; flower_index < 9U; flower_index++)
  {
    if ((flower_index % 3U) == 0U)
    {
      CorrectXBeforeAreaCLookPose();
    }

    MoveArmToPose(&area_c_look_pose, FLOWER_LOOK_WAIT_MS);
    decision = DecideFlowerGenderWithVisionAreaB(area_c_gender_order[flower_index], &debug_info);
    UpdateVisionDebugGlobals(&debug_info);

    if (decision.gender == FLOWER_FEMALE)
    {
      if ((flower_index % 3U) != 0U)
      {
        CorrectXBeforeAreaCLookPose();
      }
      pollinate_pose = BuildAreaCCompensatedPollinatePose(&area_c_pollinate_pose, &debug_info);
      PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
      MoveArmToPollinatePose(&pollinate_pose, FLOWER_TOUCH_WAIT_MS);
      MoveArmToAreaCPullbackPose();
      MoveArmToAreaCResetPose();
    }
    else
    {
      PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
      MoveArmToAreaCResetPoseFromLookPose();
    }

    if (((flower_index + 1U) % 3U) == 0U)
    {
      move_pulse = AREA_C_PLANT_MOVE_PULSE_STEP;
    }
    else
    {
      move_pulse = AREA_C_FLOWER_MOVE_PULSE_STEP;
    }

    chassis_move_forward(move_pulse, AREA_C_MOVE_FINISH_WAIT_MS);
  }
}

static void RunAreaCSingleFlowerDebug(void)
{
  VisionDebugInfo debug_info;
  FlowerGenderDecision decision;
  ArmPose pollinate_pose;
  ChassisMotionConfig chassis_motion_config;

  g_vision_parse_mode = VISION_PARSE_MODE_AREA_B;
  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  MoveArmToPose(&area_c_reset_pose, ARM_RESET_WAIT_MS);
  MoveArmToPose(&area_c_look_pose, FLOWER_LOOK_WAIT_MS);
  decision = DecideFlowerGenderWithVisionAreaB(FLOWER_FEMALE, &debug_info);
  UpdateVisionDebugGlobals(&debug_info);

  if (decision.gender == FLOWER_FEMALE)
  {
    pollinate_pose = BuildAreaCCompensatedPollinatePose(&area_c_pollinate_pose, &debug_info);
    PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
    MoveArmToPollinatePose(&pollinate_pose, FLOWER_TOUCH_WAIT_MS);
    MoveArmToAreaCPullbackPose();
    MoveArmToAreaCResetPose();
  }
  else
  {
    PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
    MoveArmToAreaCResetPoseFromLookPose();
  }
}

static void RunAreaCLookPoseDebug(void)
{
  arm_pose_initialized = 0U;
  MoveArmToPose(&area_c_reset_pose, ARM_RESET_WAIT_MS);
  MoveArmToPose(&area_c_look_pose, FLOWER_LOOK_WAIT_MS);
}

/*
 * A 区空跑测试：
 * 按正式路线移动，但不做授粉。
 * 每到一个左右植物位置，都停留一段时间方便观察。
 */
static void RunAreaATravelTest(void)
{
  int group_index;
  ChassisMotionConfig chassis_motion_config;

  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();
  MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
  MoveCarToFirstPlant();

  for (group_index = 0; group_index < AREA_A_GROUP_COUNT; group_index++)
  {
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    DelayWithBackground(PLANT_STOP_WAIT_MS);

    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    DelayWithBackground(PLANT_STOP_WAIT_MS);

    if (group_index < (AREA_A_GROUP_COUNT - 1))
    {
      MoveCarToNextGroup();
    }
  }

  MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
}

static void RunChassisStepDebugTest(uint8_t move_forward)
{
  ChassisMotionConfig chassis_motion_config;

  chassis_motion_config.speed_rpm = VISION_X_P_CHASSIS_SPEED_RPM;
  chassis_motion_config.accel = VISION_X_P_CHASSIS_ACCEL;
  chassis_motion_config.mode = VISION_X_P_CHASSIS_MODE;
  chassis_motion_config.sync_delay_ms = VISION_X_P_CHASSIS_SYNC_MS;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  if (move_forward != 0U)
  {
    chassis_move_forward(CHASSIS_DEBUG_TEST_PULSE, CHASSIS_DEBUG_TEST_WAIT_MS);
  }
  else
  {
    chassis_move_backward(CHASSIS_DEBUG_TEST_PULSE, CHASSIS_DEBUG_TEST_WAIT_MS);
  }
}

static void RunChassisForwardThenLeftTurnTest(void)
{
  ChassisMotionConfig chassis_motion_config;

  chassis_motion_config.speed_rpm = VISION_X_P_CHASSIS_SPEED_RPM;
  chassis_motion_config.accel = VISION_X_P_CHASSIS_ACCEL;
  chassis_motion_config.mode = VISION_X_P_CHASSIS_MODE;
  chassis_motion_config.sync_delay_ms = VISION_X_P_CHASSIS_SYNC_MS;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  /* Path debug: forward first, then in-place left turn. */
  chassis_move_forward(CHASSIS_PATH_DEBUG_FORWARD_PULSE, CHASSIS_PATH_DEBUG_FORWARD_WAIT_MS);
  chassis_turn_left(CHASSIS_PATH_DEBUG_TURN_PULSE, CHASSIS_PATH_DEBUG_TURN_WAIT_MS);
}

static void RunChassisRouteDebugMode66(void)
{
  ChassisMotionConfig chassis_motion_config;

  chassis_motion_config.speed_rpm = VISION_X_P_CHASSIS_SPEED_RPM;
  chassis_motion_config.accel = VISION_X_P_CHASSIS_ACCEL;
  chassis_motion_config.mode = VISION_X_P_CHASSIS_MODE;
  chassis_motion_config.sync_delay_ms = VISION_X_P_CHASSIS_SYNC_MS;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  chassis_move_forward(CHASSIS_MODE66_FORWARD1_PULSE, CHASSIS_MODE66_FORWARD1_WAIT_MS);
  chassis_turn_right(CHASSIS_MODE66_TURN1_PULSE, CHASSIS_MODE66_TURN1_WAIT_MS);
  chassis_move_forward(CHASSIS_MODE66_FORWARD2_PULSE, CHASSIS_MODE66_FORWARD2_WAIT_MS);
  chassis_turn_right(CHASSIS_MODE66_TURN2_PULSE, CHASSIS_MODE66_TURN2_WAIT_MS);
  chassis_move_forward(CHASSIS_MODE66_FORWARD3_PULSE, CHASSIS_MODE66_FORWARD3_WAIT_MS);
}

static void RunAreaAThenMode66ThenAreaB(void)
{
  RunAreaAPollination();
  RunChassisRouteDebugMode66();
  RunAreaBThreePlantFixedPollination();
}

static void RunAreaAThenMode66ThenAreaBChassisOnly(void)
{
  uint8_t group_index;
  uint8_t plant_index;
  ChassisMotionConfig chassis_motion_config;

  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  MoveCarToFirstPlant();
  for (group_index = 0U; group_index < AREA_A_GROUP_COUNT; group_index++)
  {
    if (group_index < (AREA_A_GROUP_COUNT - 1U))
    {
      MoveCarToNextGroup();
    }
  }

  RunChassisRouteDebugMode66();

  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);
  chassis_prepare();

  for (plant_index = 0U; plant_index < 3U; plant_index++)
  {
    chassis_move_forward(AREA_B_MOVE_PULSE_STEP, AREA_B_MOVE_FINISH_WAIT_MS);
  }
}

static void RunServo2SingleTest(void)
{
  float queried_angle;
  float target_angle_forward;
  float target_angle_backward;

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 2, &queried_angle) != FSUS_STATUS_SUCCESS)
  {
    return;
  }

  current_servo2_angle = queried_angle;
  arm_pose_initialized = 1U;

  target_angle_forward = queried_angle + 20.0f;
  target_angle_backward = queried_angle - 20.0f;

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, target_angle_forward, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo2_angle = target_angle_forward;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, target_angle_backward, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo2_angle = target_angle_backward;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, queried_angle, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo2_angle = queried_angle;
  DelayWithBackground(2000U);
}

static void RunServo3SingleTest(void)
{
  float queried_angle;
  float target_angle_forward;
  float target_angle_backward;

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 3, &queried_angle) != FSUS_STATUS_SUCCESS)
  {
    return;
  }

  current_servo3_angle = queried_angle;
  arm_pose_initialized = 1U;

  target_angle_forward = queried_angle + 20.0f;
  target_angle_backward = queried_angle - 20.0f;

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, target_angle_forward, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = target_angle_forward;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, target_angle_backward, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = target_angle_backward;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, queried_angle, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = queried_angle;
  DelayWithBackground(2000U);
}

static void RunServo3Mode12PathTest(void)
{
  float queried_angle;

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 3, &queried_angle) != FSUS_STATUS_SUCCESS)
  {
    return;
  }

  current_servo3_angle = queried_angle;
  arm_pose_initialized = 1U;

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, -100.0f, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = -100.0f;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, -172.0f, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = -172.0f;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, queried_angle, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = queried_angle;
  DelayWithBackground(2000U);
}

static void RunServo23Mode12PathTest(void)
{
  float queried_servo3_angle;
  float queried_servo2_angle;
  float servo2_reset_target;
  float servo2_look_target;

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 3, &queried_servo3_angle) != FSUS_STATUS_SUCCESS)
  {
    return;
  }

  if (FSUS_QueryServoAngleMTurn(&FSUS_usart1, 2, &queried_servo2_angle) != FSUS_STATUS_SUCCESS)
  {
    return;
  }

  current_servo3_angle = queried_servo3_angle;
  current_servo2_angle = queried_servo2_angle;
  arm_pose_initialized = 1U;

  servo2_reset_target = NormalizeServoTargetNearCurrent(current_servo2_angle, 175.0f);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, -100.0f, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(150U);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_reset_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = -100.0f;
  current_servo2_angle = servo2_reset_target;
  DelayWithBackground(2000U);

  servo2_look_target = NormalizeServoTargetNearCurrent(current_servo2_angle, 160.0f);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, -172.0f, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(150U);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, servo2_look_target, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = -172.0f;
  current_servo2_angle = servo2_look_target;
  DelayWithBackground(2000U);

  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 3, queried_servo3_angle, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  DelayWithBackground(150U);
  FSUS_SetServoAngleMTurnByVelocity(&FSUS_usart1, 2, queried_servo2_angle, SERVO_MOVE_SPEED, SERVO_ACCEL_TIME_MS, SERVO_DECEL_TIME_MS, 0);
  current_servo3_angle = queried_servo3_angle;
  current_servo2_angle = queried_servo2_angle;
  DelayWithBackground(2000U);
}

static void RunFullMode12PathTest(void)
{
  arm_pose_initialized = 0U;
  MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
  MoveArmToPose(&right_camera_high_pose, FLOWER_LOOK_WAIT_MS);
}

/*
 * 根据 PROGRAM_MODE 选择运行内容。
 * 这样同一份程序既能跑正式流程，也能单独调试局部功能。
 */
static void RunProgramByMode(void)
{
  ChassisMotionConfig chassis_motion_config;

  chassis_motion_config.speed_rpm = area_a_car_config.speed_rpm;
  chassis_motion_config.accel = area_a_car_config.accel;
  chassis_motion_config.mode = area_a_car_config.mode;
  chassis_motion_config.sync_delay_ms = area_a_car_config.sync_delay_ms;
  chassis_set_motion_config(&chassis_motion_config);

  if (PROGRAM_MODE == 1)
  {
    PlayVoiceMessage(voice_female_data, (uint16_t)sizeof(voice_female_data));
    DelayWithBackground(1000);
    PlayVoiceMessage(voice_male_data, (uint16_t)sizeof(voice_male_data));
    return;
  }

  if (PROGRAM_MODE == 2)
  {
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    PollinateOnePlant(0, RIGHT_PLANT);
    PollinateOnePlant(0, LEFT_PLANT);
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 3)
  {
    RunAreaATravelTest();
    return;
  }

  if (PROGRAM_MODE == 12)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_high_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 13)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_middle_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 14)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_low_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 15)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&left_camera_high_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 16)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&left_camera_middle_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 17)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&left_camera_low_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 24)
  {
    RunVisionRecognitionTestForFirstGroup();
    return;
  }

  if (PROGRAM_MODE == 25)
  {
    RunPollinateCompDebugPose(RIGHT_PLANT, HIGH_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 26)
  {
    RunPollinateCompDebugPose(RIGHT_PLANT, MIDDLE_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 27)
  {
    RunPollinateCompDebugPose(RIGHT_PLANT, LOW_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 28)
  {
    RunPollinateCompDebugPose(LEFT_PLANT, HIGH_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 29)
  {
    RunPollinateCompDebugPose(LEFT_PLANT, MIDDLE_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 30)
  {
    RunPollinateCompDebugPose(LEFT_PLANT, LOW_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 31)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_high_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&right_high_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 32)
  {
    RunPollinateCompMoveDebugPose(RIGHT_PLANT, MIDDLE_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 33)
  {
    RunPollinateCompMoveDebugPose(RIGHT_PLANT, LOW_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 34)
  {
    CorrectXBeforeLookPose(LEFT_PLANT, HIGH_FLOWER);
    RunPollinateCompMoveDebugPose(LEFT_PLANT, HIGH_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 35)
  {
    CorrectXBeforeLookPose(LEFT_PLANT, MIDDLE_FLOWER);
    RunPollinateCompMoveDebugPose(LEFT_PLANT, MIDDLE_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 36)
  {
    CorrectXBeforeLookPose(LEFT_PLANT, LOW_FLOWER);
    RunPollinateCompMoveDebugPose(LEFT_PLANT, LOW_FLOWER);
    return;
  }

  if (PROGRAM_MODE == 39)
  {
    RunAreaBFixedPollination();
    return;
  }

  if (PROGRAM_MODE == AREA_B_VISION_DEBUG_MODE)
  {
    RunAreaBVisionDebug(0U);
    return;
  }

  if (PROGRAM_MODE == AREA_B_VISION_DEBUG_REVERSE_MODE)
  {
    RunAreaBVisionDebug(1U);
    return;
  }

  if (PROGRAM_MODE == 42)
  {
    RunServo3SingleTest();
    return;
  }

  if (PROGRAM_MODE == 43)
  {
    RunServo2SingleTest();
    return;
  }

  if (PROGRAM_MODE == 44)
  {
    RunServo3Mode12PathTest();
    return;
  }

  if (PROGRAM_MODE == 45)
  {
    RunServo23Mode12PathTest();
    return;
  }

  if (PROGRAM_MODE == 46)
  {
    RunFullMode12PathTest();
    return;
  }

  if (PROGRAM_MODE == 47)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_high_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&right_high_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 48)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_middle_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&right_middle_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 49)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_low_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&right_low_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 50)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&left_camera_high_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&left_high_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&left_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 51)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&left_camera_middle_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&left_middle_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&left_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 52)
  {
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;
    MoveArmToPose(&left_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&left_camera_low_pose, FLOWER_LOOK_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&left_low_flower_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&left_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 53)
  {
    VisionDebugInfo debug_info;
    ArmPose pollinate_pose;

    g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;

    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    MoveArmToPose(&right_camera_high_pose, FLOWER_LOOK_WAIT_MS);

    DecideFlowerGenderWithVision(RIGHT_PLANT, HIGH_FLOWER, FLOWER_FEMALE, &debug_info);
    pollinate_pose = BuildCompensatedPollinatePose(RIGHT_PLANT, HIGH_FLOWER, &debug_info);
    UpdateVisionDebugGlobals(&debug_info);

    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&pollinate_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 54)
  {
    VisionDebugInfo debug_info;
    ArmPose pollinate_pose;

    g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;

    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    CorrectXBeforeLookPose(RIGHT_PLANT, HIGH_FLOWER);

    DecideFlowerGenderWithVision(RIGHT_PLANT, HIGH_FLOWER, FLOWER_FEMALE, &debug_info);
    pollinate_pose = BuildCompensatedPollinatePose(RIGHT_PLANT, HIGH_FLOWER, &debug_info);
    UpdateVisionDebugGlobals(&debug_info);

    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&pollinate_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 57)
  {
    VisionDebugInfo debug_info;
    ArmPose pollinate_pose;

    g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;

    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    CorrectXBeforeLookPose(RIGHT_PLANT, MIDDLE_FLOWER);

    DecideFlowerGenderWithVision(RIGHT_PLANT, MIDDLE_FLOWER, FLOWER_FEMALE, &debug_info);
    pollinate_pose = BuildCompensatedPollinatePose(RIGHT_PLANT, MIDDLE_FLOWER, &debug_info);
    UpdateVisionDebugGlobals(&debug_info);

    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&pollinate_pose, POLLINATE_DEBUG_TOUCH_WAIT_MS);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 58)
  {
    VisionDebugInfo debug_info;
    ArmPose pollinate_pose;
    ArmPose touch_pose;

    g_vision_parse_mode = VISION_PARSE_MODE_AREA_A;
    pollinate_debug_stream_state.enabled = 0U;
    arm_pose_initialized = 0U;

    MoveArmToPose(&right_reset_pose, ARM_RESET_WAIT_MS);
    CorrectXBeforeLookPose(RIGHT_PLANT, LOW_FLOWER);

    DecideFlowerGenderWithVision(RIGHT_PLANT, LOW_FLOWER, FLOWER_FEMALE, &debug_info);
    pollinate_pose = BuildCompensatedPollinatePose(RIGHT_PLANT, LOW_FLOWER, &debug_info);
    UpdateVisionDebugGlobals(&debug_info);

    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPollinatePose(&pollinate_pose, 1000U);
    touch_pose = pollinate_pose;
    touch_pose.angle4 = -80.0f;
    MoveArmToPollinatePose(&touch_pose, 500U);
    MoveArmToPollinatePose(&pollinate_pose, 0U);
    DelayWithBackground(POLLINATE_DEBUG_STAGE_WAIT_MS);
    MoveArmToPose(&right_reset_pose, POLLINATE_DEBUG_RETURN_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 59)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&area_b_forward_left_look_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 60)
  {
    arm_pose_initialized = 0U;
    MoveArmToPose(&area_b_forward_right_look_pose, FLOWER_LOOK_WAIT_MS);
    return;
  }

  if (PROGRAM_MODE == 61)
  {
    RunAreaBThreePlantFixedPollination();
    return;
  }

  if (PROGRAM_MODE == 62)
  {
    RunAreaCFixedPollination();
    return;
  }

  if (PROGRAM_MODE == 63)
  {
    RunAreaCSingleFlowerDebug();
    return;
  }

  if (PROGRAM_MODE == 64)
  {
    RunAreaCLookPoseDebug();
    return;
  }

  if (PROGRAM_MODE == 55)
  {
    RunChassisStepDebugTest(1U);
    return;
  }

  if (PROGRAM_MODE == 56)
  {
    RunChassisStepDebugTest(0U);
    return;
  }

  if (PROGRAM_MODE == 65)
  {
    /* Chassis path debug mode: forward 45000 pulses, then left turn 25000 pulses. */
    RunChassisForwardThenLeftTurnTest();
    return;
  }

  if (PROGRAM_MODE == 66)
  {
    /* Chassis route debug mode:
     * forward 45000 -> right turn 25000 ->
     * forward 65000 -> right turn 25000 ->
     * forward 22500.
     */
    RunChassisRouteDebugMode66();
    return;
  }

  if (PROGRAM_MODE == 67)
  {
    /* Full chained flow:
     * Area A full pollination ->
     * mode 66 chassis route ->
     * Area B three-plant full pollination.
     */
    RunAreaAThenMode66ThenAreaB();
    return;
  }

  if (PROGRAM_MODE == 68)
  {
    /* Chassis-only chained flow:
     * Area A chassis path ->
     * mode 66 chassis route ->
     * Area B chassis path only.
     */
    RunAreaAThenMode66ThenAreaBChassisOnly();
    return;
  }

  RunAreaAPollination();
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ????????????? 2?? */
  User_Uart_Init(&huart2);

  /* ???? 3 ?????????????? */
  StartCameraUartReceive();

  HAL_Delay(500);

  RunProgramByMode();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    ParseCameraPacketTextIfReady();
    RefreshPollinateCompDebugStream();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
