#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>
#include "driver/i2c_master.h"

#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

// 如果使用 Duplex I2S 模式，请注释下面一行
#define AUDIO_I2S_METHOD_SIMPLEX

#ifdef AUDIO_I2S_METHOD_SIMPLEX

#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_4
#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_5
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_6
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_7
#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_15
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_16

#else

#define AUDIO_I2S_GPIO_WS GPIO_NUM_4
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_5
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_6
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_7

#endif


#define BUILTIN_LED_GPIO        GPIO_NUM_48
#define BOOT_BUTTON_GPIO        GPIO_NUM_0
#define TOUCH_BUTTON_GPIO       GPIO_NUM_NC
#define VOLUME_UP_BUTTON_GPIO   GPIO_NUM_40
#define VOLUME_DOWN_BUTTON_GPIO GPIO_NUM_39

#define DISPLAY_SDA_PIN GPIO_NUM_41
#define DISPLAY_SCL_PIN GPIO_NUM_42
#define DISPLAY_WIDTH   128
#define DISPLAY_HEIGHT  32


#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y true

// SG90舵机控制引脚
#define HEAD_SERVO_GPIO GPIO_NUM_18
#define LEFT_ARM_SERVO_GPIO  GPIO_NUM_8
#define RIGHT_ARM_SERVO_GPIO GPIO_NUM_9

// 舵机参数配置
#define SERVO_MIN_PULSEWIDTH_US 500           // 最小脉宽（微秒）对应0度
#define SERVO_MAX_PULSEWIDTH_US 2500          // 最大脉宽（微秒）对应180度
#define SERVO_MIN_DEGREE 0                    // 最小角度
#define SERVO_MAX_DEGREE 180                  // 最大角度
#define SERVO_TIMEBASE_RESOLUTION_HZ 1000000  // 1MHz, 1us per tick
#define SERVO_TIMEBASE_PERIOD 20000           // 20000 ticks, 20ms (50Hz)

// 舵机默认位置和限制
#define SERVO_DEFAULT_ANGLE 90                // 默认中心位置
#define SERVO_MAX_SPEED_DEGREE_PER_SEC 180    // 最大转速限制

// 每个舵机的独立标定参数。
//
// *_CENTER_DEGREE：
//   舵机“回到原点/基准位”的逻辑角度。对头部来说，就是摄像头看正前方。
//
// *_MIN_DEGREE / *_MAX_DEGREE：
//   机械结构允许的安全范围。命令超出范围时会自动夹紧到这个范围内。
//   当前头部先采用 60~120，后续如果实物更适合 70~130，只改这里即可。
//
// *_REVERSE：
//   如果发现“左看/右看”或“抬手/放下”的方向和预期相反，不要改动作代码，
//   直接把对应舵机的 REVERSE 改成 true。
//
// *_MIN_PULSEWIDTH_US / *_MAX_PULSEWIDTH_US：
//   脉宽标定。普通 180 度和很多 270 度舵机都能用 500~2500us 起步。
//   若后续发现角度不线性或行程异常，再针对某个舵机单独微调。
#define HEAD_SERVO_CENTER_DEGREE      90
#define HEAD_SERVO_MIN_DEGREE         60
#define HEAD_SERVO_MAX_DEGREE         120
#define HEAD_SERVO_REVERSE            false
#define HEAD_SERVO_MIN_PULSEWIDTH_US  SERVO_MIN_PULSEWIDTH_US
#define HEAD_SERVO_MAX_PULSEWIDTH_US  SERVO_MAX_PULSEWIDTH_US
#define HEAD_SERVO_MAX_SPEED          SERVO_MAX_SPEED_DEGREE_PER_SEC

#define LEFT_ARM_SERVO_CENTER_DEGREE      90
#define LEFT_ARM_SERVO_MIN_DEGREE         45
#define LEFT_ARM_SERVO_MAX_DEGREE         135
#define LEFT_ARM_SERVO_REVERSE            false
#define LEFT_ARM_SERVO_MIN_PULSEWIDTH_US  SERVO_MIN_PULSEWIDTH_US
#define LEFT_ARM_SERVO_MAX_PULSEWIDTH_US  SERVO_MAX_PULSEWIDTH_US
#define LEFT_ARM_SERVO_MAX_SPEED          120

#define RIGHT_ARM_SERVO_CENTER_DEGREE      90
#define RIGHT_ARM_SERVO_MIN_DEGREE         45
#define RIGHT_ARM_SERVO_MAX_DEGREE         135
#define RIGHT_ARM_SERVO_REVERSE            false
#define RIGHT_ARM_SERVO_MIN_PULSEWIDTH_US  SERVO_MIN_PULSEWIDTH_US
#define RIGHT_ARM_SERVO_MAX_PULSEWIDTH_US  SERVO_MAX_PULSEWIDTH_US
#define RIGHT_ARM_SERVO_MAX_SPEED          120


// 板子版本信息
#define BREAD_COMPACT_WIFI_WITH_SERVO_VERSION "1.0.0"

// lx其他外设定义

//led
//#define LED_GPIO_PIN      GPIO_NUM_21
//电机
// 右电机
#define MOTOR_AIN1 GPIO_NUM_47
#define MOTOR_AIN2 GPIO_NUM_14
#define MOTOR_PWMA GPIO_NUM_17
// 左电机
#define MOTOR_BIN1 GPIO_NUM_46
#define MOTOR_BIN2 GPIO_NUM_21
#define MOTOR_PWMB GPIO_NUM_19
// PWM参数
#define MOTOR_PWM_FREQ 1000
#define MOTOR_PWM_RESOLUTION LEDC_TIMER_10_BIT

// TJC 串口屏 UART 引脚 (使用 UART1)
#define TJC_TXD_PIN         GPIO_NUM_1
#define TJC_RXD_PIN         GPIO_NUM_2

// =========================
// Ultrasonic sensor (HC-SR04)
// =========================
//
// 超声波测距传感器用于巡逻模式下的避障。
// - Trig: 输出 10μs 高电平触发测距。
// - Echo: 输入高电平宽度，换算距离。
//
// ⚠️ 重要：HC-SR04 的 Echo 引脚输出 5V 逻辑电平，
//   而 ESP32-S3 的 GPIO 最高耐压 3.3V。
//   请务必用电阻分压（如 2.2kΩ+3.3kΩ）将 Echo 降到 3.3V 再接 GPIO！
//
// GPIO 选择说明：
// - 默认使用 GPIO11(Trig)/GPIO12(Echo)。
// - 如果你的 ESP32-S3 模组带 Octal PSRAM，GPIO26-37 可能被 PSRAM 占用，
//   建议避开这些引脚。可在下面自由改到其他空闲 GPIO。
// - 修改后只影响超声波功能，与其他外设无关。
#define ULTRASONIC_TRIG_GPIO                GPIO_NUM_11
#define ULTRASONIC_ECHO_GPIO                GPIO_NUM_12
#define ULTRASONIC_OBSTACLE_THRESHOLD_CM    25              // 视为障碍物的距离阈值(cm)
#define ULTRASONIC_MEASURE_INTERVAL_MS      50              // 后台测量周期(ms)
#define ULTRASONIC_TIMEOUT_US               30000           // 单次测量超时(μs)，约5m

// =========================
// RobotController 组合动作参数
// =========================
//
// 本段参数全部供 robot_controller.cc 使用，调整动作效果只需修改此处。
#define ROBOT_DEFAULT_MOVE_SPEED       150     // 默认前进速度(0-1000)
#define ROBOT_DEFAULT_MOVE_DURATION_MS 8000    // 默认前进持续毫秒
#define ROBOT_ARM_SWING_INTERVAL_MS    800    // 摆臂换向间隔(ms)，越大越慢
#define ROBOT_ARM_SWING_ANGLE          25      // 摆臂幅度(度)，中心90°±此值

// 巡逻/避障模式参数
//
// 新版巡逻模式：遇障才转向。
// 机器人持续前进，遇到障碍物后停下，左右探测选较宽敞的方向，
// 转向后继续前进。达到最大避障次数后巡逻结束。
#define ROBOT_PATROL_FORWARD_SPEED           150     // 前进速度(0-1000)
#define ROBOT_PATROL_OBSTACLE_TURN_SPEED     150     // 避障转向速度(0-1000)
#define ROBOT_PATROL_OBSTACLE_TURN_MS        800     // 避障单次转向持续时间(ms，需实测调整)
#define ROBOT_PATROL_OBSTACLE_SETTLE_MS      200     // 转向后等待超声波稳定的时间(ms)
#define ROBOT_PATROL_OBSTACLE_CONSECUTIVE    3       // 连续多少次检测到障碍物后才确认停下(防误触发)
#define ROBOT_PATROL_CYCLES                  50      // 最大避障次数(达到后巡逻结束)
#define ROBOT_PATROL_HEAD_MIN          60      // 头部巡检最小角度
#define ROBOT_PATROL_HEAD_MAX          120     // 头部巡检最大角度
#define ROBOT_PATROL_HEAD_SPEED        5000    // 头部单程扫描耗时(ms)


// Hardware wiring for the merged Xiaozhi + care-sensor firmware.
#define CARE_DHT11_GPIO                    GPIO_NUM_10
#define CARE_BATTERY_I2C_PORT              I2C_NUM_1
#define CARE_BATTERY_SDA_GPIO              GPIO_NUM_13
#define CARE_BATTERY_SCL_GPIO              GPIO_NUM_38
#define CARE_BATTERY_I2C_FREQ_HZ           400000

// Logical platform devices remain separate even though they share one ESP32-S3.
#define CARE_PLATFORM_TELEMETRY_URL        "http://platform.example:9000/api/telemetry"
#define CARE_TELEMETRY_DEVICE_ID           "esp32-01"
#define CARE_TELEMETRY_DEVICE_TOKEN        "REPLACE_WITH_CARE_TELEMETRY_DEVICE_TOKEN"
#define CARE_BATTERY_DEVICE_ID             "battery-01"
#define CARE_BATTERY_DEVICE_TOKEN          "REPLACE_WITH_CARE_BATTERY_DEVICE_TOKEN"

#define CARE_DHT_READ_INTERVAL_MS          2000
#define CARE_BATTERY_READ_INTERVAL_MS      1000
#define CARE_UPLOAD_INTERVAL_MS            5000
#define CARE_HTTP_TIMEOUT_MS               5000


#endif // _BOARD_CONFIG_H_
