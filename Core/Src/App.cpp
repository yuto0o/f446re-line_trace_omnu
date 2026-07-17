#include "App.hpp"
#include "main.h" // CubeMXが生成するメインヘッダ（GPIOや各種構造体の定義が含まれる）
#include <cmath>
#include <cstdarg>
#include <cstdio>

// CubeMXで生成されたextern宣言（環境に合わせてmain.h等で定義されているものを流用）
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim3; // モーター1用タイマー (例)
extern TIM_HandleTypeDef htim4; // モーター2用タイマー (例)
extern TIM_HandleTypeDef htim1; // モーター3用タイマー (例)
extern UART_HandleTypeDef huart2;

// printfの共通関数が未定義の場合は、ここで簡易的に定義するか、既存のRetarget機能を使用してください。
// 今回は動作を明確にするため、内部で使用するシリアル出力関数を定義します。
void SerialPrint(const char *fmt, ...) {
  char buf[128];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, HAL_MAX_DELAY);
}

namespace {
// --- ユーザー設定：ピン・タイマーマッピング ---
// ご自身のCubeMXの設定に合わせて、ポート・ピン・タイマーチャンネルを書き換えてください。
struct MotorHardware {
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  GPIO_TypeDef *dir_port;
  uint16_t dir_pin;
};

const MotorHardware MOTORS[] = {
    {&htim3, TIM_CHANNEL_1, M1_DIR_GPIO_Port, M1_DIR_Pin}, // モーター1
    {&htim4, TIM_CHANNEL_1, M2_DIR_GPIO_Port, M2_DIR_Pin}, // モーター2
    {&htim1, TIM_CHANNEL_2, M3_DIR_GPIO_Port, M3_DIR_Pin}  // モーター3
};

// タイマーのカウント周波数 (例: インプットクロックが84MHzで、PSC=83の場合、1MHz
// = 1,000,000Hz) ご自身のCubeMXのClock ConfigurationおよびTimer
// Prescalerに合わせて設定してください。
const uint32_t TIMER_CLOCK_HZ = 1000000;

const int SENSOR_COUNT = 6;
// STM32のADCは12bit（0〜4095）です。Arduino(10bit:
// 0〜1023)の閾値500は、12bit換算で約2000になります。
const uint16_t SENSOR_RAW_THRESHOLD = 2000;
const bool SENSOR_BLACK_HIGH = false;

// DMA用バッファ (ADCのスキャン結果が自動的にここに格納され続ける)
// uint16_t adc_buffer[SENSOR_COUNT];
volatile uint16_t adc_buffer[SENSOR_COUNT];

// --- 機体パラメータ ---
const float SENSOR_RADIUS = 70.0f;
const float WHEEL_DISTANCE = 120.0f;
const float WHEEL_DIAMETER = 48.0f;
const float STEPS_PER_REV = 3200.0f;

const float M_PI_F = 3.14159265f;
const float MOTOR_LINEAR_SCALE = STEPS_PER_REV / (M_PI_F * WHEEL_DIAMETER);
const float MOTOR_ROTATION_SCALE = WHEEL_DISTANCE * MOTOR_LINEAR_SCALE;

// --- 速度・PIDパラメータ ---
const float MAX_SPEED = 120.0f;
const float MIN_SPEED = 10.0f;

const float KP = 0.8f;
const float KI = 0.17f;
const float KD = 0.05f;
const float I_THRESHOLD = 0.0f;

const float SPEED_KP = 0.05f;
const float SPEED_KI = 0.0f;
const float SPEED_KD = 0.04f;

const float DT_SECONDS = 0.01f; // 10ms
const float SPIN_OMEGA = 2.2f;
const float HEADING_BLEND = 0.249f;
const float FORCE_LEFT_SPEED = 2.0943951f;

const int LOST_THRESHOLD_STEPS = 33;
const float LINE_DEG_TO_RAD = M_PI_F / 180.0f;
const float SENSOR_ANGLES_DEG[] = {60.0f, 0.0f, 300.0f, 240.0f, 180.0f, 120.0f};

struct Vec2 {
  float x;
  float y;
};

struct ControllerOutput {
  Vec2 v_local;
  float omega;
  bool force_left;
  float excess_err;
  float err_integral;
  float dynamic_speed;
};

float clampFloat(float value, float min_value, float max_value) {
  if (value < min_value)
    return min_value;
  if (value > max_value)
    return max_value;
  return value;
}

class OmnibotController {
public:
  OmnibotController()
      : local_heading{0.0f, 1.0f}, latest_front_local{0.0f, SENSOR_RADIUS},
        latest_back_local{0.0f, -SENSOR_RADIUS}, prev_err(0.0f),
        err_integral(0.0f), prev_abs_err(0.0f), abs_err_integral(0.0f),
        front_lost_steps(0) {}

  ControllerOutput update(const int active_sensor_indices[], int active_count,
                          float dt_seconds) {
    rotateMemory(-SPIN_OMEGA * dt_seconds);

    Vec2 active_positions[SENSOR_COUNT];
    int active_position_count = 0;
    bool front_updated = false;

    for (int i = 0; i < active_count; ++i) {
      int idx = active_sensor_indices[i];
      Vec2 sensor_pos = sensorPosition(idx);
      active_positions[active_position_count++] = sensor_pos;

      if (dot(sensor_pos, local_heading) > 0.0f) {
        latest_front_local = sensor_pos;
        front_updated = true;
      } else {
        latest_back_local = sensor_pos;
      }
    }

    if (front_updated) {
      front_lost_steps = 0;
    } else {
      ++front_lost_steps;
    }

    Vec2 target_heading = subtract(latest_front_local, latest_back_local);
    if (length(target_heading) > 0.001f) {
      target_heading = normalize(target_heading);
    }

    bool is_force_left = false;
    if (front_lost_steps >= LOST_THRESHOLD_STEPS) {
      rotateLocalHeading(FORCE_LEFT_SPEED * dt_seconds);
      is_force_left = true;
    } else {
      local_heading = normalize(add(scale(local_heading, 1.0f - HEADING_BLEND),
                                    scale(target_heading, HEADING_BLEND)));
    }

    Vec2 lateral_dir{-local_heading.y, local_heading.x};
    float err_val = prev_err;
    if (active_position_count > 0) {
      Vec2 line_center{0.0f, 0.0f};
      for (int i = 0; i < active_position_count; ++i) {
        line_center.x += active_positions[i].x;
        line_center.y += active_positions[i].y;
      }
      line_center.x /= static_cast<float>(active_position_count);
      line_center.y /= static_cast<float>(active_position_count);
      err_val = dot(line_center, lateral_dir);
    }

    float excess_err = 0.0f;
    if (err_val > I_THRESHOLD) {
      excess_err = err_val - I_THRESHOLD;
    } else if (err_val < -I_THRESHOLD) {
      excess_err = err_val + I_THRESHOLD;
    }

    if (excess_err != 0.0f) {
      err_integral += excess_err * dt_seconds;
    } else {
      err_integral = 0.0f;
    }
    err_integral = clampFloat(err_integral, -500.0f, 500.0f);

    float d_err_val = (err_val - prev_err) / dt_seconds;
    prev_err = err_val;

    float correction_speed =
        (KP * err_val) + (KI * err_integral) + (KD * d_err_val);

    float abs_err = fabsf(err_val);
    abs_err_integral += abs_err * dt_seconds;
    abs_err_integral = clampFloat(abs_err_integral, 0.0f, 1000.0f);

    float d_abs_err = (abs_err - prev_abs_err) / dt_seconds;
    prev_abs_err = abs_err;

    float speed_reduction = (SPEED_KP * abs_err) +
                            (SPEED_KI * abs_err_integral) +
                            (SPEED_KD * d_abs_err);
    float dynamic_speed = MAX_SPEED - speed_reduction;
    dynamic_speed = clampFloat(dynamic_speed, MIN_SPEED, MAX_SPEED);

    Vec2 v_forward = scale(local_heading, dynamic_speed);
    Vec2 v_lateral = scale(lateral_dir, correction_speed);
    Vec2 v_local = add(v_forward, v_lateral);

    ControllerOutput output;
    output.v_local = v_local;
    output.omega = SPIN_OMEGA;
    output.force_left = is_force_left;
    output.excess_err = excess_err;
    output.err_integral = err_integral;
    output.dynamic_speed = dynamic_speed;
    return output;
  }

private:
  Vec2 local_heading;
  Vec2 latest_front_local;
  Vec2 latest_back_local;
  float prev_err;
  float err_integral;
  float prev_abs_err;
  float abs_err_integral;
  int front_lost_steps;

  static Vec2 add(Vec2 a, Vec2 b) { return Vec2{a.x + b.x, a.y + b.y}; }
  static Vec2 subtract(Vec2 a, Vec2 b) { return Vec2{a.x - b.x, a.y - b.y}; }
  static Vec2 scale(Vec2 v, float s) { return Vec2{v.x * s, v.y * s}; }
  static float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
  static float length(Vec2 v) { return sqrtf(v.x * v.x + v.y * v.y); }

  static Vec2 normalize(Vec2 v) {
    float len = length(v);
    if (len <= 0.001f)
      return Vec2{0.0f, 1.0f};
    return Vec2{v.x / len, v.y / len};
  }

  static Vec2 rotateVec(Vec2 v, float angle_rad) {
    float c = cosf(angle_rad);
    float s = sinf(angle_rad);
    return Vec2{v.x * c - v.y * s, v.x * s + v.y * c};
  }

  static Vec2 sensorPosition(int index) {
    float angle_rad = SENSOR_ANGLES_DEG[index] * LINE_DEG_TO_RAD;
    return Vec2{static_cast<float>(SENSOR_RADIUS * cosf(angle_rad)),
                static_cast<float>(SENSOR_RADIUS * sinf(angle_rad))};
  }

  void rotateMemory(float angle_rad) {
    local_heading = rotateVec(local_heading, angle_rad);
    latest_front_local = rotateVec(latest_front_local, angle_rad);
    latest_back_local = rotateVec(latest_back_local, angle_rad);
  }

  void rotateLocalHeading(float angle_rad) {
    local_heading = rotateVec(local_heading, angle_rad);
    local_heading = normalize(local_heading);
  }
};

OmnibotController robot;
uint32_t last_control_ms = 0;
uint32_t last_serial_ms = 0;
float current_speed_m1 = 0.0f; // デバッグモニター用

// 個々のモーターへの低レイヤ周波数・方向設定関数
void setSingleMotorSpeed(const MotorHardware &motor, float speed) {
  // 速度が極小（1ステップ/秒未満）の場合は出力をカット
  if (fabsf(speed) < 1.0f) {
    __HAL_TIM_SET_COMPARE(motor.htim, motor.channel, 0); // Duty 0%
    return;
  }

  // 1. 方向(DIR)ピンの設定
  if (speed >= 0.0f) {
    HAL_GPIO_WritePin(motor.dir_port, motor.dir_pin, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(motor.dir_port, motor.dir_pin, GPIO_PIN_RESET);
    speed = -speed; // 周波数計算のために絶対値にする
  }

  // 2. ARRレジスタの計算と反映
  // 周波数 f = speed (steps/s)
  // ARR = (Timer_Clock / f) - 1
  uint32_t arr = (TIMER_CLOCK_HZ / static_cast<uint32_t>(speed)) - 1;

  // 16bitタイマーのオーバーフロー対策 (最大65535)
  if (arr > 65535)
    arr = 65535;
  if (arr < 1)
    arr = 1; // ゼロ除算・極小値防止

  __HAL_TIM_SET_AUTORELOAD(motor.htim, arr);
  __HAL_TIM_SET_COMPARE(motor.htim, motor.channel, (arr + 1) / 2); // Duty 50%
}

void stopMotors() {
  setSingleMotorSpeed(MOTORS[0], 0.0f);
  setSingleMotorSpeed(MOTORS[1], 0.0f);
  setSingleMotorSpeed(MOTORS[2], 0.0f);
}

int readActiveSensors(int active_sensor_indices[]) {
  int active_count = 0;
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    // DMAによって自動更新されているバッファから生値を取得
    uint16_t raw = adc_buffer[i];
    // bool is_active = false;

    // if (SENSOR_BLACK_HIGH) {
    //   is_active = (raw < SENSOR_RAW_THRESHOLD);
    // } else {
    //   is_active = (raw >= SENSOR_RAW_THRESHOLD);
    // }
    bool is_active = (raw < SENSOR_RAW_THRESHOLD);

    if (is_active) {
      active_sensor_indices[active_count++] = i;
    }
  }
  return active_count;
}

// void moveOmni(float x, float y, float w) {
//   float motor_x = x * MOTOR_LINEAR_SCALE;
//   float motor_y = y * MOTOR_LINEAR_SCALE;
//   float motor_w = w * MOTOR_ROTATION_SCALE;

//   float speed_1 = -motor_x + motor_w;
//   float speed_2 = 0.5f * motor_x + 0.866025f * motor_y + motor_w;
//   float speed_3 = 0.5f * motor_x - 0.866025f * motor_y + motor_w;

//   current_speed_m1 = speed_1; // デバッグ用退避

//   setSingleMotorSpeed(MOTORS[0], speed_1);
//   setSingleMotorSpeed(MOTORS[1], speed_2);
//   setSingleMotorSpeed(MOTORS[2], speed_3);
// }
const float MAX_ACCEL_STEPS = 4000.0f;

void moveOmni(float x, float y, float w) {
  // 1. 目標となるモーター速度(steps/s)を計算
  float target_motor_x = x * MOTOR_LINEAR_SCALE;
  float target_motor_y = y * MOTOR_LINEAR_SCALE;
  float target_motor_w = w * MOTOR_ROTATION_SCALE;

  float target_speed_1 = -target_motor_x + target_motor_w;
  float target_speed_2 =
      0.5f * target_motor_x + 0.866025f * target_motor_y + target_motor_w;
  float target_speed_3 =
      0.5f * target_motor_x - 0.866025f * target_motor_y + target_motor_w;

  // 2. 現在の実際の出力速度を保持しておく静的変数
  static float current_speed_1 = 0.0f;
  static float current_speed_2 = 0.0f;
  static float current_speed_3 = 0.0f;

  // 3. 1回のループ(DT=10ms)で許可される最大速度変化量
  float max_delta = MAX_ACCEL_STEPS * DT_SECONDS;

  // 加速を制限するヘルパー関数（現在の速度から、最大変化量の範囲内で目標速度に近づける）
  auto applyAccel = [](float current, float target, float delta) {
    if (target > current + delta)
      return current + delta;
    if (target < current - delta)
      return current - delta;
    return target;
  };

  // 4. スムージングされた速度を計算
  current_speed_1 = applyAccel(current_speed_1, target_speed_1, max_delta);
  current_speed_2 = applyAccel(current_speed_2, target_speed_2, max_delta);
  current_speed_3 = applyAccel(current_speed_3, target_speed_3, max_delta);

  current_speed_m1 = current_speed_1; // デバッグ用退避

  // 5. タイマーへ出力
  setSingleMotorSpeed(MOTORS[0], current_speed_1);
  setSingleMotorSpeed(MOTORS[1], current_speed_2);
  setSingleMotorSpeed(MOTORS[2], current_speed_3);
}
} // namespace

// --- 外部公開関数 (main.cppから呼ぶ) ---

void App_Init(void) {
  // 1. センサー用ADCのDMAスタート (Circularモードなので一回呼べばOK)
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, SENSOR_COUNT);

  // 2. モーター用タイマーのPWM出力スタート
  HAL_TIM_PWM_Start(MOTORS[0].htim, MOTORS[0].channel);
  HAL_TIM_PWM_Start(MOTORS[1].htim, MOTORS[1].channel);
  HAL_TIM_PWM_Start(MOTORS[2].htim, MOTORS[2].channel);

  stopMotors();

  SerialPrint("Press START BUTTON to RUN.\r\n");

  // スタートボタン待ち (CubeMX側でプルアップに設定されている前提)
  while (HAL_GPIO_ReadPin(START_BUTTON_GPIO_Port, START_BUTTON_Pin) ==
         GPIO_PIN_SET) {
    HAL_Delay(10);
  }
  HAL_Delay(50); // チャタリング防止
  while (HAL_GPIO_ReadPin(START_BUTTON_GPIO_Port, START_BUTTON_Pin) ==
         GPIO_PIN_RESET) {
    HAL_Delay(10);
  }

  last_control_ms = HAL_GetTick();
  last_serial_ms = HAL_GetTick();
  SerialPrint("Line trace START!\r\n");
}

void App_Loop(void) {
  uint32_t now_ms = HAL_GetTick();

  // 10ms周期の制御ループ
  if (now_ms - last_control_ms >= 10) {
    int active_sensor_indices[SENSOR_COUNT];
    int active_count = readActiveSensors(active_sensor_indices);

    ControllerOutput output =
        robot.update(active_sensor_indices, active_count, DT_SECONDS);

    moveOmni(output.v_local.x, output.v_local.y, output.omega);

    last_control_ms += 10;
  }
  if (now_ms - last_serial_ms >= 500) {
    // ★ センサー6個の生値を一括出力
    SerialPrint("Sensors: %4d, %4d, %4d, %4d, %4d, %4d\r\n", adc_buffer[0],
                adc_buffer[1], adc_buffer[2], adc_buffer[3], adc_buffer[4],
                adc_buffer[5]);
    // ロボットが「アクティブ(黒線上)」と判定したセンサーのインデックスを確認する
    int active_sensor_indices[SENSOR_COUNT];
    int active_count = readActiveSensors(active_sensor_indices);

    // 0と1でセンサー6個の状態を可視化
    int states[6] = {0, 0, 0, 0, 0, 0};
    for (int i = 0; i < active_count; i++) {
      states[active_sensor_indices[i]] = 1;
    }

    // コントローラーの旋回モード状態も取得
    ControllerOutput output =
        robot.update(active_sensor_indices, active_count, DT_SECONDS);

    // 画面出力例: [1 0 0 0 0 0] Count:1, ForceLeft:0
    SerialPrint("[%d %d %d %d %d %d] Count:%d, ForceLeft:%d\r\n", states[0],
                states[1], states[2], states[3], states[4], states[5],
                active_count, output.force_left);

    // last_serial_ms = now_ms;

    last_serial_ms = now_ms;
  }

  // 500ms周期のデバッグ出力
  if (now_ms - last_serial_ms >= 500) {
    SerialPrint("Spd1=%.0f\r\n", current_speed_m1);
    last_serial_ms = now_ms;
  }
}

// void App_Loop(void) {
//   uint32_t now_ms = HAL_GetTick();

//   // 10ms周期の制御ループ
//   if (now_ms - last_control_ms >= 10) {
//     // ★ センサー処理とPIDをすべてコメントアウト・無視する！
//     // int active_sensor_indices[SENSOR_COUNT];
//     // int active_count = readActiveSensors(active_sensor_indices);
//     // ControllerOutput output = robot.update(active_sensor_indices,
//     // active_count, DT_SECONDS);

//     // ==========================================
//     // 【テスト1】機体を前進（X方向プラス）させてみる
//     // ロボットが「正面」に向かってまっすぐ進めば、配置とDIRは完璧です。
//     // ==========================================
//     moveOmni(100.0f, 100.0f, 0.0f); // X=20, Y=0, 旋回=0

//     // ※テスト1が成功したら、次はここを(0.0f, 20.0f,
//     // 0.0f)に変えて横移動(Y方向)をテストします。

//     last_control_ms += 10;
//   }
// }