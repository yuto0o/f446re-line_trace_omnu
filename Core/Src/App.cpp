// Core/Src/App.cpp

#include "App.hpp"
#include "main.h"
#include <cmath>
#include <cstdio>

extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart2;
extern ADC_HandleTypeDef hadc1; // ★追加: CubeMXが生成したADC1のハンドル

// printfの出力を USART2 に横流しする設定
extern "C" int _write(int file, char *ptr, int len) {
  HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 10);
  return len;
}

// --- ハードウェアタイマー駆動のステッパークラス ---
class HardwareStepper {
  // (前回と全く同じなので省略せずにそのまま残してください)
private:
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  GPIO_TypeDef *dirPort;
  uint16_t dirPin;
  float currentSpeed;

public:
  HardwareStepper(TIM_HandleTypeDef *h, uint32_t ch, GPIO_TypeDef *dPort,
                  uint16_t dPin)
      : htim(h), channel(ch), dirPort(dPort), dirPin(dPin), currentSpeed(0) {}

  void begin() { HAL_TIM_PWM_Stop(htim, channel); }

  void setSpeed(float speed) {
    if (speed == currentSpeed)
      return;
    currentSpeed = speed;

    if (fabsf(speed) < 0.1f) {
      HAL_TIM_PWM_Stop(htim, channel);
    } else {
      if (speed > 0)
        HAL_GPIO_WritePin(dirPort, dirPin, GPIO_PIN_SET);
      else
        HAL_GPIO_WritePin(dirPort, dirPin, GPIO_PIN_RESET);

      uint32_t period_us = (uint32_t)(1000000.0f / fabsf(speed));
      if (period_us > 65535)
        period_us = 65535;

      __HAL_TIM_SET_AUTORELOAD(htim, period_us);
      __HAL_TIM_SET_COMPARE(htim, channel, period_us / 2);
      HAL_TIM_PWM_Start(htim, channel);
    }
  }
};

// --- グローバル変数 ---
HardwareStepper test_stepper(&htim1, TIM_CHANNEL_3, GPIOB, GPIO_PIN_4);

uint32_t last_update_ms = 0;
const float RUN_SPEED = 20000.0f; // 動く時の速度

extern "C" void App_Init(void) {
  // CNC ShieldのEnableピン(PA9)をLOW
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_RESET);
  test_stepper.begin();
  last_update_ms = HAL_GetTick();

  printf("Sensor Test Started!\r\n");
}

extern "C" void App_Loop(void) {
  uint32_t now_ms = HAL_GetTick();

  // 50ms (0.05秒) ごとにセンサーを読んで判定する
  if (now_ms - last_update_ms >= 50) {

    // --- 1. センサー（ADC）の読み取り（ArduinoのanalogRead相当） ---
    HAL_ADC_Start(&hadc1);                // ADC計測スタート
    HAL_ADC_PollForConversion(&hadc1, 1); // 計測完了まで待機 (最大1ms)
    uint32_t sensor_val = HAL_ADC_GetValue(&hadc1); // 値を取得 (0〜4095)
    HAL_ADC_Stop(&hadc1);                           // ADC計測ストップ

    // --- 2. シリアルモニターへ出力 ---
    printf("Sensor PA0: %lu\r\n", sensor_val);

    // --- 3. センサー値に基づいてモーターを制御 ---
    // ※フォトリフレクタの特性に合わせて 2000 の部分は調整してください
    if (sensor_val > 3500) {
      // 値が大きい（白など）場合は前進
      test_stepper.setSpeed(RUN_SPEED);
    } else {
      // 値が小さい（黒、または宙に浮いている）場合は停止
      test_stepper.setSpeed(0.0f);
    }

    last_update_ms = now_ms;
  }
}