// // Core/Src/App.cpp
// #include "App.hpp"
// #include "main.h" // HALの関数やピン定義を使うために必要
// #include <cmath>

// // 1. 外部で定義されているタイマーのハンドルを引っ張ってくる
// extern TIM_HandleTypeDef htim1;
// extern TIM_HandleTypeDef htim3;
// extern TIM_HandleTypeDef htim4;
// // (もしADCのDMAを使うなら extern ADC_HandleTypeDef hadc1; など)

// // 2. クラスの定義
// // - ハードウェアタイマーでパルスを出す HardwareStepper クラス（前回お見せしたもの）
// // - 元のコードにあった OmnibotController クラス（中身はそのまま！）

// // 3. グローバル変数の宣言
// // HardwareStepper stepper_1(...);
// // OmnibotController robot;
// // uint32_t last_control_ms = 0;

// // 4. C言語から呼ばれる関数の実体
// void App_Init(void) {
//     // センサーのDMA初期化
//     // モーターの初期化 (stepper_1.begin() など)
//     // スタートボタン待機ループ
//     // last_control_ms = HAL_GetTick();
// }

// void App_Loop(void) {
//     // 10ms周期でセンサーを読んで、robot.update() を実行し、
//     // moveOmni() で各モーターの setSpeed() を呼ぶ処理
// }

// Core/Src/App.cpp/
#include "App.hpp"
#include "main.h"
#include <cmath>
#include <cstdio>  // ★追加: printfを使うため
// CubeMXが自動生成したTIM1のハンドル
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart2;

extern "C" int _write(int file, char *ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 10);
    return len;
}

// --- ハードウェアタイマー駆動のステッパークラス ---
class HardwareStepper {
private:
    TIM_HandleTypeDef* htim;
    uint32_t channel;
    GPIO_TypeDef* dirPort;
    uint16_t dirPin;
    float currentSpeed; 

public:
    HardwareStepper(TIM_HandleTypeDef* h, uint32_t ch, GPIO_TypeDef* dPort, uint16_t dPin)
        : htim(h), channel(ch), dirPort(dPort), dirPin(dPin), currentSpeed(0) {}

    void begin() {
        HAL_TIM_PWM_Stop(htim, channel);
    }

    void setSpeed(float speed) {
        if (speed == currentSpeed) return;
        currentSpeed = speed;

        if (fabsf(speed) < 0.1f) {
            HAL_TIM_PWM_Stop(htim, channel);
        } else {
            // DIRピンの制御 (正の数ならHIGH, 負の数ならLOW)
            if (speed > 0) {
                HAL_GPIO_WritePin(dirPort, dirPin, GPIO_PIN_SET);
            } else {
                HAL_GPIO_WritePin(dirPort, dirPin, GPIO_PIN_RESET);
            }

            // 速度(Hz)から周期(マイクロ秒)を計算
            uint32_t period_us = (uint32_t)(1000000.0f / fabsf(speed));
            if(period_us > 65535) period_us = 65535; // 16bitタイマのオーバーフロー防止

            // タイマーレジスタの書き換え (ARR:周期, CCR:パルス幅50%)
            __HAL_TIM_SET_AUTORELOAD(htim, period_us);
            __HAL_TIM_SET_COMPARE(htim, channel, period_us / 2);

            // PWM出力開始
            HAL_TIM_PWM_Start(htim, channel);
        }
    }
};

// --- テスト用のグローバルインスタンス ---
// STEP: PA10 (TIM1_CH3), DIR: PB4
HardwareStepper test_stepper(&htim1, TIM_CHANNEL_3, GPIOB, GPIO_PIN_4);

uint32_t last_toggle_ms = 0;
bool is_forward = true;
uint32_t last_print_ms = 0;
// const float TEST_SPEED = 3200.0f; // テスト速度 (1000 step/s)

float current_speed = 0.0f;       // 現在の速度
const float MAX_SPEED = 500000.0f;  // 目標の最高速度 (step/s)
const float ACCELERATION = 10000.0f;// 加速度 (step/s^2) -> 1秒間に500ずつ速度が上がる

// --- メイン関数から呼ばれる処理 ---
extern "C" void App_Init(void) {
    // 【追加】CNC ShieldのEnableピン(PA9)をLOWにして、モータードライバをONにする
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_RESET);
    test_stepper.begin();
    last_toggle_ms = HAL_GetTick();
    last_print_ms = HAL_GetTick(); // ★追加
    
    // 初期状態として正転を開始
    test_stepper.setSpeed(current_speed);

    // 起動時のメッセージ
    printf("System Started!\r\n");
}

extern "C" void App_Loop(void) {
    uint32_t now_ms = HAL_GetTick();

    // 2000ms (2秒) ごとに回転方向を反転させるテスト
    // if (now_ms - last_toggle_ms >= 2000) {
    //     if (is_forward) {
    //         test_stepper.setSpeed(-TEST_SPEED); // 逆転
    //     } else {
    //         test_stepper.setSpeed(TEST_SPEED);  // 正転
    //     }
    //     is_forward = !is_forward;
    //     last_toggle_ms = now_ms;
    // }

    if (now_ms - last_toggle_ms >= 10) {
        
        // まだ最高速度に達していなければ加速する
        if (current_speed < MAX_SPEED) {
            // 0.01秒分の加速量を足す (500 * 0.01 = 5.0ずつ増える)
            current_speed += ACCELERATION * 0.01f;
            
            // 最高速度をオーバーしたら頭打ちにする
            if (current_speed > MAX_SPEED) {
                current_speed = MAX_SPEED;
            }
            
            // タイマーの周期を更新
            test_stepper.setSpeed(current_speed);
        }

        last_toggle_ms = now_ms;
    }
    if (now_ms - last_print_ms >= 100) {
        // STM32のシリアル通信では改行に \r\n を使うのが安全です
        printf("Speed: %.1f\r\n", current_speed); 
        last_print_ms = now_ms;
    }

    // ★注目: ここに runSpeed() のような処理は一切ありません。
    // CPUが何もしなくても、タイマーが勝手にパルスを出し続けます。
}