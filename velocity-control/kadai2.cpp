// 課題2: 1 m の直線を 5 秒で走る (0.2 m/s) ように PWM デューティ比を調整する
//
// 流れ: 電源ON → 2秒待つ (LED点滅) → キックスタート → 一定デューティで RUN_TIME 秒 → 停止
// 調整するのは下の「調整用パラメータ」だけ。
// Keil uVision5: 課題1のプロジェクトの main.cpp をこの内容に置き換えて Build (F7)。
#include "mbed.h"
#include "Motor.h"
#include "adrobo.h"

BusOut led(LED1, LED2, LED3, LED4);
// プログラム上の MOTOR1x が実際は右輪, MOTOR2x が左輪だった (kadai3 で確認) ので入れ替え
Motor motor_left(MOTOR21, MOTOR22);    // 左輪
Motor motor_right(MOTOR11, MOTOR12);   // 右輪

// ===== 調整用パラメータ =====
const float DUTY_LEFT  = 0.30f;  // 左輪 (MOTOR21/22) の走行デューティ比
const float DUTY_RIGHT = 0.30f;  // 右輪 (MOTOR11/12) の走行デューティ比 (曲がるなら左右で差をつける)

const float KICK_DUTY  = 0.80f;  // 動き出しだけ強く押すデューティ比
const float KICK_TIME  = 0.10f;  // キックの時間 [s] (0 にするとキックなし)

const float RUN_TIME   = 5.0f;   // 走行時間 [s] (キック込み)

// 片方が逆に回るときは -1 にする (今は CN1・CN2 とも配線を差し替えて逆にしてあるので +1)
const float DIR_LEFT   =  1.0f;
const float DIR_RIGHT  =  1.0f;
// ============================

// 秒で待つ。wait() は mbed OS 6 で無くなったので、どの版にもある wait_us() で書く
void wait_sec(float sec) {
    wait_us((int)(sec * 1000000.0f));
}

void drive(float l, float r) {
    motor_left  = DIR_LEFT  * l;
    motor_right = DIR_RIGHT * r;
}

int main() {
    motor_left.setMaxRatio(1.0);   // これが無いと最大 25% に制限されることがある
    motor_right.setMaxRatio(1.0);
    drive(0.0f, 0.0f);

    // スタート前に 2 秒待つ (ロボットを置く時間)。LED を点滅
    for (int i = 0; i < 10; i++) {
        led = (i % 2) ? 0x0 : 0xF;
        wait_sec(0.2f);
    }

    Timer t;
    t.start();
    led = 0x1;

    // キックスタート: 不感帯 (静止摩擦) を越えるために一瞬だけ強く押す
    if (KICK_TIME > 0.0f) {
        drive(KICK_DUTY, KICK_DUTY);
        wait_sec(KICK_TIME);
    }

    // 一定デューティで走る
    led = 0x3;
    drive(DUTY_LEFT, DUTY_RIGHT);
    while (t.read() < RUN_TIME) {
        wait_sec(0.01f);
    }

    // 停止
    drive(0.0f, 0.0f);
    led = 0xF;
    while (1) {
        wait_sec(1.0f);
    }
}
