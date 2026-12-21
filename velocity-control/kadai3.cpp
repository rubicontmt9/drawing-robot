// 課題3: エンコーダをカウントし, 車輪の速度を測る
//
// 資料のサンプルとの違い:
//   - 速度の計算を Ticker の割り込み (20ms ごと) で行う. サンプルは wait(0.1) で 100ms 待つのに
//     sampling_time = 0.020 で割っているため, 速度が 5 倍に出てしまう.
//   - カウンタの累計値も表示する (レポートは「カウンタ値の変化を写真記録」).
//   - 表示は整数 (mm/s). mbed の版によっては printf の %f が使えないため.
//
// 表示 (100ms ごと, 9600bps):  cnt L:<左の累計>  R:<右の累計>   v L:<左 mm/s>  R:<右 mm/s>
// 使い方: 車輪を手で回す (DRIVE_DUTY = 0) か, 浮かせてモーターで回す (DRIVE_DUTY = 0.30 など).
// Keil uVision5: QEI ライブラリの入ったプロジェクトで main.cpp をこの内容に置き換えて Build.
#include "mbed.h"
#include "Motor.h"
#include "QEI.h"
#include "adrobo.h"

BusOut led(LED1, LED2, LED3, LED4);
BusIn in(GPIO1, GPIO2, GPIO3, GPIO4);
// 実測 (2026-12-07): プログラム上の MOTOR1x + GPIO1/2 のエンコーダが右輪,
// MOTOR2x + GPIO3/4 が左輪だった. モーターとエンコーダはセットで入れ替える.
QEI qei_left(GPIO3, GPIO4, NC, 48, QEI::X4_ENCODING);    // 左輪
QEI qei_right(GPIO1, GPIO2, NC, 48, QEI::X4_ENCODING);   // 右輪
Motor motor_left(MOTOR21, MOTOR22);    // 左輪
Motor motor_right(MOTOR11, MOTOR12);   // 右輪
Ticker control;

const double sampling_time  = 0.020;   // 速度を計算する周期 [s]
const double move_per_pulse = 0.0005;  // 1パルスあたりの移動量 [m]

// ===== 調整用 =====
const float DRIVE_DUTY = 0.0f;   // 0 = 手で回す. 0.30 などにすると両輪をモーターで回す
// 前進方向に回したときに速度がマイナスになる側は -1 にする
// (2026-12-07 の実測: モーターで前進させると両輪ともマイナスだったので, 入れ替え後はこの組み合わせ)
const int ENC_SIGN_LEFT  = -1;
const int ENC_SIGN_RIGHT =  1;
// ==================

// 割り込みと main で共有する変数は volatile
volatile long   count_left = 0, count_right = 0;   // 累計カウント
volatile double speed_left = 0.0, speed_right = 0.0;  // [m/s]

// 20ms ごとに呼ばれる割り込み処理 (短く終わらせる)
void control_handler() {
    int enc_left  = qei_left.getPulses();
    int enc_right = qei_right.getPulses();
    qei_left.reset();
    qei_right.reset();

    count_left  += ENC_SIGN_LEFT  * enc_left;
    count_right += ENC_SIGN_RIGHT * enc_right;
    speed_left  = ENC_SIGN_LEFT  * move_per_pulse * enc_left  / sampling_time;
    speed_right = ENC_SIGN_RIGHT * move_per_pulse * enc_right / sampling_time;
}

int main() {
    in.mode(PullUp);
    motor_left.setMaxRatio(1.0);
    motor_right.setMaxRatio(1.0);
    motor_left  = DRIVE_DUTY;
    motor_right = DRIVE_DUTY;

    control.attach(&control_handler, sampling_time);

    int n = 0;
    while (1) {
        // 割り込みで書き換わる値をまとめて取り出す
        __disable_irq();
        long   cl = count_left,  cr = count_right;
        double vl = speed_left,  vr = speed_right;
        __enable_irq();

        printf("cnt L:%7ld  R:%7ld   v L:%5d  R:%5d mm/s\r\n",
               cl, cr, (int)(vl * 1000.0), (int)(vr * 1000.0));

        led = (++n) & 0xF;    // 動いている目印
        wait_us(100000);      // 100ms ごとに表示
    }
}
