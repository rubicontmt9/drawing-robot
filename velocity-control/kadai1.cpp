// 課題1: 両輪デューティ比 1.0 (全力) で走らせ, 最高速度を測る
//
//   S1: 押してから 2 秒後に走り出す → RUN_TIME 秒走って停止 → 記録をシリアルに出す
//   (S2 は使わない)
// PC 側: python kadai4_log.py 1   (logs/1_Kp0_Ki0_V1_*.csv に保存. 「目標」欄はデューティ比 1.0 の意味)
// 速度はエンコーダで 20 ms ごとに測る. 加速が終わった後の区間の距離と時間から最高速度を出す.
// ビルドには -Os balanced オプションが必要 (資料より).
#include "mbed.h"
#include "Motor.h"
#include "QEI.h"
#include "adrobo.h"

BusOut led(LED1, LED2, LED3, LED4);
BusIn in(GPIO1, GPIO2, GPIO3, GPIO4);
DigitalIn sw1(PB_0, PullUp);           // S1 (押すと 0)
DigitalIn sw2(PB_1, PullUp);           // S2 (押すと 0)
// kadai3 で確認した組み合わせ: MOTOR2x + GPIO3/4 が左輪, MOTOR1x + GPIO1/2 が右輪
QEI qei_left(GPIO3, GPIO4, NC, 48, QEI::X4_ENCODING);
QEI qei_right(GPIO1, GPIO2, NC, 48, QEI::X4_ENCODING);
// 4-2 の記録 (2026-12-12) から, MOTOR2x が GPIO1/2 側, MOTOR1x が GPIO3/4 側の車輪を回していた
// (指令と速度が左右で入れ替わっていた) ので, エンコーダに合わせてモーターを入れ替え
Motor motor_left(MOTOR11, MOTOR12);    // GPIO3/4 のエンコーダの車輪
Motor motor_right(MOTOR21, MOTOR22);   // GPIO1/2 のエンコーダの車輪
Ticker control;

// ===== 調整用パラメータ =====
const float  DUTY      = 1.0f;  // 全力
const float  RUN_TIME  = 1.5f;  // 走行時間 [s] (最高速度 0.7 m/s なら約 1 m. 場所に合わせて変える)
// ============================
const double KP = 0.0, KI = 0.0;   // ロガーの書式に合わせるためだけの値 (制御はしない)

const int ENC_SIGN_LEFT  = -1;  // 前進でプラスになる向き (kadai3 で確認)
const int ENC_SIGN_RIGHT =  1;

const double sampling_time  = 0.020;
const double move_per_pulse = 0.0005;
const double LPF_GAMMA      = 0.4;

double v_ref = 0.0;
double speed_left_lpf = 0.0, speed_right_lpf = 0.0;
long   pulse_sum_left = 0, pulse_sum_right = 0;

const int MAX_N = 500;                            // 10 秒分
short log_vl[MAX_N], log_vr[MAX_N], log_ul[MAX_N], log_ur[MAX_N];
volatile int n_log = 0;
volatile bool running = false;

double low_pass_filter(double val, double pre_val, double gamma) {
    return gamma * pre_val + (1.0 - gamma) * val;
}

short to_short(double x) {
    if (x >  32767.0) return  32767;
    if (x < -32768.0) return -32768;
    return (short)x;
}

void control_handler() {
    int enc_left  = ENC_SIGN_LEFT  * qei_left.getPulses();
    int enc_right = ENC_SIGN_RIGHT * qei_right.getPulses();
    qei_left.reset();
    qei_right.reset();
    if (!running) {
        motor_left = 0.0f;
        motor_right = 0.0f;
        return;
    }
    pulse_sum_left  += enc_left;
    pulse_sum_right += enc_right;

    double speed_left  = move_per_pulse * enc_left  / sampling_time;
    double speed_right = move_per_pulse * enc_right / sampling_time;
    speed_left_lpf  = low_pass_filter(speed_left,  speed_left_lpf,  LPF_GAMMA);
    speed_right_lpf = low_pass_filter(speed_right, speed_right_lpf, LPF_GAMMA);

    // 開ループで全力 (速度制御はしない)
    double u_left  = DUTY;
    double u_right = DUTY;
    motor_left  = u_left;
    motor_right = u_right;

    if (n_log < MAX_N) {
        log_vl[n_log] = to_short(speed_left_lpf  * 1000.0);
        log_vr[n_log] = to_short(speed_right_lpf * 1000.0);
        log_ul[n_log] = to_short(u_left  * 1000.0);
        log_ur[n_log] = to_short(u_right * 1000.0);
        n_log++;
    }
}

void dump() {
    printf("PARAM,%d,%d,%d,%d\r\n", (int)(KP * 1000 + 0.5), (int)(KI * 1000 + 0.5),
           (int)(v_ref * 1000 + 0.5), (int)(RUN_TIME * 1000 + 0.5f));
    for (int k = 0; k < n_log; k++) {
        printf("S,%d,%d,%d,%d,%d\r\n", k * 20, log_vl[k], log_vr[k], log_ul[k], log_ur[k]);
    }
    printf("DIST,%d,%d\r\n", (int)(pulse_sum_left * move_per_pulse * 1000),
           (int)(pulse_sum_right * move_per_pulse * 1000));
    printf("END\r\n");
}

void run_once() {
    // 状態をリセット
    speed_left_lpf = speed_right_lpf = 0.0;
    pulse_sum_left = pulse_sum_right = 0;
    n_log = 0;

    for (int k = 0; k < 10; k++) {      // 2 秒待つ (手を離す時間)
        led = (k % 2) ? 0x0 : 0xF;
        wait_us(200000);
    }
    qei_left.reset();
    qei_right.reset();
    running = true;
    Timer t;
    t.start();
    while (t.read() < RUN_TIME && n_log < MAX_N) wait_us(10000);
    running = false;                    // 次の割り込みでモーターを止める
    wait_us(100000);
    motor_left = 0.0f;
    motor_right = 0.0f;
    dump();
}

void wait_release(DigitalIn &sw) {
    wait_us(30000);
    while (sw.read() == 0) wait_us(10000);
    wait_us(30000);
}

int main() {
    in.mode(PullUp);
    motor_left.setMaxRatio(1.0);
    motor_right.setMaxRatio(1.0);
    motor_left = 0.0f;
    motor_right = 0.0f;
    control.attach(&control_handler, sampling_time);   // running = false の間はモーター 0

    v_ref = DUTY;                      // ロガーの「目標」欄にデューティ比を入れる
    printf("READY: S1 = run at duty %d/1000 for %d ms\r\n", (int)(DUTY * 1000 + 0.5f), (int)(RUN_TIME * 1000 + 0.5f));
    while (1) {
        led = 0x1;
        if (sw1.read() == 0) {
            wait_release(sw1);
            run_once();
        }
        wait_us(10000);
    }
}
