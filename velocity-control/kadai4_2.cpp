// 課題4 実験4-2: P ゲインのチューニング (KI = 0)
//
// Kp を書き換えてビルドし直さなくても, ボタンで切り替えて何回でも走れる.
//   S2: 次の Kp に切り替える (LED に何番目かを 2 進数で表示. 1 = 0001)
//   S1: 押してから 2 秒後に走り出す → RUN_TIME 秒走って停止 → 記録をシリアルに出す
// 手順: Kp を小さい方から順に走らせ, 車輪が震える (発振する) 最初の Kp を探す.
//       その 1 つ前 (発振直前) の 0.8 倍くらいを最適な Kp にする.
//       細かく探したいときは KP_LIST を書き換える.
//       最適な Kp が決まったら KP_LIST をその値だけにして負荷あり (斜面・箱押し) で走る.
// PC 側: python kadai4_log.py 4-2  (Kp ごとにファイルが分かれて保存される)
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
const double KP_LIST[] = { 8.8 };   // 4-2 の結果: 11 まで安定, 12 で発振 → 11 × 0.8 = 8.8 (負荷あり用)
const double KI        = 0.0;   // 4-2 は P のみ
const double V_REF     = 0.20;  // 目標速度 [m/s]
const float  RUN_TIME  = 3.0f;  // 走行時間 [s] (0.2 m/s で約 60 cm)
// ============================
const int N_KP = sizeof(KP_LIST) / sizeof(KP_LIST[0]);

const int ENC_SIGN_LEFT  = -1;  // 前進でプラスになる向き (kadai3 で確認)
const int ENC_SIGN_RIGHT =  1;

const double sampling_time  = 0.020;
const double move_per_pulse = 0.0005;
const double LPF_GAMMA      = 0.4;

double kp = 0.0;
double speed_left_lpf = 0.0, speed_right_lpf = 0.0;
double i_left = 0.0, i_right = 0.0;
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

    double delta_speed_left  = V_REF - speed_left_lpf;
    double delta_speed_right = V_REF - speed_right_lpf;
    i_left  += delta_speed_left  * sampling_time;
    i_right += delta_speed_right * sampling_time;

    double u_left  = kp * delta_speed_left  + KI * i_left;
    double u_right = kp * delta_speed_right + KI * i_right;
    // 出力は -1〜1 に制限 (はみ出すとモーターの扱いが分からないため)
    if (u_left  >  1.0) u_left  =  1.0;
    if (u_left  < -1.0) u_left  = -1.0;
    if (u_right >  1.0) u_right =  1.0;
    if (u_right < -1.0) u_right = -1.0;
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
    printf("PARAM,%d,%d,%d,%d\r\n", (int)(kp * 1000 + 0.5), (int)(KI * 1000 + 0.5),
           (int)(V_REF * 1000 + 0.5), (int)(RUN_TIME * 1000 + 0.5f));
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
    i_left = i_right = 0.0;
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

    int idx = 0;
    kp = KP_LIST[idx];
    printf("READY: S2 = next Kp, S1 = run.  Kp = %d/1000 (%d/%d)\r\n",
           (int)(kp * 1000 + 0.5), idx + 1, N_KP);
    while (1) {
        led = (idx + 1) & 0xF;
        if (sw2.read() == 0) {
            idx = (idx + 1) % N_KP;
            kp = KP_LIST[idx];
            printf("Kp = %d/1000 (%d/%d)\r\n", (int)(kp * 1000 + 0.5), idx + 1, N_KP);
            wait_release(sw2);
        }
        if (sw1.read() == 0) {
            wait_release(sw1);
            run_once();
        }
        wait_us(10000);
    }
}
