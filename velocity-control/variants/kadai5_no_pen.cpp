// 課題5: 軌道制御で図形 (鉢つきの花, 4 色) を描く
//
// Lect-3 の方法: 100 ms ごとに path_data.h の次の車輪速度 {右, 左} [mm/s] を目標にして,
// 20 ms ごとの PI 速度制御 (課題4 で決めた Kp 8.8, Ki 10) で追従する.
//
//   S1: 押してから 2 秒後に走り出す → 最後まで走って停止 → 記録をシリアルに出す
//   S2: 記録をもう一度シリアルに出す
// PC 側: python kadai5_log.py   (記録から計算した軌跡を計画と重ねて保存)
//
// ペン切替モジュール (サーボ 2 個) は USE_PEN を 1 にすると動かす. 0 なら車輪だけ動く.
// USE_DRUM 0 (ドラムのサーボが故障中): 色替えの行でロボットが止まって待つ.
//   LED が色の番号で点滅している間に手でドラムを回して色を合わせ, S1 を押すと
//   0.8 s 後にペンが下りて続きを走る. ドラムは SERVO3, 上下は SERVO2 か SERVO4 (SERVO1 は接触不良).
// path_data.h と pen_events.h は main.cpp と同じフォルダに置く.
// ビルドには -Os balanced オプションが必要 (資料より).
#include "mbed.h"
#include "Motor.h"
#include "QEI.h"
#include "adrobo.h"
#include "path_data.h"      // velo_data[] = {右, 左, 右, 左, ...} [mm/s], MaxNum (trajectory-plan/plan_flower.py で生成)
#include "pen_events.h"     // ペンの上げ下げ・色替えをする行 (make_pen_events.py で生成)

// ===== 設定 =====
#define USE_PEN 0                   // 1: ペン切替モジュールを動かす / 0: 動かさない
#define USE_DRUM 0                  // 1: ドラムもサーボで回す (SERVO3) / 0: ドラムは手で回す
#define PAUSE_FOR_COLOR 1           // USE_DRUM 0 のとき: 1 = 色替えの行で止まって S1 を待つ / 0 = 止まらず通しで描く (色はそのまま)
const double KP = 8.8;              // 課題4 で決めた値
const double KI = 10.0;
// 位置の遅れを直す制御 (速度だけの PI だと車輪が 5〜15 cm 遅れて向きが大きくずれたので追加)
//   出力 = FF (目標速度から決めた出力) + KPP x (目標位置 - 実際の位置) + KV x (目標速度 - 実際の速度)
#define USE_POS_CTRL 1              // 0 = Lect-3 どおりの速度 PI だけ
const double KPP = 60.0;            // 位置の遅れ 1 mm につき出力 0.06
const double KV  = 4.0;             // 速度の差に掛ける (振動を抑える)
const double FF_GAIN = 2.0;         // 目標速度 [m/s] → 出力 (12/21 の記録: 0.11 m/s に出力 約 0.5 が要った)
const double FF_DEAD = 0.20;        // 動き出しに要る分
// ペン切替モジュール (USE_PEN 1 のときだけ使う). ピンと角度は実物に合わせて決める
// ドラム = SERVO3 (D0). 上下 = SERVO1/2/4 の全部に同じ信号を出す (SERVO1 は接触不良なので 2 か 4 につなぐ)
const int DRUM_US[4] = { 2380, 1810, 1315, 765 };    // 色 1〜4 の位置 [us]. 実機で合わせた値 (servo_web.html, 2026-12-22)
const int LIFT_UP_US   = 2310;      // ペン上げ: servo_web.html で合わせた値 (2026-12-22). 設計値は 2190 [+ が腕の上向き]
const int LIFT_DOWN_US =  810;      // ペン下ろし: 中立から腕を下へ 69°. 実機で確認
#if USE_DRUM
const int DRUM_SETTLE_TICKS = 58;   // ドラムを回してからペンを下ろすまで [20 ms 単位] = 1.16 s (色替えの停止は 2 s)
#else
const int DRUM_SETTLE_TICKS = 40;   // S1 を押してからペンを下ろすまで [20 ms 単位] = 0.8 s
#endif
// ドラムを回したあと左右に振って, ペンを上下機構の上に落ち着かせる
const int DRUM_SHAKE_US    = 60;    // 振る幅 [us] (約 6°)
const int DRUM_SHAKE_START = 25;    // 回し始めてから振り始めるまで [20 ms 単位] = 0.5 s
const int DRUM_SHAKE_STEP  = 6;     // 片側に振っている時間 [20 ms 単位] = 0.12 s
const int DRUM_SHAKE_NUM   = 4;     // 振る回数 (右, 左, 右, 左). このあと元の位置に戻す
// ================

BusOut led(LED1, LED2, LED3, LED4);
BusIn in(GPIO1, GPIO2, GPIO3, GPIO4);
DigitalIn sw1(PB_0, PullUp);           // S1 (押すと 0)
DigitalIn sw2(PB_1, PullUp);           // S2 (押すと 0)
// 課題4 と同じ組み合わせ: MOTOR1x + GPIO3/4 が左輪, MOTOR2x + GPIO1/2 が右輪
QEI qei_left(GPIO3, GPIO4, NC, 48, QEI::X4_ENCODING);
QEI qei_right(GPIO1, GPIO2, NC, 48, QEI::X4_ENCODING);
Motor motor_left(MOTOR11, MOTOR12);
Motor motor_right(MOTOR21, MOTOR22);
Ticker control;
#if USE_PEN
PwmOut servo_lift(SERVO1);
PwmOut servo_lift2(SERVO2);
PwmOut servo_lift4(SERVO4);
#if USE_DRUM
PwmOut servo_drum(SERVO3);
#endif
#endif

const int ENC_SIGN_LEFT  = -1;  // 前進でプラスになる向き (kadai3 で確認)
const int ENC_SIGN_RIGHT =  1;
const double sampling_time  = 0.020;
const double move_per_pulse = 0.0005;
const double LPF_GAMMA      = 0.4;

double speed_left_ref = 0.0, speed_right_ref = 0.0;
double speed_left_lpf = 0.0, speed_right_lpf = 0.0;
double i_left = 0.0, i_right = 0.0;
double pos_ref_left = 0.0, pos_ref_right = 0.0;   // 目標の車輪の位置 [m] (目標速度の積算)
long pos_pulse_left = 0, pos_pulse_right = 0;     // 実際の車輪の位置 [パルス]
int t_cnt = 0;                  // 20 ms のカウンター
int vpath_idx = 0;              // 軌道データ配列の Index
int ev_idx = 0;                 // 次に実行するペンの動作
int pen_down_timer = -1;        // ドラムを回した後, ペンを下ろすまでの残り [20 ms]
volatile bool paused = false;   // 色替え待ち (USE_DRUM 0 のとき)
volatile int wait_color = 0;    // 待っている色の番号
volatile bool running = false;

// 100 ms ごとに, その間に進んだ距離から求めた実際の車輪速度 [mm/s] を記録する
short log_vl[MaxNum], log_vr[MaxNum];
int pulse_100_left = 0, pulse_100_right = 0;
volatile int n_log = 0;

double low_pass_filter(double val, double pre_val, double gamma) {
    return gamma * pre_val + (1.0 - gamma) * val;
}

void pen_lift(bool down) {
#if USE_PEN
    int us = down ? LIFT_DOWN_US : LIFT_UP_US;
    servo_lift.pulsewidth_us(us);
    servo_lift2.pulsewidth_us(us);
    servo_lift4.pulsewidth_us(us);
#endif
}

int drum_color = 0;             // 今選んでいる色
void pen_color(int c) {
    drum_color = c;
#if USE_PEN && USE_DRUM
    servo_drum.pulsewidth_us(DRUM_US[c]);
#endif
}

// ドラムを回してから e ティック目の動き: 左右に振って, 最後に元の位置へ戻す
void drum_shake(int e) {
#if USE_PEN && USE_DRUM
    int k = e - DRUM_SHAKE_START;
    if (k < 0 || k % DRUM_SHAKE_STEP != 0) return;
    k /= DRUM_SHAKE_STEP;
    if (k < DRUM_SHAKE_NUM)       servo_drum.pulsewidth_us(DRUM_US[drum_color] + ((k % 2) ? -DRUM_SHAKE_US : DRUM_SHAKE_US));
    else if (k == DRUM_SHAKE_NUM) servo_drum.pulsewidth_us(DRUM_US[drum_color]);
#endif
}

// vpath_idx 行目に入ったときに, その行で決められたペンの動作をする
void do_pen_events() {
    while (ev_idx < PEN_EVENT_NUM && pen_event_row[ev_idx] <= vpath_idx) {
        int a = pen_event_act[ev_idx];
        if (a == PEN_UP) {
            pen_lift(false);
            led = 0x1;
        } else {                       // 色を選んでからペンを下ろす
            pen_lift(false);
#if USE_PEN && !USE_DRUM && PAUSE_FOR_COLOR
            wait_color = a;            // 止まって S1 を待つ (手でドラムを回す)
            paused = true;
#else
            pen_color(a);
            pen_down_timer = DRUM_SETTLE_TICKS;
            led = 0x1 << ((a % 3) + 1);
#endif
        }
        ev_idx++;
    }
}

void control_handler() {
    int enc_left  = ENC_SIGN_LEFT  * qei_left.getPulses();
    int enc_right = ENC_SIGN_RIGHT * qei_right.getPulses();
    qei_left.reset();
    qei_right.reset();
    if (running) {                     // 止まっている間 (色替え待ち) に動いた分も数える
        pos_pulse_left  += enc_left;
        pos_pulse_right += enc_right;
    }
    if (!running || paused) {
        motor_left = 0.0f;
        motor_right = 0.0f;
        speed_left_lpf = speed_right_lpf = 0.0;   // 止まっている間は PI をリセット
        i_left = i_right = 0.0;
        return;
    }
    double speed_left  = move_per_pulse * enc_left  / sampling_time;
    double speed_right = move_per_pulse * enc_right / sampling_time;
    speed_left_lpf  = low_pass_filter(speed_left,  speed_left_lpf,  LPF_GAMMA);
    speed_right_lpf = low_pass_filter(speed_right, speed_right_lpf, LPF_GAMMA);
    pulse_100_left  += enc_left;
    pulse_100_right += enc_right;

    /*------------------ Lect-3 の書き換え部分 ------------------*/
    if (t_cnt == 5) {                  // 100 ms ごとに次の行へ
        if (n_log < MaxNum) {          // 今の行の間に実際に出た速度を記録
            log_vl[n_log] = (short)(pulse_100_left  * move_per_pulse / 0.1 * 1000.0);
            log_vr[n_log] = (short)(pulse_100_right * move_per_pulse / 0.1 * 1000.0);
            n_log++;
        }
        pulse_100_left = pulse_100_right = 0;
        vpath_idx++;
        t_cnt = 0;
        do_pen_events();
    }
    if (vpath_idx < MaxNum) {          // 右車輪と左車輪の目標値
        speed_right_ref = (double)velo_data[vpath_idx * 2]     / 1000.0;
        speed_left_ref  = (double)velo_data[vpath_idx * 2 + 1] / 1000.0;
    } else {                           // 軌道が終わったら停止
        speed_right_ref = 0.0;
        speed_left_ref  = 0.0;
    }
    if (pen_down_timer > 0) {
        --pen_down_timer;
        drum_shake(DRUM_SETTLE_TICKS - pen_down_timer);
        if (pen_down_timer == 0) pen_lift(true);
    }
    double delta_speed_left  = speed_left_ref  - speed_left_lpf;
    double delta_speed_right = speed_right_ref - speed_right_lpf;
    i_left  += delta_speed_left  * sampling_time;
    i_right += delta_speed_right * sampling_time;
#if USE_POS_CTRL
    pos_ref_left  += speed_left_ref  * sampling_time;
    pos_ref_right += speed_right_ref * sampling_time;
    double e_left  = pos_ref_left  - pos_pulse_left  * move_per_pulse;
    double e_right = pos_ref_right - pos_pulse_right * move_per_pulse;
    double ff_left  = FF_GAIN * speed_left_ref;
    double ff_right = FF_GAIN * speed_right_ref;
    if (speed_left_ref  > 0.0) ff_left  += FF_DEAD; else if (speed_left_ref  < 0.0) ff_left  -= FF_DEAD;
    if (speed_right_ref > 0.0) ff_right += FF_DEAD; else if (speed_right_ref < 0.0) ff_right -= FF_DEAD;
    double u_left  = ff_left  + KPP * e_left  + KV * delta_speed_left;
    double u_right = ff_right + KPP * e_right + KV * delta_speed_right;
#else
    double u_left  = KP * delta_speed_left  + KI * i_left;
    double u_right = KP * delta_speed_right + KI * i_right;
#endif
    if (u_left  >  1.0) u_left  =  1.0;
    if (u_left  < -1.0) u_left  = -1.0;
    if (u_right >  1.0) u_right =  1.0;
    if (u_right < -1.0) u_right = -1.0;
    motor_left  = u_left;
    motor_right = u_right;
    t_cnt++;                           // 20 ms ループの実行回数
    /*------------------------------------------------------------*/
}

// 記録をマイコンのフラッシュ (最後の 4 KB) に残す. USB を外して走らせても,
// あとで USB を挿して S2 を押せば読み出せる (挿したときのリセットで RAM は消えるため).
#define LOG_FLASH_ADDR 0x0800F000u
#define LOG_MAGIC      0x4B35u
#define LOG_FLASH_ROWS 1023

void save_log() {
    int n = (n_log > LOG_FLASH_ROWS) ? LOG_FLASH_ROWS : n_log;
    FLASH_EraseInitTypeDef er;
    uint32_t page_err = 0;
    er.TypeErase = FLASH_TYPEERASE_PAGES;
    er.PageAddress = LOG_FLASH_ADDR;
    er.NbPages = 2;
    HAL_FLASH_Unlock();
    HAL_FLASHEx_Erase(&er, &page_err);
    uint32_t a = LOG_FLASH_ADDR;
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, a, LOG_MAGIC); a += 2;
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, a, (uint16_t)n); a += 2;
    for (int k = 0; k < n; k++) {
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, a, (uint16_t)log_vr[k]); a += 2;
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, a, (uint16_t)log_vl[k]); a += 2;
    }
    HAL_FLASH_Lock();
}

void dump() {
    const uint16_t *f = (const uint16_t *)LOG_FLASH_ADDR;
    int n = n_log;
    bool from_flash = false;
    if (n == 0 && f[0] == LOG_MAGIC && f[1] <= LOG_FLASH_ROWS) {   // RAM が空ならフラッシュから
        n = f[1];
        from_flash = true;
    }
    printf("PATH,%d,%d\r\n", MaxNum, n);
    for (int k = 0; k < n; k++) {
        // 行番号, 計画 右, 計画 左, 実際 右, 実際 左 [mm/s]
        int vr = from_flash ? (short)f[2 + 2 * k] : log_vr[k];
        int vl = from_flash ? (short)f[3 + 2 * k] : log_vl[k];
        int pr = (k < MaxNum) ? velo_data[k * 2] : 0;
        int pl = (k < MaxNum) ? velo_data[k * 2 + 1] : 0;
        printf("P,%d,%d,%d,%d,%d\r\n", k, pr, pl, vr, vl);
    }
    printf("END\r\n");
}

void wait_release(DigitalIn &sw);

void run_once() {
    speed_left_lpf = speed_right_lpf = 0.0;
    i_left = i_right = 0.0;
    pos_ref_left = pos_ref_right = 0.0;
    pos_pulse_left = pos_pulse_right = 0;
    t_cnt = 0;
    vpath_idx = 0;
    ev_idx = 0;
    pen_down_timer = -1;
    paused = false;
    n_log = 0;
    pulse_100_left = pulse_100_right = 0;
    pen_lift(false);

    for (int k = 0; k < 10; k++) {      // 2 秒待つ (手を離す時間)
        led = (k % 2) ? 0x0 : 0xF;
        wait_us(200000);
    }
    led = 0x1;
    qei_left.reset();
    qei_right.reset();
    do_pen_events();                    // 0 行目の動作
    running = true;
    int blink = 0;
    while (vpath_idx < MaxNum + 5) {    // 最後の行の後 0.5 s 止まって待つ
        if (paused) {                   // 色替え待ち: 色の番号 (1〜4) の LED を点滅
            led = (++blink / 10 % 2) ? (0x1 << wait_color) : 0x0;
            if (sw1.read() == 0) {
                wait_release(sw1);
                led = 0x1 << wait_color;
                pen_down_timer = DRUM_SETTLE_TICKS;   // 0.8 s 後にペンを下ろす
                paused = false;
            }
        }
        wait_us(20000);
    }
    running = false;
    wait_us(100000);
    motor_left = 0.0f;
    motor_right = 0.0f;
    pen_lift(false);
    save_log();
    led = 0xF;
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
#if USE_PEN
    servo_lift.period_ms(20);
    servo_lift2.period_ms(20);
    servo_lift4.period_ms(20);
#if USE_DRUM
    servo_drum.period_ms(20);
    pen_color(0);
#endif
#endif
    pen_lift(false);
    control.attach(&control_handler, sampling_time);

    printf("READY: S1 = run path (%d rows, %d s), S2 = dump log. USE_PEN = %d, USE_DRUM = %d\r\n",
           MaxNum, MaxNum / 10, USE_PEN, USE_DRUM);
    while (1) {
        if (sw1.read() == 0) {
            wait_release(sw1);
            run_once();
        }
        if (sw2.read() == 0) {
            wait_release(sw2);
            dump();
        }
        wait_us(10000);
    }
}
