// 車輪ごとの正転・逆転テスト (CN1 と CN2 の差・ギヤボックスの偏心を調べる)
//
// 必要なライブラリ: Motor, QEI, adrobo (課題3・4 と同じプロジェクトで OK)
// 使い方: ロボットを持ち上げて車輪を浮かせ, S1 を押す. PC 側は wheel_log.py で記録.
//
// 1) 不感帯: デューティを 0 から 0.01 ずつ上げて「動き出す値」, 下げて「止まる値」を測る
// 2) 定速: デューティを固定して 1 秒落ち着かせ, 3 秒間 50ms ごとの速度を取る
//    平均・最小・最大・ばらつき を出す. 1回転ごとに速くなったり遅くなったりする (偏心・きつい所)
//    と, 最小と最大の差 (リップル) が大きくなる.
// 出力 (9600bps, すべて整数):
//   START,<motor>,<dir>,<動き出すデューティ×1000>,<止まるデューティ×1000>
//   DATA,<motor>,<dir>,<duty×1000>,<平均 mm/s>,<最小 mm/s>,<最大 mm/s>,<標準偏差 mm/s>
//   motor: 1 = CN1 (motor_left), 2 = CN2 (motor_right) / dir: 1 = 正 (前進), -1 = 逆
#include "mbed.h"
#include "Motor.h"
#include "QEI.h"
#include "adrobo.h"

BusOut led(LED1, LED2, LED3, LED4);
BusIn in(GPIO1, GPIO2, GPIO3, GPIO4);
Motor motor_left(MOTOR11, MOTOR12);    // CN1
Motor motor_right(MOTOR21, MOTOR22);   // CN2
QEI qei_left(GPIO1, GPIO2, NC, 48, QEI::X4_ENCODING);
QEI qei_right(GPIO3, GPIO4, NC, 48, QEI::X4_ENCODING);
DigitalIn sw1(PB_0, PullUp);           // S1 (押すと 0)

const double MOVE_PER_PULSE = 0.0005;  // [m/パルス] 資料の値
const float  DUTIES[] = { 0.25f, 0.30f, 0.40f, 0.60f };
const int    N_DUTY = sizeof(DUTIES) / sizeof(DUTIES[0]);
const int    WIN_MS = 50;              // 速度を出す区間 [ms]
const int    MOVE_MM_S = 20;           // これより速ければ「回っている」とみなす [mm/s]

void wait_ms_(int ms) { wait_us(ms * 1000); }

void drive(int motor, float v) {
    if (motor == 1) motor_left = v;
    else            motor_right = v;
}

void stop_all() { motor_left = 0.0f; motor_right = 0.0f; }

int pulses(int motor) {   // 前回からのパルス数 (符号付き)
    QEI &q = (motor == 1) ? qei_left : qei_right;
    int p = q.getPulses();
    q.reset();
    return p;
}

// WIN_MS の間の速度 [mm/s] (向きは無視して大きさだけ)
int speed_mm_s(int motor) {
    pulses(motor);
    Timer t;
    t.start();
    wait_ms_(WIN_MS);
    int p = pulses(motor);
    float dt = t.read();
    float v = (float)(MOVE_PER_PULSE * 1000.0 * p / dt);
    return (int)(v < 0 ? -v : v);
}

// 不感帯: 上げて動き出す値, 下げて止まる値
void dead_zone(int motor, int dir) {
    int start = -1, stop = -1;
    for (int d = 0; d <= 1000; d += 10) {
        drive(motor, dir * d / 1000.0f);
        wait_ms_(150);
        if (speed_mm_s(motor) > MOVE_MM_S) { start = d; break; }
    }
    if (start >= 0) {
        for (int d = start; d >= 0; d -= 10) {
            drive(motor, dir * d / 1000.0f);
            wait_ms_(150);
            if (speed_mm_s(motor) <= MOVE_MM_S) { stop = d; break; }
        }
    }
    stop_all();
    printf("START,%d,%d,%d,%d\r\n", motor, dir, start, stop);
    wait_ms_(500);
}

void steady(int motor, int dir, float duty) {
    const int N = 3000 / WIN_MS;
    drive(motor, dir * duty);
    wait_ms_(1000);                 // 落ち着かせる
    long sum = 0, sum2 = 0;
    int vmin = 1000000, vmax = 0;
    for (int i = 0; i < N; i++) {
        int v = speed_mm_s(motor);
        sum += v; sum2 += (long)v * v;
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }
    stop_all();
    int mean = (int)(sum / N);
    long var = sum2 / N - (long)mean * mean;
    int sd = 0;
    while ((long)(sd + 1) * (sd + 1) <= var) sd++;   // 整数の平方根
    printf("DATA,%d,%d,%d,%d,%d,%d,%d\r\n", motor, dir, (int)(duty * 1000 + 0.5f), mean, vmin, vmax, sd);
    wait_ms_(700);                  // 止まるまで待つ
}

int main() {
    in.mode(PullUp);
    motor_left.setMaxRatio(1.0);
    motor_right.setMaxRatio(1.0);
    stop_all();

    printf("READY: lift the wheels and press S1\r\n");
    while (sw1.read() == 1) { led = led ^ 0xF; wait_ms_(200); }
    led = 0x1;
    wait_ms_(1000);

    for (int motor = 1; motor <= 2; motor++) {
        for (int dir = 1; dir >= -1; dir -= 2) {
            led = (motor == 1 ? 0x1 : 0x2) | (dir > 0 ? 0x4 : 0x8);
            dead_zone(motor, dir);
            for (int i = 0; i < N_DUTY; i++) steady(motor, dir, DUTIES[i]);
        }
    }
    stop_all();
    printf("END\r\n");
    led = 0xF;
    while (1) wait_ms_(1000);
}
