// サーボの原点合わせ + 上下 (サーボ2) とドラム (サーボ1) の角度合わせ
//
// 1. 原点合わせ
//    電源を入れると SERVO1〜4 の全部に 1500 us (中立) を出す (LED 全点灯).
//    止まったらホーンを差す. 上下は片腕ホーンを「水平・スライダの方」に向ける.
//
// 2. 上下の角度合わせ
//    S1: 上 → 下 → 中立 → 上 … と切り替える (LED: 上 = LED4, 下 = LED1, 中立 = LED1+LED4). ドラムは動かない
//    PC のシリアル (COM21, 115200) でキーを押して, いま選んでいる位置 (上 / 下) を調整する:
//      +  /  -   : 10 us ずつ増やす / 減らす (約 1°)
//      >  /  <   : 50 us ずつ
//      u / d / c : 上 / 下 / 中立 に動かす (S1 と同じ)
//      t         : ドラムの回る向きの確認 (-30° → 中立 → +30° → 中立)
//      p         : いまの値を表示
//    決まったら表示された LIFT_UP_US / LIFT_DOWN_US を kadai5.cpp に写す.
//    (+ が腕の上向き. 上はスライダが上でつかえない所, 下はペン先が紙に軽く当たる所)
//
// 3. ドラム (サーボ1) の原点と 4 色の位置合わせ (ドラムは SERVO3 につなぐ)
//    中立: 十字ホーンの腕の 1 本を「ドラム軸 → ペン穴」の向きに差す
//          (このときペン穴の上は 2 本目と 3 本目のペンの間 = どのペンも下りない)
//    S2: 色 1 → 色 2 → 色 3 → 色 4 → 中立 → 色 1 … と切り替える (LED: 色の番号, 中立 = LED2+LED3). 上下は動かない
//    1 / 2 / 3 / 4 : 色 1〜4 の位置へ (設計値: 中立から +67.5° / +22.5° / -22.5° / -67.5°)
//                    t で +30° がどちらに回るかを見て, 逆なら r で符号を入れ替える
//    + - > < で選んでいる色の位置を調整. 決まったら DRUM_US を kadai5.cpp に写す.
//
// 制御ボード (adrobo.h): SERVO1 = D9, SERVO2 = D1, SERVO3 = D0, SERVO4 = D10.
// ドラム = SERVO3 だけ. 上下 = SERVO1/2/4 (SERVO1 は接触不良なので 2 か 4 につなぐ).
// 両方つないだままでよい: 上下のキーは上下だけ, ドラムのキーはドラムだけを動かす.
#include "mbed.h"
#include "adrobo.h"

RawSerial pc(USBTX, USBRX);

// 受信は割り込みでリングバッファに貯める. ループで readable() を見ていると,
// 待っている間に届いた文字が取りこぼされる (受信レジスタは 1 文字分しかない)
volatile char rx_buf[128];
volatile int rx_head = 0, rx_tail = 0;
void rx_isr() {
    while (pc.readable()) {
        char c = pc.getc();
        int n = (rx_head + 1) % 128;
        if (n != rx_tail) { rx_buf[rx_head] = c; rx_head = n; }
    }
}
bool rx_ready() { return rx_head != rx_tail; }
char rx_get() {
    char c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % 128;
    return c;
}
BusOut led(LED1, LED2, LED3, LED4);
DigitalIn sw1(PB_0, PullUp);    // S1 (押すと 0)
DigitalIn sw2(PB_1, PullUp);    // S2 (押すと 0)

PwmOut servo1(SERVO1);
PwmOut servo2(SERVO2);
PwmOut servo3(SERVO3);
PwmOut servo4(SERVO4);

const int CENTER_US  = 1500;    // SG90 の中立
const int US_PER_DEG = 10;      // SG90 互換品のおおよその値
const int US_MIN = 500, US_MAX = 2500;

int up_us   = 2310;             // 実機で合わせた値 (2026-12-22, 設計値 2190)
int down_us =  810;             // 設計値: 中立から腕を下へ 69°
int drum_us[4] = { 2380, 1810, 1315, 765 };   // 実機で合わせた値 (2026-12-22)
int pos = 0;                    // 0 = 中立, 1 = 上, 2 = 下, 3〜6 = ドラムの色 1〜4

void set_lift(int us) {
    servo1.pulsewidth_us(us);
    servo2.pulsewidth_us(us);
    servo4.pulsewidth_us(us);
}

void set_drum(int us) {
    servo3.pulsewidth_us(us);
}

int clampu(int us) {
    return us < US_MIN ? US_MIN : us > US_MAX ? US_MAX : us;
}

int cur_us() {
    if (pos == 1) return up_us;
    if (pos == 2) return down_us;
    if (pos >= 3 && pos <= 6) return drum_us[pos - 3];
    return CENTER_US;
}

void print_values() {
    pc.printf("  LIFT_UP_US = %d, LIFT_DOWN_US = %d\r\n", up_us, down_us);
    pc.printf("  DRUM_US[4] = { %d, %d, %d, %d }\r\n", drum_us[0], drum_us[1], drum_us[2], drum_us[3]);
}

void show(bool quiet = false) {
    const char *name[] = { "center", "UP", "DOWN", "color1", "color2", "color3", "color4", "drum center", "lift center" };
    int us = cur_us();
    if (pos == 0)      { set_lift(CENTER_US); set_drum(CENTER_US); }
    else if (pos <= 2 || pos == 8) set_lift(us);   // 上 / 下 / 上下だけの中立 (pos 8)
    else               set_drum(us);   // 色 1〜4 とドラムだけの中立 (pos 7)
    if (pos == 0)      led = 0xF;
    else if (pos == 1) led = 0x8;
    else if (pos == 2) led = 0x1;
    else if (pos == 7) led = 0x6;               // ドラムの中立 (LED2 と LED3)
    else if (pos == 8) led = 0x9;               // 上下の中立 (LED1 と LED4)
    else               led = 0x1 << (pos - 3);   // 色の番号の LED
    if (!quiet) {
        pc.printf("%-6s %4d us (%+d deg)\r\n", name[pos], us, (us - CENTER_US) / US_PER_DEG);
        print_values();
    }
    // Web のスライダ (servo_web.html) 用: VAL pos up down d1 d2 d3 d4
    pc.printf("VAL %d %d %d %d %d %d %d\r\n", pos, up_us, down_us, drum_us[0], drum_us[1], drum_us[2], drum_us[3]);
}

void adjust(int d) {
    if (pos == 1)      up_us = clampu(up_us + d);
    else if (pos == 2) down_us = clampu(down_us + d);
    else if (pos >= 3 && pos <= 6) drum_us[pos - 3] = clampu(drum_us[pos - 3] + d);
    else {
        pc.printf("select u / d / 1-4 first\r\n");
        return;
    }
    show();
}

void reverse_drum() {           // ドラムの回る向きが逆のとき: 中立をはさんで反転
    for (int i = 0; i < 4; i++) drum_us[i] = clampu(2 * CENTER_US - drum_us[i]);
    pc.printf("drum direction reversed\r\n");
    show();
}

void direction_test() {
    const int seq[] = { -30, 0, 30, 0 };
    for (int i = 0; i < 4; i++) {
        set_drum(CENTER_US + seq[i] * US_PER_DEG);   // ドラムだけ
        led = (seq[i] < 0) ? 0x1 : (seq[i] > 0) ? 0x8 : 0xF;
        pc.printf("test %+d deg\r\n", seq[i]);
        wait_us(1000000);
    }
    show();
}

// Web のスライダから: "#<場所>,<us>\n" で値を直接入れてその位置へ動かす.
// 場所: 1 = 上, 2 = 下, 3〜6 = 色 1〜4, 7 = ドラムの中立, 8 = 上下の中立, 0 = 両方中立 (us は無視)
void set_command() {
    char buf[16];
    int n = 0;
    Timer t;
    t.start();
    while (n < 15 && t.read_ms() < 200) {
        if (rx_ready()) {
            char c = rx_get();
            if (c == '\n' || c == '\r') break;
            buf[n++] = c;
        }
    }
    buf[n] = 0;
    int slot = -1, us = 0;
    if (sscanf(buf, "%d,%d", &slot, &us) < 1 || slot < 0 || slot > 8) {
        pc.printf("bad command: #%s\r\n", buf);
        return;
    }
    us = clampu(us);
    if (slot == 1) up_us = us;
    else if (slot == 2) down_us = us;
    else if (slot >= 3 && slot <= 6) drum_us[slot - 3] = us;
    pos = slot;
    show(true);
}

int main() {
    pc.baud(115200);
    pc.attach(&rx_isr, RawSerial::RxIrq);   // Web のスライダの反応を良くするため 9600 から上げた (miniterm も 115200 で開く)
    servo1.period_ms(20);
    servo2.period_ms(20);
    servo3.period_ms(20);
    servo4.period_ms(20);
    pos = 0;
    pc.printf("\r\nSERVO CAL: S1 = lift center/UP/DOWN, S2 = drum center/color1-4, keys + - > < u d c 1 2 3 4 r t p\r\n");
    show();

    while (1) {
        if (sw1.read() == 0) {
            pos = (pos == 1) ? 2 : (pos == 2) ? 8 : 1;   // 上 → 下 → 中立. ドラムは動かさない
            show();
            wait_us(30000);
            while (sw1.read() == 0) wait_us(10000);
            wait_us(30000);
        }
        if (sw2.read() == 0) {          // S2: ドラムを 中立 → 色1〜4 → 中立
            pos = (pos >= 3 && pos < 6) ? pos + 1 : (pos == 6) ? 7 : 3;   // 上下は動かさない
            show();
            wait_us(30000);
            while (sw2.read() == 0) wait_us(10000);
            wait_us(30000);
        }
        if (rx_ready()) {
            int c = rx_get();
            switch (c) {
                case '+': case '=': adjust(+10); break;
                case '-': case '_': adjust(-10); break;
                case '>': case '.': adjust(+50); break;
                case '<': case ',': adjust(-50); break;
                case 'u': pos = 1; show(); break;
                case 'd': pos = 2; show(); break;
                case 'c': pos = 0; show(); break;
                case '1': case '2': case '3': case '4': pos = 3 + (c - '1'); show(); break;
                case 'r': reverse_drum(); break;
                case 't': direction_test(); break;
                case 'p': show(); break;
                case '#': set_command(); break;
                default: break;
            }
        }
        if (!rx_ready()) wait_us(2000);
    }
}
