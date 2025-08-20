#include "mbed.h"

BufferedSerial pc(USBTX, USBRX, 115200);
CAN can(PB_12, PB_13);

// volatile: この変数が割り込みなど、プログラムのメインフロー以外で変更される可能性があることをコンパイラに伝える。
// これにより、コンパイラの最適化が抑制され、常にメモリから最新の値が読み込まれることが保証される。
volatile int16_t raw_angle = 0; // エンコーダーの値(0~8191)
int16_t last_raw_angle = 0;
long total_angle = 0; // 積算角度
int32_t round_count = 0; // 回転数
float angle_deg = 0.0f; // 角度 (度)

// CANメッセージ受信時の割り込みハンドラ
void onCanReceived() {
    CANMessage msg;
    if (can.read(msg)) {
        if (msg.id == 0x201) {
            // エンコーダ値はデータの上位2バイト (ビッグエンディアン)
            raw_angle = (msg.data[0] << 8) | msg.data[1];
        }
    }
}

int main() {
    can.frequency(1000000);
    can.attach(&onCanReceived, CAN::RxIrq);

    while (1) {
        // 割り込みを無効にして、安全に値をコピー
        core_util_critical_section_enter();
        int16_t current_raw_angle = raw_angle;
        core_util_critical_section_exit();

        // 角度の差分を計算
        int16_t diff = current_raw_angle - last_raw_angle;

        // エンコーダ値が大きくジャンプした場合
        if (diff > 4096) { // 8191 → 0の方向
            round_count--;
        } else if (diff < -4096) { // 0 → 8191の方向
            round_count++;
        }

        total_angle = round_count * 8192 + current_raw_angle;
        angle_deg = (float)current_raw_angle * 360.0f / 8192.0f;

        printf("Raw: %5d, Angle: %6.2f deg, Rounds: %4d, Total Angle: %8ld\r\n", current_raw_angle, angle_deg, round_count, total_angle);

        // 最後の角度を更新
        last_raw_angle = current_raw_angle;

        // 100ms待機
        wait_ns(1000000);
    }
}
