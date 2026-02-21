#include <Arduino.h>
#include <driver/twai.h>
#include <cstring>

namespace {
// CANトランシーバ接続ピン
constexpr gpio_num_t CAN_TX = GPIO_NUM_16;
constexpr gpio_num_t CAN_RX = GPIO_NUM_4;
constexpr uint16_t MOTOR_CAN_ID = 0x001;
constexpr uint32_t SERIAL_BAUD = 115200;

// 直付け給電なら false のままでOK。
constexpr bool USE_MOSFET_POWER_PIN = false;
constexpr uint8_t MOSFET_POWER_PIN = 27;

constexpr uint32_t CTRL_MODE_REGISTER = 0x0A;
constexpr uint32_t CTRL_MODE_VELOCITY = 3;
constexpr uint16_t CONFIG_WRITE_ID = 0x7FF;
// 速度モード指令フレームIDは 0x200 + CAN_ID
constexpr uint16_t SPEED_CMD_BASE_ID = 0x200;
// マニュアル既定のフィードバックID (MST_ID)
constexpr uint16_t FEEDBACK_ID_DEFAULT = 0x000;

constexpr float SPEED_POSITIVE = 6.283f; // rad/s
constexpr float SPEED_NEGATIVE = -6.283f;
constexpr uint32_t PHASE_MOVE_MS = 5000;
constexpr uint32_t PHASE_STOP_MS = 2000;
constexpr uint32_t SPEED_SEND_INTERVAL_MS = 50;

enum class SequencePhase {
    // +速度 -> 停止 -> -速度 -> 停止 をループ
    MovePositive,
    StopAfterPositive,
    MoveNegative,
    StopAfterNegative,
};

SequencePhase phase = SequencePhase::MovePositive;
uint32_t phase_started_at_ms = 0;
uint32_t last_speed_send_at_ms = 0;
bool twai_ready = false;

bool send_can_standard_8bytes(uint16_t id, const uint8_t data[8]) {
    twai_message_t tx{};
    tx.identifier = id;
    tx.extd = 0;
    tx.rtr = 0;
    tx.data_length_code = 8;
    std::memcpy(tx.data, data, 8);
    return twai_transmit(&tx, pdMS_TO_TICKS(10)) == ESP_OK;
}

bool send_special_motor_command(uint8_t command) {
    // DM系で使われる特殊コマンド形式 (0xFC:Enable / 0xFD:Disable / 0xFE:Zero)
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, command};
    const bool ok = send_can_standard_8bytes(MOTOR_CAN_ID, data);
    Serial.printf("[DM-S3519] special cmd=0x%02X id=0x%03X (%s)\n", command, MOTOR_CAN_ID, ok ? "OK" : "FAIL");
    return ok;
}

bool send_can_standard_4bytes(uint16_t id, const uint8_t data[4]) {
    twai_message_t tx{};
    tx.identifier = id;
    tx.extd = 0;
    tx.rtr = 0;
    tx.data_length_code = 4;
    std::memcpy(tx.data, data, 4);
    return twai_transmit(&tx, pdMS_TO_TICKS(10)) == ESP_OK;
}

void write_ctrl_mode_velocity() {
    // CAN設定コマンド:
    // ID=0x7FF, D2=0x55(write), D3=RID(0x0A), D4..D7=3(velocity mode)
    uint8_t data[8] = {};
    data[0] = static_cast<uint8_t>(MOTOR_CAN_ID & 0xFF);
    data[1] = static_cast<uint8_t>((MOTOR_CAN_ID >> 8) & 0xFF);
    data[2] = 0x55;
    data[3] = static_cast<uint8_t>(CTRL_MODE_REGISTER);
    data[4] = static_cast<uint8_t>(CTRL_MODE_VELOCITY & 0xFF);
    data[5] = static_cast<uint8_t>((CTRL_MODE_VELOCITY >> 8) & 0xFF);
    data[6] = static_cast<uint8_t>((CTRL_MODE_VELOCITY >> 16) & 0xFF);
    data[7] = static_cast<uint8_t>((CTRL_MODE_VELOCITY >> 24) & 0xFF);

    const bool ok = send_can_standard_8bytes(CONFIG_WRITE_ID, data);
    Serial.printf("[DM-S3519] write CTRL_MODE=3 (%s)\n", ok ? "OK" : "FAIL");
}

void send_velocity(float v_des_rad_s) {
    // 速度モードでは payload は float(4byte, little-endian)
    uint8_t payload[4] = {};
    std::memcpy(payload, &v_des_rad_s, sizeof(float));
    const uint16_t id = SPEED_CMD_BASE_ID + MOTOR_CAN_ID;
    const bool ok = send_can_standard_4bytes(id, payload);
    Serial.printf("[DM-S3519] speed=%.3f rad/s id=0x%03X (%s)\n", v_des_rad_s, id, ok ? "OK" : "FAIL");
}

void poll_feedback() {
    twai_message_t rx{};
    if (twai_receive(&rx, 0) != ESP_OK) {
        return;
    }
    if (rx.extd || rx.rtr) {
        return;
    }
    if (rx.identifier == FEEDBACK_ID_DEFAULT && rx.data_length_code >= 1) {
        const uint8_t d0 = rx.data[0];
        // d0下位4bit=ID, 上位4bit=状態/エラー
        // 例: 0=Disabled, 1=Enabled (マニュアル記載)
        const uint8_t id_low = d0 & 0x0F;
        const uint8_t err_high = (d0 >> 4) & 0x0F;
        Serial.printf(
            "[DM-S3519] feedback id=0x%03X d0=0x%02X (id_low=%u err_high=%u)\n",
            rx.identifier,
            d0,
            id_low,
            err_high
        );
    }
}

void update_phase(uint32_t now_ms) {
    // 非ブロッキングで相を進める。delay()で長時間止めない。
    const uint32_t elapsed = now_ms - phase_started_at_ms;
    switch (phase) {
        case SequencePhase::MovePositive:
            if (elapsed >= PHASE_MOVE_MS) {
                phase = SequencePhase::StopAfterPositive;
                phase_started_at_ms = now_ms;
            }
            break;
        case SequencePhase::StopAfterPositive:
            if (elapsed >= PHASE_STOP_MS) {
                phase = SequencePhase::MoveNegative;
                phase_started_at_ms = now_ms;
            }
            break;
        case SequencePhase::MoveNegative:
            if (elapsed >= PHASE_MOVE_MS) {
                phase = SequencePhase::StopAfterNegative;
                phase_started_at_ms = now_ms;
            }
            break;
        case SequencePhase::StopAfterNegative:
            if (elapsed >= PHASE_STOP_MS) {
                phase = SequencePhase::MovePositive;
                phase_started_at_ms = now_ms;
            }
            break;
    }
}

float target_speed_for_phase() {
    switch (phase) {
        case SequencePhase::MovePositive:
            return SPEED_POSITIVE;
        case SequencePhase::StopAfterPositive:
            return 0.0f;
        case SequencePhase::MoveNegative:
            return SPEED_NEGATIVE;
        case SequencePhase::StopAfterNegative:
            return 0.0f;
    }
    return 0.0f;
}

bool init_twai() {
    // DM-S3519 既定の 1Mbps で起動
    const twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
    const twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
    const twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        return false;
    }
    return twai_start() == ESP_OK;
}
} // namespace

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(500);

    Serial.println("[DM-S3519] velocity mode test start");
    Serial.printf("[DM-S3519] CAN TX=%d RX=%d CAN_ID=%u baud=1Mbps\n", CAN_TX, CAN_RX, MOTOR_CAN_ID);

    if (USE_MOSFET_POWER_PIN) {
        pinMode(MOSFET_POWER_PIN, OUTPUT);
        digitalWrite(MOSFET_POWER_PIN, HIGH);
    }

    twai_ready = init_twai();
    if (!twai_ready) {
        Serial.println("[DM-S3519] TWAI init failed");
        return;
    }

    // モータ側の起動直後を避けるため少し待ってからモード設定
    delay(200);
    write_ctrl_mode_velocity();
    delay(50);
    send_special_motor_command(0xFC); // enable
    phase_started_at_ms = millis();
}

void loop() {
    if (!twai_ready) {
        delay(1000);
        return;
    }

    const uint32_t now_ms = millis();
    update_phase(now_ms);

    // 速度指令は一定周期で送り続ける
    if ((now_ms - last_speed_send_at_ms) >= SPEED_SEND_INTERVAL_MS) {
        last_speed_send_at_ms = now_ms;
        send_velocity(target_speed_for_phase());
    }

    poll_feedback();
    delay(2);
}
