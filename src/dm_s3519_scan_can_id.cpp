#include <Arduino.h>
#include <driver/twai.h>
#include <cstdint>

namespace {
constexpr gpio_num_t CAN_TX = GPIO_NUM_16;
constexpr gpio_num_t CAN_RX = GPIO_NUM_4;
constexpr uint32_t SERIAL_BAUD = 115200;

// 必要に応じて探索範囲を広げる
constexpr uint16_t SCAN_ID_MIN = 1;
constexpr uint16_t SCAN_ID_MAX = 64;

constexpr uint16_t QUERY_ID = 0x7FF;
constexpr uint8_t READ_CMD = 0x33;
constexpr uint8_t RID_ESC_ID = 0x08; // ESC_ID (Receive ID)

constexpr uint32_t QUERY_INTERVAL_MS = 40;
constexpr uint32_t RESPONSE_WAIT_MS = 25;

uint16_t scanning_id = SCAN_ID_MIN;
uint32_t last_query_at_ms = 0;
bool twai_ready = false;
bool found = false;

void send_read_esc_id(uint16_t target_can_id) {
    twai_message_t tx{};
    tx.identifier = QUERY_ID;
    tx.extd = 0;
    tx.rtr = 0;
    tx.data_length_code = 8;
    tx.data[0] = static_cast<uint8_t>(target_can_id & 0xFF);
    tx.data[1] = static_cast<uint8_t>((target_can_id >> 8) & 0xFF);
    tx.data[2] = READ_CMD;
    tx.data[3] = RID_ESC_ID;
    tx.data[4] = 0x00;
    tx.data[5] = 0x00;
    tx.data[6] = 0x00;
    tx.data[7] = 0x00;

    const esp_err_t err = twai_transmit(&tx, pdMS_TO_TICKS(10));
    Serial.printf(
        "[SCAN] query id=0x%03X frame=0x%03X result=%d\n",
        target_can_id,
        QUERY_ID,
        static_cast<int>(err)
    );
}

bool poll_for_response(uint16_t queried_id) {
    const uint32_t start_ms = millis();
    while ((millis() - start_ms) < RESPONSE_WAIT_MS) {
        twai_message_t rx{};
        if (twai_receive(&rx, pdMS_TO_TICKS(2)) != ESP_OK) {
            continue;
        }
        if (rx.extd || rx.rtr || rx.data_length_code < 8) {
            continue;
        }

        // マニュアルの read response:
        // D2=0x33, D3=RID, D4..D7=Data(uint32 little-endian)
        if (rx.data[2] != READ_CMD || rx.data[3] != RID_ESC_ID) {
            continue;
        }

        const uint16_t echoed_can_id = static_cast<uint16_t>(rx.data[0]) |
                                       (static_cast<uint16_t>(rx.data[1]) << 8);
        const uint32_t esc_id_data = static_cast<uint32_t>(rx.data[4]) |
                                     (static_cast<uint32_t>(rx.data[5]) << 8) |
                                     (static_cast<uint32_t>(rx.data[6]) << 16) |
                                     (static_cast<uint32_t>(rx.data[7]) << 24);

        Serial.printf(
            "[FOUND] queried=0x%03X echoed=0x%03X esc_id=0x%03lX resp_id=0x%03lX\n",
            queried_id,
            echoed_can_id,
            static_cast<unsigned long>(esc_id_data),
            static_cast<unsigned long>(rx.identifier)
        );

        found = true;
        return true;
    }
    return false;
}

bool init_twai() {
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

    Serial.println("[SCAN] DM-S3519 CAN ID scanner start");
    Serial.printf("[SCAN] CAN TX=%d RX=%d baud=1Mbps\n", CAN_TX, CAN_RX);
    Serial.printf("[SCAN] range: 0x%03X..0x%03X\n", SCAN_ID_MIN, SCAN_ID_MAX);

    twai_ready = init_twai();
    if (!twai_ready) {
        Serial.println("[SCAN] TWAI init failed");
        return;
    }
    Serial.println("[SCAN] TWAI init OK");
}

void loop() {
    if (!twai_ready || found) {
        delay(1000);
        return;
    }

    const uint32_t now_ms = millis();
    if ((now_ms - last_query_at_ms) < QUERY_INTERVAL_MS) {
        delay(1);
        return;
    }
    last_query_at_ms = now_ms;

    send_read_esc_id(scanning_id);
    if (poll_for_response(scanning_id)) {
        Serial.println("[SCAN] stop: ID detected");
        return;
    }

    scanning_id++;
    if (scanning_id > SCAN_ID_MAX) {
        scanning_id = SCAN_ID_MIN;
        Serial.println("[SCAN] no response in range, restart scan");
    }
}
