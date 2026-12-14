// ============================================================================
// KAVACH USB GATEWAY NODE (ESP32 #3 — PLUGGED INTO LAPTOP USB)
// Fixes applied:
//   - Compatible with BOTH Arduino-ESP32 v2.x (IDF 4.4) and v3.x (IDF 5.x)
//   - Proper Wi-Fi STA + WIFI_PS_NONE + explicit WIFI_IF_STA broadcast peer
//   - Emits 500 ms gateway_hb JSON so localhost UI ALWAYS knows Gateway status
//   - Relays ESTOP, RELEASE, RESET, THROTTLE, TRACK, DIR commands in Slot 0
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_idf_version.h>
#include <esp_phy_init.h>
#include <ArduinoJson.h>
#include "hardware_config.h"
#include "shared_protocol.h"

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static volatile uint8_t  g_cmd_flags    = CMD_FLAG_NONE;
static volatile uint8_t  g_target_speed = 55;
static volatile uint8_t  g_track_t1     = 0;  // 0 = auto/RFID, 1 = Track A, 2 = Track B
static volatile uint8_t  g_track_t2     = 0;
static volatile int8_t   g_dir_t1       = 1;  // +1 = Forward, -1 = Reverse
static volatile int8_t   g_dir_t2       = 1;
static volatile uint32_t g_seq          = 0;
static volatile uint32_t g_tx_ok        = 0;
static volatile uint32_t g_tx_fail      = 0;
static volatile uint32_t g_rx_any       = 0;

static volatile bool     g_t1_fresh     = false;
static volatile bool     g_t2_fresh     = false;
static volatile uint32_t g_t1_last_ms   = 0;
static volatile uint32_t g_t2_last_ms   = 0;
static TrainTelemetryPacket g_pkt_t1;
static TrainTelemetryPacket g_pkt_t2;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static uint64_t g_last_beacon_us = 0;
static uint32_t g_last_hb_ms     = 0;
static String   g_serial_buf     = "";

// Handle both ESP-IDF 5.x (Arduino-ESP32 3.x) and ESP-IDF 4.x (Arduino-ESP32 2.x)
static void handleIncomingPacket(const uint8_t* data, int len) {
    g_rx_any = g_rx_any + 1;
    if (len == (int)sizeof(TrainTelemetryPacket) && data[0] == PKT_TYPE_TELEMETRY) {
        TrainTelemetryPacket pkt;
        memcpy(&pkt, data, sizeof(pkt));
        uint32_t now_ms = millis();
        portENTER_CRITICAL_ISR(&g_mux);
        if (pkt.train_id == 1) {
            g_pkt_t1 = pkt;
            g_t1_fresh = true;
            g_t1_last_ms = now_ms;
        } else if (pkt.train_id == 2) {
            g_pkt_t2 = pkt;
            g_t2_fresh = true;
            g_t2_last_ms = now_ms;
        }
        portEXIT_CRITICAL_ISR(&g_mux);
    }
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    (void)info;
    handleIncomingPacket(data, len);
}
#else
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    (void)mac;
    handleIncomingPacket(data, len);
}
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void onEspNowSent(const esp_now_send_info_t* tx_info, esp_now_send_status_t status) {
    (void)tx_info;
#else
void onEspNowSent(const uint8_t* mac, esp_now_send_status_t status) {
    (void)mac;
#endif
    if (status == ESP_NOW_SEND_SUCCESS) g_tx_ok = g_tx_ok + 1;
    else g_tx_fail = g_tx_fail + 1;
}

void emitTelemetryJson(const TrainTelemetryPacket& p) {
    Serial.printf(
        "{\"type\":\"telemetry\",\"train_id\":%u,\"seq\":%lu,\"uptime_ms\":%lu,"
        "\"ftsp_offset_us\":%ld,\"track_id\":%u,\"dir\":%d,\"rfid_tag\":%u,"
        "\"pos_cm\":%.2f,\"pos_std_cm\":%.2f,\"speed_cms\":%.2f,"
        "\"yaw_dps\":%.2f,\"servo_deg\":%.1f,\"us_cm\":%.1f,\"us_gated\":%u,"
        "\"gap_safe_cm\":%.2f,\"d_trigger_cm\":%.2f,\"brake_reason\":%u,"
        "\"gps_fix\":%u,\"as5600_agc\":%u,\"sensor_health\":%u}\n",
        p.train_id, (unsigned long)p.seq, (unsigned long)p.uptime_ms,
        (long)p.ftsp_offset_us, p.track_id, (int)p.direction, p.last_rfid_tag,
        p.pos_cm, p.pos_std_cm, p.speed_cms,
        p.yaw_dps, p.servo_deg, p.ultrasonic_cm, p.us_gated_out,
        p.gap_safe_cm, p.d_trigger_cm, p.brake_reason,
        p.gps_fix, p.as5600_agc, p.sensor_health
    );
}

void processSerialCommand(const String& line) {
    JsonDocument doc;
    if (deserializeJson(doc, line) != DeserializationError::Ok) return;

    const char* cmd = doc["cmd"] | "";
    if (strcmp(cmd, "ESTOP") == 0) {
        g_cmd_flags |= CMD_FLAG_ESTOP;
        g_cmd_flags &= ~CMD_FLAG_RELEASE;
        Serial.println("{\"type\":\"ack\",\"cmd\":\"ESTOP\",\"status\":\"LATCHED\"}");
    } else if (strcmp(cmd, "RELEASE") == 0) {
        g_cmd_flags &= ~CMD_FLAG_ESTOP;
        g_cmd_flags |= CMD_FLAG_RELEASE;
        Serial.println("{\"type\":\"ack\",\"cmd\":\"RELEASE\",\"status\":\"CLEARED\"}");
    } else if (strcmp(cmd, "RESET") == 0) {
        g_cmd_flags |= CMD_FLAG_RESET_ODOM;
        Serial.println("{\"type\":\"ack\",\"cmd\":\"RESET\",\"status\":\"SENT\"}");
    } else if (strcmp(cmd, "THROTTLE") == 0) {
        int val = constrain((int)(doc["val"] | 55), 0, 100);
        g_target_speed = (uint8_t)val;
        Serial.printf("{\"type\":\"ack\",\"cmd\":\"THROTTLE\",\"val\":%d}\n", val);
    } else if (strcmp(cmd, "SET_TRACK") == 0) {
        int tid = doc["train_id"] | 1;
        int trk = constrain((int)(doc["track_id"] | 1), 1, 2);
        if (tid == 1) g_track_t1 = (uint8_t)trk;
        else if (tid == 2) g_track_t2 = (uint8_t)trk;
        Serial.printf("{\"type\":\"ack\",\"cmd\":\"SET_TRACK\",\"train_id\":%d,\"track_id\":%d}\n", tid, trk);
    } else if (strcmp(cmd, "SET_DIR") == 0) {
        int tid = doc["train_id"] | 1;
        int d   = ((int)(doc["dir"] | 1) >= 0) ? 1 : -1;
        if (tid == 1) g_dir_t1 = (int8_t)d;
        else if (tid == 2) g_dir_t2 = (int8_t)d;
        Serial.printf("{\"type\":\"ack\",\"cmd\":\"SET_DIR\",\"train_id\":%d,\"dir\":%d}\n", tid, d);
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(200);

    // Reliable ESP-NOW Wi-Fi STA initialization (Channel 11, max TX, zero sleep)
    esp_phy_erase_cal_data_in_nvs();
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    while (!WiFi.STA.started()) {
        delay(20);
    }
    WiFi.setChannel(ESPNOW_WIFI_CHANNEL);
#else
    delay(100);
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
#endif
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);

    int n_nets = WiFi.scanNetworks(false, true);
    for (int i = 0; i < n_nets; i++) {
        Serial.printf("{\"type\":\"scan\",\"ssid\":\"%s\",\"rssi\":%ld,\"ch\":%ld}\n",
                      WiFi.SSID(i).c_str(), (long)WiFi.RSSI(i), (long)WiFi.channel(i));
    }
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    WiFi.setChannel(ESPNOW_WIFI_CHANNEL);
#else
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
#endif

    esp_err_t e_init = esp_now_init();
    if (e_init != ESP_OK) {
        Serial.printf("{\"type\":\"error\",\"msg\":\"ESP-NOW init failed: 0x%x\"}\n", e_init);
        return;
    }
    esp_err_t e_rxcb = esp_now_register_recv_cb(onEspNowRecv);
    esp_err_t e_txcb = esp_now_register_send_cb(onEspNowSent);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.ifidx   = WIFI_IF_STA;
    peer.channel = ESPNOW_WIFI_CHANNEL;
    peer.encrypt = false;
    esp_err_t e_peer = esp_now_add_peer(&peer);
    if (e_peer != ESP_OK) {
        Serial.printf("{\"type\":\"error\",\"msg\":\"ESP-NOW add peer failed: 0x%x\"}\n", e_peer);
    }

    uint8_t cur_ch = 0; wifi_second_chan_t sec_ch = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&cur_ch, &sec_ch);
    Serial.printf("{\"type\":\"gateway_ready\",\"mac\":\"%s\",\"channel\":%u,\"nets\":%d,\"e_init\":%d,\"e_rxcb\":%d,\"e_txcb\":%d,\"e_peer\":%d}\n",
                  WiFi.macAddress().c_str(), cur_ch, n_nets, e_init, e_rxcb, e_txcb, e_peer);
    g_last_beacon_us = esp_timer_get_time();
    g_last_hb_ms = millis();
}

void loop() {
    // 1. Read incoming JSON commands from FastAPI localhost UI
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            g_serial_buf.trim();
            if (g_serial_buf.length() > 0) processSerialCommand(g_serial_buf);
            g_serial_buf = "";
        } else if (g_serial_buf.length() < 256) {
            g_serial_buf += c;
        }
    }

    // 2. Broadcast 50 ms TDMA Slot 0 FTSP Beacon
    uint64_t now_us = esp_timer_get_time();
    if (now_us - g_last_beacon_us >= 50000ULL) {
        g_last_beacon_us = now_us;
        GatewayBeaconPacket beacon = {};
        beacon.pkt_type         = PKT_TYPE_BEACON;
        g_seq                   = g_seq + 1;
        beacon.seq              = g_seq;
        beacon.master_time_us   = now_us;
        beacon.cmd_flags        = g_cmd_flags;
        beacon.target_speed_pct = g_target_speed;
        beacon.track_t1         = g_track_t1;
        beacon.track_t2         = g_track_t2;
        beacon.dir_t1           = g_dir_t1;
        beacon.dir_t2           = g_dir_t2;

        esp_now_send(BROADCAST_MAC, (const uint8_t*)&beacon, sizeof(beacon));
        g_cmd_flags &= ~(CMD_FLAG_RELEASE | CMD_FLAG_RESET_ODOM);
    }

    // 3. Emit fresh Train 1 & Train 2 packets over USB Serial
    bool emit1 = false, emit2 = false;
    TrainTelemetryPacket snap1, snap2;
    portENTER_CRITICAL(&g_mux);
    if (g_t1_fresh) { snap1 = g_pkt_t1; g_t1_fresh = false; emit1 = true; }
    if (g_t2_fresh) { snap2 = g_pkt_t2; g_t2_fresh = false; emit2 = true; }
    portEXIT_CRITICAL(&g_mux);

    if (emit1) emitTelemetryJson(snap1);
    if (emit2) emitTelemetryJson(snap2);

    // 4. Emit 500 ms Gateway Heartbeat so Dashboard ALWAYS confirms Gateway USB & RF status
    uint32_t now_ms = millis();
    if (now_ms - g_last_hb_ms >= 500) {
        g_last_hb_ms = now_ms;
        uint32_t t1_age = (g_t1_last_ms > 0) ? (now_ms - g_t1_last_ms) : 99999;
        uint32_t t2_age = (g_t2_last_ms > 0) ? (now_ms - g_t2_last_ms) : 99999;
        uint8_t cur_ch = 0;
        wifi_second_chan_t sec_ch = WIFI_SECOND_CHAN_NONE;
        esp_wifi_get_channel(&cur_ch, &sec_ch);
        Serial.printf(
            "{\"type\":\"gateway_hb\",\"mac\":\"%s\",\"ch\":%u,\"seq\":%lu,"
            "\"tx_ok\":%lu,\"tx_fail\":%lu,\"rx_any\":%lu,\"t1_age_ms\":%lu,\"t2_age_ms\":%lu}\n",
            WiFi.macAddress().c_str(), cur_ch, (unsigned long)g_seq,
            (unsigned long)g_tx_ok, (unsigned long)g_tx_fail, (unsigned long)g_rx_any,
            (unsigned long)t1_age, (unsigned long)t2_age
        );
    }
}
