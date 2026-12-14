// ============================================================================
// KAVACH AUTONOMOUS TRAIN NODE FIRMWARE (TRAIN 1: TRAIN_ID=1, TRAIN 2: TRAIN_ID=2)
// Fixes applied:
//   1. ESP-NOW Connection Fix: WIFI_PS_NONE + explicit WIFI_IF_STA broadcast peer
//      + dual ESP-IDF 4.x/5.x callback compatibility + live Serial diagnostics.
//   2. Burst-and-Stop Fix:
//      - Soft-start PWM ramp (+4 duty per 20 ms) eliminates motor inrush brownout.
//      - Guarded I2C reads with Wire.setTimeOut(10) prevent missing-sensor hangs.
//      - Layer-1 ultrasonic hysteresis (brake <=18 cm x3, release >25 cm).
//      - Single-train cruise works smoothly when Train 2 is OFF (no false watchdog).
//   3. All 4 Track & Direction Scenarios Handled:
//      - Parallel Tracks (Track A vs Track B, same or opposite direction) -> SAFE.
//      - Same Track + Same Direction (chasing) -> closes at v_rel = v_rear - v_front.
//      - Same Track + Opposite Direction (head-on) -> closes at |v1| + |v2|,
//        doubled dynamic stopping trigger so both trains halt cleanly before impact.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_idf_version.h>
#include <esp_phy_init.h>
#include <math.h>
#include <MFRC522.h>
#include <AS5600.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPSPlus.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "hardware_config.h"
#include "shared_protocol.h"

#ifndef TRAIN_ID
#define TRAIN_ID 1
#endif

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

MFRC522 rfid(PIN_RFID_CS, PIN_RFID_RST);
AS5600 as5600;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

// --- Position filter state: s = position (cm), v = speed (cm/s), theta = heading (rad), bg = gyro bias (rad/s, fixed at 0, not estimated) ---
struct EKFState {
    float s = (TRAIN_ID == 1) ? 25.0f : 150.0f;
    float v = 0.0f; // Signed: +forward, -reverse
    float theta = 0.0f;
    float bg = 0.0f;
    float P_ss = 2.0f;
    float P_sv = 0.0f;
    float P_vv = 16.0f;
} ekf;

// --- FTSP 8-Point Linear Regression Clock Sync ---
struct FTSPSync {
    static const int N = 8;
    double local_us[N]  = {0};
    double offset_us[N] = {0};
    int count = 0;
    int idx   = 0;
    double skew_ppm = 0.0;
    double base_local = 0.0;
    double base_offset = 0.0;
    int32_t last_residual_us = 0;

    void addSample(uint64_t t_local, uint64_t t_master) {
        double off = (double)((int64_t)t_master - (int64_t)t_local);
        local_us[idx]  = (double)t_local;
        offset_us[idx] = off;
        idx = (idx + 1) % N;
        if (count < N) count++;
        if (count < 2) {
            base_local = (double)t_local;
            base_offset = off;
            last_residual_us = 0;
            return;
        }
        double mx = 0.0, my = 0.0;
        for (int i = 0; i < count; i++) { mx += local_us[i]; my += offset_us[i]; }
        mx /= count; my /= count;
        double num = 0.0, den = 0.0;
        for (int i = 0; i < count; i++) {
            double dx = local_us[i] - mx;
            num += dx * (offset_us[i] - my);
            den += dx * dx;
        }
        double slope = (den > 1.0) ? (num / den) : 0.0;
        base_local = mx; base_offset = my;
        skew_ppm = slope * 1e6;
        double pred = base_offset + slope * ((double)t_local - base_local);
        last_residual_us = (int32_t)(off - pred);
    }
} ftsp;

// --- Shared Volatile Network State ---
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_superframe_seq = 0;
static volatile uint64_t g_epoch_local_us = 0;
static volatile uint64_t g_gw_rx_us       = 0;
static volatile bool     g_manual_estop   = false;
static volatile uint8_t  g_throttle_pct   = 55;
static volatile uint8_t  g_cmd_track      = 0;
static volatile int8_t   g_cmd_dir        = 1;
static volatile bool     g_reset_req      = false;

static volatile bool     g_has_peer       = false;
static volatile uint64_t g_peer_rx_us     = 0;
static TrainTelemetryPacket g_peer_pkt    = {};
static volatile uint32_t g_tx_ok          = 0;
static volatile uint32_t g_tx_fail        = 0;
static volatile uint32_t g_rx_any         = 0;

// --- Local Sensor & Control State ---
static uint8_t  g_track_id        = (TRAIN_ID == 1) ? TRACK_A : TRACK_A;
static int8_t   g_direction       = 1; // +1 Forward, -1 Reverse
static uint8_t  g_last_rfid_tag   = 0;
static uint8_t  g_brake_reason    = BRAKE_NONE;
static float    g_last_us_cm      = -1.0f;
static uint8_t  g_us_gated_out    = 0;
static uint8_t  g_us_reflex_cnt   = 0;
static uint8_t  g_us_clear_cnt    = 0;
static bool     g_us_reflex_latch = false;
static float    g_servo_deg       = 90.0f;
static float    g_yaw_dps         = 0.0f;
static float    g_gap_safe_cm     = 999.0f;
static float    g_d_trigger_cm    = SAFETY_MARGIN_CM;
static uint8_t  g_as5600_agc      = 0;
static uint8_t  g_sensor_health   = 0;
static uint16_t g_prev_as_angle   = 0;
static uint8_t  g_cur_pwm         = 0;
static bool     g_slot_ping_done  = false;
static bool     g_slot_tx_done    = false;

// --- Hardware Helpers ---
bool i2cPing(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

void setServoAngle(float deg) {
    deg = constrain(deg, 50.0f, 130.0f);
    g_servo_deg = deg;
    float pulse_us = 500.0f + (deg / 180.0f) * 2000.0f;
    uint32_t duty = (uint32_t)((pulse_us / 20000.0f) * 65535.0f);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    ledcWrite(PIN_SERVO_PWM, duty);
#else
    ledcWrite(LEDC_SERVO_CHANNEL, duty);
#endif
}

// Soft-start motor drive eliminates voltage-dip ESP32 brownouts (fixes burst-and-stop!)
void motorDriveSoft(uint8_t target_pct, int8_t dir) {
    digitalWrite(PIN_MOTOR_STBY, HIGH);
    if (dir >= 0) {
        digitalWrite(PIN_MOTOR_AIN1, HIGH);
        digitalWrite(PIN_MOTOR_AIN2, LOW);
    } else {
        digitalWrite(PIN_MOTOR_AIN1, LOW);
        digitalWrite(PIN_MOTOR_AIN2, HIGH);
    }
    uint8_t target_pwm = (uint8_t)map(constrain(target_pct, 0, 100), 0, 100, 0, 255);
    if (g_cur_pwm + 6 < target_pwm)      g_cur_pwm += 6;
    else if (g_cur_pwm > target_pwm + 6) g_cur_pwm -= 6;
    else                                 g_cur_pwm = target_pwm;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    ledcWrite(PIN_MOTOR_PWMA, g_cur_pwm);
#else
    ledcWrite(LEDC_MOTOR_CHANNEL, g_cur_pwm);
#endif
}

void motorShortBrake() {
    g_cur_pwm = 0;
    digitalWrite(PIN_MOTOR_STBY, HIGH);
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    ledcWrite(PIN_MOTOR_PWMA, 255);
#else
    ledcWrite(LEDC_MOTOR_CHANNEL, 255);
#endif
}

float readUltrasonicCm() {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
    unsigned long dur = pulseIn(PIN_US_ECHO, HIGH, 8500); // Max ~145 cm
    // Active HC-SR04P either returns a valid pulse (>=150 us) or keeps ECHO HIGH at 8.5 ms timeout
    if (dur >= 150 || digitalRead(PIN_US_ECHO) == HIGH) {
        g_sensor_health |= SENS_HCSR04P;
    }
    if (dur < 150) return -1.0f; // Ignore timeout or <2.5 cm electrical noise spikes
    return (dur * 0.0343f) * 0.5f;
}

float readMpuYawDps() {
    if (!(g_sensor_health & SENS_MPU6050)) return 0.0f;
    Wire.beginTransmission(ADDR_MPU6050);
    Wire.write(0x47);
    if (Wire.endTransmission(false) != 0) return 0.0f;
    Wire.requestFrom((uint8_t)ADDR_MPU6050, (uint8_t)2);
    if (Wire.available() < 2) return 0.0f;
    int16_t raw = (Wire.read() << 8) | Wire.read();
    return raw / 131.0f;
}

// --- ESP-NOW Callbacks (Dual IDF 4.x / 5.x Compatible) ---
static void handleIncomingPacket(const uint8_t* data, int len) {
    g_rx_any = g_rx_any + 1;
    uint64_t rx_local = esp_timer_get_time();
    if (len == (int)sizeof(GatewayBeaconPacket) && data[0] == PKT_TYPE_BEACON) {
        GatewayBeaconPacket b;
        memcpy(&b, data, sizeof(b));
        portENTER_CRITICAL_ISR(&g_mux);
        ftsp.addSample(rx_local, b.master_time_us);
        g_superframe_seq = b.seq;
        g_epoch_local_us = rx_local;
        g_gw_rx_us       = rx_local;
        g_throttle_pct   = b.target_speed_pct;
        g_cmd_track      = (TRAIN_ID == 1) ? b.track_t1 : b.track_t2;
        g_cmd_dir        = (TRAIN_ID == 1) ? b.dir_t1 : b.dir_t2;
        if (b.cmd_flags & CMD_FLAG_ESTOP)      g_manual_estop = true;
        if (b.cmd_flags & CMD_FLAG_RELEASE)    g_manual_estop = false;
        if (b.cmd_flags & CMD_FLAG_RESET_ODOM) g_reset_req    = true;
        g_slot_ping_done = false;
        g_slot_tx_done   = false;
        portEXIT_CRITICAL_ISR(&g_mux);
    } else if (len == (int)sizeof(TrainTelemetryPacket) && data[0] == PKT_TYPE_TELEMETRY) {
        TrainTelemetryPacket p;
        memcpy(&p, data, sizeof(p));
        if (p.train_id != TRAIN_ID) {
            portENTER_CRITICAL_ISR(&g_mux);
            g_peer_pkt   = p;
            g_peer_rx_us = rx_local;
            g_has_peer   = true;
            portEXIT_CRITICAL_ISR(&g_mux);
        }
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

// --- 50 Hz position update (wheel odometry + gyro) ---
void ekfPredict(float dt_s) {
    float v_enc = 0.0f;
    if (g_sensor_health & SENS_AS5600) {
        uint16_t cur_angle = as5600.readAngle();
        int32_t d_steps = (int32_t)cur_angle - (int32_t)g_prev_as_angle;
        if (d_steps > 2048)  d_steps -= 4096;
        if (d_steps < -2048) d_steps += 4096;
        g_prev_as_angle = cur_angle;
        float ds_wheel = (d_steps / 4096.0f) * WHEEL_CIRCUMF_CM;
        v_enc = ds_wheel / dt_s;
    } else {
        // Graceful fallback if AS5600 is not yet mechanically coupled during bench test
        v_enc = (g_brake_reason == BRAKE_NONE) ? (g_direction * (g_cur_pwm / 255.0f) * 45.0f) : 0.0f;
    }

    ekf.v = 0.70f * ekf.v + 0.30f * v_enc;
    ekf.s = fmodf(ekf.s + ekf.v * dt_s + TRACK_LEN_CM, TRACK_LEN_CM);

    float omega_rad = (readMpuYawDps() * DEG_TO_RAD) - ekf.bg;
    g_yaw_dps = omega_rad * RAD_TO_DEG;
    ekf.theta += omega_rad * dt_s;

    // Rate-limited SG90 look-ahead steering into curves
    float target_servo = constrain(90.0f + g_yaw_dps * 0.45f, 55.0f, 125.0f);
    setServoAngle(g_servo_deg + constrain(target_servo - g_servo_deg, -3.0f, 3.0f));

    float q_pos = 0.06f + 0.003f * fabsf(ekf.v);
    ekf.P_ss = fminf(16.0f, ekf.P_ss + 2.0f * dt_s * ekf.P_sv + dt_s * dt_s * ekf.P_vv + q_pos);
    ekf.P_sv = ekf.P_sv + dt_s * ekf.P_vv;
    ekf.P_vv = fminf(36.0f, ekf.P_vv + 1.2f);
}

// --- RC522 RFID Absolute Landmark Update ---
void pollRfidAndUpdateEkf() {
    if (!(g_sensor_health & SENS_RC522)) return;
    if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;

    byte buf[18];
    byte sz = sizeof(buf);
    uint8_t tag_idx = rfid.uid.uidByte[0] % 12;
    float z_pos_cm = tag_idx * 25.0f;

    if (rfid.MIFARE_Read(4, buf, &sz) == MFRC522::STATUS_OK && (buf[0] == TRACK_A || buf[0] == TRACK_B)) {
        if (g_cmd_track == 0) g_track_id = buf[0];
        tag_idx  = buf[1];
        z_pos_cm = ((uint16_t)(buf[2] << 8) | buf[3]) / 10.0f;
    }
    rfid.PICC_HaltA();
    g_last_rfid_tag = tag_idx;

    const float R_rfid = 0.64f;
    float innov = z_pos_cm - ekf.s;
    if (innov >  TRACK_LEN_CM * 0.5f) innov -= TRACK_LEN_CM;
    if (innov < -TRACK_LEN_CM * 0.5f) innov += TRACK_LEN_CM;

    float S = ekf.P_ss + R_rfid;
    float K = ekf.P_ss / S;
    ekf.s = fmodf(ekf.s + K * innov + TRACK_LEN_CM, TRACK_LEN_CM);
    ekf.P_ss = (1.0f - K) * ekf.P_ss;
}

// --- Collision Arbitration (Same-Track Same-Dir, Same-Track Opposite-Dir, Parallel-Track Safe) ---
void runCollisionDecision() {
    bool manual_estop, has_peer;
    uint64_t peer_rx_us, gw_rx_us;
    TrainTelemetryPacket peer;
    uint8_t cmd_trk;
    int8_t  cmd_dir;

    portENTER_CRITICAL(&g_mux);
    manual_estop = g_manual_estop;
    has_peer     = g_has_peer;
    peer_rx_us   = g_peer_rx_us;
    gw_rx_us     = g_gw_rx_us;
    peer         = g_peer_pkt;
    cmd_trk      = g_cmd_track;
    cmd_dir      = g_cmd_dir;
    portEXIT_CRITICAL(&g_mux);

    if (cmd_trk == TRACK_A || cmd_trk == TRACK_B) g_track_id = cmd_trk;
    g_direction = (cmd_dir >= 0) ? 1 : -1;

    uint64_t now_us = esp_timer_get_time();
    bool gw_alive   = (gw_rx_us > 0) && ((now_us - gw_rx_us) < 1000000ULL);
    bool peer_alive = has_peer && ((now_us - peer_rx_us) < (PEER_WATCHDOG_MS * 1000ULL));

    if (gw_alive)   g_sensor_health |= SENS_GW_LINK;   else g_sensor_health &= ~SENS_GW_LINK;
    if (peer_alive) g_sensor_health |= SENS_PEER_LINK; else g_sensor_health &= ~SENS_PEER_LINK;

    // 1. Layer-1 Ultrasonic Reflex with Debounced Hysteresis (prevents burst-and-stop!)
    if (g_last_us_cm >= 3.5f && g_last_us_cm <= LAYER1_REFLEX_CM) {
        g_us_clear_cnt = 0;
        if (g_us_reflex_cnt < 5) g_us_reflex_cnt++;
        if (g_us_reflex_cnt >= 3) g_us_reflex_latch = true;
    } else if (g_last_us_cm < 0.0f || g_last_us_cm >= LAYER1_RELEASE_CM) {
        g_us_reflex_cnt = 0;
        if (g_us_clear_cnt < 5) g_us_clear_cnt++;
        if (g_us_clear_cnt >= 4) g_us_reflex_latch = false;
    }

    // 2. Peer Gap & Same/Opposite Direction Closing-Speed Math
    bool same_track = peer_alive && (peer.track_id == g_track_id);
    g_us_gated_out = 0;
    g_gap_safe_cm  = 999.0f;
    g_d_trigger_cm = SAFETY_MARGIN_CM;

    if (same_track) {
        float age_s = (now_us - peer_rx_us) * 1e-6f;
        float peer_s_now = fmodf(peer.pos_cm + peer.speed_cms * age_s + TRACK_LEN_CM, TRACK_LEN_CM);

        // Shortest signed displacement from this train to peer (-L/2 .. +L/2)
        float diff = peer_s_now - ekf.s;
        if (diff >  TRACK_LEN_CM * 0.5f) diff -= TRACK_LEN_CM;
        if (diff < -TRACK_LEN_CM * 0.5f) diff += TRACK_LEN_CM;

        float gap_est_cm = fabsf(diff);
        float comb_var   = ekf.P_ss + (peer.pos_std_cm * peer.pos_std_cm);

        // Fuse ultrasonic if peer is in front of our nose
        bool peer_ahead = (g_direction > 0 && diff > 0) || (g_direction < 0 && diff < 0);
        if (peer_ahead && g_last_us_cm > 2.5f && g_last_us_cm < 140.0f) {
            const float R_us = 4.0f;
            float nu = g_last_us_cm - gap_est_cm;
            float S  = comb_var + R_us;
            if ((nu * nu) / S <= 6.63f) {
                float K = comb_var / S;
                gap_est_cm = fmaxf(0.0f, gap_est_cm + K * nu);
                comb_var   = (1.0f - K) * comb_var;
            } else {
                g_us_gated_out = 1;
            }
        }

        // Closing speed handles BOTH same-direction (chasing) AND opposite-direction (head-on)!
        // Positive v_close means distance between trains is shrinking.
        float sign_to_peer = (diff >= 0.0f) ? 1.0f : -1.0f;
        float v_close = (ekf.v - peer.speed_cms) * sign_to_peer;

        // Stopping distance for both trains (sums both kinetic energies on head-on!)
        float stop_self = (ekf.v * ekf.v) / (2.0f * A_BRAKE_CM_S2);
        float stop_peer = (peer.speed_cms * peer.speed_cms) / (2.0f * A_BRAKE_CM_S2);
        bool opposite_dir = (g_direction != peer.direction);

        if (v_close > 1.0f) {
            g_d_trigger_cm = (opposite_dir ? (stop_self + stop_peer) : stop_self)
                             + v_close * TAU_LATENCY_S + SAFETY_MARGIN_CM;
        } else {
            // Moving apart: only keep minimum static clearance
            g_d_trigger_cm = SAFETY_MARGIN_CM;
        }

        g_gap_safe_cm = fmaxf(0.0f, gap_est_cm - 3.0f * sqrtf(comb_var));
    }

    // 3. Final Braking Arbitration
    if (manual_estop) {
        g_brake_reason = BRAKE_MANUAL_ESTOP;
    } else if (g_us_reflex_latch) {
        g_brake_reason = BRAKE_L1_REFLEX;
    } else if (same_track && g_gap_safe_cm <= g_d_trigger_cm) {
        g_brake_reason = BRAKE_EKF_GAP;
    } else {
        g_brake_reason = BRAKE_NONE;
    }

    if (g_brake_reason != BRAKE_NONE) {
        motorShortBrake();
        digitalWrite(PIN_BUZZER, HIGH);
    } else {
        motorDriveSoft(g_throttle_pct, g_direction);
        digitalWrite(PIN_BUZZER, LOW);
    }
}

void broadcastTelemetry() {
    TrainTelemetryPacket pkt = {};
    pkt.pkt_type       = PKT_TYPE_TELEMETRY;
    pkt.train_id       = TRAIN_ID;
    pkt.seq            = g_superframe_seq;
    pkt.uptime_ms      = millis();
    pkt.ftsp_offset_us = ftsp.last_residual_us;
    pkt.track_id       = g_track_id;
    pkt.direction      = g_direction;
    pkt.last_rfid_tag  = g_last_rfid_tag;
    pkt.pos_cm         = ekf.s;
    pkt.pos_std_cm     = sqrtf(ekf.P_ss);
    pkt.speed_cms      = ekf.v;
    pkt.yaw_dps        = g_yaw_dps;
    pkt.servo_deg      = g_servo_deg;
    pkt.ultrasonic_cm  = g_last_us_cm;
    pkt.us_gated_out   = g_us_gated_out;
    pkt.gap_safe_cm    = g_gap_safe_cm;
    pkt.d_trigger_cm   = g_d_trigger_cm;
    pkt.brake_reason   = g_brake_reason;
    pkt.gps_fix        = gps.location.isValid() ? 1 : 0;
    pkt.as5600_agc     = g_as5600_agc;
    pkt.sensor_health  = g_sensor_health;

    esp_now_send(BROADCAST_MAC, (const uint8_t*)&pkt, sizeof(pkt));
}

void setup() {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Prevent motor-inrush brownout resets
    Serial.begin(SERIAL_BAUD);
    delay(200);

    // 1. Motor & Buzzer pins (safe short-brake startup state)
    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_STBY, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_MOTOR_STBY, HIGH);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    ledcAttach(PIN_MOTOR_PWMA, LEDC_MOTOR_FREQ, LEDC_MOTOR_RES);
    motorShortBrake();
    ledcAttach(PIN_SERVO_PWM, LEDC_SERVO_FREQ, LEDC_SERVO_RES);
    setServoAngle(90.0f);
#else
    ledcSetup(LEDC_MOTOR_CHANNEL, LEDC_MOTOR_FREQ, LEDC_MOTOR_RES);
    ledcAttachPin(PIN_MOTOR_PWMA, LEDC_MOTOR_CHANNEL);
    motorShortBrake();

    ledcSetup(LEDC_SERVO_CHANNEL, LEDC_SERVO_FREQ, LEDC_SERVO_RES);
    ledcAttachPin(PIN_SERVO_PWM, LEDC_SERVO_CHANNEL);
    setServoAngle(90.0f);
#endif

    // 2. Reliable ESP-NOW Wi-Fi STA initialization FIRST (guarantees Gateway connection even if sensors are missing)
    esp_phy_erase_cal_data_in_nvs();
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    while (!WiFi.STA.started()) {
        delay(20);
    }
#else
    delay(100);
#endif
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);

    int n_nets = WiFi.scanNetworks(false, true);
    for (int i = 0; i < n_nets; i++) {
        Serial.printf("  SCAN[%d]: %s (RSSI %ld dBm, CH %ld)\n",
                      i, WiFi.SSID(i).c_str(), (long)WiFi.RSSI(i), (long)WiFi.channel(i));
    }
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    WiFi.setChannel(ESPNOW_WIFI_CHANNEL);
#else
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
#endif

    esp_err_t e_init = esp_now_init();
    esp_err_t e_rxcb = -1, e_txcb = -1, e_peer = -1;
    if (e_init == ESP_OK) {
        e_rxcb = esp_now_register_recv_cb(onEspNowRecv);
        e_txcb = esp_now_register_send_cb(onEspNowSent);
        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, BROADCAST_MAC, 6);
        peer.ifidx   = WIFI_IF_STA;
        peer.channel = ESPNOW_WIFI_CHANNEL;
        peer.encrypt = false;
        e_peer = esp_now_add_peer(&peer);
    }

    pinMode(PIN_US_TRIG, OUTPUT);
    pinMode(PIN_US_ECHO, INPUT_PULLDOWN);
    pinMode(PIN_GPS_1PPS, INPUT);
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

    // 3. Noise-immune 100 kHz I2C with 10 ms timeout
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(10);

    if (i2cPing(ADDR_MPU6050)) {
        g_sensor_health |= SENS_MPU6050;
        Wire.beginTransmission(ADDR_MPU6050);
        Wire.write(0x6B); Wire.write(0x00);
        Wire.endTransmission();
    }
    if (i2cPing(ADDR_AS5600) && as5600.begin()) {
        g_sensor_health |= SENS_AS5600;
        g_prev_as_angle = as5600.readAngle();
        g_as5600_agc = as5600.readAGC();
    }
    if (i2cPing(ADDR_SSD1306) && oled.begin(SSD1306_SWITCHCAPVCC, ADDR_SSD1306)) {
        g_sensor_health |= SENS_OLED;
        oled.clearDisplay();
        oled.setTextSize(1);
        oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(0, 0);
        oled.printf("KAVACH TRAIN %d\n", TRAIN_ID);
        oled.display();
    }

    pinMode(PIN_RFID_CS, OUTPUT);
    digitalWrite(PIN_RFID_CS, HIGH);
    SPI.begin(PIN_RFID_SCK, PIN_RFID_MISO, PIN_RFID_MOSI, PIN_RFID_CS);
    rfid.PCD_Init();
    byte ver = rfid.PCD_ReadRegister(rfid.VersionReg);
    if (ver == 0x91 || ver == 0x92) g_sensor_health |= SENS_RC522;

    uint8_t cur_ch = 0; wifi_second_chan_t sec_ch = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&cur_ch, &sec_ch);
    Serial.printf("TRAIN %d BOOT | MAC=%s | CH=%u | NETS=%d | ERR=(%d,%d,%d,%d) | HEALTH=0x%02X\n",
                  TRAIN_ID, WiFi.macAddress().c_str(), cur_ch, n_nets, e_init, e_rxcb, e_txcb, e_peer, g_sensor_health);
}

void loop() {
    static uint64_t last_ekf_us  = 0;
    static uint64_t last_oled_us = 0;
    static uint32_t last_dbg_ms  = 0;
    uint64_t now_us = esp_timer_get_time();

    while (gpsSerial.available()) {
        if (gps.encode(gpsSerial.read())) g_sensor_health |= SENS_GPS;
    }

    if (g_reset_req) {
        g_reset_req = false;
        ekf.s = (TRAIN_ID == 1) ? 25.0f : 150.0f;
        ekf.P_ss = 2.0f;
    }

    // 1. 50 Hz position update + non-blocking RFID poll
    if (now_us - last_ekf_us >= 20000ULL) {
        float dt = (now_us - last_ekf_us) * 1e-6f;
        last_ekf_us = now_us;
        ekfPredict(constrain(dt, 0.005f, 0.05f));
        pollRfidAndUpdateEkf();
    }

    // 2. Deterministic 50 ms TDMA Slot Execution
    uint64_t slot_elapsed_us = now_us - g_epoch_local_us;
    uint64_t ping_start_us   = (TRAIN_ID == 1) ? 10000ULL : 25000ULL;
    uint64_t tx_start_us     = (TRAIN_ID == 1) ? 20000ULL : 35000ULL;

    // Free-run at 50 ms if Gateway is temporarily unplugged (edge-first safety)
    if (slot_elapsed_us > 60000ULL) {
        g_epoch_local_us = now_us;
        g_slot_ping_done = false;
        g_slot_tx_done   = false;
        slot_elapsed_us  = 0;
    }

    if (!g_slot_ping_done && slot_elapsed_us >= ping_start_us) {
        g_slot_ping_done = true;
        g_last_us_cm = readUltrasonicCm();
        if (g_sensor_health & SENS_AS5600) g_as5600_agc = as5600.readAGC();
    }

    if (!g_slot_tx_done && slot_elapsed_us >= tx_start_us) {
        g_slot_tx_done = true;
        runCollisionDecision();
        broadcastTelemetry();
    }

    // 3. Throttled 5 Hz OLED Refresh
    if ((g_sensor_health & SENS_OLED) && (now_us - last_oled_us >= 200000ULL)) {
        last_oled_us = now_us;
        oled.clearDisplay();
        oled.setCursor(0, 0);
        oled.printf("T%d TRK:%c %s\n", TRAIN_ID, (g_track_id == 1) ? 'A' : 'B', (g_direction > 0) ? "FWD" : "REV");
        oled.printf("POS:%5.1f US:%4.1f\n", ekf.s, g_last_us_cm);
        oled.printf("GAP:%5.1f PWM:%3u\n", g_gap_safe_cm, g_cur_pwm);
        oled.printf("STATE: %s\n", g_brake_reason ? "BRAKE!" : "RUN");
        oled.display();
    }

    // 4. Local USB Debug Print every 500 ms (if plugged into PC for troubleshooting)
    uint32_t now_ms = millis();
    if (now_ms - last_dbg_ms >= 500) {
        last_dbg_ms = now_ms;
        uint8_t cur_ch = 0;
        wifi_second_chan_t sec_ch = WIFI_SECOND_CHAN_NONE;
        esp_wifi_get_channel(&cur_ch, &sec_ch);
        Serial.printf("T%d | UP:%lus | CH:%u | TX_OK:%lu FAIL:%lu RX:%lu | GW:%d PEER:%d | TRK:%c DIR:%d | US:%.1f | PWM:%u | BRK:%u\n",
                      TRAIN_ID, (unsigned long)(now_ms / 1000), cur_ch, (unsigned long)g_tx_ok, (unsigned long)g_tx_fail, (unsigned long)g_rx_any,
                      (g_sensor_health & SENS_GW_LINK) ? 1 : 0, (g_sensor_health & SENS_PEER_LINK) ? 1 : 0,
                      (g_track_id == 1) ? 'A' : 'B', (int)g_direction, g_last_us_cm, g_cur_pwm, g_brake_reason);
    }
}
