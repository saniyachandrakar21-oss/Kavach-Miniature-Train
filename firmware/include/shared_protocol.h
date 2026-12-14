#pragma once
#include <stdint.h>

// ============================================================================
// KAVACH SHARED ESP-NOW BINARY PROTOCOL (50 ms TDMA SUPERFRAME)
// Supports: Same-Track (Same Direction & Opposite Direction) + Parallel Tracks
// ============================================================================

#define PKT_TYPE_BEACON     0x01
#define PKT_TYPE_TELEMETRY  0x02

// Command bitmask from Laptop UI -> Gateway -> Trains
#define CMD_FLAG_NONE       0x00
#define CMD_FLAG_ESTOP      0x01  // Force immediate short-brake on both trains
#define CMD_FLAG_RELEASE    0x02  // Clear latched E-STOP
#define CMD_FLAG_RESET_ODOM 0x04  // Reset position estimate

// Brake reason codes
#define BRAKE_NONE          0
#define BRAKE_EKF_GAP       1     // Same track: 3-sigma position gap <= dynamic trigger
#define BRAKE_L1_REFLEX     2     // 3 consecutive HC-SR04P readings <= 18 cm
#define BRAKE_MANUAL_ESTOP  3     // Operator clicked EMERGENCY STOP
#define BRAKE_WATCHDOG      4     // Peer lost mid-run on same track

// Sensor health bitmask (bit = 1 means ACTIVE / responding)
#define SENS_MPU6050        (1 << 0)
#define SENS_AS5600         (1 << 1)
#define SENS_RC522          (1 << 2)
#define SENS_HCSR04P        (1 << 3)
#define SENS_GPS            (1 << 4)
#define SENS_OLED           (1 << 5)
#define SENS_GW_LINK        (1 << 6)
#define SENS_PEER_LINK      (1 << 7)

// Track IDs: 1 = Track A, 2 = Track B
#define TRACK_A             1
#define TRACK_B             2

#pragma pack(push, 1)

struct GatewayBeaconPacket {
    uint8_t  pkt_type;         // PKT_TYPE_BEACON
    uint32_t seq;              // Superframe counter
    uint64_t master_time_us;   // Gateway clock (FTSP root)
    uint8_t  cmd_flags;        // CMD_FLAG_*
    uint8_t  target_speed_pct; // 0..100 cruise throttle
    uint8_t  track_t1;         // 0 = keep RFID/auto, 1 = Track A, 2 = Track B
    uint8_t  track_t2;         // 0 = keep RFID/auto, 1 = Track A, 2 = Track B
    int8_t   dir_t1;           // +1 = forward, -1 = reverse
    int8_t   dir_t2;           // +1 = forward, -1 = reverse
};

struct TrainTelemetryPacket {
    uint8_t  pkt_type;         // PKT_TYPE_TELEMETRY
    uint8_t  train_id;         // 1 = Train 1 (A), 2 = Train 2 (B)
    uint32_t seq;              // Superframe sequence
    uint32_t uptime_ms;        // Detects ESP32 brownout reboots immediately
    int32_t  ftsp_offset_us;   // Clock sync offset vs Gateway (us)

    uint8_t  track_id;         // 1 = Track A, 2 = Track B
    int8_t   direction;        // +1 = Forward, -1 = Reverse
    uint8_t  last_rfid_tag;    // Last scanned NTAG213 tag index
    float    pos_cm;           // Filtered position (0..300 cm)
    float    pos_std_cm;       // Position 1-sigma uncertainty (cm)
    float    speed_cms;        // Signed speed (+fwd / -rev, cm/s)
    float    yaw_dps;          // MPU-6050 yaw rate (deg/s)
    float    servo_deg;        // SG90 angle (deg)
    float    ultrasonic_cm;    // HC-SR04P distance (-1 if no echo)
    uint8_t  us_gated_out;     // 1 if Mahalanobis gate rejected echo

    float    gap_safe_cm;      // 3-sigma gap to peer (cm, 999 if different track/no peer)
    float    d_trigger_cm;     // Dynamic stopping threshold (cm)
    uint8_t  brake_reason;     // BRAKE_* enum
    uint8_t  gps_fix;          // 1 if NEO-6M has satellite fix
    uint8_t  as5600_agc;       // AS5600 magnet AGC (64..192 ideal)
    uint8_t  sensor_health;    // SENS_* bitmask
};

#pragma pack(pop)
