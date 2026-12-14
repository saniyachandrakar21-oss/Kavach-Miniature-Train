#pragma once
#include <Arduino.h>

// ============================================================================
// KAVACH MINIATURE TRAIN — VERIFIED HARDWARE PINOUT & BUS CONFIGURATION
// Board: ESP32-WROOM-32D / 32E (3.3V Logic, 240 MHz Dual-Core)
// ============================================================================

// --- I2C Bus (100 kHz) — Shared by MPU-6050, AS5600, SSD1306 OLED ---
#define PIN_I2C_SDA         21
#define PIN_I2C_SCL         22
#define I2C_CLOCK_HZ        100000  // 100 kHz for maximum noise immunity with DC motors
#define ADDR_MPU6050        0x68
#define ADDR_AS5600         0x36
#define ADDR_SSD1306        0x3C

// --- Layer 1: Ultrasonic (HC-SR04P 3.3V) + Curve-Steering Servo (SG90) ---
#define PIN_US_TRIG         32
#define PIN_US_ECHO         33
#define PIN_SERVO_PWM       4

// Separate LEDC Timers to prevent Motor (20 kHz) vs Servo (50 Hz) clash:
#define LEDC_MOTOR_CHANNEL  0   // LEDC Timer 0 (20 kHz)
#define LEDC_MOTOR_FREQ     20000
#define LEDC_MOTOR_RES      8   // 0..255 duty

#define LEDC_SERVO_CHANNEL  2   // LEDC Timer 1 (50 Hz)
#define LEDC_SERVO_FREQ     50
#define LEDC_SERVO_RES      16

// --- Layer 2: RC522 RFID (13.56 MHz VSPI, 3.3V ONLY) ---
#define PIN_RFID_CS         5
#define PIN_RFID_SCK        18
#define PIN_RFID_MISO       19
#define PIN_RFID_MOSI       23
#define PIN_RFID_RST        27

// --- Layer 2: NEO-6M GPS (UART2 @ 9600 baud + 1-PPS on input-only GPIO 36) ---
#define PIN_GPS_RX          16  // Connects to NEO-6M TX
#define PIN_GPS_TX          17  // Connects to NEO-6M RX
#define PIN_GPS_1PPS        36
#define GPS_BAUD            9600

// --- Motor Driver (TB6612FNG) & Alerts ---
#define PIN_MOTOR_PWMA      25
#define PIN_MOTOR_AIN1      26
#define PIN_MOTOR_AIN2      14
#define PIN_MOTOR_STBY      13
#define PIN_BUZZER          15

// --- Wireless (ESP-NOW) & USB Serial Gateway ---
#define ESPNOW_WIFI_CHANNEL 11  // Clean channel (avoids campus Ch 1 congestion)
#define SERIAL_BAUD         115200

// --- Track & Safety Parameters ---
#define WHEEL_CIRCUMF_CM    20.42f  // 65 mm wheel (pi * 6.5 cm)
#define TRACK_LEN_CM        300.0f  // Total track length in cm
#define A_BRAKE_CM_S2       120.0f  // Short-brake deceleration
#define TAU_LATENCY_S       0.070f  // 50 ms TDMA + 20 ms actuation
#define SAFETY_MARGIN_CM    14.0f   // Physical nose-to-tail buffer
#define LAYER1_REFLEX_CM    18.0f   // Hard ultrasonic stop threshold
#define LAYER1_RELEASE_CM   25.0f   // Hysteresis to prevent burst-and-stop oscillation
#define PEER_WATCHDOG_MS    600     // 600 ms peer timeout (only if peer was active on same track)
