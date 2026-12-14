// ============================================================================
// KAVACH DAY-1 BENCH DIAGNOSTIC FIRMWARE
// Verifies: MAC address, I2C bus (MPU-6050 0x68, AS5600 0x36, SSD1306 0x3C),
// AS5600 magnet AGC health, RC522 RFID NTAG213 scan, HC-SR04P distance.
// Compatible with Serial Monitor AND Serial Studio @ 115200 baud.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <MFRC522.h>
#include <AS5600.h>
#include <Adafruit_SSD1306.h>
#include "hardware_config.h"

MFRC522 rfid(PIN_RFID_CS, PIN_RFID_RST);
AS5600 as5600;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);

bool hasMPU = false, hasAS5600 = false, hasOLED = false;

bool i2cPing(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

float readUltrasonicCm() {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
    unsigned long dur = pulseIn(PIN_US_ECHO, HIGH, 20000); // 20 ms timeout (~340 cm)
    if (dur == 0) return -1.0f;
    return (dur * 0.0343f) * 0.5f;
}

float readMpuYawDps() {
    if (!hasMPU) return 0.0f;
    Wire.beginTransmission(ADDR_MPU6050);
    Wire.write(0x47); // GYRO_ZOUT_H
    if (Wire.endTransmission(false) != 0) return 0.0f;
    Wire.requestFrom((uint8_t)ADDR_MPU6050, (uint8_t)2);
    if (Wire.available() < 2) return 0.0f;
    int16_t raw = (Wire.read() << 8) | Wire.read();
    return raw / 131.0f; // +/- 250 dps sensitivity
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(400);

    WiFi.mode(WIFI_STA);
    Serial.println("\n=== KAVACH BENCH DIAGNOSTIC ===");
    Serial.print("ESP32 MAC ADDRESS: ");
    Serial.println(WiFi.macAddress());

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    hasMPU    = i2cPing(ADDR_MPU6050);
    hasAS5600 = i2cPing(ADDR_AS5600);
    hasOLED   = i2cPing(ADDR_SSD1306);

    if (hasMPU) {
        // Wake MPU-6050 from sleep
        Wire.beginTransmission(ADDR_MPU6050);
        Wire.write(0x6B);
        Wire.write(0x00);
        Wire.endTransmission();
    }
    if (hasAS5600) {
        as5600.begin();
    }
    if (hasOLED) {
        oled.begin(SSD1306_SWITCHCAPVCC, ADDR_SSD1306);
        oled.clearDisplay();
        oled.setTextSize(1);
        oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(0, 0);
        oled.println("KAVACH BENCH DIAG");
        oled.printf("MAC:%s\n", WiFi.macAddress().c_str());
        oled.printf("MPU:%d AS56:%d\n", hasMPU, hasAS5600);
        oled.display();
    }

    SPI.begin(PIN_RFID_SCK, PIN_RFID_MISO, PIN_RFID_MOSI, PIN_RFID_CS);
    rfid.PCD_Init();
    byte ver = rfid.PCD_ReadRegister(rfid.VersionReg);

    pinMode(PIN_US_TRIG, OUTPUT);
    pinMode(PIN_US_ECHO, INPUT);

    Serial.printf("I2C -> MPU6050(0x68):%s | AS5600(0x36):%s | OLED(0x3C):%s\n",
                  hasMPU ? "OK" : "MISSING",
                  hasAS5600 ? "OK" : "MISSING",
                  hasOLED ? "OK" : "MISSING");
    Serial.printf("SPI -> RC522 Firmware Reg: 0x%02X (%s)\n",
                  ver, (ver == 0x91 || ver == 0x92) ? "OK" : "CHECK WIRING");
}

void loop() {
    float usCm   = readUltrasonicCm();
    float yawDps = readMpuYawDps();
    uint16_t rawAngle = hasAS5600 ? as5600.readAngle() : 0;
    uint8_t agc       = hasAS5600 ? as5600.readAGC() : 0;
    bool magOK        = hasAS5600 ? as5600.detectMagnet() : false;

    String uidHex = "NONE";
    if (rfid.PICC_IsNewCardPresent() && rfid.PICC_ReadCardSerial()) {
        uidHex = "";
        for (byte i = 0; i < rfid.uid.size; i++) {
            char buf[4];
            snprintf(buf, sizeof(buf), "%02X", rfid.uid.uidByte[i]);
            uidHex += buf;
        }
        rfid.PICC_HaltA();
    }

    // Emit clean JSON line for Serial Studio / Serial Monitor
    Serial.printf("{\"type\":\"diag\",\"mpu\":%d,\"as5600\":%d,\"oled\":%d,"
                  "\"us_cm\":%.1f,\"yaw_dps\":%.2f,\"as_angle\":%u,\"as_agc\":%u,"
                  "\"mag_ok\":%d,\"rfid_uid\":\"%s\"}\n",
                  hasMPU, hasAS5600, hasOLED, usCm, yawDps, rawAngle, agc, magOK, uidHex.c_str());

    delay(100);
}
