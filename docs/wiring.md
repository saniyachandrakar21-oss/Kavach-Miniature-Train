# Wiring

These pin numbers are the ones in `firmware/include/hardware_config.h`. If you change a pin in the code, change it here too.

Each train has one ESP32 with everything below connected. The gateway ESP32 has nothing connected except its USB cable.

## Pins

| Part | ESP32 pins | Bus | Power |
|---|---|---|---|
| MPU-6050 gyro | SDA = 21, SCL = 22 | I2C, address 0x68 | 3.3 V |
| AS5600 wheel encoder | SDA = 21, SCL = 22 | I2C, address 0x36 | 3.3 V |
| SSD1306 OLED screen | SDA = 21, SCL = 22 | I2C, address 0x3C | 3.3 V |
| HC-SR04P ultrasonic sensor | TRIG = 32, ECHO = 33 | pulse timing | 3.3 V |
| SG90 servo | signal = 4 | 50 Hz PWM | about 5 V from the buck converter |
| RC522 RFID reader | CS = 5, SCK = 18, MISO = 19, MOSI = 23, RST = 27 | SPI | **3.3 V only** |
| NEO-6M GPS | ESP32 RX = 16 (to GPS TX), ESP32 TX = 17 (to GPS RX), 1PPS = 36 | UART, 9600 baud | about 5 V from the buck converter |
| TB6612FNG motor driver | PWMA = 25, AIN1 = 26, AIN2 = 14, STBY = 13 | 20 kHz PWM | motor supply (VM) = battery (7.4 V), logic supply (VCC) = 3.3 V |
| Active buzzer | 15 | on / off | 3.3 V |

The I2C bus runs at 100 kHz. The three I2C parts have different addresses, so they share the same two wires without clashing.

The GPS 1PPS wire is connected to pin 36, but the firmware does not use it. The GPS only reports whether it has a fix.

The motor PWM (20 kHz) and the servo PWM (50 Hz) use separate timers, so changing the train's speed does not make the servo twitch.

## Power

```text
2 x 18650 cells in series (7.4 V)
   ├── 1000 µF capacitor across VM and GND ──► TB6612FNG VM  (motor power)
   └── LM2596S buck converter (set to about 5 V)
          └──► ESP32 VIN, SG90 servo, NEO-6M GPS
                 └── ESP32 3.3 V pin ──► RC522, AS5600, MPU-6050, OLED, HC-SR04P, buzzer, TB6612FNG VCC

All grounds are joined together.
```

## Wiring notes

- **Power the RC522 from 3.3 V only.** 5 V can damage it.
- **Use the 3.3 V HC-SR04P.** A normal 5 V HC-SR04 sends a 5 V signal on ECHO, which can damage the ESP32 pin. If you do use a 5 V one, put a resistor divider on ECHO.
- **Keep the 1000 µF capacitor on VM and GND**, and keep the separate buck converter for the ESP32 and servo. Without them, the ESP32 can reset when the motor brakes or the servo moves.
- **Mount the RC522 under the train**, close to the track (the reader only reads at about 1 to 3 cm).
- **Put a small magnet on the wheel axle** in front of the AS5600 so it can count wheel turns.
