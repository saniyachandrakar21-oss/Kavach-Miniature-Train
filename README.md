# Kavach Miniature Train

A small model of a train collision-avoidance system, inspired by Indian Railways' **Kavach**.

Two toy trains run on a curved track. Each train works out where it is on the track and tells the other train over Wi-Fi. If both trains are on the same track and get too close, they brake on their own and a buzzer sounds. A laptop shows both trains live and has an emergency stop button.

This was an undergraduate project (UGP) built by a team. It is a prototype, tried on a small track with two trains. It is not a real safety system.

---

## Why we built it

Kavach is India's automatic train protection system. It keeps watching a train's speed and position, warns the loco pilot, and applies the brakes if the pilot does not act.

We wanted a low-cost extra layer against train-to-train collisions that needs very little equipment on the track. On a small model, we tried to solve three problems:

1. A sensor fixed to the front of the train cannot see the train ahead on a curve.
2. A train's position drifts between position markers (RFID tags), and it should still be roughly right if a tag is missed.
3. The trains need to share their positions quickly, and brake before they hit.

---

## How it works

There are two checks (we call them layers), and the brake is applied if **either** one says the trains are too close.

- **Layer 1: look ahead.** An ultrasonic sensor (HC-SR04P) measures the distance to the train in front. It sits on a small servo. A gyro (MPU-6050) senses when the train is turning, and the servo swings the sensor into the curve so it keeps pointing along the rails.
- **Layer 2: track position.** RFID tags stuck on the sleepers every 25 cm tell the train which track it is on and where it is. Between tags, a wheel encoder (AS5600) counts wheel turns to keep the position going. Each train sends its position to the other train over ESP-NOW (Wi-Fi) every 50 ms, and the gap is the difference between the two positions.

If the two trains are on different parallel tracks, both keep running normally.

A third ESP32 (the gateway) plugs into the laptop by USB and passes everything to the dashboard.

```mermaid
flowchart LR
    TA["Train A<br/>ESP32 + sensors"] <-->|ESP-NOW, every 50 ms| TB["Train B<br/>ESP32 + sensors"]
    TA <--> GW["Gateway ESP32<br/>(plugged into laptop)"]
    TB <--> GW
    GW -->|USB serial| PC["Laptop dashboard"]
    PC -->|stop, throttle, track, direction| GW
```

---

## Materials list

All the parts below are available from [Robu.in](https://robu.in). The two plastic battery toy trains and the curved track were bought from a local market and are not in this list.

| # | Item | Qty | Price (₹) | What it does |
|---|---|---|---|---|
| 1 | [ESP32-WROOM-32E / 32D board](https://robu.in/product/esp32-wroom-32e-development-board-module-for-arduino/) | 3 | 469 each, 1,407 total | The brain. Two go on the trains; the third plugs into the laptop as the gateway. |
| 2 | [HC-SR04P 3.3 V ultrasonic sensor](https://robu.in/product/hs-sr04p-ultrasonic-module/) | 2 | 79 each, 158 total | Measures the distance to the train ahead using sound. The 3.3 V version is safe for the ESP32. |
| 3 | [TowerPro SG90 Micro Servo (180°)](https://robu.in/product/towerpro-sg90-9gm-1-2kg-180-degree-rotation-servo-motor-good-quality/) | 2 | 99 each, 198 total | Turns the ultrasonic sensor left or right so it points along the curve. |
| 4 | [SG90 Servo Mount Bracket](https://robu.in/product/towerpro-sg90-9gm-1-2kg-180-degree-rotation-servo-motor-good-quality/) | 1 pack (2) | 39 | Holds the servo on the front of the train. |
| 5 | [MPU-6050 3-Axis Gyro + Accelerometer](https://robu.in/product/mpu-6050-gyro-sensor-2-accelerometer/) | 2 | 149 each, 298 total | Gyro. Tells the ESP32 how fast the train is turning. |
| 6 | [AS5600 Magnetic Wheel Encoder](https://robu.in/product/magnetic-encoder-sensor-module-as5600/) | 2 | 159 each, 318 total | Reads a small magnet on the wheel axle to count wheel turns (distance and speed). |
| 7 | [RC522 13.56 MHz RFID Reader Module](https://robu.in/product/rc522-rfid-card-reader-module-13-56mhz/) | 2 | 99 each, 198 total | Mounted under the train. Reads the RFID tags on the track. |
| 8 | [NTAG213 13.56 MHz RFID Sticker Tags](https://robu.in/product/13-56-mhz-ntag213-144byte-sticker-nfc-tag/) | 12 | 29 each, 348 total | Stickers on the track sleepers every 25 cm. Each one holds a track ID and its place on the track. |
| 9 | [u-blox NEO-6M GPS Module](https://robu.in/product/ublox-neo-6m-gps-module/) | 2 | 279 each, 558 total | Satellite location for outdoor use. Fitted on the trains but not used for braking; it has no signal indoors. |
| 10 | [TB6612FNG Dual DC Motor Driver](https://robu.in/product/motor-driver-tb6612fng-module-performance-ultra-small-volume-3-pi-matching-performance-ultra-l298n/) | 2 | 149 each, 298 total | Drives the train motor and does the short-brake. |
| 11 | [0.96-Inch SSD1306 I2C OLED Display](https://robu.in/product/0-96-inch-ssd1306-white-oled-display-module/) | 2 | 139 each, 278 total | Small screen on each train showing track, position, gap and brake state. |
| 12 | [3.3V–5V Active Buzzer Module](https://robu.in/product/5v-active-alarm-buzzer-module-arduino/) | 2 | 39 each, 78 total | Beeps when the brake is applied. |
| 13 | [LM2596S DC-DC Step-Down Converter](https://robu.in/product/lm2596s-dc-dc-buck-converter-power-supply/) | 2 | 129 each, 258 total | Steps the 7.4 V battery down to about 5 V for the ESP32, servo and GPS. |
| 14 | [Samsung INR18650-25R 2500mAh Battery](https://robu.in/product/samsung-inr18650-25r-2500mah-li-ion-battery/) | 4 cells | 559 each, 2,236 total | Two cells per train, in series, give 7.4 V. |
| 15 | [2-Cell 18650 Holder with ON/OFF Switch](https://robu.in/product/18650-x-2-battery-holder-with-cover-and-on-off-switch/) | 2 | 79 each, 158 total | Holds the two cells and has an ON/OFF switch. |
| 16 | [1000 uF 25V Electrolytic Capacitor Pack](https://robu.in/product/1000uf-25v-electrolytic-capacitor-dip-pack-of-5/) | 1 pack (5) | 49 | Goes across the motor driver's power pins to absorb spikes when the motor brakes. |
| 17 | [Breadboards (MB102 / mini) and jumper wires](https://robu.in/product/mb102-830-points-solderless-prototype-breadboard-power-supply-module-140-jumper-wires-arduino-diy-starter-kit/) | 1 set | 189 | For connecting the parts together. |
| 18 | [USB to Micro-USB Data Sync Cable (1m)](https://robu.in/product/usb-to-micro-usb-cable-wire-1m-for-nodemcu/) | 3 | 49 each, 147 total | For uploading code, and for the gateway's link to the laptop. |

**Total: ₹7,213** for the parts above (not counting the toy trains, track, and solder). Prices are from our original parts list and may have changed.

Wiring, pin numbers and power layout are in [docs/wiring.md](docs/wiring.md).

---

## Working process

This is what happens from switch-on to braking.

1. **Power on and self-check.** Each train's ESP32 checks its sensors, turns the servo to the middle (90°) so the ultrasonic sensor points straight ahead, and switches on the motor driver. The gateway ESP32 is plugged into the laptop.

2. **Reading the track tags.** Tags are stuck on the sleepers every 25 cm (12 tags around the 300 cm loop). Each tag stores its track (A or B) and its place on the track. When a train passes a tag, it learns which track it is on and where it is.

3. **Counting wheel turns between tags.** The AS5600 reads a small magnet on the wheel axle, 4096 steps per turn. The ESP32 turns that into distance moved, and works out speed from distance and time. Position is the last tag's position plus the distance rolled since. If a tag is missed, wheel counting carries the position on until the next tag.

4. **Pointing the sensor along curves.** The MPU-6050 gyro measures how fast the train is turning. On a straight track the servo keeps the ultrasonic sensor pointing straight ahead. In a curve, the servo turns the sensor into the curve (the firmware allows up to 35° each side, moving in small steps).

5. **Sharing positions every 50 ms.** Each train sends its train ID, track ID, position, speed, direction, turn rate, ultrasonic distance and brake state over ESP-NOW. The other train and the gateway receive it. The 50 ms is split into time slots (gateway, then Train 1, then Train 2) so the boards do not talk over each other.

6. **Checking and braking.** Each train checks whether the other train is on the same track.
   - **Different tracks:** both keep running.
   - **Same track:** two checks run every cycle.
     - *Ultrasonic check:* three readings in a row at or below 18 cm.
     - *Position check:* the gap between the two positions is compared with a trigger distance. The trigger distance gets larger the faster the trains are closing on each other.
   - If either check fires, the ESP32 short-brakes the motor (both motor-driver inputs set high, which locks the motor), sounds the buzzer, and shows the brake state on the OLED screen. The ultrasonic brake lets go again once the distance is back to 25 cm or more for four readings in a row.

7. **Laptop dashboard.** The gateway sends everything to the laptop as JSON over USB serial (115200 baud). A web page on the laptop shows both trains live, the link status, the gap and the reason for any brake. It has buttons for emergency stop, throttle, track and direction, and it saves a CSV log of the run.

The exact numbers and rules used in the firmware are in [docs/firmware-notes.md](docs/firmware-notes.md).

---

## Problems we found and how we fixed them

| Problem | Fix |
|---|---|
| A fixed front sensor points off the track in a curve and misses the train ahead. | Put the ultrasonic sensor on a servo steered by the gyro, and back it up with the track-position check (Layer 2). |
| A normal 5 V HC-SR04 sends a 5 V signal that can damage the ESP32's 3.3 V pins. | Use the 3.3 V HC-SR04P instead. |
| The motor needs a fast 20 kHz PWM signal and the servo a slow 50 Hz one. On the same ESP32 timer, the servo twitched when the speed changed. | Give the motor and the servo separate timers. |
| The ESP32 reset when the motor braked or the servo moved, because the supply voltage dipped. | Feed the motor driver straight from the battery with a 1000 µF capacitor across its power pins, and power the ESP32, servo and GPS from a separate 5 V buck converter. |
| GPS cannot give centimetre positions indoors. | Use RFID tags every 25 cm plus wheel counting for position. |
| Wi-Fi packets get delayed if the boards use different channels or look for a router. | Fix all three boards to the same channel and use ESP-NOW, which needs no router. |

Found later while testing (taken from the notes in the firmware):

| Problem | Fix |
|---|---|
| The train started and stopped over and over ("burst-and-stop"). | Ultrasonic braking with a gap between brake and release (brake at 18 cm or less, release at 25 cm or more), and a gradual motor ramp-up. |
| A loose or missing sensor could freeze the program. | I2C reads have a 10 ms timeout, so the train keeps running. |
| ESP-NOW would not connect reliably. | Wi-Fi power saving turned off, and the broadcast address added as an explicit peer. |
| Running one train alone could trigger the watchdog by mistake. | The position check only runs while the other train has been heard within the last 600 ms. |
| Wi-Fi channel 1 was crowded. | The firmware uses channel 11. |
| The DC motors add electrical noise, which can disturb the I2C wires. | The I2C bus runs at 100 kHz (slower, but more noise-resistant), down from the 400 kHz in the original plan. |

---

## What we saw

Results from our tests on a small track, as reported in the project presentation:

- On the same track, the trains braked and the buzzer sounded when the gap reached the safe distance (35 cm was the example used). The train stopped within about 8 to 10 cm after the brake was applied.
- On different parallel tracks, both trains kept running normally.
- If a tag was missed, wheel counting carried the position on until the next tag was read.

We have not included raw test logs or measurements in this repository. The firmware in this repo works out its trigger distance from the trains' speeds (see [docs/firmware-notes.md](docs/firmware-notes.md)) instead of using one fixed number.

---

## Limits

- **Ultrasonic sensor.** Short range (about 4 m on the data sheet; the firmware only listens up to about 145 cm) and a narrow beam. Temperature, noise and shiny surfaces can affect it.
- **Servo delay.** The servo only turns the sensor after the gyro notices the curve, so there is a small delay when a curve begins.
- **RFID range.** The RC522 reads only at about 1 to 3 cm, so tags and the reader need careful mounting. Wheel counting drifts between tags and depends on the next tag to correct it.
- **Wi-Fi link.** ESP-NOW has a short range and uses the crowded 2.4 GHz band. We only tested two trains and one gateway.
- **Lost radio link.** If a train stops hearing the other train for 600 ms, it stops running the position check. Only the ultrasonic check is left until the link comes back.
- **Position is a simple estimate.** Wheel counting between tags, pulled towards the tag's position when one is read. It is not a full Kalman filter.
- **Fixed braking numbers.** The braking rate, radio delay and safety margin are fixed values in `hardware_config.h`. Change them if you change the train or the track.
- **Limited testing.** Tried only on a small, simple track, with no junctions and no more than two trains.

---

## Future scope

- A better distance sensor (LiDAR, radar or a camera) for longer range and better accuracy.
- Longer-range radio for train-to-train links (LoRa, 4G/LTE or UHF).
- A proper Kalman filter that combines wheel counting, tags and the gyro.
- Predicting a collision from positions, speeds and directions, and acting before the trains get too close.
- Braking when the radio link is lost, not only when the ultrasonic sensor sees something.
- A cloud dashboard with alerts and logs.
- Weatherproof, vibration-proof hardware, and tests with junctions and more trains.

---

## Running the code

You can run the dashboard code and the offline checks without any hardware.

**You need:** Python 3.10 or newer. To flash the boards you also need [PlatformIO](https://platformio.org) (`pip install platformio`, or the VS Code extension) and the USB driver for your ESP32 board (Silicon Labs CP210x or WCH CH340) if it does not show up as a COM port.

**1. Set up (Windows):**
```powershell
.\setup.bat
```
**Linux or macOS:**
```bash
chmod +x setup.sh start_dashboard.sh
./setup.sh
```
Or by hand:
```bash
python -m venv .venv
# Windows: .venv\Scripts\activate    Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
python kavach_manager.py --check
```

**2. Flash the three ESP32 boards.** Plug in one board at a time:
```bash
python kavach_manager.py --flash gateway   # the board that stays plugged into the laptop
python kavach_manager.py --flash train_a   # Train 1
python kavach_manager.py --flash train_b   # Train 2
# Optional first test of the sensors on one breadboard:
python kavach_manager.py --flash bench_diag
```
Running `python kavach_manager.py` with no options opens a simple menu that does the same things.

**3. Start the dashboard:**
```bash
python kavach_manager.py --dashboard
```
or double-click `start_dashboard.bat` (Windows) or run `./start_dashboard.sh` (Linux/macOS). Open <http://127.0.0.1:8000> in a browser, leave **Auto scan & connect** on, and plug in the gateway board.

**4. Run the tests (no hardware needed):**
```bash
python -m unittest discover -s tests -v
```

**RFID tags.** The firmware reads a tag's track, tag number and position from the tag's memory. The tag format is described in [docs/firmware-notes.md](docs/firmware-notes.md).

---

## What is in this repository

```text
kavach-miniature-train/
├── README.md
├── LICENSE
├── docs/
│   ├── wiring.md             # pin numbers, power layout, wiring notes
│   └── firmware-notes.md     # what the firmware actually does, with numbers
├── firmware/                 # ESP32 code (PlatformIO)
│   ├── platformio.ini        # bench_diag, gateway, train_a, train_b
│   ├── include/              # pins and settings, radio message format
│   └── src/                  # bench_diag.cpp, gateway_node.cpp, train_node.cpp
├── dashboard/                # laptop web dashboard (FastAPI + WebSocket)
│   ├── main.py
│   └── static/index.html
├── tests/test_kavach.py      # offline tests, no hardware needed
├── kavach_manager.py         # menu / command line: scan ports, flash, start dashboard, run checks
├── setup.sh, setup.bat       # one-step set-up
├── start_dashboard.sh, start_dashboard.bat
├── requirements.txt
├── ruff.toml                 # lint settings
└── .github/workflows/ci.yml  # runs lint and the offline checks on GitHub
```

---

## Team

- Saniya Chandrakar
- P. Niharika
- *(add your name and any other team members here)*

**Guidance:** Prof. Raghavendra Kumar Choudhary. **Supervisor:** Dr. Anubhav Kumar.

## License

MIT. See [LICENSE](LICENSE).
