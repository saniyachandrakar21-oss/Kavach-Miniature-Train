# Firmware notes

What the ESP32 code in `firmware/` actually does, with the numbers it uses. Most settings live in `firmware/include/hardware_config.h`.

## The files

| File | What it is |
|---|---|
| `src/train_node.cpp` | Code for both trains. The build setting `TRAIN_ID` (1 or 2) picks which train it is. |
| `src/gateway_node.cpp` | Code for the board plugged into the laptop. |
| `src/bench_diag.cpp` | A first test: checks the sensors and prints the board's MAC address, on one breadboard. |
| `include/hardware_config.h` | Pin numbers, wheel size, track length, braking numbers, Wi-Fi channel. |
| `include/shared_protocol.h` | The format of the radio messages, brake reason codes and sensor-health bits. |

## Timing

- Everything runs in a 50 ms cycle. The gateway starts each cycle with a short beacon message.
- Train 1 measures the ultrasonic distance 10 ms after the beacon and sends its message at 20 ms. Train 2 measures at 25 ms and sends at 35 ms.
- If a train does not hear the gateway, it keeps running its own cycle (about 60 ms long) so it can still work without the laptop.
- The position is updated every 20 ms. The OLED screen refreshes 5 times a second.

## Clock sync

The trains note the gateway's time stamp in each beacon. They keep the last 8 and fit a straight line through them (the offset between their own clock and the gateway's, over time). This is how the trains and the gateway agree on time without using GPS. The leftover error is sent in each message.

## Position

- Wheel: 65 mm across (20.42 cm per turn). The AS5600 gives 4096 steps per turn.
- Every 20 ms the code turns the step change into distance. Speed is smoothed: 70% of the old speed plus 30% of the new reading.
- The position wraps around at 300 cm (the length of the loop). Train 1 starts at 25 cm and Train 2 at 150 cm.
- The code also keeps an "uncertainty" number. It grows while the train rolls between tags and shrinks when a tag is read.
- When a tag is read, the position is pulled towards the tag's position. How far depends on the uncertainty. In practice it is close to a full reset.
- If the AS5600 is not working (for example on the bench before it is fitted), speed is guessed from the throttle setting.
- Direction (forward or reverse) comes from the dashboard. The firmware does not work it out from the tags.
- Heading is kept by adding up the gyro's turn rate. Gyro drift is not corrected: the gyro bias is fixed at 0. The gyro is used mainly to steer the servo.

## Tag format

The reader takes 16 bytes from the tag's memory, starting at page 4.

| Byte | Meaning |
|---|---|
| 0 | Track: 1 = Track A, 2 = Track B |
| 1 | Tag number |
| 2 and 3 | Position on the track in millimetres, high byte first |

If byte 0 is not 1 or 2, the tag is treated as unwritten. The code then makes a guess: tag number = (first byte of the tag's ID) mod 12, and position = tag number × 25 cm. Tags need to be written before use. **This repository has no tool for writing tags.**

If the dashboard has forced a track for a train, the track on the tag is ignored.

## Servo

The target angle is 90° plus 0.45 × the turn rate (degrees per second), limited to 55° to 125°. The servo moves at most 3° per step, so it never jerks.

## Ultrasonic sensor

The firmware waits for an echo for about 8.5 ms, which is a range of about 145 cm. Anything closer than about 2.5 cm is treated as noise (no echo), and the brake check only counts readings from 3.5 cm upward.

## When the train brakes

A train brakes if any one of these is true. They are checked in this order.

1. **Emergency stop from the dashboard.** It stays on until released.
2. **Ultrasonic reflex.** Three readings in a row between 3.5 and 18 cm. It lets go after four readings in a row of 25 cm or more (or no echo).
3. **Position gap.** This only runs when the other train is on the same track *and* has been heard within the last 600 ms. The steps are:
   - Move the other train's last reported position forward by its speed × the age of the message.
   - Take the shortest distance between the two positions around the loop.
   - If the other train is in front and the ultrasonic reading is between 2.5 and 140 cm, blend the ultrasonic reading into the gap. If the two disagree by a lot, the ultrasonic reading is ignored for that cycle.
   - Subtract 3 × the uncertainty from the gap. This gives the "safe gap".
   - Work out the closing speed. When the trains move towards each other, their speeds add up.
   - Trigger distance = stopping distance + (closing speed × 0.070 s) + 14 cm.
     - Stopping distance = speed² ÷ (2 × 120 cm/s²). For a head-on approach, the stopping distances of both trains are added.
     - If the trains are not closing in on each other, the trigger distance is just the 14 cm margin.
   - Brake if the safe gap is at or below the trigger distance.

Trains on different tracks never trigger the position check.

**Brake action:** both motor-driver inputs go high (a short-brake that locks the motor) and the buzzer turns on. When nothing says to brake, the motor ramps up gradually to the throttle set from the dashboard.

The numbers 120 cm/s² (braking rate), 0.070 s (50 ms radio cycle plus 20 ms for the motor to react) and 14 cm (margin) are fixed values in `hardware_config.h`.

## Losing the other train

If a train has not heard the other train for 600 ms, it treats it as gone and stops running the position check. The ultrasonic check and the emergency stop still work. The firmware has a "watchdog" brake code (`BRAKE_WATCHDOG`) but never uses it, so losing the radio link does not cause a brake by itself.

## Gateway

- Sends the beacon at the start of each cycle, with the commands from the dashboard.
- Passes on these commands: emergency stop, release, reset position, throttle, track, direction.
- Sends the trains' messages to the laptop as JSON over USB serial at 115200 baud, plus a heartbeat message every 500 ms so the dashboard always knows the gateway is alive.

## GPS

The firmware reads the GPS and reports whether it has a fix. Nothing else uses it: it does not affect braking or time sync, and indoors it has no signal.

## Changes from the original plan

| In the original plan | In the firmware |
|---|---|
| Wi-Fi channel 1 | Channel 11 (channel 1 was crowded) |
| I2C at 400 kHz | I2C at 100 kHz |
| GPS 1-pulse-per-second signal to keep the train clocks in step | Clocks kept in step over ESP-NOW (see Clock sync). The GPS 1PPS wire is connected but not used. |
| One fixed safe distance (35 cm used as an example) | Trigger distance worked out from the speeds (see When the train brakes) |
