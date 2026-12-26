# AirCue – Handheld AI Gesture Presenter

[![Platform](https://img.shields.io/badge/Platform-ESP32-orange.svg)](https://www.espressif.com/en/products/socs/esp32)
[![Order PCB on PCBWay](https://img.shields.io/badge/PCB-Order%20on%20PCBWay-ff6a00.svg?logo=kicad&logoColor=white)](https://pcbway.com/g/4Aojj9)
[![Store](https://img.shields.io/badge/Tindie-Store-green.svg)](https://www.tindie.com/stores/gero87/)

A handheld presenter remote that runs a tiny neural network **on the microcontroller** to tell deliberate gestures (swipe, circle, tilt) from the natural hand movement of someone who is talking. It pairs with a computer as a standard **Bluetooth keyboard**. No cloud, no phone, no app.

> Built for the [Tindie AI Hardware Creative Challenge 2026](https://www.tindie.com/campaigns/ai-hardware-2026/).
> Hardware: ESP32-S3 + MPU6050 + OLED + microSD, on a custom PCB manufactured by PCBWay.

![AirCue PCB assembled](photos/pcb_assembled_hw_test.jpg)

## Summary

Gesture remotes are easy to build and annoying to use: a plain threshold on accelerometer or gyroscope data turns every enthusiastic hand movement into an accidental slide change. AirCue asks a measurable question:

**How many false triggers per hour does a small on-device model remove compared with a plain threshold?**

In my tests (about 10 minutes of standing, talking and gesticulating, with no intentional gestures), the model produced **30–71 false triggers per hour, against 149–279 per hour for a gyro threshold** running in parallel on the same device: roughly **3 to 7 times fewer**. It is not perfect: the model still misfires, and *tilt* is often read as *swipe left*. See [Results](#results) and [Known limitations](#known-limitations).

## Results at a glance

| Item | Result |
| --- | --- |
| Model | 6 classes (circle, idle, swipe_left, swipe_right, talking, tilt), Edge Impulse, spectral features + small neural network, int8 |
| Dataset | 180 recordings recorded with this device (30 per class, about 14 minutes), 6 axes at 100 Hz |
| Offline accuracy | 98.8 % validation, **96.5 % test** (Edge Impulse test set) |
| Speed on the ESP32-S3 | DSP 10 ms + neural network 1 ms per inference (measured); Edge Impulse estimate 1.5 KB RAM, 15.9 KB flash |
| False triggers per hour (talking, no gestures) | model **30–71** vs gyro threshold **149–279** (three runs, see below) |
| Real gestures, about 20 attempts each | circle 22 of 22 triggers correct; swipes mostly correct; tilt often read as swipe left |

Full numbers, methods and raw data: [`docs/results.md`](docs/results.md) and [`docs/data/`](docs/data/).

## What it does

- Reads an MPU6050 IMU (accelerometer + gyroscope) at 100 Hz through the sensor's FIFO.
- Classifies the last 1.5 seconds of motion ten times a second.
- Sends standard Bluetooth LE HID keyboard keys (the device appears as **AirCue**):

| Gesture | Key | Typical use |
| --- | --- | --- |
| swipe right | Right arrow | next slide |
| swipe left | Left arrow | previous slide |
| circle | B | blank / unblank the screen |
| tilt | F5 | start the slideshow |

- Gestures only send keys when **armed** with the UP button (safety by design).
- Shows the detected gesture, link state and live counters on the OLED.
- Logs every trigger (model and baseline) to the microSD card for later analysis.

## How it works

```
MPU6050 (100 Hz, FIFO) → ring buffer 1.5 s (150 × 6) → spectral features (DSP) → neural network (6 classes)
     → decision rules → Bluetooth LE HID key
```

Decision rules applied on top of the model output:

1. confidence of a gesture class at least **0.85** (adjustable),
2. the **same class on 3 consecutive windows** (windows overlap, one every 100 ms),
3. **1.5 s pause** after every trigger.

A second, simple detector (gyro magnitude above 200 °/s, same pause) runs in parallel and is only counted, never sent. This is the baseline used to measure false triggers.

## Hardware

| Part | Notes |
| --- | --- |
| ESP32-S3 DevKit (N16R8) | Plugged into sockets on the PCB |
| MPU6050 (GY-521 module) | I2C, address 0x68, INT on GPIO 15 |
| SSD1306 OLED 0.96" 128×64 | I2C, address 0x3C |
| microSD module (SPI, 3.3 V) | Data and event logging |
| 4 tactile buttons | UP / DOWN / LEFT / RIGHT on GPIO 4 / 5 / 6 / 7, internal pull-ups |
| Custom PCB, 70 × 70 mm | Designed in EasyEDA, manufactured by PCBWay |
| 3D-printed base | Designed and printed by the author |

| Bare PCB | Assembled |
| --- | --- |
| ![Bare PCB](photos/pcb_bare_front.jpg) | ![Assembled PCB](photos/pcb_assembled_imu_test.jpg) |

Schematic: [`hardware/schematic.pdf`](hardware/schematic.pdf). Full pin-by-pin connection tables: [`hardware/CONNECTIONS.md`](hardware/CONNECTIONS.md).

![Schematic](hardware/schematic.png)

## Buttons and display

| Button | Action |
| --- | --- |
| UP | Gestures on / off (`GESTI:ON` / `GESTI:OFF` on the OLED; "GESTI" means gestures, the on-screen text is Italian) |
| LEFT / RIGHT | Send Left / Right arrow manually |
| DOWN (short press) | Change OLED page |
| DOWN (hold 1 s) | Reset counters |
| UP held at power-on | Start without Bluetooth (diagnostics) |

Serial monitor (115200): `r` summary, `a` / `z` model threshold +0.05 / −0.05, `+` / `-` baseline threshold ±25 °/s.

## Getting started

1. Install the **ESP32 core for Arduino** (3.x) and the libraries **U8g2** and **NimBLE-Arduino** (by h2zero, 2.x) from the Library Manager.
2. Install the model as a library: Arduino IDE → *Sketch → Include Library → Add .ZIP Library* → [`model/ei-aircue-arduino-1.0.1-impulse-1.zip`](model/ei-aircue-arduino-1.0.1-impulse-1.zip).
3. Board settings: **ESP32S3 Dev Module**, PSRAM *OPI PSRAM*, Flash 16 MB, Partition "16M Flash (3MB APP/9.9MB FATFS)", USB CDC On Boot *Enabled*.
4. Wire or build the board as in [`hardware/CONNECTIONS.md`](hardware/CONNECTIONS.md) and flash [`firmware/aircue_hw_test`](firmware/aircue_hw_test) first: it checks I2C devices, IMU gravity, buttons and an SD read/write test.
5. Flash [`firmware/aircue_main`](firmware/aircue_main). Pair the Bluetooth device named **AirCue** with your computer, press **UP** to arm the gestures, open a presentation and flick your wrist.

Note: some old microSD cards (a 2 GB one in my case) gave write errors; a plain FAT32 card of a known brand is recommended.

### Training your own model

1. Flash [`firmware/aircue_capture`](firmware/aircue_capture): **LEFT / RIGHT** select the label, **UP** records, **DOWN** deletes the last recording. Files are saved as `/data/<label>.<NNN>.csv` on the microSD (6 axes, accelerometer in m/s², gyroscope in °/s, 100 Hz).
2. Upload the CSV files to [Edge Impulse](https://edgeimpulse.com) (label from the file name). Impulse used here: window 1500 ms, stride 100 ms, Spectral Analysis + Classification (neural network), int8.
3. Export as an Arduino library and replace the ZIP in step 2 above.

## Results

Details, tables and raw logs are in [`docs/results.md`](docs/results.md).

**Offline (Edge Impulse test set):** 96.5 % accuracy. Per class: swipe_left 100 %, tilt 100 %, idle 99.3 %, talking 93.0 %, swipe_right 91.7 %, circle 88.9 %.

**False triggers while talking with the hands (no intentional gestures, standing, about 10 minutes per run):**

| Run | Model | Gyro threshold | Source |
| --- | --- | --- | --- |
| 1 | 40 / hour | 279 / hour | OLED counters at the end of the run |
| 2 | 30 / hour | 149 / hour | OLED counters at the end of the run |
| 3 | 71 / hour (12 triggers in 612 s) | 212 / hour (36 triggers) | SD log, model threshold 0.80 |

**Real gestures, about 20 to 22 attempts each (hand counted, log in `docs/data/events_live_gesture_test.csv`):**

| Gesture performed | Correct triggers | Other-gesture triggers |
| --- | --- | --- |
| swipe right | 25 | 1 |
| swipe left | 20 | 6 |
| circle | 22 | 0 |
| tilt | 20 | 22 (read as swipe left) |

## Known limitations

- **Tilt is often read as swipe left** (22 swipe-left triggers during the tilt attempts). More tilt examples, including the return movement, should help.
- **False triggers are reduced, not eliminated**: 30–71 per hour while talking with the hands. Almost all were swipes. This is why gestures must be armed with the UP button.
- Small dataset (180 recordings) recorded by one person; not tested with other users.
- Hand-counted live test, about 20 attempts per gesture, so the percentages are indicative.
- Bluetooth tested by pairing with a Linux computer; other operating systems and phones are not tested yet.
- Powered over USB or a power bank: no battery board yet.
- Not a medical, safety or certified device.

## Repository layout

```
firmware/
  aircue_main/        # main firmware: gestures, BLE keyboard, OLED, SD log
  aircue_capture/     # records labeled IMU data to the microSD (Edge Impulse format)
  aircue_hw_test/     # bring-up test: I2C, IMU, buttons, OLED, microSD
model/                # Edge Impulse Arduino library (the trained model)
hardware/             # schematic, connection tables, PCB files
docs/                 # results, slides, raw event logs
photos/
```

## Roadmap

- [x] PCB v1 designed, manufactured and assembled
- [x] Dataset collection and model training (Edge Impulse)
- [x] BLE keyboard firmware with on-device inference
- [x] False-trigger measurement against a threshold baseline
- [x] Test with real gestures
- [ ] More data (walking, talking, more people) and a better tilt class
- [ ] Air-mouse mode (pointer moved by the wrist)
- [ ] Battery board and enclosure v2
- [ ] User-taught gestures from a phone web page served by the device

## Long-term direction: assistive input

The same approach could become a low-effort input device for people who do not have full control of their body: because the model learns from the user's own samples, a small individual movement could be taught as a command, or as a discreet call for help, instead of forcing the user to adapt to fixed gestures. This is a **direction, not a claim**: AirCue is a hobby prototype and it has not been tested with people who would rely on it. Feedback from users, therapists and accessibility specialists is welcome.

## Credits and third-party components

- Model: trained by the author in [Edge Impulse](https://edgeimpulse.com) on data recorded with this device. The exported library contains the Edge Impulse SDK (see its license in the ZIP).
- [U8g2](https://github.com/olikraus/u8g2) for the OLED, [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) for Bluetooth LE, and the Arduino core for ESP32.
- PCB manufactured by [PCBWay](https://www.pcbway.com), using the coupon provided for the challenge.
- Project started in November 2026 specifically for the Tindie AI Hardware Creative Challenge.

# Credits and Special Thanks

<img width="190" height="60" alt="immagine" src="https://github.com/user-attachments/assets/9cf2138a-ff01-4f73-9bec-2870b1177165" />

The PCBs for this product are sponsored and produced by PCBWay. As always, their service was amazing and the facbrication as well as the shipping was fast. Because of the all-in-one customs and shipping price the handling of taxes and other fees was very easy.

You can make your own PCB at:

https://pcbway.com/g/4Aojj9

## License

Firmware and documentation: MIT, see [`LICENSE`](LICENSE). The Edge Impulse library in `model/` keeps its own license.
