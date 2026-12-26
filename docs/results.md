# AirCue – Validation results

All numbers come from this device. Where a number was read from the OLED at the end of a run instead of from the SD log, it is marked.

## 1. Dataset and model

- 180 recordings made with `aircue_capture`: 30 per class, six classes: `circle`, `idle`, `swipe_left`, `swipe_right`, `talking`, `tilt`.
- Gestures are 2 s recordings, `idle` and `talking` are 10 s each: about 14 minutes in total.
- Six axes (accelerometer in m/s², gyroscope in °/s) at 100 Hz.
- Edge Impulse split: 148 recordings for training, 32 for testing.
- Impulse: window 1500 ms, stride 100 ms, Spectral Analysis (78 features) + Classification, int8.

| Metric | Value |
| --- | --- |
| Validation accuracy | 98.8 % |
| Test accuracy | 96.53 % |

Test accuracy per class:

| Class | Accuracy |
| --- | --- |
| swipe_left | 100 % |
| tilt | 100 % |
| idle | 99.3 % |
| talking | 93.0 % |
| swipe_right | 91.7 % |
| circle | 88.9 % |

About 4.7 % of `talking` windows were classified as a gesture.

## 2. Speed and memory on the ESP32-S3

| Item | Value | Source |
| --- | --- | --- |
| DSP (spectral features) | 10 ms | measured on the ESP32-S3, 240 MHz |
| Neural network | 1 ms | measured on the ESP32-S3 |
| RAM | 1.5 KB | Edge Impulse estimate |
| Flash | 15.9 KB | Edge Impulse estimate |

A new inference runs every 100 ms, so about 11 % of one core is used.

## 3. False triggers while talking (no intentional gestures)

Method: standing, device in hand and powered from a power bank, talking and gesticulating for about 10 minutes, with no intentional gestures. The model and the baseline (gyro magnitude above 200 °/s, 1.5 s pause) ran in parallel and both were only counted. Every trigger is therefore a false trigger.

| Run | Model triggers | Baseline triggers | Model per hour | Baseline per hour | Source |
| --- | --- | --- | --- | --- | --- |
| 1 | 7 | 50 | 40 | 279 | OLED counters |
| 2 | 5 | 25 | 30 | 149 | OLED counters |
| 3 | 12 (in 612 s) | 36 | 71 | 212 | SD log, model threshold 0.80 |

Observations:

- The model fires 3 to 7 times less often than the threshold.
- Run 3 used a lower confidence threshold (0.80) than the default (0.85) and fired more.
- Almost all false triggers of the model were swipes (confidence mostly between 0.8 and 1.0); in run 3 one was a circle.
- Raising the confidence threshold alone is not enough, because some false triggers have very high confidence.

Raw log of run 3: [`data/events_false_trigger_run3.csv`](data/events_false_trigger_run3.csv).

## 4. Real gestures

Method: gestures disarmed (no keys sent), counters reset with DOWN held 1 s, then about 20 to 22 attempts of one gesture at a relaxed pace (about 2 s apart, because of the 1.5 s pause after each trigger), in the order swipe right, swipe left, circle, tilt. The attempts were counted by hand; the triggers come from the SD log ([`data/events_live_gesture_test.csv`](data/events_live_gesture_test.csv), model threshold 0.85, blocks separated by the `RESET` rows).

| Gesture performed | Correct triggers | Other triggers |
| --- | --- | --- |
| swipe right | 25 | 1 swipe left |
| swipe left | 20 | 5 tilt, 1 swipe right |
| circle | 22 | none |
| tilt | 20 | 22 swipe left, 1 swipe right |

Notes:

- Counts above the number of attempts mean that a gesture sometimes triggered twice, or that a few more attempts were made than counted.
- Circle was never confused with another gesture in this test.
- Tilt is the weak class: during the tilt attempts the model produced as many swipe-left triggers as tilt triggers. The return movement after a tilt probably looks like a swipe. More tilt recordings are the planned fix.
- The first two blocks of that log (about 86 s) are warm-up attempts and are not used in the table.

## 5. What is not measured yet

- Behaviour with users other than the author.
- Behaviour while walking.
- Battery life (no battery board yet).
- Bluetooth compatibility on operating systems other than Linux.
