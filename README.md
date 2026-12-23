# Thalattu

**A thottil cradle that learns the one swing your baby falls asleep to, from the person who knows it.**

Built on the Arduino UNO R4 WiFi for the [Emotion in Motion](https://www.hackster.io/contests/emotion-in-motion) challenge (Hackster × Arduino × Renesas).

## Why

My younger sister would only fall asleep when one person rocked her thottil: my aunt. Anyone else could swing the same cradle and she'd keep crying. Same cradle, same baby, and only one person's swing worked.

Every swing has its own pattern, and a baby sleeps to the one it knows. Electric thottil swings rock on a timer, and hobby "smart cradles" swing when they hear crying. Neither knows how *this* baby likes to be rocked. Thalattu learns it from the person who does.

## How it works

| Mode | What happens |
|---|---|
| **Watch** | A parent rocks the baby by hand. The motor is slack. An IMU records every swing and a microphone tracks the crying. |
| **Learn** | When the baby settles, the cradle scores how quickly it happened and keeps the parent's best pattern: how hard they rocked while the baby cried, and how they wound down after. |
| **Help** | Next time the baby is upset, the cradle rocks the same way, and follows the parent's wind-down as the baby calms. |
| **Hand back** | If the cradle feels a push it didn't make, the motor goes slack and it goes back to watching. A touch on the stop pad keeps the motor off for at least a minute. If the baby is still upset after 5 minutes, it stops, messages a parent's phone and stays off for 10 minutes. |

The swing is driven by *energy pumping*: push along the swing when it's too small, brake gently when it's too big. It never commands more than a hard-capped amplitude.

## Status

Early stage, before hardware. Honest state of each part:

- `firmware/thalattu/thalattu_logic.h`: cry detection, swing cycle detection, learning, replay and safety logic. **Unit-tested on a laptop** (`make -C test`).
- `firmware/thalattu/thalattu.ino`: the full mode machine for the UNO R4 WiFi. **Compiles** (35% flash, 39% RAM), and `make -C test` runs the same sketch on a laptop against a simulated cradle, including every fault in the Safety section. **Not yet run on a real cradle.** Every tuning constant is a starting guess.
- `tools/compare_swings.py`: compares how different people rock the same cradle from phone recordings. **Tested on synthetic data.** Real recordings coming next.

## Try the early test (no hardware needed)

1. Tape a phone to a thottil or any hanging cradle.
2. In the free **phyphox** app, record *Gyroscope* while 2–3 people each rock it for about a minute. Export each as CSV.
3. Run:

```sh
python3 tools/compare_swings.py Aunt=aunt.csv Amma=amma.csv Me=me.csv
```

It prints each person's swing period, strength and wind-down, and writes `swings.svg`.

## Build the firmware

```sh
arduino-cli core install arduino:renesas_uno
arduino-cli lib install "Adafruit LSM6DS"
cp firmware/thalattu/arduino_secrets.example.h firmware/thalattu/arduino_secrets.h   # then edit it
arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi firmware/thalattu
```

## Wiring

| Part | UNO R4 WiFi |
|---|---|
| Electret mic (bias network) | Built-in op-amp: + on A1, − on A2, output on A3 |
| LSM6DSOX IMU | Qwiic connector (Wire1) |
| BTS7960 motor driver | RPWM D5, LPWM D6, R_EN + L_EN D7, with a 10 kΩ resistor from D7 to GND so the motor stays off while the board resets |
| Stop pad (touch module, active-low, or button to GND) | D2 |
| 12 V supply | VIN + motor driver |

## Bill of materials (≈ ₹5,700–6,100, about $70)

| Item | Qty | ~₹ |
|---|---|---|
| Arduino UNO R4 WiFi | 1 | 2,350 (1,340 for UNO EK R4 WiFi) |
| Adafruit LSM6DSOX 6-DoF IMU (STEMMA QT / Qwiic) | 1 | 1,380 |
| 12 V geared DC motor (30–60 RPM) + spring-arm linkage | 1 | 600 |
| BTS7960 43 A motor driver | 1 | 300–700 |
| PAM8302 amplifier + 8 Ω speaker | 1 | 450 |
| Electret mic + resistors/caps | 1 | 50 |
| microSD module (SPI) | 1 | 60 |
| Touch module / copper tape | 1 | 150 |
| CR2032 holder + cell | 1 | 50 |
| 12 V 3 A adapter | 1 | 350 |

## Safety

This is a baby's bed. The motor freewheels whenever it isn't rocking, and it drives the cradle through a spring arm so it can never lock it. The firmware switches the motor off when:

| What happens | Response |
|---|---|
| Someone touches the stop pad | Off at once, for at least 60 s |
| The cradle swings faster than the hard cap (1.65 rad/s) | Off within that swing, for at least 60 s |
| Someone pushes the cradle | Off; back to watching. Helps again at the earliest 10 s after the cradle comes to rest |
| The cradle is held or blocked | Off after 4 s without a swing (6 s when starting), and a message to the parent |
| The motion sensor is unplugged or stops measuring | Off until the cradle is restarted, and a message to the parent |
| The program hangs while driving | Off within 0.3 s, then the watchdog restarts the board |
| The board restarts | Off for at least 60 s |
| The baby is still upset after 5 minutes | Off for at least 10 minutes, and a message to the parent |

All development and testing uses a 3–5 kg weighted doll, never a baby. Thalattu helps a parent who is nearby; it does not replace one.

## Roadmap

- [ ] Phone recordings of real people rocking a thottil (`compare_swings.py`)
- [ ] Mic + op-amp + IMU on the R4; calibrate cry and swing thresholds
- [ ] Motor + spring arm; tune the swing controller with the weighted doll, then trigger every row of the Safety table on the real cradle
- [ ] Lullaby / white noise / recorded thalattu through the DAC and microSD
- [ ] Night log with the RTC; morning summary written by an on-device LLM on the parent's phone
- [ ] Stop pad on the R4's built-in capacitive touch instead of a separate module

## License

MIT
