# Line Follower: IARC and Meshmerize robots

![Both line followers on the IARC track at Techkriti '26](docs/images/track.jpg)

The autonomous line-following robots I built and programmed for the **International Autonomous Robotics Challenge (IARC) at Techkriti, IIT Kanpur**, in 2025 and 2026. I later adapted them for **Meshmerize at Techfest, IIT Bombay**, a maze-solving line-follower event.

| Year | Competition | Result |
|---|---|---|
| Mar 2025 | IARC, Techkriti '25, IIT Kanpur | Participated |
| Oct 2025 | Meshmerize, Techfest 2025–26 Bangalore zonals, IIT Bombay | **3rd place** |
| Dec 2025 | Meshmerize, Techfest 2025–26 nationals, IIT Bombay | Participated |
| Mar 2026 | IARC, Techkriti '26, IIT Kanpur | **2nd place** (₹15,000 prize), against undergraduate teams (team Yo_Bangalore_Bullsharks) |

> Built January 2025 to March 2026. Published to GitHub in December 2026.

## Videos

- ▶️ [Techkriti competition run, version 2 robot](https://youtube.com/shorts/4KTlrQgmd2M)
- ▶️ [Techfest run, version 1 robot](https://youtube.com/shorts/VZWMbtgLf90)
- ▶️ [Techfest dry run, version 1 robot](https://youtube.com/shorts/QrRyjrxgCOw)
- ▶️ [Line following test, version 1 robot](https://youtu.be/5kMX9qoRgiY)
- ▶️ [Node detection test, version 1 robot](https://youtu.be/qpDX5sTM9uY)

## The robot (Techkriti '26 version)

<p align="center"><img src="docs/images/topdown.jpg" width="48%" alt="Line follower from above"> <img src="docs/images/closeup.jpg" width="48%" alt="Line follower on the track"></p>

```
8 × IR + BNO055 ─► ESP32 · PD loop ─► L298N ─► drive motors
```

| Part | Use |
|---|---|
| ESP32 | Controller, Bluetooth tuning |
| 8-channel IR array | Line position and node (junction) detection |
| BNO055 IMU | Accurate turns at nodes |
| L298N + 300 RPM geared DC motors with encoders | Drive |
| SH1106 OLED, ultrasonic sensor | Fitted, but the competition code does not use them |

**Control:** PD steering on the IR line position (Kp 350.4, Kd 120, base PWM 200 in the competition code), a hard turn when one of the two outer sensors on a side sees the line, and the BNO055 for turns at nodes.

**Route:** the competition code follows a fixed list of moves, `LRTRLKRLR`, written into the sketch. At each node it takes the next letter: `L` and `R` turn, and `T` and `S` go straight on until the next right or left branch. It does not explore the track by itself. The Meshmerize code does that, with a left-straight-right priority.

### Pins (`final_Code`)

| Signal | ESP32 GPIO |
|---|---|
| IR sensors L4, L3, L2, L1 | 26, 25, 33, 32 |
| IR sensors R1, R2, R3, R4 | 35, 34, 15, 2 |
| Left motor forward / back (L298N) | 14 / 27 |
| Right motor forward / back (L298N) | 13 / 12 |
| Left encoder A / B | 19 / 23 |
| Right encoder A / B | 5 / 18 |
| Start button (active high) | 4 |
| LED | 16 |
| BNO055 (I²C) | 21 SDA / 22 SCL (ESP32 defaults) |
| Ultrasonic trigger / echo (not used) | 17 / 39 |

## How it developed

Each event folder has the competition sketch at the top. Every other sketch from that time, mostly experiments and near-copies, is in its `archive/` folder.

| Folder | Competition | What's in it |
|---|---|---|
| `techkriti-2025/` | IARC 2025 | First camera-based line tracking (Python/OpenCV), then an ESP32 with 7- and 8-channel IR and PID, node detection, object avoidance, Bluetooth control |
| `techfest-meshmerize/` | Meshmerize 2025–26 | Maze solving: dry-run exploration, path shortening (`LUL → S` and similar rules), path saved in flash, playback; gyro turns; encoder and DFS experiments; a Python maze simulator (`simulator/`, run `python3 meshmerize_simulator.py`); a version adapted for a changed map |
| `techkriti-2026/` | IARC 2026 | PD line follower, the final competition code with a fixed route, a Bluetooth tuning version, ESP32-CAM black/white detection and a XIAO ESP32-S3 TinyML classifier |

### Which code ran where

| Competition | Code |
|---|---|
| IARC, Techkriti '25 | [`techkriti-2025/final_lf/`](techkriti-2025/final_lf/final_lf.ino) |
| IARC, Techkriti '26 | [`techkriti-2026/final_Code/`](techkriti-2026/final_Code/final_Code.ino) |
| Meshmerize zonals, Techfest 2025–26 | [`techfest-meshmerize/final_final_competition/`](techfest-meshmerize/final_final_competition/final_final_competition.ino) |

`final_lf` was last saved on 14 May 2025, after the March event, so it may differ slightly from the version that ran. I didn't record which file ran at the Meshmerize nationals. The folder names are the ones I used while working, so several start with "final". The code is kept as it was at the time, and its known quirks are listed in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md#known-quirks).

Details: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) · [docs/TIMELINE.md](docs/TIMELINE.md)

## Run it

1. Arduino IDE with the ESP32 core, Adafruit BNO055 and U8g2 libraries.
2. Open the sketch for the version you want. The Techkriti '26 competition code is `techkriti-2026/final_Code/final_Code.ino`.
3. Check the pin numbers at the top of the sketch against your wiring, then upload.
4. For the Python scripts (simulator and camera tests): `pip install -r requirements.txt`.

## Results

<p align="center"><img src="docs/images/techkriti_2026_certificate.jpg" width="48%" alt="Techkriti '26 IARC certificate, 2nd place"> <img src="docs/images/techfest_certificate.jpg" width="48%" alt="Techfest Meshmerize certificate, 3rd place"></p>

## Author

**Anvay Varshney** ([@Anvay2011](https://github.com/Anvay2011)), team Bangalore Bullsharks (Yo_Bangalore_Bullsharks at Techkriti '26).

## Licence

[MIT](LICENSE) © 2025–2026 Anvay Varshney
