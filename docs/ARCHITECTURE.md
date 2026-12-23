# Architecture

## IARC robot (Techkriti '26)

```
8 IR sensors ─► line error ─► PD controller ─► L298N ─► left / right motors
                    │
                    └─► node (junction) detected ─► next move from the fixed route ─► BNO055 turn
```

- **Competition build (`final_Code`):** PD on the four inner sensors, Kp 350.4, Kd 120, base PWM 200. If one of the two outer sensors on a side sees the line, the robot does a hard turn instead. At each node it takes the next letter of the fixed route `LRTRLKRLR`. Encoders measure the 6 cm it drives forward before each move. The sketch also declares an SH1106 OLED and an ultrasonic sensor, but never uses them.
- **Earlier build (`archive/line_follower_techkriti_26`):** Kp 600, Kd 30, with the correction also multiplied by the base speed. That makes it hit the limit (PWM 80 to 230) for almost any error, so it steers hard left, hard right or straight rather than smoothly. The competition build fixed this.

# Meshmerize robot

## Meshmerize control loop

```
8 IR sensors ─► error (line position) ─► P controller ─► left / right PWM
                     │
                     └─► junction or line end? ─► IMU turn (BNO055 yaw) ─► record L / R / S / U
```

- **Steering:** `correction = Kp × error / 1000`, Kp = 360. Left speed = base − correction, right = base + correction, clamped to the maximum PWM.
- **Turns:** the robot spins toward a target yaw, slows down as it gets close, and stops once it is within 3°.
- **Lost line:** if the sensors stop changing for 500 ms, the robot moves forward briefly and re-checks.

## Path shortening

The dry-run path is a string such as `LULSRUL…`. Every `U` marks a dead end, and these rules remove them:

| Pattern | Becomes |
|---|---|
| `LUL` | `S` |
| `RUR` | `S` |
| `LUR`, `RUL` | `U` |
| `LUS`, `SUL` | `R` |
| `RUS`, `SUR` | `L` |
| `SUS` | `U` |

The rules repeat until no pattern is left. The result is saved to NVS under the key `path`.

## Versions

| Folder (in `techfest-meshmerize/archive/`, except the zonal code) | What changed |
|---|---|
| `experiments/basic_lf*`, `lf*` | First line follower, then junction lists and turn checks |
| `experiments/gyro_*`, `proportional_Only_Gyro_Straight` | IMU-based straight driving and turns |
| `experiments/lf_dry_run_nvs_storage`, `gyro_nvs_*` | Saving the path in NVS between runs |
| `final/play_shortest_path`, `shrotest_path_nvs_lf` | Shortest-path playback |
| `final/final_competition` → `../final_final_competition` | Zonal competition code |
| `final/*_speed`, `*_200_*`, `*_255pwm_*`, `*_60_*` | Speed and PWM variants |
| `bluetooth/*` | Bluetooth logging and tuning |
| `experiments/encoder_*`, `dfs_logic`, `pid` | Later: encoders, DFS exploration, PID tests |

## Known quirks

I kept the competition sketches as they ran, so these are still in the code:

- **`final_Code` (Techkriti '26):** the route contains a `K`, which has no code behind it, so the robot skips that letter. `<Arduino.h>` is included twice, and the comment on `BUTTON_PIN` says GPIO14 although the pin is GPIO4.
- **`final_lf` (Techkriti '25):** two `else if` blocks in a row have the same condition (all four outer sensors), so the second never runs.
- **`final_final_competition` (Meshmerize zonals):** `update()` inverts the sensor readings (1 = line), but `lineFollowP()` reads them directly (0 = line). After a right turn, the code that should wrap the target angle never runs. `wrapAngle()` corrects the difference afterwards, so the check still works.
