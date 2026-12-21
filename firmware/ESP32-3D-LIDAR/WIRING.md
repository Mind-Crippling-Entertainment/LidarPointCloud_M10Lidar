# Wiring Schematic

Pin assignments come from `sender.cpp` (ESP-NOW) and the Wi-Fi sketch. Board: DOIT ESP32 DevKit v1.

## ESP-NOW mode

### Sender ESP32 (LiDAR + IMU)

```text
                        +-----------------------+
   M10 LiDAR            |  ESP32 DevKit v1      |           BNO055 IMU
  +-----------+         |      (SENDER)         |         +-----------+
  | TX  (out) |-------->| GPIO16 (RX2)          |         |           |
  | RX  (in)  |<--------| GPIO17 (TX2) [opt.]   |         |           |
  | GND       |----+----| GND                   |----+----| GND       |
  | 5V        |<-+ |    | VIN (5V in)           |         |           |
  +-----------+  | |    | 3V3                   |---------->| VIN       |
                 | |    | GPIO21 (SDA)          |<------->| SDA       |
  External 5V ---+ |    | GPIO22 (SCL)          |-------->| SCL       |
  supply (GND -----+    |                       |         | PS0 -> GND|
  tied to ESP GND)      | USB -> PC (flash only) |         | PS1 -> GND|
                        +-----------------------+         +-----------+
```

| From | To (ESP32 Sender) | Notes |
| :--- | :--- | :--- |
| M10 `TX` | `GPIO16` (RX2) | 460800 bps, 3.3V TTL |
| M10 `RX` | `GPIO17` (TX2) | Optional |
| M10 `GND` | `GND` | Common ground is required |
| M10 `5V` | External 5V rail | Do not power from the ESP32 3V3 pin |
| 5V rail | `VIN` | Powers the ESP32 through its onboard regulator |
| BNO055 `VIN` | `3V3` | |
| BNO055 `GND` | `GND` | |
| BNO055 `SDA` | `GPIO21` | I2C, address 0x28 or 0x29 auto-detected |
| BNO055 `SCL` | `GPIO22` | |
| BNO055 `PS0`, `PS1` | `GND` | I2C mode |

### BNO055 pins on the ESP32 board

Standard 30-pin DOIT ESP32 DevKit v1, USB connector at the bottom, antenna at the top. Pins used for the BNO055 are marked `<== BNO055`.

```text
                  +--------[ antenna ]--------+
          EN  [ ] |                           | [ ]  D23
     VP (36)  [ ] |                           | [x]  D22 (SCL)  <== BNO055 SCL
     VN (39)  [ ] |                           | [ ]  TX0
         D34  [ ] |                           | [ ]  RX0
         D35  [ ] |                           | [x]  D21 (SDA)  <== BNO055 SDA
         D32  [ ] |       ESP32-WROOM-32      | [x]  GND        <== BNO055 GND
         D33  [ ] |                           | [ ]  D19
         D25  [ ] |                           | [ ]  D18
         D26  [ ] |                           | [ ]  D5
         D27  [ ] |                           | [L]  D17 (TX2)  -> M10 RX
         D14  [ ] |                           | [L]  D16 (RX2)  <- M10 TX
         D12  [ ] |                           | [ ]  D4
         D13  [ ] |                           | [ ]  D2 (LED)
         GND  [L] |                           | [ ]  D15
         VIN  [P] |                           | [x]  3V3        <== BNO055 VIN
                  +-----------[ USB ]---------+
```

| BNO055 pin | ESP32 label | Notes |
| :--- | :--- | :--- |
| `VIN` | `3V3` (bottom right) | 3.3V power |
| `GND` | `GND` (right side, next to D21) | Or the GND on the left side |
| `SDA` | `D21` | I2C data |
| `SCL` | `D22` | I2C clock |
| `PS0` | `GND` | I2C mode |
| `PS1` | `GND` | I2C mode |

`[L]` marks the LiDAR pins (`D16`, `D17`, and a `GND` shared with the 5V supply).
`[P]` marks `VIN`, the 5V power input from the 5V rail.

Power notes: feed 5V into `VIN` only, never into `3V3`. Connect the 5V rail ground to an ESP32 `GND`. Avoid connecting the 5V rail and USB at the same time, because many clone boards have no diode isolation and the supplies can back-feed each other. Disconnect `VIN` while flashing over USB if unsure.
Some boards have a different pin order or count (for example 36-pin versions). Go by the printed labels on your board.

### Receiver ESP32

No external wiring. Plug it into the PC by USB and select its COM port in the viewer.

```mermaid
flowchart LR
    M10["M10 LiDAR"] -- "UART 460800" --> S["ESP32 Sender"]
    IMU["BNO055 IMU"] -- "I2C 21/22" --> S
    S -. "ESP-NOW wireless" .-> R["ESP32 Receiver"]
    R -- "USB serial 460800" --> PC["PC: m10_lidar_viewer"]
    PSU["5V supply"] --> M10
```

## Wi-Fi mode (`esp32-wifi`)

The single ESP32 is wired exactly like the Sender above. Its Wi-Fi access point streams UDP to the PC, so no second board is needed.

## Notes

- Tie all grounds together: M10, 5V supply, ESP32 and BNO055.
- The M10 TX output must be 3.3V logic. If your unit outputs 5V logic, add a level shifter or a divider on that line.
- Keep the 5V supply separate from the ESP32 3V3 rail.
