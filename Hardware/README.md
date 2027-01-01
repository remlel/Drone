# Flight controller: SpeedyBee F405 V4

Reference sheet for the homemade firmware, built from the Betaflight readings of 2026-12-31 (phase 1 bring-up, USB only).
Raw CLI outputs (`status`, `diff all`, `dump`, `resource`, `timer`, `dma show`) are kept as-is in [betaflight/](betaflight/).

## Factory state

- Betaflight **4.4.3** (target `SPEEDYBEEF405V4`, build Nov 18 2023), factory configuration: `diff all` is empty, nothing was changed.
- To restore: flash Betaflight 4.4.3 for `SPEEDYBEEF405V4`, then paste `diff all` in the CLI.

## Flashing: DFU mode

- Enter: unplug USB, hold the **BOOT** button, plug USB, release after ~2 s. The blue LED stops blinking (ST ROM bootloader runs instead of the program).
- The PC sees **STM32 BOOTLOADER** (USB ID `0483:DF11`), not a serial port. Driver: **WinUSB**, installed with Zadig (done on this PC, 2027-01-01). Verified with the Betaflight web app (DFU device detected).
- Exit: unplug and replug without the button. DFU mode erases nothing by itself; the bootloader is in ROM and cannot be erased.

## Detected hardware (`status`)

| Item | Value | Notes |
|---|---|---|
| MCU | STM32F405, 168 MHz from an **8 MHz external crystal (HSE)** + PLL | needed for clock setup |
| IMU (gyro + accel) | **ICM-42688-P**, on SPI1 | |
| Barometer | **DPS310**, on I2C1 | I2C errors: 0 |
| OSD | MAX7456, on SPI2 | unused (no FPV) |
| SD card slot | on SPI3 | "Startup failed" = no card inserted |

## Pin map (useful subset of `resource` / `timer`)

| Function | Pins | Peripheral | Notes |
|---|---|---|---|
| Status LED | **C13** | GPIO | the blue blinking LED: first firmware step |
| Beeper | C15 | GPIO | inverted (`beeper_inversion = ON`) |
| IMU SPI | SCK A5, MISO A6, MOSI A7 | SPI1 | |
| IMU chip select | **A4** | GPIO | |
| IMU data-ready interrupt | **C4** | EXTI | the IMU signals "new sample ready" |
| Baro I2C | SCL B8, SDA B9 | I2C1 | |
| Motor 1 | B6 | TIM4 CH1 | DShot (timer + DMA) |
| Motor 2 | B7 | TIM4 CH2 | |
| Motor 3 | B0 | TIM3 CH3 | |
| Motor 4 | B1 | TIM3 CH4 | |
| Battery voltage | C0 | ADC1 | `vbat_scale = 110` |
| Battery current | C1 | ADC1 | `ibata_scale = 400` |
| UART1 | TX A9, RX A10 | USART1 | free in factory config |
| UART2 | TX A2, RX A3 | USART2 | factory: RC receiver |
| UART3 | TX C10, RX C11 | USART3 | free in factory config |
| UART4 | TX A0, RX A1 | UART4 | factory: MSP (likely the on-board Bluetooth module) |
| UART5 | RX D2 only | UART5 | factory: ESC telemetry |
| UART6 | TX C6, RX C7 | USART6 | free in factory config |
| SD card | CS C14 | SPI3 | possible on-board logging later |

Motor numbering (1-4) follows Betaflight's QUADX convention; to be mapped onto the mixer's motors when the frame is assembled (phase 3).

## IMU orientation on the board

`gyro_1_sensor_align = CW90`: the IMU chip is mounted **rotated 90° about the vertical axis** relative to the board.
The driver must rotate the raw chip axes into the body frame (U forward, V left, W up). The exact sign mapping will be determined experimentally (tilt the board, see which raw axis responds) when writing the driver.

## Measurements at rest (Betaflight, USB only, 2026-12-31)

Read by eye on the Sensors tab (σ ≈ peak-to-peak / 6). Motors off: in flight, motor vibrations will dominate.

| Sensor | Reading | σ estimate | Datasheet / remarks |
|---|---|---|---|
| Gyro | about ±0.24 °/s | ~0.08 °/s | ICM-42688-P: 0.0028 °/s/√Hz → ~0.05 °/s at 250 Hz bandwidth; resolution 0.061 °/s at ±2000 °/s. Bias not visible (removed by Betaflight at boot) |
| Accel | 1 g read as 0.25 g on all 6 faces | n/a | display scale ×1/4 (app 2026 vs firmware 4.4.3), sensor consistent. Own driver must check scale with the same 6-face test |
| Baro (Betaflight altitude, filtered) | 0.6-0.7 m peak-to-peak | ~0.1 m | zero reset at every boot; simulation uses 3 Pa ≈ 0.25 m (conservative) |

## Betaflight defaults worth knowing

- Attitude estimator: Mahony-type complementary filter (`imu_dcm_kp`), same family as ours.
- Gyro sampled at ~8 kHz, PID loop at 4 kHz (our loop: 200 Hz).
- Gyro bias recomputed at every boot (`gyro_calib_duration = 125` → 1.25 s, rejected if motion exceeds `gyro_calib_noise_limit`).
- Accelerometer not calibrated (`acc_calibration = 0,0,0,0`).
- Motor protocol DSHOT300, bidirectional DShot off.
