# Gait Recorder (STM32F103RB: 4 × MPU + ADXL345 + SD)

Firmware for the **Nucleo-F103RB** development board (`STM32F103RB`, Cortex-M3, 72 MHz, 128 KB Flash, 20 KB RAM) paired with a PC analysis utility. The system synchronously records the motion of four lower-limb segments together with high-rate waist acceleration for subsequent gait asymmetry analysis.

* **4 × IMU (3 × MPU-6500 + 1 × MPU-6050)** on two I²C buses (400 kHz, DMA transfers) — the on-chip DMP ([InvenSense MotionDriver 6.12](https://github.com/modm-io/Invensense-eMD)) outputs 6-axis quaternions (`Q30`), raw accelerometer data (`±2 g`), and calibrated gyroscope data (`±2000 °/s`) at **200 Hz**.
* **1 × ADXL345** mounted on the waist over SPI1 (4.5 MHz) — **3200 Hz**, `FULL_RES ±16 g`, hardware FIFO (`stream` mode, watermark 16), and `EXTI1` interrupt.
* **microSD logging** (SPI2, FatFs, FAT32) in a self-describing binary **v3** format with per-block **CRC-16/CCITT-FALSE** (~48 KB/s, ~175 MB/hour, `f_sync` once per second).
* **Debug console** over `USART2` (ST-LINK VCP, **921,600 baud**, UTF-8, non-blocking ring-buffer TX).
* **PC utility** [`tools/gait_check.py`](tools/gait_check.py) — validates `.bin` recordings and exports data to CSV (Python 3 standard library only).

---

## Table of Contents

1. [Repository Structure](#repository-structure)
2. [Wiring Diagram](#wiring-diagram)
3. [Key Engineering Decisions](#key-engineering-decisions)
4. [Controls and Serial Console](#controls-and-serial-console)
5. [Data Format and CSV Export](#data-format-and-csv-export)
6. [Known Limitations and Notes](#known-limitations-and-notes)
7. [Documentation and Datasheets](#documentation-and-datasheets)

---

## Repository Structure

```text
.
├── README.md                        # Project overview, wiring, controls, and usage guide
├── .gitignore                       # Ignores build artifacts, IDE cache, and exported data
├── 4mpu_1adxl/                      # STM32CubeIDE / CubeMX firmware project
│   ├── Core/
│   │   ├── Inc/                     # Header files (app_config.h, sensor_config.h, etc.)
│   │   ├── Src/                     # Firmware source files
│   │   └── Startup/                 # Vector table and Reset_Handler
│   ├── Drivers/                     # STM32F1xx HAL and CMSIS
│   ├── FATFS/                       # FatFs integration and user_diskio (SPI2 → SD)
│   ├── Middlewares/                 # FatFs library
│   ├── ThirdParty/eMD/              # InvenSense MotionDriver 6.12
│   ├── 4mpu_1adxl.ioc               # STM32CubeMX configuration
│   ├── Makefile.cli                 # Standalone CLI build without CubeIDE
│   └── STM32F103RBTX_FLASH.ld       # Linker script
├── tools/
│   └── gait_check.py                # .bin file validator (v1/v2/v3) and CSV exporter
└── docs/
    ├── FORMAT.md                    # Detailed binary v3 and CSV format specification
    └── datasheets/                  # Official sensor datasheets (PDF)
```

---

## Wiring Diagram

### Sensors and SD Card Module

| Sensor / Module | Module Pin | STM32 (Nucleo-F103RB) | Notes / Body Segment |
|---|---|---|---|
| **MPU0 & MPU1 (I2C1)** | `VCC` | `+3V3` | Left thigh (segment 0), left shank (segment 1) |
| | `GND` | `GND` | |
| | `SCL` | `PB6` (`I2C1_SCL`) | 400 kHz |
| | `SDA` | `PB7` (`I2C1_SDA`) | 400 kHz |
| **MPU0** | `AD0` | `GND` | Address `0x68` (MPU-6500) |
| **MPU1** | `AD0` | `+3V3` | Address `0x69` (MPU-6500) |
| **MPU2 & MPU3 (I2C2)** | `VCC` | `+3V3` | Right thigh (segment 2), right shank (segment 3) |
| | `GND` | `GND` | |
| | `SCL` | `PB10` (`I2C2_SCL`) | 400 kHz |
| | `SDA` | `PB11` (`I2C2_SDA`) | 400 kHz |
| **MPU2** | `AD0` | `GND` | Address `0x68` (MPU-6050) |
| **MPU3** | `AD0` | `+3V3` | Address `0x69` (MPU-6500) |
| **MPU0–3** | `INT`, `XDA`, `XCL` | not connected | |
| **ADXL345 (SPI1)** | `VCC` | `+3V3` | Waist (HW-860 module; **do not apply 5 V!**) |
| | `GND` | `GND` | |
| | `CS` | `PA4` | GPIO Output (initial level High) |
| | `SCL` (`SCLK`) | `PA5` (`SPI1_SCK`) | Shared with Nucleo `LD2` (blinking does not affect operation) |
| | `SDA` (`SDI` / `MOSI`) | `PA7` (`SPI1_MOSI`) | |
| | `SDO` (`MISO`) | `PA6` (`SPI1_MISO`) | |
| | `INT1` | `PB1` (`EXTI1`) | Rising-edge external interrupt |
| | `INT2` | not connected | |
| **SD Module (SPI2)** | `VCC` | `+3V3` or `5V` | Depending on whether the module has an onboard regulator |
| | `GND` | `GND` | |
| | `CS` | `PB12` | GPIO Output |
| | `SCK` | `PB13` (`SPI2_SCK`) | ≤ 400 kHz during init, then 9 MHz |
| | `MISO` | `PB14` (`SPI2_MISO`) | |
| | `MOSI` | `PB15` (`SPI2_MOSI`) | |

---

## Key Engineering Decisions

* **Parallel I²C polling via DMA (`i2c_bus.c`, `mpu_acq.c`).** In a worst-case tick, reading two sensors on one bus takes ~2.9 ms; sequential blocking reads would exceed the 5 ms tick period and stall ADXL interrupts. DMA allows both buses to run in parallel, generates `NACK`/`STOP` in hardware (via the `LAST` bit), and keeps CPU load around 2–5%. Because DMA1 channels on STM32F103 are fixed (I2C2 shares ch4/5 with SPI2; I2C1 shares ch6/7 with USART2), DMA is dedicated exclusively to I²C while SD writes run by polling in the main loop and UART uses `TXE` interrupts.
* **I²C fault tolerance and STM32F1 errata workarounds.** `i2c_bus.c` filters spurious `BERR` flags (STM32F10xx errata *"Spurious bus error detection in master mode"*), releases wedged DMA channels after `SWRST`, enforces DWT-based transaction timeouts, and performs bus recovery (up to 9 SCL pulses, rate-limited to 3/s). A failed MPU does not halt recording of the remaining sensors and is automatically retried every 200 ms. FIFO resets use a two-phase non-blocking 50 ms wait timed by ticks (no `HAL_Delay` inside ISRs).
* **Two IMU chip families in one build.** MotionDriver 6.12 selects its register map at compile time (`#define MPU6050` / `MPU6500`). To keep `ThirdParty/eMD` unmodified, the driver is compiled twice via thin wrappers (`emd_6050*.c`, `emd_6500*.c`) with symbol-renaming headers (`emd_rename_*.h`), and each sensor's chip type is detected automatically from `WHO_AM_I` (`0x70` / `0x68`).
* **Lock-free buffering (`spsc.c`).** Two independent single-producer/single-consumer ring queues (`qm` — 6,651 B / 50 M-frames; `qa` — 5,400 B) with `__DMB()` memory barriers and zero-copy handoff straight into `f_write`. Buffer capacity absorbs SD card write latencies up to ~250 ms.
* **ADXL stream watchdog (`adxl_watchdog`).** If a rising edge on `INT1` is missed while the line stays high, `EXTI1` is re-triggered in software via `EXTI->SWIER` so the ADXL stream never stalls permanently.

---

## Controls and Serial Console

Connect to the ST-LINK Virtual COM Port using **921,600 baud, 8N1, UTF-8**.

### Console Commands and Buttons

| Command / Button | Action |
|---|---|
| `h` | Print command help |
| `s` | Full status: state, ticks, drops, packet/reset/error counters per MPU and I²C bus, ADXL stats, queue usage, stack headroom |
| `m` | 10 s MPU test: records `MYYMMDD_HHMMSS.bin`, prints quaternions once per second and measured packet rates |
| `a` | 10 s ADXL345 test: records `AYYMMDD_HHMMSS.bin` and reports measured sampling rate |
| `x` | SD card test (writes 1 MiB, measures throughput, reads back and verifies, deletes temporary file) |
| `r` | Re-identify all sensors and the SD card |
| `t YYMMDDHHMMSS` | Set the hardware RTC (used for filenames and file header timestamps) |
| **`B1`** (`PC13`) | Start / stop `MPU + ADXL` recording (`YYMMDD_HHMMSS.bin`); during `m`/`a` tests — stop early |
| **Marker button** (`PC8`) | During recording, injects event `1` (trial start) or `2` (trial end) into the next `M` frame |

> UART command reception is paused while recording is active; two status lines are printed once per second (MPU packets/s, empty ticks, FIFO resets, ADXL rate, queue fill levels, dropped frames, and worst-case SD latency). On power-up, sensors are only identified — polling begins when recording or a test is started.

### LED Indicators

* **Green (`PC0`) solid** — system ready to record (`READY`).
* **Green (`PC0`) blinking at 1 Hz** — recording in progress (`RECORD`).
* **Red (`PC1`) solid** — sensor fault, SD card error, or low battery (`FAULT`).

---

## Data Format and CSV Export

The complete specification of the file header (`GAIT`, 512 B), `M` frame (`AA 57`, 133 B), `A` frame (`AA 56`, `12 + 6n` B), end block (`ENDF`, 128 B), and exported CSV columns is documented separately in **[`docs/FORMAT.md`](docs/FORMAT.md)**.

### Validation and Export (`tools/gait_check.py`)

Requires Python 3 only (no third-party dependencies):

```bash
# Validate file integrity (CRCs, tick/seq gaps, sample rates, ENDF cross-check)
# Exit code: 0 — file intact, 1 — issues detected
python3 tools/gait_check.py 261206_101500.bin

# Validate + export CSV files (mpu.csv, mpu_wide.csv, adxl.csv)
python3 tools/gait_check.py 261206_101500.bin --csv out_dir

# Also compute quaternions relative to the N-pose (first valid sample)
python3 tools/gait_check.py 261206_101500.bin --csv out_dir --relative
```

### Notes for Data Analysis

* When `valid = 0`, no measurement was received from that sensor — the binary frame stores zeros, while CSV output leaves those cells **empty** (do not treat them as zero readings).
* All measurements are logged **in each sensor's native axes**; mounting matrices are stored in the file header without being applied to the data.
* `time_us` in frame `M` is the 200 Hz tick timestamp; the DMP packet itself was produced within the preceding tick window (`0…5 ms` earlier).
* ADXL345 sample timestamps are reconstructed via linear regression over `t_irq` across contiguous segments. `time_s` in both `mpu*.csv` and `adxl.csv` shares the same reference origin (the first `M` frame).
* DMP quaternions are 6-axis (no magnetometer) and experience yaw drift — capturing a reference N-pose at both the beginning and end of each session is recommended.

---

## Known Limitations and Notes

* **Mixed MPU-6500 and MPU-6050 sensor set:** in MotionDriver 6.12, `mpu_init()` for the MPU-6500 configures `ACCEL_CONFIG_2` with the accelerometer low-pass filter disabled (~1.1 kHz bandwidth vs. 44 Hz on the MPU-6050), and filter group delays differ by 1–4 ms. The file header currently records a uniform `lpf_hz = 42` for all sensors. Keep this systematic difference in mind when comparing left-thigh (6500) vs. right-thigh (6050) symmetry; standardizing all four IMUs on MPU-6500 is recommended.
* **Noise on the long `I2C1` bus:** long leads and parallel module pull-ups can cause periodic FIFO resets on `MPU0/1`. Hardware improvements include twisted pairs with `GND`, shielding, 2.2 kΩ pull-ups near the MCU, or I²C bus buffers (`P82B715` / `PCA9615`).
* **MPU accelerometer range (`±2 g`):** vigorous walking or heel strikes on the shank can exceed 2 g and saturate. The range is configurable via `MPU_ACCEL_FSR_G` in `app_config.h` — the updated scale is automatically written to the v3 header and respected by `gait_check.py`.
* **RAM utilization:** STM32F103RB RAM (20 KB) is ~99% allocated including the 2 KB minimum stack; actual stack headroom is monitored via stack painting (`s` console command).

---

## Documentation and Datasheets

* [Binary Format v3 & CSV Specification](docs/FORMAT.md)
* [InvenSense MotionDriver 6.12 (eMD / DMP)](https://github.com/modm-io/Invensense-eMD)
* [ADXL345 Datasheet (Rev. G)](docs/datasheets/ADXL345_RevG.pdf)
* [MPU-6000 / MPU-6050 Product Specification (PS-MPU-6000A-00, Rev. 3.1)](docs/datasheets/PS-MPU-6000A-00.pdf)
* [MPU-6500 Product Specification (PS-MPU-6500A-01, Rev. 1.1)](docs/datasheets/PS-MPU-6500A-01.pdf)
* [MPU-6500 Register Map and Descriptions (RM-MPU-6500A-00, Rev. 2.1)](docs/datasheets/RM-MPU-6500A-00.pdf)
