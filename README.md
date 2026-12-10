# MARV V2 firmware

Quadcopter flight-controller firmware for the MARV V2 board (RP2350B), written in Rust with embassy. It runs on both cores: core 1
is the flight core (two IMUs, estimator, controllers, motor output, all from SRAM) and core 0 does the I/O (USB and radio MAVLink,
receiver, slow sensors, SD log, settings, health). Hardware-free logic lives in three workspace crates so it can be tested on the
host and reused by the simulator.

<p align="center">
  <a href="docs/media/position-hold-flight.mp4"><img src="docs/media/position-hold-flight.gif" width="300" alt="MARV V2 flying outdoors in position hold"></a>
  <img src="docs/media/vehicle.jpg" width="300" alt="The MARV V2 quadcopter">
</p>
<p align="center"><em>Left: MARV V2 holding position outdoors on this firmware (click for the video). Right: the vehicle.</em></p>

## MARV project

| Repository | Role |
|---|---|
| **MARV-FC** (this repo) | Flight-controller firmware and its three crates (`fw-core`, `fw-flight`, `fw-settings`) |
| [MARV-GCS](https://github.com/Lmx154/MARV-GCS) | Ground station (`marv-gcs`) and command line (`marv-cli`) |
| [MARV-sim](https://github.com/Lmx154/MARV-sim) | Simulator that runs this repo's flight code |
| Sensors | [icm45686](https://github.com/Lmx154/icm45686-rs) · [lsm6dsk320x](https://github.com/Lmx154/lsm6dsk320x-rs) · [bmp581](https://github.com/Lmx154/bmp581-rs) · [bmm350](https://github.com/Lmx154/bmm350-rs) · [sam-m10q](https://github.com/Lmx154/sam-m10q) · [adc-battery](https://github.com/Lmx154/adc-battery) |
| Board I/O | [pio-sdmmc](https://github.com/Lmx154/pio-sdmmc-rs) · [qmi-psram](https://github.com/Lmx154/qmi-psram-rs) · [ws2812c](https://github.com/Lmx154/ws2812c-rs) · [usb-cdc](https://github.com/Lmx154/usb-cdc) · [pio-uart](https://github.com/Lmx154/pio-uart) |
| Motors and links | [dshot](https://github.com/Lmx154/dshot-rs) · [esc-passthrough](https://github.com/Lmx154/esc-passthrough) · [rc-port](https://github.com/Lmx154/rc-port) · [crsf-codec](https://github.com/Lmx154/crsf-codec) · [mavlink-device](https://github.com/Lmx154/mavlink-device) · [marv-dialect](https://github.com/Lmx154/marv-dialect) |

The drivers the firmware uses are pinned by commit in `Cargo.toml`.

## Check

```
tools/check.sh fast
tools/check.sh --negative
tools/check.sh --help
git config core.hooksPath tools/hooks
```

`fast` takes about 15 s and runs no test, builds no ELF and applies no gate. `--negative` is the whole check, the HIL
build included, and takes about 3 minutes 10 s (both measured 2026-12-09 on 16 cores with a warm build folder).

## Licence

MIT, see `LICENSE`.
