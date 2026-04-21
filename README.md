# moto — ESP32-C6 motorcycle data logger

Records GPS (u-blox NEO-M8N), IMU (BNO085) and env (BME280) to a raw microSD card. Playback + visualization via a Streamlit dashboard.

## Hardware

- ESP32-C6 DevKitC-1
- microSD on SPI2: MISO=GPIO3, MOSI=GPIO1, SCLK=GPIO2, CS=GPIO19
- I²C bus for BNO085 + BME280: SDA=GPIO0, SCL=GPIO20
- NEO-M8N on UART1: RX=GPIO6, TX=GPIO7
- Onboard WS2812 on GPIO8 (fix-searching indicator — red while waiting for GPS fix)

## Prerequisites

- Rust stable (`rust-toolchain.toml` pins target `riscv32imac-unknown-none-elf` + `rust-src`)
- [`probe-rs`](https://probe.rs/) for flashing/log streaming:
  ```
  cargo install probe-rs-tools --locked
  ```
- Sibling crates expected at `../sd` and `../bno080` (see `Cargo.toml` path deps)
- Python + [uv](https://docs.astral.sh/uv/) for the dashboard

## Binaries

Three `[[bin]]` targets in `src/bin/`:

| bin     | what it does                                                                 |
|---------|------------------------------------------------------------------------------|
| `moto`  | Main logger. Waits for GPS fix, then spawns GPS/IMU/env record tasks.        |
| `erase` | Zeroes block 0 of the SD card. Forces the filesystem to re-init on next run. |
| `read`  | Reads all records from the card and prints CSV-style defmt logs over RTT.   |

Flash + stream logs (via `cargo run` thanks to the `probe-rs run` runner):

```
cargo run --release --bin moto
cargo run --release --bin erase
cargo run --release --bin read
```

## Typical workflow

1. `cargo run --release --bin erase` — wipe any previous header.
2. `cargo run --release --bin moto` — outdoors, clear sky view; the onboard LED is red until first fix, then off and recording starts.
3. Power-cycle when done.
4. `cargo run --release --bin read 2>&1 | tee out.log` — dump to a file.
5. Open the dashboard, upload `out.log`.

## SD card notes

The filesystem uses three ring buffers (GPS / IMU / env), sized proportionally to each sensor's write rate. Partitioning happens on first use (header written to block 0). Re-running `erase` lets you change capacity or reset layout.

**Heads up**: the project currently caps usable blocks to 8,000,000 in `src/fs.rs` because the author's microSD turned out to be counterfeit (claims 16 GB, actually ~4 GB). Raise or remove `REAL_CAPACITY_CAP` when using a real card.

## Dashboard

```
cd dashboard
uv sync
uv run streamlit run app.py
```

Upload a log file produced by the `read` binary. You get:

- Session picker (splits on > 5 min gaps)
- Route map (when fixes are available)
- Speed / altitude / satellites / PDOP plots
- BME280 env plots
- BNO085 IMU plots (gyro / accel / quaternion)

X-axes are UTC datetime, reconstructed from GPS time + MCU elapsed-time.
