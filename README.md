# Two-Channel RC Servo Mixer (ATtiny45 / ATtiny2313)

Firmware for a two-channel **RC elevon / V-tail servo mixer** targeting both **ATtiny45** (8-pin) and **ATtiny2313** (20-pin) AVR microcontrollers. It is useful for controlling delta-wing or V-tail RC planes with a transmitter that doesn't have a built-in servo mixer.

It reads two standard RC receiver PWM channels (**Elevator / Pitch** and **Aileron / Roll**, 1000–2000 µs at ~50 Hz), computes the mixed control outputs with safe endpoint clamping, and drives two servos using **hardware-timed, zero-jitter** 50 Hz PWM outputs — with no external crystal required.

## Hardware Overview

### Pinout — ATtiny45 (8-pin DIP / SOIC)

| Pin | Port / Alt | Function | Direction | Notes |
| --- | --- | --- | --- | --- |
| 1 | `PB5` (`RESET`) | ISP Reset | Reset | Standard ISP reset pin (internal pull-up enabled) |
| 2 | `PB3` (`PCINT3`) | RC CH1 In | Input | Elevator / Pitch from receiver (no pull-up; 3.3 V / 5 V safe) |
| 3 | `PB4` (`PCINT4`) | RC CH2 In | Input | Aileron / Roll from receiver (no pull-up; 3.3 V / 5 V safe) |
| 4 | `GND` | Ground | Power | Common ground with receiver BEC and servos |
| 5 | `PB0` (`OC0A`) | Servo OUT1 | Output | Mixed output 1 (`elev + ail`), hardware-timed |
| 6 | `PB1` (`OC0B`) | Servo OUT2 | Output | Mixed output 2 (`elev - ail`), hardware-timed |
| 7 | `PB2` | Status LED | Output | Active HIGH; optional LED via 470 Ω–1 kΩ resistor to `GND` |
| 8 | `VCC` | Supply | Power | 5 V from RC receiver BEC (or 4.8 V NiMH); add 100 nF decoupling cap |

### Pinout — ATtiny2313 (20-pin DIP / SOIC)

| Pin | Port / Alt | Function | Direction | Notes |
| --- | --- | --- | --- | --- |
| 1 | `PA2` (`RESET`) | ISP Reset | Reset | Standard ISP reset pin |
| 6 | `PD2` (`INT0`) | RC CH1 In | Input | Elevator / Pitch from receiver (no pull-up; 3.3 V / 5 V safe) |
| 7 | `PD3` (`INT1`) | RC CH2 In | Input | Aileron / Roll from receiver (no pull-up; 3.3 V / 5 V safe) |
| 10 | `GND` | Ground | Power | Common ground with receiver BEC and servos |
| 12 | `PB0` | Status LED | Output | Active HIGH; optional LED via 470 Ω–1 kΩ resistor to `GND` |
| 15 | `PB3` (`OC1A`) | Servo OUT1 | Output | Mixed output 1 (`elev + ail`), 16-bit hardware Timer1 PWM |
| 16 | `PB4` (`OC1B`) | Servo OUT2 | Output | Mixed output 2 (`elev - ail`), 16-bit hardware Timer1 PWM |
| 20 | `VCC` | Supply | Power | 5 V from RC receiver BEC (or 4.8 V NiMH); add 100 nF decoupling cap |
| Other | `PA0..1`, `PB1..2`, `PB5..7`, `PD0..1`, `PD4..6` | Unused | Input | Internal pull-ups enabled |

> **Hardware note:** If operating with only a single input channel connected (e.g. bench testing), add a 10 kΩ–100 kΩ pull-down resistor on the unconnected input pin so it stays cleanly LOW in failsafe.

## How the Algorithm Works

### 1. Mixing Equations

All pulse measurements and mixing calculations are performed directly in **microseconds** (1 µs resolution) with signed 16-bit arithmetic and strict endpoint clamping (`1000–2000 µs`):

1. Valid input pulses (`750–2250 µs`) are clamped to `[1000, 2000] µs`.
2. Deflections from neutral (`1500 µs`) are computed:
   * `elev_delta = clamp(CH1, 1000..2000) - 1500` (`-500 .. +500 µs`)
   * `ail_delta  = clamp(CH2, 1000..2000) - 1500` (`-500 .. +500 µs`)
3. Mixed outputs are computed and clamped to `[1000, 2000] µs`:
   * `OUT1 = clamp(1500 + elev_delta + ail_delta, 1000..2000)`
   * `OUT2 = clamp(1500 + elev_delta - ail_delta, 1000..2000)`

| Stick Command | CH1 (Elev) | CH2 (Ail) | OUT1 | OUT2 |
| --- | --- | --- | --- | --- |
| Neutral | 1500 µs | 1500 µs | 1500 µs | 1500 µs |
| Full UP elevator | 2000 µs | 1500 µs | 2000 µs | 2000 µs |
| Full DOWN elevator | 1000 µs | 1500 µs | 1000 µs | 1000 µs |
| Full RIGHT aileron | 1500 µs | 2000 µs | 2000 µs | 1000 µs |
| Full LEFT aileron | 1500 µs | 1000 µs | 1000 µs | 2000 µs |
| Corner UP + RIGHT | 2000 µs | 2000 µs | 2000 µs *(clamped)* | 1500 µs |
| Corner DOWN + LEFT | 1000 µs | 1000 µs | 1000 µs *(clamped)* | 1500 µs |

### 2. Per-Channel Failsafe & Status LED

Each channel tracks the number of 20 ms frames since its last valid pulse. If a channel receives no valid pulse for `25` frames (`~500 ms`), that channel returns to neutral (`1500 µs`) independently of the other channel.

| LED Pattern | Meaning |
| --- | --- |
| 4 fast flashes (~0.32 s) | Startup / MCU reset (non-blocking; servo outputs active immediately) |
| Solid ON | **Normal lock** — both CH1 and CH2 receiving valid pulses |
| Fast blink (~80 ms ON / ~80 ms OFF) | **Partial signal** — only one channel active (other held at 1500 µs) |
| Slow blink (~0.64 s ON / ~0.64 s OFF) | **Failsafe** — no valid signal on either channel (both outputs at 1500 µs) |

## Building and Uploading

### Prerequisites

* `avr-gcc`, `avr-libc`, `binutils-avr` (`avr-objcopy`, `avr-objdump`, `avr-size`)
* `avrdude`
* `make`
* `gcc` (optional, for the host unit test suite `make test`)
* `libsimavr-dev` (optional, for full ATtiny45 & ATtiny2313 firmware simulation via `make sim` / `make sim-all`)

On Debian/Ubuntu:

```bash
sudo apt install gcc-avr avr-libc binutils-avr avrdude make
# Optional: for simavr firmware simulation
sudo apt install libsimavr-dev
```

### Common Commands

```bash
# Build firmware for both ATtiny45 and ATtiny2313 and display memory usage
make all-mcus

# Build for a specific target MCU (default: attiny45)
make attiny45
make attiny2313
# or equivalently:
make MCU=attiny45
make MCU=attiny2313

# Build and run host unit tests (mixing, clamping, failsafe, LED & timer math)
make test

# Run full simavr simulation suite on both ATtiny45 and ATtiny2313 (all 6 scenarios each)
make sim-all

# Run simavr simulation for a single MCU
make MCU=attiny45 sim
make MCU=attiny2313 sim

# Run a single scenario and export CSV telemetry + GTKWave VCD waveform
make MCU=attiny45 sim SIM_ARGS="--scenario flight_profile --csv build/flight.csv --vcd build/flight.vcd"

# Build and flash firmware (default programmer: usbasp)
make MCU=attiny45 flash
make MCU=attiny2313 flash

# Program MCU fuses (only needed once on a fresh chip)
#   ATtiny45   : LFUSE = 0xe2 (8 MHz int RC, CKDIV8 off), HFUSE = 0xdd (2.7 V BOD)
#   ATtiny2313 : LFUSE = 0xe4 (8 MHz int RC, CKDIV8 off), HFUSE = 0xdb (2.7 V BOD)
make MCU=attiny45 fuses
make MCU=attiny2313 fuses

# Inspect current fuses without modifying them
make MCU=attiny45 read-fuses
make MCU=attiny2313 read-fuses

# Generate source-annotated disassembly (build/<mcu>/servo_mixer.lss)
make MCU=attiny45 disasm
make MCU=attiny2313 disasm

# Remove build artifacts
make clean

# Show all targets and configurable variables
make help
```

### Overridable Variables

```bash
make MCU=attiny2313 PROGRAMMER=usbtiny AVRDUDE_PORT=usb BITCLOCK=100 flash
```

| Variable | ATtiny45 Default | ATtiny2313 Default | Description |
| --- | --- | --- | --- |
| `MCU` | `attiny45` | `attiny2313` | `avr-gcc` target MCU |
| `AVRDUDE_MCU` | `t45` | `t2313` | `avrdude` part ID |
| `F_CPU` | `8000000UL` | `8000000UL` | CPU clock frequency in Hz |
| `LFUSE` | `0xe2` | `0xe4` | Low fuse byte (8 MHz internal RC, `CKDIV8` off) |
| `HFUSE` | `0xdd` | `0xdb` | High fuse byte (2.7 V BOD, `SPIEN` on, `RSTDISBL` off) |
| `PROGRAMMER` | `usbasp` | `usbasp` | `avrdude` programmer type (`-c`) |
| `BITCLOCK` | `200` | `200` | ISP bit clock period in µs (`-B`) |
| `AVRDUDE_PORT` | *(empty)* | *(empty)* | Optional programmer port (`-P`) |

## Simulation (`simavr`)

`sim/sim_mixer.c` executes the exact compiled `build/<mcu>/servo_mixer.elf` on `simavr`'s `attiny45` and `attiny2313` cores at 8 MHz (5.0 V `VCC`), driving virtual 50 Hz RC receiver channels (both staggered PPM and simultaneous 2.4 GHz modes) while measuring hardware output pulse widths, frame periods, jitter, status LED patterns, and watchdog health:

* `startup` — Verifies the 4 non-blocking reset LED flashes while neutral `1500 µs` / 50 Hz servo pulses are immediately active, followed by the slow failsafe blink with no signal.
* `mixing` — Sweeps the full elevon / V-tail stick truth table (neutral, full pitch/roll, all 4 saturated corners, asymmetric mixes, and 1 µs fine steps), verifying exact output pulse widths and solid ON lock LED.
* `simultaneous` — Drives CH1 and CH2 with simultaneous rising edges (2.4 GHz receiver) and an asynchronous `20,317 µs` phase-walking frame rate to verify low-jitter hardware output timing under overlapping interrupts.
* `glitch_rejection` — Injects short (`200 µs`) and long (`5000 µs`) invalid glitches, extended EPA trim (`850` / `2150 µs` clamped to `1000` / `2000 µs`), and a stuck-HIGH fault (> 600 ms) triggering per-channel failsafe.
* `failsafe` — Verifies full lock (solid LED) → CH2 loss (fast blink after ~500 ms, CH2 neutral while CH1 remains active) → both lost (slow blink, both centered at `1500 µs`) → clean immediate recovery.
* `flight_profile` — Runs a dynamic RC flight maneuver sequence (takeoff climb, banked right turn, brief 200 ms RF fade that holds without false failsafe, banked left dive, and landing flare) suited for CSV and GTKWave VCD inspection.

### Example Invocations

```bash
# Run all 6 automated verification scenarios on both ATtiny45 and ATtiny2313
make sim-all

# Run all scenarios on a single MCU
make MCU=attiny45 sim
make MCU=attiny2313 sim

# List available scenarios and CLI options
make sim SIM_ARGS="--list"
make sim SIM_ARGS="--help"

# Run a single scenario and export CSV telemetry + GTKWave VCD waveform
make MCU=attiny45 sim SIM_ARGS="--scenario flight_profile --csv build/attiny45_flight.csv --vcd build/attiny45_flight.vcd"
make MCU=attiny2313 sim SIM_ARGS="--scenario flight_profile --csv build/attiny2313_flight.csv --vcd build/attiny2313_flight.vcd"
```

