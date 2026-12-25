# Maglev Controller — Development Snapshot

**Status: incomplete control skeleton. This supplied snapshot is not build-ready and has not demonstrated closed-loop levitation.** It preserves an early development state rather than a working controller release.

The code combines four-coil current monitoring, thermal-state logic, PWM commands, and a Serial CLI. It contains INA219 monitor-mode code alongside a later INA240 analog-current sampling path. The fast interrupt handler is a placeholder; Hall position feedback and an outer levitation controller are not implemented in this file.

## Intended hardware and dependencies

- A Teensy-style Arduino environment is suggested by `IntervalTimer`, `analogWriteFrequency`, and `analogWriteResolution`; the exact MCU/board remains unconfirmed.
- Adafruit INA219, Adafruit ADS1X15, Wire, and board-provided IntervalTimer support.
- Four coil-driver channels, four current-sense inputs/modules, and an ADS1115. The actual board revision and complete wiring are not provided.

| Connection | Sketch assignment |
| --- | --- |
| North coil H / L | 23 / 19 |
| Southwest coil H / L | 22 / 18 |
| Southeast coil H / L | 21 / 17 |
| Center coil H / L | 20 / 16 |
| Driver enable / fault | 2 / 3 |
| INA240 analog inputs | A0 / A1 / A2 / A3 |
| INA219 object addresses | 0x40 / 0x41 / 0x44 / 0x45 |
| ADS1115 object | Default address; board wiring unconfirmed |

## Unresolved items visible in the supplied source

- Thermistor constants `R1`, `c1`, `c2`, and `c3` are referenced but never defined. The snapshot cannot compile as supplied without resolving them and other board/library compatibility issues.
- INA219 initialization calls and library compatibility need review against the selected dependency versions.
- The timer callback performs blocking I2C reads and may print Serial messages; interrupt scheduling and bus access need review.
- The main loop samples INA240 inputs while the monitor timer also writes the shared current measurements from INA219 modules. A single coherent sensing/control path has not been selected.
- FAST mode stops the monitor timer, but its replacement handler is empty and is not started. Main-loop output updates continue independently of the mode selection.
- Output-command updates are not gated on a latched enable/fault state. The existing disable and fault code is not evidence of a validated protective interlock.
- A single ADS1115 channel map is proposed for four thermistors and three Hall inputs without implemented multiplexing or separate-device selection. Hall sampling is not implemented.
- Thermistor calibration, divider reference, gain selection, and invalid-reading handling are unfinished.
- Configured bus voltage, shunt values, gains, thermal thresholds, and current/duty limits are development assumptions, not verified operating ratings.

This repository documents the prototype software state. Resolve and validate the controller architecture on the actual hardware before using it to energize coils.

## Open the sketch

Open `Maglev_V1.ino` in Arduino IDE. If prompted, allow the IDE to move it into a matching `Maglev_V1/` sketch folder. Select the actual connected board and port, install the listed libraries, and verify the GPIO map and attached electronics before uploading.

The `.ino` file is preserved byte-for-byte from David John's supplied sketch. It has been read and statically reviewed for this repository, but this snapshot has not been compiled or hardware-tested during repository preparation. Exact board and dependency versions are not pinned because they were not supplied.

## Project resources

- [CAD in Onshape](https://cad.onshape.com/documents/30d7663503414045566802a2/w/00ac12248827283e32ca0448/e/639414d3a2fdf705735379eb)
- [Engineering portfolio repository](https://github.com/ReallyBigShoe/engineering-portfolio)

## License

No license has been selected for this snapshot. Public visibility does not itself grant a reuse license.
