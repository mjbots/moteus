# Changelog

This file tracks notable changes per shipped component. Each component is
released independently; see [RELEASING.md](RELEASING.md) for the process.

The format is loosely based on [Keep a Changelog](https://keepachangelog.com/).

Entries are added under a component's `### Unreleased` heading by the
change that introduces them; cutting a release only renames that
heading to the version and date.

## firmware

### Unreleased

- Stop re-running the DRV8353 current sense amplifier auto calibration at each enable (moteus-r4.8 and later, moteus-n1, moteus-x1, moteus-r5).  On some units it left a step in one phase's current reading at zero current, which degraded low current control, most visibly on the moteus-n1 since firmware 1.1.0.
- Added jerk limiting for internally generated trajectories.  When a jerk limit is set, acceleration changes no faster than that rate, resulting in S curve velocity profiles for both position and velocity moves.
 - `servo.default_jerk_limit` sets the default, which is unset (`nan`) out of the box so existing behavior is unchanged.
 - Register 0x02f or the `j` option of the diagnostic protocol `d pos` command override it for a single command.
- Position mode accepts a commanded acceleration, register 0x02e or the `x` option of `d pos`.  The commanded velocity changes at that rate until it reaches the velocity limit, so that the commanded trajectory is a parabola.  With a jerk limit set, the trajectory which is generated joins it with matching acceleration, so that successive commands can be chained without the acceleration returning to zero in between.

### 1.2.1 - 2026-12-04

- Fix register and diagnostic stream replies being dropped or truncated when they would start in the last 22 bytes of a 64 byte CAN-FD frame (#124)

### 1.2.0 - 2026-11-09

- Add a FET junction temperature estimator (`fet_model` telemetry).
 - Derating and the over-temperature fault now apply to the estimated junction temperature via `servo.fet_junction_fault_temperature` and `servo.fet_junction_temperature_margin`, in addition to the board thermistor, and report the new limit code 106 and fault code 51 when it is in effect.
 - A motor over-temperature fault now reports the new fault code 52 instead of 38.
 - After power up, the junction estimate starts at the beginning of its derating band and takes about a minute to settle, so less current is available for short pulses until then.  Setting `servo.fet_junction_hot_start` to false starts the estimate at the board thermistor instead.
- Support pull-up pin modes for I2C configured pins, this is mostly useful for the moteus-c1 aux1 pins, as they have no software configurable I2C pullup resistors
- Reduce firmware flash image size through improved serialization (mjlib upgrade)
- Support the moteus-r5

### 1.1.2 - 2026-08-04

- Change the default gate drive strength for moteus-n1 to the values which it was qualified at.  When the moteus-c1 was introduced, the moteus-n1 was accidentally set to more aggressive gate drive strength values.  This could result in increased gate drive failure rates with poor phase wire soldering or input voltages above 36V.
- Improve hall effect performance
  - Reduce velocity ripple by not starting the velocity decay process until *after* the expected transition
  - Improve velocity estimation when hall rising and falling times are mismatched
- Fix AksIM-2 wrapping on startup
- CUI AMT21: Actually operate the RS485 bus in half-duplex mode.  Previously, transmit was always asserted, which would occasionally sometimes work, but resulted in two masters on the bus at the same time.
- Improve I2C aux port robustness
  - Reset peripherals that are unresponsive
  - Enable the STM32 analog filter
  - Disable the STM32 own address matching feature
- Fix the location of the default UART port for moteus-c1 and moteus-n1.  The location of the UART port by default for all controllers now matches the documentation:
  - moteus-r4: AUX2/ABS
  - moteus-n1: AUX1
  - moteus-c1: AUX2
  - moteus-x1: AUX1

### 1.1.1 - 2026-08-04

Erroneous release with no changelog

### 1.1.0 - 2026-08-04

Erroneous release with no changelog

### 1.0.0 - 2026-05-28

#### Firmware improvements

- Use a CSA gain based kCurrentSampleTime - this reduces the effective modulation depth in all configurations, more with the default CSA gain, but is actually correct and does not result in spurious current sense noise at high duty cycles no matter what CSA gain is configured
- Actually count errors if hall sensors flip more than one bit at a time
- Fix the used bitrate for I2C2, which affects I2C on aux2.  Previously, actual operation was at half the configured bitrate.
- When targetting a near-zero speed with an acceleration limit, in some cases we could oscillate.  Fix this to reach the target without oscillation.
- Force a hall sensor update on boot, if we otherwise got unlucky, a hall configuration could report no encoder configured
- For hall sensors, if our "slow velocity" heuristic coasts to the end of a sector, but then no more hall updates arrive, gradually recenter back to the center of the sector

#### Other firmware behavior changes

- Fix various undefined behaviors and assertions in the firmware that could be triggered by misconfiguration.

#### Utilities and examples

- `utils/measure_ma732_bct.py` is more likely to work if Y axis trimming is required.
- `utils/measure_inertia.py` has improved accuracy
- Various compensation scripts could fail if encoder values were unfortunately situated relative to the pi/-pi boundary
- `utils/plot_highrate.py` accepts hex / oct / bin literals for --emit-debug
- `lib/python/examples/ruckig_multiservo.py` both works properly on Windows and reports the mode and fault for each device

#### Release engineering

- First semver release, ABI bumped to 0x010000 (1.0.0), although no functional ABI changes were made.
- Implement a ubsan build, verify it in CI.
- Support building on Ubuntu 26.04

## python

### Unreleased

- `PythonCanDevice` now requests 1Mbps/5Mbps CAN-FD from every python-can interface, including third party plugins, not just `pcan`.  The 0.666 sample point is additionally requested from `kvaser`, `vector`, `nixnet`, `cansub`, and `candle`.  Any bitrate or bit timing option given explicitly or in a python-can configuration file takes precedence.
- Added the `jerk_limit` argument to `make_position`, `set_position`, and `move_to`.
- Added the `acceleration` argument to `make_position` and `set_position`.
- `lib/python/examples/ruckig_multiservo.py` commands the acceleration of the trajectory along with its position and velocity, and gives each servo jerk, acceleration, and velocity limits.  `--no-acceleration` restores the previous behavior for older firmware.
- Fix "TypeError: exceptions must derive from BaseException" when using the default transport from more than one event loop, for instance by calling asyncio.run() more than once.  A new default transport is now created once the event loop of the previous one has finished.
- The minimum supported python version is now 3.9 (moteus and moteus_gui).  Earlier versions could already not satisfy the scipy dependency (3.7), or had no working moteus_pi3hat package (3.8).
- `parse_registers` and `scale_register` now scale integer values of the phase PWM, phase voltage, voltage FOC, DQ voltage, commanded current, fixed current override, and set output registers, instead of returning raw counts.
- **Changed units:** `parse_registers` and `scale_register` now report the voltage FOC theta and theta rate registers (0x018 and 0x01e) in radians and radians/s for all resolutions, matching the arguments of `make_vfoc`.  F32 values were previously divided by pi, so they are now larger by a factor of pi.
- Fix `Controller.query` and `Controller.make_query` reading an arbitrary controller on the bus when the controller is addressed by UUID.

### 1.1.3 - 2026-11-07

- moteus_tool now reports hall effect performance in the calibration report
- moteus.Stream uses adaptive polling delays to reduce latency

### 1.1.2 - 2026-08-04

- Improve hall effect calibration
  - Fine calibration of hall transition point within the electrical cycle
  - Sweep through 3 electrical cycles in forward and reverse direction
  - If a hall sensor transition happens to be right on a sample point and oscillates, do something reasonable
- Support firmware ABI 1.1.0

### 1.1.1 - 2026-08-04

Unreleased version

### 1.1.0 - 2026-08-04

Erroneous release with no changelog

### 1.0.0 - 2026-05-28

#### Improvements

- `moteus_tool --calibrate` for controllers configured for hall commutation now calibrate a fine position for each hall transition, which improves performance and consistency for hall based configurations

#### Fixes

- `moteus.move_to` now respects the `velocity_limit` argument across all devices
- `moteus.move_to` works properly when exiting the stopped state
- Don't inject `await` when it isn't needed, rending some python mode definitions possible that previously would have triggered syntax errors
- Fix the order of D and Q axes for current mode requests

## cpp

### Unreleased

- Added `jerk_limit` and `acceleration` to `PositionMode::Command` and `PositionMode::Format`.
- Fixed the scaling of the PWM input duty cycle and set output registers when parsed through `GenericQuery` or `Query::Result::extra`.  Previously they were treated as integers, which also truncated floating point values.
- **Changed units:** the voltage FOC theta and theta rate registers (0x018 and 0x01e), when parsed through `GenericQuery` or `Query::Result::extra`, are now reported in radians and radians/s for all resolutions, matching `VFOCMode::Command`.  Floating point values were previously divided by pi, so theta is now larger by a factor of pi.  Integer theta values were already in radians.  Theta rate was previously treated as an integer, which also truncated floating point values.

### 1.0.0 - 2026-05-28

* First semver based release.

## rust

The `moteus`, `moteus-protocol`, and `moteus-derive` crates share one
version and are released together.

### Unreleased

- Added jerk limiting: `PositionCommand::jerk_limit`, the
  `CommandJerkLimit` register (0x02f), and `jerk_limit` for `move_to`
  options and setpoints.
- Added `PositionCommand::acceleration` and the `CommandAcceleration`
  register (0x02e).
- Fixed the scaling of integer values in `QueryResult::extra` for the
  analog input, PWM output, set output, and stay-within torque and gain
  scale registers.  Previously they were returned as raw counts.
- **Changed units:** the voltage FOC theta and theta rate registers
  (0x018 and 0x01e) in `QueryResult::extra` are now reported in radians
  and radians/s for all resolutions, matching `VFOCCommand`.  Float
  values were previously divided by pi, so they are now larger by a
  factor of pi.

### 0.5.5 - 2026-09-04

- Integer transport arguments accept negative values, so
  `--pi3hat-cpu -1` works as a bare argument (previously only
  `--pi3hat-cpu=-1` or `none` did).

### 0.5.4 - 2026-09-04

#### Improvements

- The examples accept transport-specific arguments and report those in
  help messages.
- New `transport::args::parse_with_transport_args::<T>()`: parses a
  clap derive struct together with every registered transport
  argument.
- The `bandwidth_test` example uses the synchronous transport.
- docs.rs renders the feature-gated API (async transports, clap
  helpers).
- The bazel crate specifications are exported from
  `lib/rust/crates.bzl` for downstream workspaces.

#### Fixes

- The crates build on their declared MSRV of 1.75 again (0.5.3 used
  `Option::is_none_or`, which needs 1.82). CI now checks the MSRV.
- `TransportOptions::from_arg_matches()` no longer panics when the
  command defines only a subset of the transport arguments.

#### Behavior changes

- `dispatch_frame` never delivers replies to requests that do not
  expect one.
- `create_transports` / `create_async_transports` actually report
  failure error messages to callers.

### 0.5.3 - 2026-06-17

- The example bodies are exposed as a library via the `examples`
  feature, so downstream binaries can reuse them with other
  transports.
- `ArgSpec::new()` lets external transport factories declare
  command-line arguments.

### 0.5.2 - 2026-06-17

- Re-release; no library changes.

### 0.5.1 - 2026-06-17

- Support out-of-crate transports: parent-only transport devices and
  `known_can_ids` routing hints.
- Support moteus connected directly over TTL-level UART.
- Examples moved into the crate.
