// Copyright 2026 mjbots Robotic Systems, LLC.  info@mjbots.com
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Query types for reading telemetry from moteus controllers.
//!
//! Queries request register values from the controller and parse the response.

use crate::frame::CanFdFrame;
use crate::mode::{HomeState, Mode};
use crate::multiplex::{parse_frame, Subframe, Value, WriteCanData, WriteCombiner};
use crate::register::Register;
use crate::resolution::Resolution;
use crate::scaling;

/// Maximum number of extra (custom) registers that can be queried.
pub const MAX_EXTRA: usize = 16;

/// Format configuration for queries.
///
/// Specifies which registers to query and at what resolution.
/// Setting a field to `Resolution::Ignore` means that register will not be queried.
///
/// # Examples
///
/// ```
/// use moteus_protocol::Resolution;
/// use moteus_protocol::query::QueryFormat;
///
/// // Default format queries position, velocity, torque, and q_current
/// let default = QueryFormat::default();
///
/// // Comprehensive format includes all standard registers
/// let full = QueryFormat::comprehensive();
///
/// // Or customize individual registers
/// let mut custom = QueryFormat::default();
/// custom.abs_position = Resolution::Float;
/// custom.voltage = Resolution::Int16;
/// ```
#[non_exhaustive]
#[derive(Debug, Clone)]
pub struct QueryFormat {
    pub mode: Resolution,
    pub position: Resolution,
    pub velocity: Resolution,
    pub torque: Resolution,
    pub q_current: Resolution,
    pub d_current: Resolution,
    pub abs_position: Resolution,
    pub power: Resolution,
    pub motor_temperature: Resolution,
    pub trajectory_complete: Resolution,
    pub home_state: Resolution,
    pub voltage: Resolution,
    pub temperature: Resolution,
    pub fault: Resolution,

    pub aux1_gpio: Resolution,
    pub aux2_gpio: Resolution,

    pub aux1_pwm_input_period_us: Resolution,
    pub aux1_pwm_input_duty_cycle: Resolution,
    pub aux2_pwm_input_period_us: Resolution,
    pub aux2_pwm_input_duty_cycle: Resolution,

    /// Extra registers to query, as (register_number, resolution) pairs.
    /// Entries with `Resolution::Ignore` are unused. Active entries must be
    /// sorted by register number (maintained by `add_extra`).
    pub extra: [(u16, Resolution); MAX_EXTRA],
}

impl Default for QueryFormat {
    fn default() -> Self {
        QueryFormat {
            mode: Resolution::Int8,
            position: Resolution::Float,
            velocity: Resolution::Float,
            torque: Resolution::Float,
            q_current: Resolution::Ignore,
            d_current: Resolution::Ignore,
            abs_position: Resolution::Ignore,
            power: Resolution::Ignore,
            motor_temperature: Resolution::Ignore,
            trajectory_complete: Resolution::Ignore,
            home_state: Resolution::Ignore,
            voltage: Resolution::Int8,
            temperature: Resolution::Int8,
            fault: Resolution::Int8,
            aux1_gpio: Resolution::Ignore,
            aux2_gpio: Resolution::Ignore,
            aux1_pwm_input_period_us: Resolution::Ignore,
            aux1_pwm_input_duty_cycle: Resolution::Ignore,
            aux2_pwm_input_period_us: Resolution::Ignore,
            aux2_pwm_input_duty_cycle: Resolution::Ignore,
            extra: [(u16::MAX, Resolution::Ignore); MAX_EXTRA],
        }
    }
}

impl QueryFormat {
    /// Creates a minimal query format (mode, position, velocity, torque only).
    pub fn minimal() -> Self {
        QueryFormat {
            voltage: Resolution::Ignore,
            temperature: Resolution::Ignore,
            fault: Resolution::Ignore,
            ..Default::default()
        }
    }

    /// Creates a comprehensive query format with all common fields.
    pub fn comprehensive() -> Self {
        QueryFormat {
            q_current: Resolution::Float,
            d_current: Resolution::Float,
            abs_position: Resolution::Float,
            power: Resolution::Float,
            motor_temperature: Resolution::Float,
            trajectory_complete: Resolution::Int8,
            home_state: Resolution::Int8,
            ..Default::default()
        }
    }

    /// Returns the number of active extra register entries.
    pub fn extra_count(&self) -> usize {
        self.extra
            .iter()
            .filter(|(_, r)| *r != Resolution::Ignore)
            .count()
    }

    /// Adds an extra register to query.
    pub fn add_extra(&mut self, register: u16, resolution: Resolution) {
        // Find the first unused slot
        let slot = self
            .extra
            .iter()
            .position(|(_, r)| *r == Resolution::Ignore);
        if let Some(idx) = slot {
            self.extra[idx] = (register, resolution);
            let count = idx + 1;
            // Sort active entries by register number using insertion sort
            for i in (1..count).rev() {
                if self.extra[i].0 < self.extra[i - 1].0 {
                    self.extra.swap(i, i - 1);
                } else {
                    break;
                }
            }
        }
    }

    /// Serializes the query to a CAN frame and returns expected reply size.
    pub fn serialize(&self, frame: &mut CanFdFrame) -> u8 {
        let mut writer = WriteCanData::new(frame);
        let mut reply_size: u8 = 0;

        // First block: Mode through Power (registers 0x000-0x007)
        {
            let resolutions = [
                self.mode,
                self.position,
                self.velocity,
                self.torque,
                self.q_current,
                self.d_current,
                self.abs_position,
                self.power,
            ];
            let mut combiner = WriteCombiner::new(
                0x10, // Read base
                Register::Mode.address(),
                &resolutions,
            );
            for _ in 0..resolutions.len() {
                combiner.maybe_write(&mut writer);
            }
            reply_size += combiner.reply_size();
        }

        // Second block: MotorTemperature through Fault (registers 0x00a-0x00f)
        {
            let resolutions = [
                self.motor_temperature,
                self.trajectory_complete,
                self.home_state,
                self.voltage,
                self.temperature,
                self.fault,
            ];
            let mut combiner =
                WriteCombiner::new(0x10, Register::MotorTemperature.address(), &resolutions);
            for _ in 0..resolutions.len() {
                combiner.maybe_write(&mut writer);
            }
            reply_size += combiner.reply_size();
        }

        // Third block: GPIO status (registers 0x05e-0x05f)
        {
            let resolutions = [self.aux1_gpio, self.aux2_gpio];
            let mut combiner =
                WriteCombiner::new(0x10, Register::Aux1GpioStatus.address(), &resolutions);
            for _ in 0..resolutions.len() {
                combiner.maybe_write(&mut writer);
            }
            reply_size += combiner.reply_size();
        }

        // Fourth block: PWM input (registers 0x072-0x075)
        {
            let resolutions = [
                self.aux1_pwm_input_period_us,
                self.aux1_pwm_input_duty_cycle,
                self.aux2_pwm_input_period_us,
                self.aux2_pwm_input_duty_cycle,
            ];
            let mut combiner =
                WriteCombiner::new(0x10, Register::Aux1PwmInputPeriod.address(), &resolutions);
            for _ in 0..resolutions.len() {
                combiner.maybe_write(&mut writer);
            }
            reply_size += combiner.reply_size();
        }

        // Extra registers — group nearby registers into spans of up to
        // MAX_GROUP_SPAN so the resolution array stays on the stack.
        let extra_count = self.extra_count();
        if extra_count > 0 {
            const MAX_GROUP_SPAN: usize = 64;
            let mut group_start = 0;

            while group_start < extra_count {
                let base_reg = self.extra[group_start].0;
                let mut group_end = group_start + 1;

                while group_end < extra_count
                    && (self.extra[group_end].0 - base_reg) < MAX_GROUP_SPAN as u16
                {
                    group_end += 1;
                }

                let last_reg = self.extra[group_end - 1].0;
                let span = (last_reg - base_reg + 1) as usize;

                let mut resolutions = [Resolution::Ignore; MAX_GROUP_SPAN];
                for i in group_start..group_end {
                    let (reg, res) = self.extra[i];
                    resolutions[(reg - base_reg) as usize] = res;
                }

                let mut combiner = WriteCombiner::new(0x10, base_reg, &resolutions[..span]);
                for _ in 0..span {
                    combiner.maybe_write(&mut writer);
                }
                reply_size += combiner.reply_size();

                group_start = group_end;
            }
        }

        reply_size
    }
}

/// Extra register value pair.
#[derive(Debug, Clone, Copy, Default)]
pub struct ExtraValue {
    /// Register number
    pub register: u16,
    /// Register value
    pub value: f32,
}

/// Result of parsing a query response.
///
/// # Examples
///
/// ```
/// use moteus_protocol::CanFdFrame;
/// use moteus_protocol::query::QueryResult;
///
/// // After receiving a response frame from the device...
/// fn handle_response(frame: &CanFdFrame) {
///     let result = QueryResult::parse(frame);
///     if result.mode.is_error() {
///         eprintln!("Fault code: {}", result.fault);
///     }
/// }
/// ```
#[non_exhaustive]
#[derive(Debug, Clone, Default)]
pub struct QueryResult {
    pub mode: Mode,
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub q_current: f32,
    pub d_current: f32,
    pub abs_position: f32,
    pub power: f32,
    pub motor_temperature: f32,
    pub trajectory_complete: bool,
    pub home_state: HomeState,
    pub voltage: f32,
    pub temperature: f32,
    pub fault: i8,

    pub aux1_gpio: i8,
    pub aux2_gpio: i8,

    pub aux1_pwm_input_period_us: i32,
    pub aux1_pwm_input_duty_cycle: f32,
    pub aux2_pwm_input_period_us: i32,
    pub aux2_pwm_input_duty_cycle: f32,

    /// Extra register values. `None` entries are unused.
    pub extra: [Option<ExtraValue>; MAX_EXTRA],
}

impl QueryResult {
    /// Creates a new QueryResult with NaN values.
    pub fn new() -> Self {
        QueryResult {
            mode: Mode::Stopped,
            position: f32::NAN,
            velocity: f32::NAN,
            torque: f32::NAN,
            q_current: f32::NAN,
            d_current: f32::NAN,
            abs_position: f32::NAN,
            power: f32::NAN,
            motor_temperature: f32::NAN,
            trajectory_complete: false,
            home_state: HomeState::Relative,
            voltage: f32::NAN,
            temperature: f32::NAN,
            fault: 0,
            aux1_gpio: 0,
            aux2_gpio: 0,
            aux1_pwm_input_period_us: 0,
            aux1_pwm_input_duty_cycle: 0.0,
            aux2_pwm_input_period_us: 0,
            aux2_pwm_input_duty_cycle: 0.0,
            extra: [None; MAX_EXTRA],
        }
    }

    /// Parses a query response from a CAN frame.
    pub fn parse(frame: &CanFdFrame) -> Self {
        Self::parse_data(&frame.data[..frame.size as usize])
    }

    /// Parses a query response from raw bytes.
    pub fn parse_data(data: &[u8]) -> Self {
        let mut result = QueryResult::new();

        for subframe in parse_frame(data) {
            let (register, value) = match subframe {
                Subframe::Register {
                    register,
                    value: Some(value),
                    ..
                } => (register, value),
                _ => continue,
            };

            match register {
                r if r == Register::Mode.address() => {
                    result.mode = Mode::try_from(value.to_i32() as u8).unwrap_or(Mode::Stopped);
                }
                r if r == Register::Position.address() => {
                    result.position = value.to_f32(&scaling::POSITION);
                }
                r if r == Register::Velocity.address() => {
                    result.velocity = value.to_f32(&scaling::VELOCITY);
                }
                r if r == Register::Torque.address() => {
                    result.torque = value.to_f32(&scaling::TORQUE);
                }
                r if r == Register::QCurrent.address() => {
                    result.q_current = value.to_f32(&scaling::CURRENT);
                }
                r if r == Register::DCurrent.address() => {
                    result.d_current = value.to_f32(&scaling::CURRENT);
                }
                r if r == Register::AbsPosition.address() => {
                    result.abs_position = value.to_f32(&scaling::POSITION);
                }
                r if r == Register::Power.address() => {
                    result.power = value.to_f32(&scaling::POWER);
                }
                r if r == Register::MotorTemperature.address() => {
                    result.motor_temperature = value.to_f32(&scaling::TEMPERATURE);
                }
                r if r == Register::TrajectoryComplete.address() => {
                    result.trajectory_complete = value.to_i32() != 0;
                }
                r if r == Register::HomeState.address() => {
                    result.home_state =
                        HomeState::try_from(value.to_i32() as u8).unwrap_or(HomeState::Relative);
                }
                r if r == Register::Voltage.address() => {
                    result.voltage = value.to_f32(&scaling::VOLTAGE);
                }
                r if r == Register::Temperature.address() => {
                    result.temperature = value.to_f32(&scaling::TEMPERATURE);
                }
                r if r == Register::Fault.address() => {
                    result.fault = value.to_i32() as i8;
                }
                r if r == Register::Aux1GpioStatus.address() => {
                    result.aux1_gpio = value.to_i32() as i8;
                }
                r if r == Register::Aux2GpioStatus.address() => {
                    result.aux2_gpio = value.to_i32() as i8;
                }
                r if r == Register::Aux1PwmInputPeriod.address() => {
                    result.aux1_pwm_input_period_us = value.to_i32();
                }
                r if r == Register::Aux1PwmInputDutyCycle.address() => {
                    result.aux1_pwm_input_duty_cycle = value.to_f32(&scaling::PWM);
                }
                r if r == Register::Aux2PwmInputPeriod.address() => {
                    result.aux2_pwm_input_period_us = value.to_i32();
                }
                r if r == Register::Aux2PwmInputDutyCycle.address() => {
                    result.aux2_pwm_input_duty_cycle = value.to_f32(&scaling::PWM);
                }
                _ => {
                    if let Some(slot) = result.extra.iter().position(|e| e.is_none()) {
                        result.extra[slot] = Some(ExtraValue {
                            register,
                            value: parse_generic(register, value),
                        });
                    } else {
                        debug_assert!(
                            false,
                            "MAX_EXTRA ({MAX_EXTRA}) exceeded, register 0x{register:x} dropped"
                        );
                    }
                }
            }
        }

        result
    }

    /// Gets an extra value by register number.
    pub fn get_extra(&self, register: u16) -> Option<f32> {
        for entry in &self.extra {
            match entry {
                Some(ev) if ev.register == register => return Some(ev.value),
                None => return None,
                _ => {}
            }
        }
        None
    }
}

/// Parses a generic register value based on register number.
fn parse_generic(register: u16, value: Value) -> f32 {
    use crate::scaling;
    use core::f32::consts::PI;

    // Determine scaling based on register
    let reg = Register::from_address(register);

    let scaling = match reg {
        // The theta registers are divided by pi on the wire for all
        // resolutions, including float.  Report radians and radians/s
        // to match `VFOCCommand`.
        Some(Register::VFocTheta) => return value.to_f32(&scaling::PWM) * PI,
        Some(Register::VFocThetaRate) => return value.to_f32(&scaling::VELOCITY) * PI,

        Some(Register::Position)
        | Some(Register::AbsPosition)
        | Some(Register::CommandPosition)
        | Some(Register::CommandStopPosition)
        | Some(Register::CommandStayWithinLowerBound)
        | Some(Register::CommandStayWithinUpperBound)
        | Some(Register::SetOutputNearest)
        | Some(Register::SetOutputExact)
        | Some(Register::ControlPosition)
        | Some(Register::ControlPositionError)
        | Some(Register::Encoder0Position)
        | Some(Register::Encoder1Position)
        | Some(Register::Encoder2Position) => &scaling::POSITION,

        Some(Register::Velocity)
        | Some(Register::CommandVelocity)
        | Some(Register::CommandVelocityLimit)
        | Some(Register::ControlVelocity)
        | Some(Register::ControlVelocityError)
        | Some(Register::Encoder0Velocity)
        | Some(Register::Encoder1Velocity)
        | Some(Register::Encoder2Velocity) => &scaling::VELOCITY,

        Some(Register::Torque)
        | Some(Register::CommandFeedforwardTorque)
        | Some(Register::CommandPositionMaxTorque)
        | Some(Register::CommandStayWithinFeedforwardTorque)
        | Some(Register::CommandStayWithinPositionMaxTorque)
        | Some(Register::ControlTorque)
        | Some(Register::ControlTorqueError)
        | Some(Register::PositionKp)
        | Some(Register::PositionKi)
        | Some(Register::PositionKd)
        | Some(Register::PositionFeedforward)
        | Some(Register::PositionCommand) => &scaling::TORQUE,

        Some(Register::QCurrent)
        | Some(Register::DCurrent)
        | Some(Register::CommandQCurrent)
        | Some(Register::CommandDCurrent)
        | Some(Register::CommandFixedCurrentOverride) => &scaling::CURRENT,

        Some(Register::Voltage)
        | Some(Register::VoltagePhaseA)
        | Some(Register::VoltagePhaseB)
        | Some(Register::VoltagePhaseC)
        | Some(Register::VFocVoltage)
        | Some(Register::VoltageDqD)
        | Some(Register::VoltageDqQ)
        | Some(Register::CommandFixedVoltageOverride) => &scaling::VOLTAGE,

        Some(Register::Temperature) | Some(Register::MotorTemperature) => &scaling::TEMPERATURE,

        Some(Register::Power) => &scaling::POWER,

        Some(Register::CommandTimeout) | Some(Register::CommandStayWithinTimeout) => &scaling::TIME,

        Some(Register::CommandAccelLimit) | Some(Register::CommandAcceleration) => {
            &scaling::ACCELERATION
        }

        Some(Register::CommandJerkLimit) => &scaling::JERK,

        Some(Register::CommandKpScale)
        | Some(Register::CommandKdScale)
        | Some(Register::CommandIlimitScale)
        | Some(Register::CommandStayWithinKpScale)
        | Some(Register::CommandStayWithinKdScale)
        | Some(Register::CommandStayWithinIlimitScale)
        | Some(Register::PwmPhaseA)
        | Some(Register::PwmPhaseB)
        | Some(Register::PwmPhaseC)
        | Some(Register::Aux1AnalogIn1)
        | Some(Register::Aux1AnalogIn2)
        | Some(Register::Aux1AnalogIn3)
        | Some(Register::Aux1AnalogIn4)
        | Some(Register::Aux1AnalogIn5)
        | Some(Register::Aux2AnalogIn1)
        | Some(Register::Aux2AnalogIn2)
        | Some(Register::Aux2AnalogIn3)
        | Some(Register::Aux2AnalogIn4)
        | Some(Register::Aux2AnalogIn5)
        | Some(Register::Aux1Pwm1)
        | Some(Register::Aux1Pwm2)
        | Some(Register::Aux1Pwm3)
        | Some(Register::Aux1Pwm4)
        | Some(Register::Aux1Pwm5)
        | Some(Register::Aux2Pwm1)
        | Some(Register::Aux2Pwm2)
        | Some(Register::Aux2Pwm3)
        | Some(Register::Aux2Pwm4)
        | Some(Register::Aux2Pwm5)
        | Some(Register::Aux1PwmInputDutyCycle)
        | Some(Register::Aux2PwmInputDutyCycle) => &scaling::PWM,

        _ => &scaling::INT,
    };

    value.to_f32(scaling)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_query_format_default() {
        let format = QueryFormat::default();
        assert_eq!(format.mode, Resolution::Int8);
        assert_eq!(format.position, Resolution::Float);
        assert_eq!(format.q_current, Resolution::Ignore);
    }

    fn bytes(frame: &CanFdFrame) -> &[u8] {
        &frame.data[..frame.size as usize]
    }

    #[test]
    fn test_query_format_serialize() {
        let format = QueryFormat::default();
        let mut frame = CanFdFrame::new();
        let reply_size = format.serialize(&mut frame);

        assert_eq!(reply_size, 22);
        assert_eq!(bytes(&frame), &[0x11, 0x00, 0x1f, 0x01, 0x13, 0x0d]);
    }

    #[test]
    fn test_query_format_serialize_with_extras() {
        let mut format = QueryFormat::minimal();
        format.add_extra(0x100, Resolution::Float);
        format.add_extra(0x102, Resolution::Int16);
        let mut frame = CanFdFrame::new();
        let reply_size = format.serialize(&mut frame);

        assert_eq!(reply_size, 29);
        assert_eq!(
            bytes(&frame),
            &[0x11, 0x00, 0x1f, 0x01, 0x1d, 0x80, 0x02, 0x15, 0x82, 0x02]
        );
    }

    #[test]
    fn test_query_format_serialize_with_distant_extras() {
        // Extras spanning more than 64 registers get separate groups.
        let mut format = QueryFormat::minimal();
        format.add_extra(0x010, Resolution::Int32);
        format.add_extra(0x100, Resolution::Float);
        let mut frame = CanFdFrame::new();
        let reply_size = format.serialize(&mut frame);

        assert_eq!(reply_size, 30);
        assert_eq!(
            bytes(&frame),
            &[0x11, 0x00, 0x1f, 0x01, 0x19, 0x10, 0x1d, 0x80, 0x02]
        );
    }

    #[test]
    fn test_query_result_parse() {
        // Build a simple reply: mode=10, position=0.5
        let data = [
            0x21, // Reply Int8, count=1
            0x00, // Register 0 (MODE)
            0x0a, // Mode::Position (10)
            0x2d, // Reply Float, count=1
            0x01, // Register 1 (POSITION)
            0x00, 0x00, 0x00, 0x3f, // 0.5 as f32
        ];

        let result = QueryResult::parse_data(&data);
        assert_eq!(result.mode, Mode::Position);
        assert!((result.position - 0.5).abs() < 0.001);
    }

    #[test]
    fn test_query_result_parse_extras() {
        // Reply with mode + two extra registers (0x100 as Float, 0x102 as Int16)
        let data = [
            0x21, // Reply Int8, count=1
            0x00, // Register 0 (MODE)
            0x0a, // Mode::Position (10)
            0x2d, // Reply Float, count=1
            0x80, 0x02, // Register 0x100 (varuint)
            0x00, 0x00, 0xc8, 0x42, // 100.0 as f32
            0x25, // Reply Int16, count=1
            0x82, 0x02, // Register 0x102 (varuint)
            0x39, 0x30, // 12345 as i16
        ];

        let result = QueryResult::parse_data(&data);
        assert_eq!(result.mode, Mode::Position);
        assert!(result.extra[0].is_some());
        let e0 = result.extra[0].unwrap();
        assert_eq!(e0.register, 0x100);
        assert!((e0.value - 100.0).abs() < 0.001);
        assert!(result.extra[1].is_some());
        let e1 = result.extra[1].unwrap();
        assert_eq!(e1.register, 0x102);
        assert_eq!(e1.value as i32, 12345);
        assert!(result.extra[2].is_none());

        assert!((result.get_extra(0x100).unwrap() - 100.0).abs() < 0.001);
        assert_eq!(result.get_extra(0x102).unwrap() as i32, 12345);
        assert!(result.get_extra(0x999).is_none());
    }

    #[test]
    fn test_vfoc_theta_round_trip() {
        use crate::command::{VFOCCommand, VFOCFormat};
        use core::f32::consts::PI;

        for (resolution, tolerance) in [
            (Resolution::Int8, 0.02),
            (Resolution::Int16, 0.001),
            (Resolution::Int32, 0.0001),
            (Resolution::Float, 0.00001),
        ] {
            let command = VFOCCommand {
                theta: PI / 2.0,
                voltage: 2.0,
                theta_rate: Some(2.0 * PI),
            };
            let format = VFOCFormat {
                theta: resolution,
                voltage: Resolution::Float,
                theta_rate: resolution,
            };
            let mut frame = CanFdFrame::new();
            command.serialize(&mut frame, &format);

            let result = QueryResult::parse(&frame);
            let theta = result.get_extra(Register::VFocTheta.address()).unwrap();
            let theta_rate = result.get_extra(Register::VFocThetaRate.address()).unwrap();
            assert!((theta - PI / 2.0).abs() < tolerance, "{theta}");
            assert!((theta_rate - 2.0 * PI).abs() < tolerance, "{theta_rate}");
        }
    }

    #[test]
    fn test_parse_generic_scaling() {
        fn check(registers: &[core::ops::RangeInclusive<u16>], scaling: &scaling::Scaling) {
            for register in registers.iter().cloned().flatten() {
                for (value, expected) in [
                    (Value::Int8(100), 100.0 * scaling.int8),
                    (Value::Int16(100), 100.0 * scaling.int16),
                    (Value::Int32(100), 100.0 * scaling.int32),
                    (Value::Float(0.25), 0.25),
                ] {
                    assert_eq!(
                        parse_generic(register, value),
                        expected,
                        "register 0x{register:03x} {value:?}"
                    );
                }
            }
        }

        check(
            &[
                0x001..=0x001,
                0x006..=0x006,
                0x020..=0x020,
                0x026..=0x026,
                0x038..=0x038,
                0x03b..=0x03b,
                0x040..=0x041,
                0x050..=0x050,
                0x052..=0x052,
                0x054..=0x054,
                0x130..=0x131,
            ],
            &scaling::POSITION,
        );
        check(
            &[
                0x002..=0x002,
                0x021..=0x021,
                0x028..=0x028,
                0x039..=0x039,
                0x03c..=0x03c,
                0x051..=0x051,
                0x053..=0x053,
                0x055..=0x055,
            ],
            &scaling::VELOCITY,
        );
        check(
            &[
                0x003..=0x003,
                0x022..=0x022,
                0x025..=0x025,
                0x030..=0x034,
                0x03a..=0x03a,
                0x03d..=0x03d,
                0x042..=0x042,
                0x045..=0x045,
            ],
            &scaling::TORQUE,
        );
        check(
            &[0x004..=0x005, 0x01c..=0x01d, 0x02c..=0x02c],
            &scaling::CURRENT,
        );
        check(&[0x007..=0x007], &scaling::POWER);
        check(&[0x00a..=0x00a, 0x00e..=0x00e], &scaling::TEMPERATURE);
        check(
            &[0x00d..=0x00d, 0x014..=0x016, 0x019..=0x01b, 0x02a..=0x02a],
            &scaling::VOLTAGE,
        );
        check(
            &[
                0x010..=0x012,
                0x023..=0x024,
                0x02b..=0x02b,
                0x043..=0x044,
                0x047..=0x047,
                0x060..=0x064,
                0x068..=0x06c,
                0x073..=0x073,
                0x075..=0x075,
                0x076..=0x07f,
            ],
            &scaling::PWM,
        );
        check(&[0x027..=0x027, 0x046..=0x046], &scaling::TIME);
        check(&[0x029..=0x029, 0x02e..=0x02e], &scaling::ACCELERATION);
        check(&[0x02f..=0x02f], &scaling::JERK);
        check(
            &[
                0x000..=0x000,
                0x00b..=0x00c,
                0x00f..=0x00f,
                0x02d..=0x02d,
                0x048..=0x048,
                0x058..=0x058,
                0x05c..=0x05f,
                0x070..=0x072,
                0x074..=0x074,
                0x100..=0x102,
                0x110..=0x110,
                0x120..=0x122,
                0x132..=0x133,
                0x140..=0x141,
                0x150..=0x158,
            ],
            &scaling::INT,
        );
    }
}
