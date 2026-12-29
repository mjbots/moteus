// Copyright 2023 mjbots Robotic Systems, LLC.  info@mjbots.com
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

#include "mjbots/moteus/moteus_protocol.h"

#include <boost/test/auto_unit_test.hpp>

#include <string>

using namespace mjbots;

namespace tt = boost::test_tools;

namespace {
std::string Hexify(const moteus::CanData& frame) {
  char buf[10] = {};
  std::string result;
  for (size_t i = 0; i < frame.size; i++) {
    ::snprintf(buf, sizeof(buf) - 1, "%02x", static_cast<int>(frame.data[i]));
    result += buf;
  }
  return result;
}
}

BOOST_AUTO_TEST_CASE(QueryMake) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  const auto reply_size = moteus::Query::Make(&write_frame, {});

  BOOST_TEST(Hexify(frame) == "11001f01130d");
  BOOST_TEST(reply_size == 22);
}

BOOST_AUTO_TEST_CASE(QueryMakeEverything) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  moteus::Query::Format fmt;
  fmt.q_current = moteus::kFloat;
  fmt.d_current = moteus::kFloat;
  fmt.abs_position = moteus::kFloat;
  fmt.power = moteus::kFloat;

  fmt.motor_temperature = moteus::kInt8;
  fmt.trajectory_complete = moteus::kInt8;
  fmt.home_state = moteus::kInt8;

  fmt.aux1_gpio = moteus::kInt8;
  fmt.aux2_gpio = moteus::kInt8;

  fmt.extra[0].register_number = moteus::Register::kEncoder0Position;
  fmt.extra[0].resolution = moteus::kFloat;
  fmt.extra[1].register_number = moteus::Register::kEncoder0Velocity;
  fmt.extra[1].resolution = moteus::kFloat;

  const auto reply_size = moteus::Query::Make(&write_frame, fmt);
  BOOST_TEST(Hexify(frame) == "11001c070110060a125e1e50");
  BOOST_TEST(reply_size == 57);
}


BOOST_AUTO_TEST_CASE(QueryMinimal) {
  moteus::CanData query_data{
    {
      0x24, 0x04, 0x00,
      0x0a, 0x00,  // mode
      0x10, 0x02,  // position
      0x00, 0xfe,  // velocity
      0x20, 0x00,  // torque
      0x23, 0x0d,
      0x20,  // voltage
      0x30,  // temperature
      0x40,  // fault
    },
    16,
  };

  const auto result = moteus::Query::Parse(&query_data);
  BOOST_TEST((result.mode == moteus::Mode::kPosition));
  BOOST_TEST(result.position == 0.0528);
  BOOST_TEST(result.velocity == -0.128);
  BOOST_TEST(result.torque == 0.320);
  BOOST_TEST(result.voltage == 16.0);
  BOOST_TEST(result.temperature == 48.0);
  BOOST_TEST(result.fault == 64);
}

BOOST_AUTO_TEST_CASE(QueryMaximal) {
  moteus::CanData query_data{
    {
      0x24, 0x08, 0x00,
      0x0a, 0x00,  // mode
      0x10, 0x02,  // position
      0x00, 0xfe,  // velocity
      0x20, 0x00,  // torque
      0x10, 0x00,  // q current
      0x40, 0x00,  // d current
      0x70, 0x00,  // abs_position
      0x50, 0x00,  // power

      0x20, 0x06, 0x0a,
      0x10,  // motor temp
      0x01,  // trajectory complete
      0x02,  // home state
      0x20,  // voltage
      0x30,  // temperature
      0x40,  // fault

      0x24, 0x02, 0x50,
      0x20, 0x00,  // encoder 0 position
      0x30, 0x00,  // encoder 0 velocity
    },
    35,
  };

  const auto result = moteus::Query::Parse(&query_data);
  BOOST_TEST((result.mode == moteus::Mode::kPosition));
  BOOST_TEST(result.position == 0.0528);
  BOOST_TEST(result.velocity == -0.128);
  BOOST_TEST(result.torque == 0.320);
  BOOST_TEST(result.q_current == 1.6);
  BOOST_TEST(result.d_current == 6.4);
  BOOST_TEST(result.abs_position == 0.0112);
  BOOST_TEST(result.power == 4.0);
  BOOST_TEST(result.motor_temperature == 16.0);
  BOOST_TEST(result.trajectory_complete == true);
  BOOST_TEST((result.home_state == moteus::HomeState::kOutput));
  BOOST_TEST(result.voltage == 16.0);
  BOOST_TEST(result.temperature == 48.0);
  BOOST_TEST(result.fault == 64);

  BOOST_TEST(result.extra[0].register_number == moteus::Register::kEncoder0Position);
  BOOST_TEST(result.extra[0].value == 0.0032);
  BOOST_TEST(result.extra[1].register_number == moteus::Register::kEncoder0Velocity);
  BOOST_TEST(result.extra[1].value == 0.012);
  BOOST_TEST(result.extra[2].register_number == std::numeric_limits<int16_t>::max());
}

BOOST_AUTO_TEST_CASE(GenericQueryMake) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  moteus::GenericQuery::Format fmt;

  fmt.values[0].register_number = moteus::Register::kEncoder0Position;
  fmt.values[0].resolution = moteus::kFloat;
  fmt.values[1].register_number = moteus::Register::kEncoder0Velocity;
  fmt.values[1].resolution = moteus::kFloat;

  fmt.values[2].register_number = moteus::Register::kAux1AnalogIn1;
  fmt.values[2].resolution = moteus::kInt16;
  fmt.values[3].register_number = moteus::Register::kAux1AnalogIn2;
  fmt.values[3].resolution = moteus::kInt16;

  const auto reply_size = moteus::GenericQuery::Make(&write_frame, {}, fmt);
  BOOST_TEST(Hexify(frame) == "1e501660");
  BOOST_TEST(reply_size == 16);
}

BOOST_AUTO_TEST_CASE(GenericQueryParse) {
  moteus::CanData query_data {
    {
      0x24, 0x04, 0x00,
      0x0a, 0x00,  // mode
      0x10, 0x02,  // position
      0x00, 0xfe,  // velocity
      0x20, 0x00,  // torque
      0x23, 0x0d,
      0x20,  // voltage
      0x30,  // temperature
      0x40,  // fault
    },
    16,
  };

  const auto result = moteus::GenericQuery::Parse(&query_data);
  BOOST_TEST(result.values[0].register_number == 0);
  BOOST_TEST(result.values[0].value == 10.0);

  BOOST_TEST(result.values[1].register_number == 1);
  BOOST_TEST(result.values[1].value == 0.0528);

  BOOST_TEST(result.values[2].register_number == 2);
  BOOST_TEST(result.values[2].value == -0.128);

  BOOST_TEST(result.values[3].register_number == 3);
  BOOST_TEST(result.values[3].value == 0.320);

  BOOST_TEST(result.values[4].register_number == 13);
  BOOST_TEST(result.values[4].value == 16.0);

  BOOST_TEST(result.values[5].register_number == 14);
  BOOST_TEST(result.values[5].value == 48.0);

  BOOST_TEST(result.values[6].register_number == 15);
  BOOST_TEST(result.values[6].value == 64.0);
}

BOOST_AUTO_TEST_CASE(GenericQueryParseScaling) {
  const uint8_t data[] = {
    0x21, 0x18, 0x7f,  // vfoc theta, int8
    0x25, 0x18, 0xff, 0x7f,  // vfoc theta, int16
    0x29, 0x18, 0xff, 0xff, 0xff, 0x7f,  // vfoc theta, int32
    0x2d, 0x18, 0x00, 0x00, 0x80, 0x3f,  // vfoc theta, float
    0x21, 0x1e, 0x14,  // vfoc theta rate, int8
    0x25, 0x1e, 0x40, 0x1f,  // vfoc theta rate, int16
    0x29, 0x1e, 0x40, 0x0d, 0x03, 0x00,  // vfoc theta rate, int32
    0x24, 0x04, 0x72,
    0xe8, 0x03,  // aux1 pwm input period
    0xff, 0x7f,  // aux1 pwm input duty cycle
    0xd0, 0x07,  // aux2 pwm input period
    0x01, 0x80,  // aux2 pwm input duty cycle
    0x24, 0x04, 0xb0, 0x02,
    0x88, 0x13,  // set output nearest
    0x78, 0xec,  // set output exact
    0x01, 0x00,  // require reindex
    0x02, 0x00,  // recapture position velocity
    0x2d, 0x1e, 0x00, 0x00, 0x00, 0x3f,  // vfoc theta rate, float
  };

  const auto result = moteus::GenericQuery::Parse(data, sizeof(data));

  const struct {
    int16_t register_number;
    double value;
  } expected[] = {
    { moteus::Register::kVFocTheta, M_PI },
    { moteus::Register::kVFocTheta, M_PI },
    { moteus::Register::kVFocTheta, M_PI },
    { moteus::Register::kVFocTheta, M_PI },
    { moteus::Register::kVFocThetaRate, 2.0 * M_PI },
    { moteus::Register::kVFocThetaRate, 2.0 * M_PI },
    { moteus::Register::kVFocThetaRate, 2.0 * M_PI },
    { moteus::Register::kAux1PwmInputPeriod, 1000.0 },
    { moteus::Register::kAux1PwmInputDutyCycle, 1.0 },
    { moteus::Register::kAux2PwmInputPeriod, 2000.0 },
    { moteus::Register::kAux2PwmInputDutyCycle, -1.0 },
    { moteus::Register::kSetOutputNearest, 0.5 },
    { moteus::Register::kSetOutputExact, -0.5 },
    { moteus::Register::kRequireReindex, 1.0 },
    { moteus::Register::kRecapturePositionVelocity, 2.0 },
    { moteus::Register::kVFocThetaRate, 0.5 * M_PI },
  };

  int index = 0;
  for (const auto& item : expected) {
    BOOST_TEST(result.values[index].register_number == item.register_number);
    BOOST_TEST(result.values[index].value == item.value,
               boost::test_tools::tolerance(1e-9));
    index++;
  }
  BOOST_TEST(result.values[index].register_number == -1);
}

BOOST_AUTO_TEST_CASE(PositionDefaults) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  const auto reply_size = moteus::PositionMode::Make(&write_frame, {}, {});

  BOOST_TEST(Hexify(frame) == "01000a0e200000000000000000");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(PositionMaximal) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::PositionMode::Command cmd;
  cmd.position = 0.25;
  cmd.velocity = 0.50;
  cmd.feedforward_torque = 1.0;
  cmd.kp_scale = 0.25;
  cmd.kd_scale = 0.125;
  cmd.maximum_torque = 8.0;
  cmd.stop_position = 2.0;
  cmd.watchdog_timeout = 0.2;
  cmd.velocity_limit = 5.0;
  cmd.accel_limit = 2.0;
  cmd.fixed_voltage_override = 4.0;

  moteus::PositionMode::Format fmt;
  fmt.position = moteus::kInt16;
  fmt.velocity = moteus::kInt16;
  fmt.feedforward_torque = moteus::kInt16;
  fmt.kp_scale = moteus::kInt16;
  fmt.kd_scale = moteus::kInt16;
  fmt.maximum_torque = moteus::kInt16;
  fmt.stop_position = moteus::kInt16;
  fmt.watchdog_timeout = moteus::kInt16;
  fmt.velocity_limit = moteus::kInt16;
  fmt.accel_limit = moteus::kInt16;
  fmt.fixed_voltage_override = moteus::kInt16;

  const auto reply_size = moteus::PositionMode::Make(&write_frame, cmd, fmt);

  BOOST_TEST(Hexify(frame) == "01000a040b20c409d0076400ff1fff0f2003204ec800204ed0072800");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(PositionJerkLimit) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::PositionMode::Command cmd;
  cmd.jerk_limit = 10.0;

  moteus::PositionMode::Format fmt;
  fmt.jerk_limit = moteus::kInt16;

  const auto reply_size = moteus::PositionMode::Make(&write_frame, cmd, fmt);

  BOOST_TEST(Hexify(frame) == "01000a0e200000000000000000052f6400");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(PositionAcceleration) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::PositionMode::Command cmd;
  cmd.acceleration = 2.0;
  cmd.jerk_limit = 10.0;

  moteus::PositionMode::Format fmt;
  fmt.acceleration = moteus::kInt16;
  fmt.jerk_limit = moteus::kInt16;

  const auto reply_size = moteus::PositionMode::Make(&write_frame, cmd, fmt);

  BOOST_TEST(Hexify(frame) == "01000a0e200000000000000000062ed0076400");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(VFOCMake) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::VFOCMode::Command cmd;
  cmd.theta_rad = 0.2;
  cmd.voltage = 0.5;
  cmd.theta_rad_rate = 1.0;

  const auto reply_size = moteus::VFOCMode::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "0100070e183661823d0000003f0d1e83f9a23e");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(CurrentMake) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::CurrentMode::Command cmd;
  cmd.d_A = 1.0;
  cmd.q_A = 2.0;

  const auto reply_size = moteus::CurrentMode::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "0100090e1c000000400000803f");
  BOOST_TEST(reply_size == 0);
}

// Regression test: Format::d_A and Format::q_A had been wired into
// the resolution slots in the wrong order (slot 0 == reg 0x1c == Q,
// but the resolution at slot 0 was format.d_A).  When only one of
// d_A / q_A is non-ignore, that swap caused the
// kIgnore-resolution branch in WriteCanData::WriteMapped to fire
// and abort().
BOOST_AUTO_TEST_CASE(CurrentMakeQOnly) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::CurrentMode::Command cmd;
  cmd.q_A = 2.0;
  moteus::CurrentMode::Format fmt;
  fmt.d_A = moteus::Resolution::kIgnore;
  fmt.q_A = moteus::Resolution::kFloat;

  const auto reply_size =
      moteus::CurrentMode::Make(&write_frame, cmd, fmt);

  // WriteFloat 1 reg 0x1c, value 2.0
  BOOST_TEST(Hexify(frame) == "0100090d1c00000040");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(CurrentMakeDOnly) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::CurrentMode::Command cmd;
  cmd.d_A = 1.0;
  moteus::CurrentMode::Format fmt;
  fmt.d_A = moteus::Resolution::kFloat;
  fmt.q_A = moteus::Resolution::kIgnore;

  const auto reply_size =
      moteus::CurrentMode::Make(&write_frame, cmd, fmt);

  // WriteFloat 1 reg 0x1d, value 1.0
  BOOST_TEST(Hexify(frame) == "0100090d1d0000803f");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(StayWithinDefaults) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::StayWithinMode::Command cmd;
  cmd.lower_bound = 1.0;
  cmd.upper_bound = 2.0;

  const auto reply_size = moteus::StayWithinMode::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "01000d0e400000803f00000040");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(StayWithinMaximal) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::StayWithinMode::Command cmd;
  cmd.lower_bound = 0.5;
  cmd.upper_bound = 1.0;
  cmd.feedforward_torque = 2.0;
  cmd.kp_scale = 0.25;
  cmd.kd_scale = 0.5;
  cmd.maximum_torque = 2.0;
  cmd.watchdog_timeout = 0.05;

  moteus::StayWithinMode::Format fmt;
  fmt.feedforward_torque = moteus::kFloat;
  fmt.kp_scale = moteus::kFloat;
  fmt.kd_scale = moteus::kFloat;
  fmt.maximum_torque = moteus::kFloat;
  fmt.watchdog_timeout = moteus::kFloat;

  const auto reply_size = moteus::StayWithinMode::Make(&write_frame, cmd, fmt);

  BOOST_TEST(Hexify(frame) == "01000d0c07400000003f0000803f000000400000803e0000003f00000040cdcc4c3d");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(BrakeMode) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  const auto reply_size = moteus::BrakeMode::Make(&write_frame, {}, {});

  BOOST_TEST(Hexify(frame) == "01000f");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(MakeStop) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  const auto reply_size = moteus::StopMode::Make(&write_frame, {}, {});

  BOOST_TEST(Hexify(frame) == "010000");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(GpioWrite) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  moteus::GpioWrite::Command cmd;
  cmd.aux1 = 2;
  cmd.aux2 = 4;
  const auto reply_size = moteus::GpioWrite::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "025c0204");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(GpioRead) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  moteus::GpioRead::Command cmd;

  const auto reply_size = moteus::GpioRead::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "125e");
  BOOST_TEST(reply_size == 4);
}

BOOST_AUTO_TEST_CASE(OutputNearest) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  moteus::OutputNearest::Command cmd;
  cmd.position = 2.0;
  const auto reply_size = moteus::OutputNearest::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "0db00200000040");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(OutputExact) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);
  moteus::OutputExact::Command cmd;
  cmd.position = 3.0;
  const auto reply_size = moteus::OutputExact::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "0db10200004040");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(RequireReindex) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  const auto reply_size = moteus::RequireReindex::Make(&write_frame, {}, {});

  BOOST_TEST(Hexify(frame) == "01b20201");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(DiagnosticWrite) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  std::string msg = "tel stop\n";

  moteus::DiagnosticWrite::Command cmd;
  cmd.channel = 1;
  cmd.data = msg.data();
  cmd.size = msg.size();

  const auto reply_size = moteus::DiagnosticWrite::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "40010974656c2073746f700a");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(DiagnosticRead) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  const auto reply_size = moteus::DiagnosticRead::Make(&write_frame, {}, {});

  BOOST_TEST(Hexify(frame) == "420130");
  BOOST_TEST(reply_size == 51);
}

BOOST_AUTO_TEST_CASE(ClockTrim) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::ClockTrim::Command cmd;
  cmd.trim = 5;

  const auto reply_size = moteus::ClockTrim::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "097105000000");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(AuxPwmWrite) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::AuxPwmWrite::Command cmd;
  cmd.aux1_pwm1 = 0.2;
  cmd.aux2_pwm3 = 0.4;

  const auto reply_size = moteus::AuxPwmWrite::Make(&write_frame, cmd, {});

  BOOST_TEST(Hexify(frame) == "05769919057d3233");
  BOOST_TEST(reply_size == 0);
}

BOOST_AUTO_TEST_CASE(DiagnosticReadFlowMake) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::DiagnosticReadFlow::Command cmd;
  cmd.channel = 1;
  cmd.packet_number = 0;
  cmd.max_length = 48;

  const auto reply_size = moteus::DiagnosticReadFlow::Make(
      &write_frame, cmd, {});

  // [0x44, channel=1, packet_number=0, max_length=48]
  BOOST_TEST(Hexify(frame) == "44010030");
  BOOST_TEST(reply_size == 52);
}

BOOST_AUTO_TEST_CASE(DiagnosticReadFlowMakeHighPacket) {
  moteus::CanData frame;
  moteus::WriteCanData write_frame(&frame);

  moteus::DiagnosticReadFlow::Command cmd;
  cmd.channel = 1;
  cmd.packet_number = 200;
  cmd.max_length = 48;

  const auto reply_size = moteus::DiagnosticReadFlow::Make(
      &write_frame, cmd, {});

  // packet_number 200 = 0xc8, stored as signed int8 = -56 = 0xc8
  BOOST_TEST(Hexify(frame) == "4401c830");
  BOOST_TEST(reply_size == 52);
}

BOOST_AUTO_TEST_CASE(DiagnosticFlowResponseParse) {
  // [0x43, channel=1, packet_number=5, size=3, data="abc"]
  const uint8_t data[] = {0x43, 0x01, 0x05, 0x03, 'a', 'b', 'c'};
  auto result = moteus::DiagnosticFlowResponse::Parse(data, sizeof(data));

  BOOST_TEST(result.channel == 1);
  BOOST_TEST(result.packet_number == 5);
  BOOST_TEST(result.size == 3);
  BOOST_TEST(result.data[0] == 'a');
  BOOST_TEST(result.data[1] == 'b');
  BOOST_TEST(result.data[2] == 'c');
}

BOOST_AUTO_TEST_CASE(DiagnosticFlowResponseParseHighPacket) {
  // packet_number=200 (0xc8)
  const uint8_t data[] = {0x43, 0x01, 0xc8, 0x02, 'x', 'y'};
  auto result = moteus::DiagnosticFlowResponse::Parse(data, sizeof(data));

  BOOST_TEST(result.channel == 1);
  BOOST_TEST(result.packet_number == 200);
  BOOST_TEST(result.size == 2);
}

BOOST_AUTO_TEST_CASE(DiagnosticFlowResponseParseEmpty) {
  // Empty data response.
  const uint8_t data[] = {0x43, 0x01, 0x03, 0x00};
  auto result = moteus::DiagnosticFlowResponse::Parse(data, sizeof(data));

  BOOST_TEST(result.channel == 1);
  BOOST_TEST(result.packet_number == 3);
  BOOST_TEST(result.size == 0);
}

BOOST_AUTO_TEST_CASE(DiagnosticFlowResponseParseWrongType) {
  // Not a flow response (0x41 = regular kServerToClient).
  const uint8_t data[] = {0x41, 0x01, 0x02, 'a', 'b'};
  auto result = moteus::DiagnosticFlowResponse::Parse(data, sizeof(data));

  BOOST_TEST(result.channel == -1);
}

BOOST_AUTO_TEST_CASE(DiagnosticFlowResponseParseTooShort) {
  const uint8_t data[] = {0x43, 0x01, 0x05};
  auto result = moteus::DiagnosticFlowResponse::Parse(data, sizeof(data));

  BOOST_TEST(result.channel == -1);
}
