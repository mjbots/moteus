#!/usr/bin/python3 -B

# Copyright 2025 mjbots Robotic Systems, LLC.  info@mjbots.com
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math
import unittest

import moteus.protocol as protocol
import moteus.multiplex as mp


class ProtocolTest(unittest.TestCase):
    def test_scale_register_position(self):
        # Position uses 0.01, 0.0001, 0.00001 scales
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.POSITION, mp.INT8, 100),
            1.0)  # 100 * 0.01
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.POSITION, mp.INT16, 10000),
            1.0)  # 10000 * 0.0001
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.POSITION, mp.INT32, 100000),
            1.0)  # 100000 * 0.00001

    def test_scale_register_velocity(self):
        # Velocity uses 0.1, 0.00025, 0.00001 scales
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.VELOCITY, mp.INT8, 10),
            1.0)  # 10 * 0.1
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.VELOCITY, mp.INT16, 4000),
            1.0)  # 4000 * 0.00025

    def test_scale_register_torque(self):
        # Torque uses 0.5, 0.01, 0.001 scales
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.TORQUE, mp.INT8, 2),
            1.0)  # 2 * 0.5
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.TORQUE, mp.INT16, 100),
            1.0)  # 100 * 0.01

    def test_scale_register_nan(self):
        # NaN is represented as the minimum value for each type
        self.assertTrue(math.isnan(
            protocol.scale_register(protocol.Register.POSITION, mp.INT8, -128)))
        self.assertTrue(math.isnan(
            protocol.scale_register(protocol.Register.POSITION, mp.INT16, -32768)))
        self.assertTrue(math.isnan(
            protocol.scale_register(protocol.Register.POSITION, mp.INT32, -2147483648)))

    def test_scale_register_unmapped_returns_raw(self):
        # Regression test: registers that are not in the explicit
        # dispatch table (UUID*, MODEL_NUMBER, *_VERSION,
        # DRIVER_FAULT*, etc.) carry raw integer payloads.  The NaN
        # sentinel only applies to scaled fixed-point registers, so
        # the int8/16/32 minimum value must NOT be remapped to NaN
        # for these.
        for reg in (protocol.Register.UUID1,
                    protocol.Register.UUID2,
                    protocol.Register.UUID3,
                    protocol.Register.UUID4,
                    protocol.Register.MODEL_NUMBER,
                    protocol.Register.FIRMWARE_VERSION,
                    protocol.Register.DRIVER_FAULT1,
                    protocol.Register.DRIVER_FAULT2):
            self.assertEqual(
                protocol.scale_register(reg, mp.INT8, -128), -128,
                msg=f'{reg!r} INT8 min misinterpreted')
            self.assertEqual(
                protocol.scale_register(reg, mp.INT16, -32768), -32768,
                msg=f'{reg!r} INT16 min misinterpreted')
            self.assertEqual(
                protocol.scale_register(reg, mp.INT32, -2147483648),
                -2147483648,
                msg=f'{reg!r} INT32 min misinterpreted')

            # int(...) on the result must not raise (callers like
            # transport._extract_uuid_from_result rely on this).
            int(protocol.scale_register(reg, mp.INT32, -2147483648))

    def test_scale_register_none(self):
        # None input should return None
        self.assertIsNone(protocol.scale_register(protocol.Register.POSITION, mp.INT8, None))

    def test_scale_register_command_position(self):
        # Command position uses same scales as position
        self.assertAlmostEqual(
            protocol.scale_register(protocol.Register.COMMAND_POSITION, mp.INT16, 10000),
            1.0)

    def test_parse_command_currents(self):
        # make_current with INT16 resolutions, Q before D.
        data = bytes.fromhex('01 00 09 06 1c 7d 00 d3 ff')
        cmd = protocol.parse_registers(data).command
        self.assertAlmostEqual(cmd[protocol.Register.COMMAND_Q_CURRENT], 12.5)
        self.assertAlmostEqual(cmd[protocol.Register.COMMAND_D_CURRENT], -4.5)

        # make_position with an INT32 fixed current override.
        data = bytes.fromhex('01 00 0a 09 2c e2 04 00 00')
        cmd = protocol.parse_registers(data).command
        self.assertAlmostEqual(
            cmd[protocol.Register.COMMAND_FIXED_CURRENT_OVERRIDE], 1.25)
        reply = protocol.parse_registers(bytes.fromhex('25 2c 00 80')).response
        self.assertTrue(math.isnan(
            reply[protocol.Register.COMMAND_FIXED_CURRENT_OVERRIDE]))

    def test_parse_phase_pwm_and_voltage(self):
        # REPLY INT8, three entries in each group, including a NaN sentinel.
        data = bytes([0x23, 0x10, 0x00, 0x40, 0x7f,
                      0x23, 0x14, 0x03, 0xfd, 0x80,
                      0x23, 0x19, 0x09, 0x04, 0xfe])
        reply = protocol.parse_registers(data).response
        self.assertEqual(reply[0x10], 0.0)
        self.assertAlmostEqual(reply[0x11], 64 / 127)
        self.assertEqual(reply[0x12], 1.0)
        self.assertEqual(reply[0x14], 1.5)
        self.assertEqual(reply[0x15], -1.5)
        self.assertTrue(math.isnan(reply[0x16]))
        self.assertEqual(reply[0x19], 4.5)
        self.assertEqual(reply[0x1a], 2.0)
        self.assertEqual(reply[0x1b], -1.0)

    def test_scale_vfoc_theta(self):
        R = protocol.Register
        for resolution, value in [(mp.INT8, 127),
                                  (mp.INT16, 32767),
                                  (mp.INT32, 2147483647),
                                  (mp.F32, 1.0)]:
            self.assertAlmostEqual(
                protocol.scale_register(R.VFOC_THETA, resolution, value),
                math.pi)

        for resolution, value in [(mp.INT8, 20),
                                  (mp.INT16, 8000),
                                  (mp.INT32, 200000),
                                  (mp.F32, 2.0)]:
            self.assertAlmostEqual(
                protocol.scale_register(R.VFOC_THETA_RATE, resolution, value),
                2.0 * math.pi)

        for register in [R.VFOC_THETA, R.VFOC_THETA_RATE]:
            self.assertTrue(math.isnan(
                protocol.scale_register(register, mp.INT16, -32768)))

    def test_scale_set_output(self):
        for register in [protocol.Register.SET_OUTPUT_NEAREST,
                         protocol.Register.SET_OUTPUT_EXACT]:
            for resolution, value in [(mp.INT8, -50),
                                      (mp.INT16, -5000),
                                      (mp.INT32, -50000),
                                      (mp.F32, -0.5)]:
                self.assertAlmostEqual(
                    protocol.scale_register(register, resolution, value), -0.5)

    def test_parse_registers_response(self):
        # 0x25 = REPLY INT16, count 1, register 0x01 (POSITION), value 100
        data = bytes([0x25, 0x01, 0x64, 0x00])
        result = protocol.parse_registers(data)

        self.assertIsInstance(result, protocol.ParsedRegisters)
        self.assertEqual(len(result.command), 0)
        self.assertEqual(len(result.response), 1)
        self.assertEqual(len(result.query), 0)
        self.assertEqual(len(result.errors), 0)

        # Position 100 * 0.0001 (INT16 scale) = 0.01
        self.assertAlmostEqual(result.response[1], 0.01)

    def test_parse_registers_command(self):
        # 0x05 = WRITE INT16, count 1, register 0x20 (COMMAND_POSITION), value 200
        data = bytes([0x05, 0x20, 0xc8, 0x00])
        result = protocol.parse_registers(data)

        self.assertEqual(len(result.command), 1)
        self.assertEqual(len(result.response), 0)

        # Command position 200 * 0.0001 = 0.02
        self.assertAlmostEqual(result.command[0x20], 0.02)

    def test_parse_registers_query(self):
        # 0x11 = READ INT8, count 1, register 0x01
        data = bytes([0x11, 0x01])
        result = protocol.parse_registers(data)

        self.assertEqual(len(result.command), 0)
        self.assertEqual(len(result.response), 0)
        self.assertEqual(len(result.query), 1)
        self.assertEqual(result.query[0], (0x01, mp.INT8))

    def test_parse_registers_error(self):
        # 0x30 = WRITE_ERROR, register 0x05, error code 0x01
        data = bytes([0x30, 0x05, 0x01])
        result = protocol.parse_registers(data)

        self.assertEqual(len(result.errors), 1)
        self.assertEqual(result.errors[0], (0x05, 0x01))

    def test_parse_registers_mixed(self):
        # Response followed by query
        # 0x21 = REPLY INT8, count 1, register 0x00 (MODE), value 10
        # 0x11 = READ INT8, count 1, register 0x01
        data = bytes([0x21, 0x00, 0x0a, 0x11, 0x01])
        result = protocol.parse_registers(data)

        self.assertEqual(len(result.response), 1)
        self.assertEqual(result.response[0x00], 10)  # MODE is int
        self.assertEqual(len(result.query), 1)
        self.assertEqual(result.query[0], (0x01, mp.INT8))


if __name__ == '__main__':
    unittest.main()
