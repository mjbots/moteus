#!/usr/bin/python3 -B

# Copyright 2026 mjbots Robotic Systems, LLC.  info@mjbots.com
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

"""Test that the mpat CLI tool runs and produces output."""

import json
import math
import os
import re
import subprocess
import unittest

from bazel_tools.tools.python.runfiles import runfiles


class MpatTest(unittest.TestCase):
    def setUp(self):
        self.runfiles = runfiles.Create()
        self.mpat = self.runfiles.Rlocation(
            "com_github_mjbots_moteus/utils/mpat")

    def run_mpat(self, *args):
        """Run the mpat CLI with the given arguments and return the
        subprocess result."""
        result = subprocess.run(
            [self.mpat] + list(args),
            capture_output=True,
            text=True
        )
        return result

    def run_mpat_json(self, *args):
        """Run the mpat CLI with --json and return parsed JSON output.

        Returns None if the analysis returned null."""
        result = self.run_mpat('--json', *args)
        self.assertEqual(result.returncode, 0, result.stderr)
        data = json.loads(result.stdout)
        return data

    def assertFieldAlmostEqual(self, data, field, expected, places=1):
        """Assert that a field in the JSON output is approximately equal
        to the expected value."""
        self.assertIsNotNone(data, "Analysis returned null")
        self.assertIn(field, data)
        self.assertAlmostEqual(data[field], expected, places=places,
                               msg=f"{field}: {data[field]} != {expected}")

    def assertFieldGreater(self, data, field, value):
        """Assert that a field in the JSON output is greater than a
        value."""
        self.assertIsNotNone(data, "Analysis returned null")
        self.assertIn(field, data)
        self.assertGreater(data[field], value,
                           msg=f"{field}: {data[field]} not > {value}")

    def assertFieldLess(self, data, field, value):
        """Assert that a field in the JSON output is less than a
        value."""
        self.assertIsNotNone(data, "Analysis returned null")
        self.assertIn(field, data)
        self.assertLess(data[field], value,
                        msg=f"{field}: {data[field]} not < {value}")

    def assertFieldEqual(self, data, field, expected):
        """Assert that a field in the JSON output is exactly equal to
        the expected value."""
        self.assertIsNotNone(data, "Analysis returned null")
        self.assertIn(field, data)
        self.assertEqual(data[field], expected,
                         msg=f"{field}: {data[field]} != {expected}")

    def assertLimitingFactor(self, data, expected):
        """Assert that the analysis reports the given limiting
        factor."""
        self.assertFieldEqual(data, "limiting_factor", expected)

    def test_help(self):
        """Test that --help produces output."""
        result = self.run_mpat("--help")
        self.assertEqual(result.returncode, 0)
        self.assertIn("moteus Performance Analysis Tool", result.stdout)
        self.assertIn("--analysis", result.stdout)

    def test_max_torque(self):
        """Test max_torque analysis produces valid output."""
        result = self.run_mpat(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "10")
        self.assertEqual(result.returncode, 0)
        self.assertIn("Nm", result.stdout)

    def test_json_output(self):
        """Test JSON output format."""
        data = self.run_mpat_json(
            "--analysis", "max_current",
            "--controller", "moteus-x1",
            "--voltage", "48")
        self.assertIsNotNone(data)
        self.assertIn("phase_current", data)
        # At stall, the default velocity, the x1's junction estimate
        # binds before its board temperature.
        self.assertLimitingFactor(data, "max_junction_temp")

    def test_json_output_no_limiting_factor(self):
        """An operating point has no limiting factor, so none is
        reported."""
        data = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "5",
            "--torque", "0.1")
        self.assertIsNotNone(data)
        self.assertNotIn("limiting_factor", data)

    def test_fw_off_max_velocity(self):
        """FW off: max_velocity is back-EMF limited."""
        data = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--torque", "0",
            "--field_weakening", "off",
            "--motor_cooling", "max")
        self.assertFieldAlmostEqual(data, "velocity", 102.0, places=0)
        self.assertLimitingFactor(data, "back_emf")

    def test_fw_on_max_velocity_extended(self):
        """FW on with max cooling: velocity extends beyond base speed."""
        data = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--torque", "0",
            "--field_weakening", "on",
            "--motor_cooling", "max")
        self.assertFieldGreater(data, "velocity", 101)

    def test_fw_on_below_base_speed_no_effect(self):
        """FW on at low speed: same torque as FW off."""
        off = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "10",
            "--field_weakening", "off")
        on = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "10",
            "--field_weakening", "on")
        self.assertAlmostEqual(off["torque"], on["torque"], places=2)
        self.assertEqual(off["limiting_factor"], on["limiting_factor"])

    def test_fw_off_above_base_speed_null(self):
        """FW off above base speed: analysis returns null."""
        data = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "150",
            "--field_weakening", "off")
        self.assertIsNone(data)

    def test_fw_on_above_base_speed_torque(self):
        """FW on above base speed: non-zero torque is achievable."""
        data = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "150",
            "--field_weakening", "on",
            "--motor_cooling", "max",
            "--time", "2")
        self.assertFieldGreater(data, "torque", 0)

    def test_fw_d_current_above_base_speed(self):
        """Operating point above base speed has non-zero d_current."""
        data = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "120",
            "--torque", "0.1",
            "--field_weakening", "on")
        self.assertFieldLess(data, "d_current", 0)
        self.assertFieldGreater(data, "q_current", 0)
        # phase_current = sqrt(d^2 + q^2) > q_current
        self.assertGreater(data["phase_current"], data["q_current"])

    def test_fw_d_current_below_base_speed(self):
        """Operating point below base speed has zero d_current."""
        data = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "50",
            "--torque", "0.1",
            "--field_weakening", "on")
        self.assertFieldEqual(data, "d_current", 0)

    def test_fw_copper_loss_increases_above_base(self):
        """Copper loss is higher with FW above base speed due to d-axis."""
        below = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "50",
            "--torque", "0.1",
            "--field_weakening", "on")
        above = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "120",
            "--torque", "0.1",
            "--field_weakening", "on")
        self.assertGreater(above["copper_loss"], below["copper_loss"])

    def test_fw_high_torque_above_base_speed_infeasible(self):
        """FW on: operating point with high torque in FW region is
        infeasible due to voltage limit."""
        # At velocity=130 (above base ~101 Hz), the voltage needed for
        # torque=0.9 exceeds the available phase voltage, while 0.8
        # still fits.  The short duration with maximum cooling keeps
        # the thermal checks, which are reported in preference to the
        # voltage limit, out of the way.
        args = ["--analysis", "operating_point",
                "--controller", "moteus-x1",
                "--motor", "mj5208",
                "--voltage", "24",
                "--velocity", "130",
                "--field_weakening", "on",
                "--motor_cooling", "max",
                "--time", "2"]
        feasible = self.run_mpat_json(*args, "--torque", "0.8")
        infeasible = self.run_mpat_json(*args, "--torque", "0.9")
        self.assertIsNotNone(feasible)
        self.assertIsNotNone(infeasible)
        self.assertNotIn("infeasible_reason", feasible)
        self.assertFieldEqual(infeasible, "infeasible_reason", "back_emf")

    def test_fw_max_torque_reduced_above_base_speed(self):
        """FW on: max torque in FW region is less than below base speed."""
        below = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "50",
            "--field_weakening", "on",
            "--motor_cooling", "max",
            "--time", "2")
        above = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "130",
            "--field_weakening", "on",
            "--motor_cooling", "max",
            "--time", "2")
        self.assertIsNotNone(below)
        self.assertIsNotNone(above)
        self.assertGreater(below["torque"], above["torque"])
        self.assertLimitingFactor(above, "back_emf")

    def test_fw_max_velocity_lower_with_torque(self):
        """FW on: max velocity with significant torque is lower than with
        zero torque.  Uses enough torque (0.5 Nm) to ensure the thermal
        or voltage feasibility limit is binding rather than both cases
        hitting the board voltage ceiling."""
        zero = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "14",
            "--torque", "0",
            "--field_weakening", "on",
            "--motor_cooling", "max",
            "--controller_cooling", "max")
        nonzero = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "14",
            "--torque", "0.5",
            "--field_weakening", "on",
            "--motor_cooling", "max",
            "--controller_cooling", "max")
        self.assertIsNotNone(zero)
        self.assertIsNotNone(nonzero)
        # With the controller cooled, the voltage the torque takes is
        # what lowers the top speed.
        self.assertGreater(zero["velocity"], nonzero["velocity"])
        self.assertLimitingFactor(zero, "back_emf")
        self.assertLimitingFactor(nonzero, "back_emf")

    def test_fw_odrive_no_field_weakening(self):
        """ODrive controllers don't support field weakening, so
        FW-on and FW-off should give identical results."""
        off = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "odrive-s1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--torque", "0",
            "--field_weakening", "off",
            "--motor_cooling", "max")
        on = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "odrive-s1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--torque", "0",
            "--field_weakening", "on",
            "--motor_cooling", "max")
        self.assertIsNotNone(off)
        self.assertIsNotNone(on)
        self.assertAlmostEqual(off["velocity"], on["velocity"], places=4)
        self.assertLimitingFactor(off, "back_emf")
        self.assertLimitingFactor(on, "back_emf")


    # --- Winding resistance temperature tests ---

    COPPER_TEMPCO = 0.00393

    # Phase resistance 0.1 ohm, 2 C/W, 100 J/C.
    WINDING_MOTOR = [
        "--controller", "moteus-x1",
        "--motor", "model",
        "--motor.kv", "100", "--motor.r", "0.2", "--motor.l_d", "1e-4",
        "--motor.thermal_r", "2", "--motor.thermal_c", "100",
        "--motor.poles", "14",
        "--voltage", "24"]

    # Phase resistance 1 ohm at a low voltage, so the resistive drop
    # limits the current at zero velocity.
    IR_LIMITED_MOTOR = [
        "--controller", "moteus-x1",
        "--motor", "model",
        "--motor.kv", "100", "--motor.r", "2", "--motor.l_d", "1e-4",
        "--motor.thermal_r", "2", "--motor.thermal_c", "100",
        "--motor.poles", "14",
        "--voltage", "12"]

    # A moteus-c1 at 48V, whose 150W power limit is reached before its
    # 20A current limit or the motor temperature limit (its FET
    # junction limit, which at a stall comes first, is lifted).
    POWER_LIMITED_MOTOR = [
        "--controller", "moteus-c1",
        "--controller_cooling", "max",
        "--max_junction_temp", "5000",
        "--motor", "model",
        "--motor.kv", "100", "--motor.r", "1.0", "--motor.l_d", "1e-4",
        "--motor.thermal_r", "0.5", "--motor.thermal_c", "1000",
        "--motor.poles", "14",
        "--voltage", "48"]

    def resistance_ratio(self, temp):
        """The winding resistance at `temp` relative to that at 25C."""
        return 1 + self.COPPER_TEMPCO * (temp - 25)

    def electrical_power(self, data):
        return (data["copper_loss"] + data["iron_loss"] +
                data["mechanical_power"])

    def test_winding_copper_loss_at_temperature(self):
        """Copper loss uses the resistance at the winding temperature
        the operating point reaches, from the 25C value."""
        data = self.run_mpat_json(
            "--analysis", "operating_point", *self.WINDING_MOTOR,
            "--velocity", "0", "--torque", "1")
        self.assertIsNotNone(data)
        current = data["phase_current"]
        temp = data["motor_temp"]
        r25 = 0.2 / 2
        expected = 1.5 * current * current * r25 * self.resistance_ratio(temp)
        self.assertAlmostEqual(data["copper_loss"], expected, places=6)
        # At zero velocity the copper loss is all of it, and in steady
        # state the rise is that loss times the thermal resistance.
        self.assertAlmostEqual(temp, 25 + data["copper_loss"] * 2, places=6)
        self.assertGreater(temp, 70)

    def test_winding_temperature_with_ambient_and_iron_loss(self):
        """With an ambient other than 25C and iron loss, the winding
        temperature and copper loss are still self consistent."""
        data = self.run_mpat_json(
            "--analysis", "operating_point", *self.WINDING_MOTOR,
            "--motor.d0", "0.01",
            "--ambient_temp", "40",
            "--velocity", "5", "--torque", "1")
        self.assertIsNotNone(data)
        current = data["phase_current"]
        temp = data["motor_temp"]
        self.assertGreater(data["iron_loss"], 0.1)
        self.assertAlmostEqual(
            data["copper_loss"],
            1.5 * current * current * 0.1 * self.resistance_ratio(temp),
            places=6)
        self.assertAlmostEqual(
            temp, 40 + (data["copper_loss"] + data["iron_loss"]) * 2,
            places=6)

    def test_winding_transient_temperature(self):
        """Over a finite time, the rise is the loss at the final
        temperature times the transient thermal gain."""
        data = self.run_mpat_json(
            "--analysis", "operating_point", *self.WINDING_MOTOR,
            "--velocity", "0", "--torque", "1", "--time", "60")
        self.assertIsNotNone(data)
        current = data["phase_current"]
        temp = data["motor_temp"]
        gain = 2 * (1 - math.exp(-60 / (2 * 100)))
        self.assertAlmostEqual(
            data["copper_loss"],
            1.5 * current * current * 0.1 * self.resistance_ratio(temp),
            places=6)
        self.assertAlmostEqual(temp, 25 + data["copper_loss"] * gain,
                               places=6)
        self.assertLess(temp, 50)

    def test_winding_tempco_zero_matches_fixed_resistance(self):
        """With no tempco the copper loss uses the 25C resistance."""
        data = self.run_mpat_json(
            "--analysis", "operating_point", *self.WINDING_MOTOR,
            "--velocity", "0", "--torque", "1", "--motor.r_tempco", "0")
        self.assertIsNotNone(data)
        current = data["phase_current"]
        self.assertAlmostEqual(data["copper_loss"],
                               1.5 * current * current * 0.1, places=6)

    def test_winding_hot_reduces_thermally_limited_torque(self):
        """When the motor temperature is the limit, the winding is at
        its maximum temperature, so less torque is available than with
        the 25C resistance."""
        hot = self.run_mpat_json(
            "--analysis", "max_torque", *self.WINDING_MOTOR, "--velocity", "1")
        fixed = self.run_mpat_json(
            "--analysis", "max_torque", *self.WINDING_MOTOR, "--velocity", "1",
            "--motor.r_tempco", "0")
        self.assertIsNotNone(hot)
        self.assertIsNotNone(fixed)
        self.assertLimitingFactor(hot, "max_motor_temp")
        self.assertLimitingFactor(fixed, "max_motor_temp")
        self.assertAlmostEqual(hot["motor_temp"], 80, places=0)
        self.assertLess(hot["torque"], 0.95 * fixed["torque"])

    def test_winding_thermal_limit_exact_at_zero_velocity(self):
        """At zero velocity the thermally limited current is solved
        exactly, so the winding ends at exactly the maximum
        temperature, including with an ambient other than 25C."""
        data = self.run_mpat_json(
            "--analysis", "max_torque", *self.WINDING_MOTOR,
            "--velocity", "0", "--ambient_temp", "40")
        self.assertIsNotNone(data)
        self.assertLimitingFactor(data, "max_motor_temp")
        self.assertAlmostEqual(data["motor_temp"], 80, places=6)
        self.assertAlmostEqual(data["copper_loss"], (80 - 40) / 2, places=6)
        current = data["phase_current"]
        self.assertAlmostEqual(
            data["copper_loss"],
            1.5 * current * current * 0.1 * self.resistance_ratio(80),
            places=6)

    def test_winding_cool_voltage_limited_unchanged(self):
        """A voltage limited point over a short duration leaves the
        winding near ambient, so the tempco barely matters there."""
        args = ["--analysis", "max_torque", *self.WINDING_MOTOR,
                "--velocity", "30", "--time", "0.1"]
        hot = self.run_mpat_json(*args)
        fixed = self.run_mpat_json(*args, "--motor.r_tempco", "0")
        self.assertIsNotNone(hot)
        self.assertIsNotNone(fixed)
        self.assertLimitingFactor(hot, "back_emf")
        self.assertLimitingFactor(fixed, "back_emf")
        self.assertLess(hot["motor_temp"], 26)
        self.assertAlmostEqual(hot["torque"], fixed["torque"], places=2)

    def test_winding_ir_limited_current_at_zero_velocity(self):
        """At zero velocity with the resistive drop as the limit, the
        drop at the winding temperature that current produces is the
        same as the drop at 25C with no tempco, which is the available
        voltage."""
        args = ["--analysis", "max_torque", *self.IR_LIMITED_MOTOR,
                "--velocity", "0", "--time", "60"]
        hot = self.run_mpat_json(*args)
        fixed = self.run_mpat_json(*args, "--motor.r_tempco", "0")
        self.assertIsNotNone(hot)
        self.assertIsNotNone(fixed)
        self.assertLimitingFactor(hot, "back_emf")
        self.assertLimitingFactor(fixed, "back_emf")
        self.assertGreater(hot["motor_temp"], 35)
        self.assertAlmostEqual(
            hot["phase_current"] * self.resistance_ratio(hot["motor_temp"]),
            fixed["phase_current"], places=6)

    def test_winding_controller_power_limited_at_zero_velocity(self):
        """At zero velocity with the controller power as the limit,
        the copper loss is exactly that power, at the winding
        temperature it produces."""
        args = ["--analysis", "max_torque", *self.POWER_LIMITED_MOTOR,
                "--velocity", "0", "--time", "10"]
        hot = self.run_mpat_json(*args)
        fixed = self.run_mpat_json(*args, "--motor.r_tempco", "0")
        self.assertIsNotNone(hot)
        self.assertIsNotNone(fixed)
        self.assertLimitingFactor(hot, "max_controller_power")
        self.assertLimitingFactor(fixed, "max_controller_power")
        self.assertAlmostEqual(hot["copper_loss"], 150, places=6)
        self.assertAlmostEqual(fixed["copper_loss"], 150, places=6)
        self.assertAlmostEqual(
            hot["phase_current"],
            fixed["phase_current"] /
            math.sqrt(self.resistance_ratio(hot["motor_temp"])),
            places=6)

    def test_winding_max_torque_continuous_at_zero_velocity(self):
        """The exact zero velocity solution agrees with the numerical
        one used at any other velocity, for each limit."""
        cases = [
            ("thermal", self.WINDING_MOTOR, [],
             "max_motor_temp"),
            ("ir_drop", self.IR_LIMITED_MOTOR, ["--time", "60"],
             "back_emf"),
            ("controller_power", self.POWER_LIMITED_MOTOR, ["--time", "10"],
             "max_controller_power"),
        ]
        for name, motor, extra, limit in cases:
            with self.subTest(limit=name):
                args = ["--analysis", "max_torque", *motor, *extra]
                zero = self.run_mpat_json(*args, "--velocity", "0")
                moving = self.run_mpat_json(*args, "--velocity", "0.001")
                self.assertIsNotNone(zero)
                self.assertIsNotNone(moving)
                self.assertLimitingFactor(zero, limit)
                self.assertLimitingFactor(moving, limit)
                self.assertAlmostEqual(zero["torque"], moving["torque"],
                                       places=2)

    def test_winding_negative_tempco_rejected(self):
        """A negative resistance tempco would take the resistance to
        zero at some temperature, so the custom model rejects it."""
        result = self.run_mpat(
            "--analysis", "max_torque", *self.WINDING_MOTOR,
            "--velocity", "0", "--motor.r_tempco", "-0.001")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("--motor.r_tempco must be 0 or more", result.stderr)

    def test_winding_max_velocity_without_quadratic_drag(self):
        """The motor temperature limited velocity is found with no
        quadratic drag term, as well as with a tiny one.  Solving
        the quadratic by dividing by d1 gave NaN there, so the search
        fell back to the electrical limit."""
        args = ["--analysis", "max_velocity", *self.WINDING_MOTOR,
                "--torque", "0.3", "--motor.d0", "0.5"]
        none = self.run_mpat_json(*args, "--motor.d1", "0")
        tiny = self.run_mpat_json(*args, "--motor.d1", "1e-12")
        self.assertIsNone(none.get("infeasible_reason"))
        self.assertLimitingFactor(none, "max_motor_temp")
        self.assertLimitingFactor(tiny, "max_motor_temp")
        self.assertAlmostEqual(none["velocity"], tiny["velocity"], places=6)

    def test_winding_controller_power_limited_max_velocity(self):
        """The controller power limited velocity accounts for the
        copper loss at the winding temperature that velocity produces,
        so the electrical power there is exactly the limit, and the
        velocity is lower than with no tempco."""
        args = ["--analysis", "max_velocity",
                *self.POWER_LIMITED_MOTOR,
                "--motor.r", "0.4",
                "--motor.thermal_r", "1", "--motor.thermal_c", "300",
                "--motor.d0", "0.01", "--motor.d1", "0.0005",
                "--torque", "0.5"]
        for fw, places in [("off", 6), ("on", 1)]:
            with self.subTest(field_weakening=fw):
                hot = self.run_mpat_json(*args, "--field_weakening", fw)
                fixed = self.run_mpat_json(
                    *args, "--field_weakening", fw, "--motor.r_tempco", "0")
                self.assertIsNotNone(hot)
                self.assertIsNotNone(fixed)
                self.assertLimitingFactor(hot, "max_controller_power")
                self.assertLimitingFactor(fixed, "max_controller_power")
                self.assertIsNone(hot.get("infeasible_reason"))
                self.assertAlmostEqual(self.electrical_power(hot), 150,
                                       places=places)
                self.assertAlmostEqual(self.electrical_power(fixed), 150,
                                       places=places)
                self.assertGreater(hot["motor_temp"], 40)
                self.assertLess(hot["velocity"], fixed["velocity"] - 0.1)

    def test_winding_thermal_runaway_infeasible(self):
        """If the copper loss grows with temperature faster than the
        cooling removes it, there is no steady temperature."""
        data = self.run_mpat_json(
            "--analysis", "operating_point", *self.WINDING_MOTOR,
            "--motor.thermal_r", "1000",
            "--velocity", "0", "--torque", "1")
        self.assertIsNotNone(data)
        self.assertIsNone(data["motor_temp"])
        self.assertIn("Motor thermal runaway", data["infeasible_reason"])

    def test_winding_thermal_runaway_finite_time_infeasible(self):
        """Over a finite time, a runaway is reported as exceeding the
        maximum temperature."""
        data = self.run_mpat_json(
            "--analysis", "operating_point", *self.WINDING_MOTOR,
            "--motor.thermal_r", "1000",
            "--velocity", "0", "--torque", "1", "--time", "2000")
        self.assertIsNotNone(data)
        self.assertIsNone(data["motor_temp"])
        self.assertEqual(
            data["infeasible_reason"],
            "Motor temperature exceeds maximum 80.0 (thermal runaway)")

    # --- Inductance saturation tests ---

    def test_saturation_increases_max_velocity(self):
        """Inductance saturation should extend max FW velocity because
        higher effective L_d at negative i_d increases id_char.  Less
        i_d is then needed at a given speed, so the d axis copper loss
        that sets the motor temperature limit is reached later."""
        no_sat = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "14",
            "--torque", "0",
            "--field_weakening", "on",
            "--motor_cooling", "none",
            "--motor.r_tempco", "0",
            "--motor.ld_scale", "0")
        sat = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "14",
            "--torque", "0",
            "--field_weakening", "on",
            "--motor_cooling", "none",
            "--motor.r_tempco", "0",
            "--motor.ld_scale", "-3.6e-6")
        self.assertIsNotNone(no_sat)
        self.assertIsNotNone(sat)
        self.assertFieldAlmostEqual(no_sat, "velocity", 58.8, places=0)
        self.assertFieldAlmostEqual(sat, "velocity", 68.4, places=0)
        self.assertLimitingFactor(no_sat, "max_motor_temp")
        self.assertLimitingFactor(sat, "max_motor_temp")

    def test_saturation_zero_scale_matches_base(self):
        """With ld_scale=0, results should match the unsaturated model."""
        base = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "24", "--velocity", "50",
            "--field_weakening", "on")
        with_zero = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "24", "--velocity", "50",
            "--field_weakening", "on",
            "--motor.ld_scale", "0")
        self.assertIsNotNone(base)
        self.assertIsNotNone(with_zero)
        self.assertAlmostEqual(base["torque"], with_zero["torque"],
                               places=4)

    def test_saturation_below_base_speed_no_effect(self):
        """Below base speed, i_d=0, so saturation has no effect."""
        no_sat = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "24", "--velocity", "50", "--torque", "0.1",
            "--field_weakening", "on",
            "--motor.ld_scale", "0")
        sat = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "24", "--velocity", "50", "--torque", "0.1",
            "--field_weakening", "on",
            "--motor.ld_scale", "-3.6e-6")
        self.assertIsNotNone(no_sat)
        self.assertIsNotNone(sat)
        self.assertAlmostEqual(no_sat["torque"], sat["torque"], places=4)
        self.assertFieldEqual(no_sat, "d_current", 0)
        self.assertFieldEqual(sat, "d_current", 0)

    def test_saturation_reduces_d_current_magnitude(self):
        """With saturation, L_d increases at negative i_d, increasing
        id_char, which means less i_d is needed for the same speed ratio."""
        no_sat = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "24", "--velocity", "120", "--torque", "0.1",
            "--field_weakening", "on",
            "--motor.ld_scale", "0")
        sat = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "model",
            "--motor.kv", "304", "--motor.r", "0.094",
            "--motor.l_d", "57.2e-6",
            "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
            "--motor.poles", "14",
            "--voltage", "24", "--velocity", "120", "--torque", "0.1",
            "--field_weakening", "on",
            "--motor.ld_scale", "-3.6e-6")
        self.assertIsNotNone(no_sat)
        self.assertIsNotNone(sat)
        # Saturation increases id_char, so less i_d needed (smaller magnitude)
        self.assertFieldAlmostEqual(no_sat, "d_current", -26.6, places=0)
        self.assertFieldAlmostEqual(sat, "d_current", -14.4, places=0)


    # --- FET junction temperature tests ---

    def test_n1_junction_temp_reported(self):
        """The moteus-n1 has a FET thermal model, so operating points
        report an estimated junction temperature above the board
        temperature."""
        data = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-n1",
            "--motor", "mj5208",
            "--voltage", "24", "--velocity", "5", "--torque", "0.5")
        self.assertIsNotNone(data)
        self.assertIn("junction_temp", data)
        self.assertIn("fet_loss", data)
        self.assertGreater(data["junction_temp"], data["controller_temp"])
        self.assertGreater(data["fet_loss"], 0)
        self.assertLess(data["fet_loss"], data["controller_loss"])

    def test_no_junction_model(self):
        """Controllers without a FET thermal model report null."""
        data = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "odrive-s1",
            "--motor", "mj5208",
            "--voltage", "24", "--velocity", "5", "--torque", "0.5")
        self.assertIsNotNone(data)
        self.assertIsNone(data["junction_temp"])

    def test_n1_stall_hotter_than_rotating(self):
        """At stall one FET carries the full phase current, so the
        hottest junction is hotter than when rotating at the same
        current.  10 Hz is 70 Hz electrical, above where the losses
        are averaged."""
        stall = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-n1",
            "--motor", "mj5208",
            "--voltage", "24", "--velocity", "0", "--torque", "0.5")
        rotating = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-n1",
            "--motor", "mj5208",
            "--voltage", "24", "--velocity", "10", "--torque", "0.5")
        self.assertIsNotNone(stall)
        self.assertIsNotNone(rotating)
        self.assertGreater(stall["junction_temp"], rotating["junction_temp"])

    def test_n1_slow_rotation_is_locked(self):
        """As in the firmware, the losses are only averaged over a
        revolution above 50 Hz electrical.  Below that the firmware
        follows the phase currents, and a slowly turning rotor heats
        its FETs like a locked one."""
        args = ["--analysis", "max_torque",
                "--controller", "moteus-n1",
                "--motor", "mj5208",
                "--voltage", "48", "--time", "5"]

        def torque(velocity, *extra):
            data = self.run_mpat_json(*args, "--velocity", velocity, *extra)
            self.assertIsNotNone(data)
            self.assertLimitingFactor(data, "max_junction_temp")
            return data["torque"]

        # The mj5208 has 14 poles, so 50 Hz electrical is 7.14 Hz.
        locked = torque("0")
        self.assertAlmostEqual(torque("0.001"), locked, places=3)
        self.assertAlmostEqual(torque("7"), locked, places=3)
        self.assertGreater(torque("7.2"), locked + 0.1)

        # The threshold is on the rotor, behind the gear reduction.
        self.assertAlmostEqual(torque("3.5", "--gear_reduction", "2"),
                               2 * locked, places=3)
        self.assertGreater(torque("3.6", "--gear_reduction", "2"),
                           2 * locked + 0.2)

    def test_n1_max_velocity_slow_enough_to_be_locked(self):
        """The max velocity search evaluates the junction for a
        rotating motor.  When the velocity it finds is slow enough to
        count as a locked rotor, the junction is checked again there.
        A motor with very large drag is limited by controller power to
        about 5 Hz, 35 Hz electrical.  At 0.5 Nm the locked rotor
        junction is within its limit, and is the one reported.  At
        0.9 Nm only the rotating one is, so no velocity is feasible."""
        args = ["--analysis", "max_velocity",
                "--controller", "moteus-n1",
                "--motor", "model",
                "--motor.kv", "304", "--motor.r", "0.047",
                "--motor.l_d", "2.6e-5", "--motor.l_q", "4.58e-5",
                "--motor.thermal_r", "4.55", "--motor.thermal_c", "164.59",
                "--motor.poles", "14", "--motor.d0", "20",
                "--voltage", "48", "--time", "5"]

        light = self.run_mpat_json(*args, "--torque", "0.5")
        self.assertIsNotNone(light)
        self.assertIsNone(light.get("infeasible_reason"))
        self.assertLimitingFactor(light, "max_controller_power")
        self.assertLess(light["velocity"], 7.0)
        point = self.run_mpat_json(
            *args, "--analysis", "operating_point",
            "--velocity", str(light["velocity"]), "--torque", "0.5")
        self.assertAlmostEqual(light["junction_temp"],
                               point["junction_temp"], places=6)
        rotating = self.run_mpat_json(
            *args, "--analysis", "operating_point",
            "--velocity", "10", "--torque", "0.5")
        self.assertGreater(light["junction_temp"],
                           rotating["junction_temp"] + 10.0)

        heavy = self.run_mpat_json(*args, "--torque", "0.9")
        self.assertIsNotNone(heavy)
        self.assertIsNotNone(heavy.get("infeasible_reason"))

    def test_n1_stall_worst_angle(self):
        """A locked rotor is evaluated at its worst angle, so for the
        same current it is hotter than rotating even for a short
        duration.  Both stay below 200C, where the Rds(on) temperature
        feedback stops."""
        args = ["--analysis", "operating_point",
                "--controller", "moteus-n1",
                "--torque", "2", "--time", "10"]
        stall = self.run_mpat_json(*args, "--velocity", "0")
        rotating = self.run_mpat_json(*args, "--velocity", "10")
        self.assertIsNotNone(stall)
        self.assertIsNotNone(rotating)
        self.assertIsNone(stall.get("infeasible_reason"))
        self.assertLess(stall["junction_temp"], 200.0)
        self.assertGreater(stall["junction_temp"], rotating["junction_temp"])
        self.assertGreater(stall["fet_loss"], rotating["fet_loss"])

    def test_n1_fw_max_velocity_with_junction_limit(self):
        """With field weakening on, the max velocity search evaluates
        the junction for a rotating motor.  Evaluating the zero
        velocity end of the search as a locked rotor made the whole
        search fail and fall back to the electrical limit.  The limit
        sits between the rotating junction (about 107C here) and the
        locked rotor one at the same current (about 198C)."""
        args = ["--analysis", "max_velocity",
                "--controller", "moteus-n1",
                "--motor", "mj5208",
                "--voltage", "48", "--torque", "0.9", "--time", "5",
                "--max_junction_temp", "130"]
        fw_off = self.run_mpat_json(*args, "--field_weakening", "off")
        fw_on = self.run_mpat_json(*args, "--field_weakening", "on")
        self.assertIsNotNone(fw_off)
        self.assertIsNotNone(fw_on)
        self.assertIsNone(fw_on.get("infeasible_reason"))
        self.assertEqual(fw_on["limiting_factor"], "max_controller_power")
        self.assertAlmostEqual(fw_on["velocity"], fw_off["velocity"], places=1)

    def test_n1_junction_limits_max_current(self):
        """Lowering the junction limit below what the board thermistor
        would allow makes the junction the limiting factor."""
        base = self.run_mpat_json(
            "--analysis", "max_current",
            "--controller", "moteus-n1",
            "--voltage", "48", "--time", "5")
        limited = self.run_mpat_json(
            "--analysis", "max_current",
            "--controller", "moteus-n1",
            "--voltage", "48", "--time", "5",
            "--max_junction_temp", "90")
        self.assertIsNotNone(base)
        self.assertIsNotNone(limited)
        self.assertLess(limited["phase_current"], base["phase_current"])
        self.assertEqual(limited["limiting_factor"],
                         "max_junction_temp")
        self.assertFieldAlmostEqual(limited, "junction_temp", 90.0, places=0)
        self.assertLess(limited["controller_temp"], base["controller_temp"])

    def test_operating_point_max_controller_temp_override(self):
        """The operating point is checked against the configured
        controller temperature limit, not the controller default.
        Only the last failing check is reported, so the junction limit
        is raised out of the way."""
        args = ["--analysis", "operating_point",
                "--controller", "moteus-n1",
                "--torque", "4", "--time", "10",
                "--max_junction_temp", "5000"]
        default = self.run_mpat_json(*args)
        lowered = self.run_mpat_json(*args, "--max_controller_temp", "35")
        self.assertIsNotNone(default)
        self.assertIsNotNone(lowered)
        self.assertIn("exceeds maximum 60.0", default["infeasible_reason"])
        self.assertIn("exceeds maximum 35.0", lowered["infeasible_reason"])

        raised = self.run_mpat_json(*args, "--max_controller_temp", "100")
        self.assertIsNotNone(raised)
        self.assertNotIn("Controller temperature",
                         raised.get("infeasible_reason") or "")

    def test_operating_point_max_motor_temp_override(self):
        """The operating point is checked against the configured motor
        temperature limit, not the motor default.  Only the last
        failing check is reported, so the controller limits are raised
        out of the way."""
        data = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-n1",
            "--motor", "mj5208",
            "--voltage", "24", "--velocity", "5", "--torque", "0.5",
            "--max_controller_temp", "500",
            "--max_junction_temp", "500",
            "--max_motor_temp", "20")
        self.assertIsNotNone(data)
        self.assertIn("Motor temperature", data["infeasible_reason"])
        self.assertIn("exceeds maximum 20.0", data["infeasible_reason"])

    def test_fet_thermal_constants_match_firmware(self):
        """Each controller's fetThermal constants in mpat match the
        FetThermalParams set for that board in fw/moteus_hw.cc.  The
        firmware sets them in the branch opened by a "// moteus-NAME"
        comment, where NAME is the mpat controller name."""
        result = self.run_mpat('--dump_fet_thermal')
        self.assertEqual(result.returncode, 0, result.stderr)
        mpat = json.loads(result.stdout)

        path = self.runfiles.Rlocation(
            "com_github_mjbots_moteus/fw/moteus_hw.cc")
        with open(path) as f:
            source = f.read()
        firmware = {}
        # Split into (board name, text of its branch) pairs.
        parts = re.split(r'^\s*// (moteus-[\w.]+)\s*$', source,
                         flags=re.MULTILINE)
        for name, text in zip(parts[1::2], parts[2::2]):
            params = {}
            for key, value in re.findall(
                    r'result\.fet_thermal\.(\w+)\s*=\s*([^;]+);', text):
                numbers = [float(x) for x in re.findall(
                    r'[-+]?[0-9.]+(?:e[-+]?[0-9]+)?', value)]
                is_array = value.strip().startswith('{')
                params[key] = numbers if is_array else numbers[0]
            if params:
                firmware[name] = params

        self.assertTrue(firmware, "no FET thermal constants found in "
                        "fw/moteus_hw.cc")
        # These come from other firmware configuration, not
        # FetThermalParams.  maxJunctionTemp is checked in
        # test_max_junction_temp_matches_firmware.
        mpat_only = {'gate', 'shunt_ohm', 'maxJunctionTemp'}
        self.assertEqual(sorted(firmware), sorted(mpat))
        for name, fw_params in firmware.items():
            mpat_params = {k: v for k, v in mpat[name].items()
                           if k not in mpat_only}
            self.assertEqual(sorted(fw_params), sorted(mpat_params), name)
            for key, fw_value in fw_params.items():
                fw_list = fw_value if isinstance(fw_value, list) else [fw_value]
                mpat_value = mpat_params[key]
                mpat_list = (mpat_value if isinstance(mpat_value, list)
                             else [mpat_value])
                self.assertEqual(len(fw_list), len(mpat_list), f"{name} {key}")
                for a, b in zip(fw_list, mpat_list):
                    self.assertTrue(math.isclose(a, b, rel_tol=1e-6),
                                    f"{name} {key}: firmware {fw_value} "
                                    f"mpat {mpat_value}")

    def test_max_junction_temp_matches_firmware(self):
        """Each controller's maxJunctionTemp in mpat is 40% of the way
        through the firmware's default junction derating band, from
        fet_junction_fault_temperature and
        fet_junction_temperature_margin in fw/bldc_servo_structs.h."""
        result = self.run_mpat('--dump_fet_thermal')
        self.assertEqual(result.returncode, 0, result.stderr)
        mpat = json.loads(result.stdout)

        path = self.runfiles.Rlocation(
            "com_github_mjbots_moteus/fw/bldc_servo_structs.h")
        with open(path) as f:
            source = f.read()
        number = r'([-+]?[0-9.]+)f'
        margin = float(re.search(
            r'float fet_junction_temperature_margin\s*=\s*' + number + ';',
            source).group(1))
        # A chain of "(g_measured_hw_family == N) ? VALUE :" ending in
        # the default for every other family.
        fault_expr = re.search(
            r'float fet_junction_fault_temperature\s*=([^;]+);',
            source).group(1)
        fault_by_family = {
            int(family): float(value) for family, value in re.findall(
                r'g_measured_hw_family\s*==\s*(\d+)\)\s*\?\s*' + number,
                fault_expr)}
        fault_default = float(re.search(number + r'\s*$',
                                        fault_expr.strip()).group(1))

        # The hardware family of each controller, as in fw/moteus_hw.cc.
        families = {'moteus-r4': 0, 'moteus-n1': 1, 'moteus-c1': 2,
                    'moteus-x1': 3, 'moteus-r5': 4}
        self.assertEqual(sorted(families), sorted(mpat))
        for name, family in families.items():
            fault = fault_by_family.get(family, fault_default)
            expected = fault - margin + 0.4 * margin
            self.assertAlmostEqual(mpat[name]['maxJunctionTemp'], expected,
                                   places=6, msg=name)

    # --- FET conduction network tests ---
    #
    # These check mpat's network model against independent solutions
    # of the same equations as the firmware (fw/fet_thermal_model.h),
    # as rises over ambient: the six pads, the copper at the
    # thermistor (6), the board (7), and with a spreader, a second run
    # with it on the pads (8),
    #
    #   C dx/dt = P - G x
    #
    # with the thermistor's reading following node 6 through a lag, and
    # each FET's estimate the hotter of the runs.

    def fet_constants(self, name='moteus-n1'):
        result = self.run_mpat('--dump_fet_thermal')
        self.assertEqual(result.returncode, 0, result.stderr)
        return json.loads(result.stdout)[name]

    def dump_junction(self, **op):
        op = dict({'controller': 'moteus-n1', 'voltage': 36, 'pwm': 20000,
                   'phase_current': 22, 'velocity': 0, 'board_temp': 50,
                   'time': None}, **op)
        result = self.run_mpat('--dump_fet_junction', json.dumps(op))
        self.assertEqual(result.returncode, 0, result.stderr)
        return json.loads(result.stdout)

    @staticmethod
    def board_matrix(fet, spreader):
        """The network's conductance matrix and each node's heat
        capacity, with or without the spreader."""
        n = 9 if spreader else 8
        G = [[0.0] * n for _ in range(n)]

        def link(a, b, g):
            G[a][a] += g
            G[b][b] += g
            G[a][b] -= g
            G[b][a] -= g
        for i in range(6):
            link(i, 6, fet['g_pad_thermistor_W_per_K'][i])
            G[i][i] += fet['g_pad_ambient_W_per_K'][i]
            if spreader:
                link(i, 8, fet['g_pad_spreader_W_per_K'])
        for k in range(fet['network_couplings']):
            link(fet['coupling_a'][k], fet['coupling_b'][k],
                 fet['coupling_W_per_K'][k])
        link(6, 7, fet['g_thermistor_board_W_per_K'])
        G[6][6] += fet['g_thermistor_ambient_W_per_K']
        G[7][7] += fet['g_board_ambient_W_per_K']
        capacity = [fet['c_pad_J_per_K']] * 6 + [
            fet['c_thermistor_J_per_K'], fet['c_board_J_per_K']]
        if spreader:
            G[8][8] += fet['g_spreader_ambient_W_per_K']
            capacity.append(fet['c_spreader_J_per_K'])
        return G, capacity

    @staticmethod
    def runs(fet):
        if fet.get('g_pad_spreader_W_per_K', 0.0) > 0.0:
            return [False, True]
        return [False]

    @staticmethod
    def solve(G, rhs):
        n = len(rhs)
        a = [row[:] + [rhs[i]] for i, row in enumerate(G)]
        for c in range(n):
            for r in range(c + 1, n):
                f = a[r][c] / a[c][c]
                for k in range(c, n + 1):
                    a[r][k] -= f * a[c][k]
        x = [0.0] * n
        for r in reversed(range(n)):
            x[r] = (a[r][n] - sum(a[r][k] * x[k]
                                  for k in range(r + 1, n))) / a[r][r]
        return x

    @staticmethod
    def locked_rotor_losses(fet, voltage, pwm, current, angle_deg, junction):
        """The firmware loss model at a locked rotor, with every leg
        at 50% duty and switching, as mpat assumes."""
        def rds(tj):
            return fet['rds_on_25C_ohm'] * (
                1.0 + fet['rds_on_tempco_per_C'] *
                (min(max(tj, -55.0), 200.0) - 25.0))
        gate = fet['gate']
        qsw = fet['gate_switch_charge_coulomb']
        overlap_hs = qsw * (1.0 / gate['hs_source_A'] + 1.0 / gate['hs_sink_A'])
        overlap_ls = qsw * (1.0 / gate['ls_source_A'] + 1.0 / gate['ls_sink_A'])
        # The switching energies and the rate growth, zero when
        # absent, as in the firmware.
        kva = fet.get('switching_energy_J_per_V_A', 0.0)
        ka2 = fet.get('switching_energy_J_per_A2', 0.0)
        kd = fet.get('deadtime_diode_V_s', 0.0)
        rate = pwm * (1.0 + fet.get('hard_switching_per_Hz', 0.0) * pwm)
        leg = 0.5 * pwm * (fet.get('switching_energy_J', 0.0) +
                           fet.get('switching_energy_J_per_V', 0.0) * voltage)
        losses = [0.0] * 6
        for ch in range(3):
            i = current * math.cos(math.radians(angle_deg - 120.0 * ch))
            hs, ls = 2 * ch, 2 * ch + 1
            losses[hs] = i * i * (rds(junction[hs]) +
                                  fet['r_extra_ohm']) * 0.5 + leg
            losses[ls] = i * i * (rds(junction[ls]) + fet['r_extra_ohm'] +
                                  fet['shunt_ohm']) * 0.5 + leg
            overlap = overlap_hs if i >= 0 else overlap_ls
            hard, other = (hs, ls) if i >= 0 else (ls, hs)
            losses[hard] += (
                0.5 * voltage * abs(i) * overlap * rate *
                fet['switching_loss_scale'] +
                rate * (kva * voltage * abs(i) + ka2 * i * i))
            losses[other] += 2.0 * pwm * kd * abs(i)
        return losses

    def check_network_steady_state(self, name):
        """The steady junction temperatures mpat reports are, for each
        FET, the hotter of the runs solved for the losses it reports,
        and those losses are the loss model's at the reported junction
        temperatures.  No FET reads below the board."""
        fet = self.fet_constants(name)
        self.assertGreater(fet['network_couplings'], 0)
        data = self.dump_junction(controller=name)
        board = 50.0
        losses = data['losses']
        expected = [board] * 6
        for spreader in self.runs(fet):
            G, capacity = self.board_matrix(fet, spreader)
            x = self.solve(G, losses + [0.0] * (len(capacity) - 6))
            # In steady state the reading is at the thermistor's copper.
            for i in range(6):
                expected[i] = max(expected[i], board + x[i] - x[6] +
                                  losses[i] * fet['r_junction_pad_C_per_W'][i])
        for i in range(6):
            self.assertAlmostEqual(data['junction_temps'][i], expected[i],
                                   places=6)

        expected_losses = self.locked_rotor_losses(
            fet, 36, 20000, 22, data['angle_deg'], data['junction_temps'])
        for got, expected in zip(losses, expected_losses):
            self.assertTrue(math.isclose(got, expected, rel_tol=1e-3),
                            f"{got} != {expected}")
        temps = data['junction_temps']
        self.assertEqual(data['index'], temps.index(max(temps)))

    def test_n1_network_steady_state(self):
        self.check_network_steady_state('moteus-n1')

    def test_x1_spreader_steady_state(self):
        self.assertGreater(
            self.fet_constants('moteus-x1')['g_pad_spreader_W_per_K'], 0.0)
        self.check_network_steady_state('moteus-x1')

    def check_network_transient(self, name):
        """The closed form time response of each run's pads matches
        integrating it from the thermistor temperature, as the firmware
        does, for the losses mpat reports.  The junction stage is added
        on top in closed form, as mpat models it, rather than as the
        firmware's junction node coupled to the pad."""
        fet = self.fet_constants(name)
        t_end = 5.0
        data = self.dump_junction(controller=name, time=t_end, angle_deg=75)
        losses = data['losses']
        expected = [50.0] * 6
        for spreader in self.runs(fet):
            G, capacity = self.board_matrix(fet, spreader)
            n = len(capacity)
            x = [0.0] * n       # rises over ambient
            reading = 0.0
            lag = fet['thermistor_lag_s']
            q = losses + [0.0] * (n - 6)
            dt = 1e-3
            for step in range(int(round(t_end / dt))):
                dx = [(q[i] - sum(G[i][j] * x[j] for j in range(n))) /
                      capacity[i]
                      for i in range(n)]
                reading += dt * (x[6] - reading) / lag
                x = [x[i] + dt * dx[i] for i in range(n)]
            for i in range(6):
                r_jp = fet['r_junction_pad_C_per_W'][i] * (
                    1.0 - math.exp(-t_end / fet['tau_junction_pad_s'][i]))
                expected[i] = max(expected[i], 50.0 + x[i] - reading +
                                  losses[i] * r_jp)
        for i in range(6):
            self.assertAlmostEqual(data['junction_temps'][i], expected[i],
                                   delta=0.05)

    def test_n1_network_transient(self):
        self.check_network_transient('moteus-n1')

    def test_x1_spreader_transient(self):
        self.check_network_transient('moteus-x1')

    def test_n1_locked_rotor_worst_between_peak_angles(self):
        """With the network, a FET's neighbours heat it too, so a
        locked rotor is hottest where two phases share the current,
        between the six angles where one phase carries it all, as
        measured on the thermal fixture (around 75 deg on the n1)."""
        swept = self.dump_junction()
        offset = swept['angle_deg'] % 60.0
        self.assertGreater(offset, 5.0)
        self.assertLess(offset, 55.0)
        peak = max(self.dump_junction(angle_deg=60 * k)['junction_temp']
                   for k in range(6))
        self.assertGreater(swept['junction_temp'], peak + 1.0)

    # --- Voltage-limited torque tests ---

    def test_voltage_limits_torque_near_max_speed(self):
        """Near max speed, voltage headroom limits the achievable torque
        well below the thermal limit.  At 95% of max speed, the
        max_torque should be substantially less than at low speed."""
        low_speed = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-r4",
            "--motor", "mj5208",
            "--voltage", "14",
            "--velocity", "10")
        # max_velocity is ~57 Hz; 95% is ~54 Hz
        high_speed = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-r4",
            "--motor", "mj5208",
            "--voltage", "14",
            "--velocity", "54")
        self.assertIsNotNone(low_speed)
        self.assertIsNotNone(high_speed)
        # At 54 Hz, voltage limiting should reduce torque to less than
        # half of the low-speed value.
        self.assertGreater(low_speed["torque"], 0.1)
        self.assertLess(high_speed["torque"], low_speed["torque"] * 0.6)
        self.assertGreater(high_speed["torque"], 0)
        self.assertLimitingFactor(low_speed, "max_motor_temp")
        self.assertLimitingFactor(high_speed, "back_emf")

    def test_zero_torque_speed_matches_max_velocity(self):
        """The speed at which max_torque reaches zero should match the
        max_velocity analysis at zero torque."""
        max_vel = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-r4",
            "--motor", "mj5208",
            "--voltage", "14",
            "--torque", "0")
        self.assertIsNotNone(max_vel)
        self.assertLimitingFactor(max_vel, "back_emf")
        # Query max_torque just below max_velocity (round down to avoid
        # exceeding the getMaxVelocity gate).
        vel_str = f"{max_vel['velocity'] * 0.99:.1f}"
        at_limit = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-r4",
            "--motor", "mj5208",
            "--voltage", "14",
            "--velocity", vel_str)
        self.assertIsNotNone(at_limit)
        # Torque should be near zero at 99% of max_velocity.
        self.assertLess(at_limit["torque"], 0.05)

    # A low resistance motor near its 24V top speed, where neither
    # temperature nor power limits it.
    LOADED_SPEED_MOTOR = [
        "--motor", "model",
        "--motor.kv", "300", "--motor.r", "0.063",
        "--motor.l_d", "40e-6",
        "--motor.d0", "0.017", "--motor.d1", "0.00023",
        "--motor.thermal_r", "2", "--motor.thermal_c", "145",
        "--motor.poles", "28",
        "--max_motor_temp", "100",
        "--controller_cooling", "4030sink",
        "--voltage", "24"]

    def test_loaded_max_velocity_matches_max_torque(self):
        """Without field weakening, the voltage used by the load current
        lowers the back-EMF limited velocity.  max_torque at the
        velocity max_velocity finds must give the same torque back."""
        for controller in ["moteus-r4", "moteus-r5"]:
            args = ["--controller", controller, *self.LOADED_SPEED_MOTOR]
            previous = None
            for torque in [0, 0.13, 0.37]:
                with self.subTest(controller=controller, torque=torque):
                    speed = self.run_mpat_json(
                        "--analysis", "max_velocity", *args,
                        "--torque", str(torque))
                    self.assertLimitingFactor(speed, "back_emf")
                    self.assertIsNone(speed.get("infeasible_reason"))
                    if previous is not None:
                        self.assertLess(speed["velocity"], previous - 1.0)
                    previous = speed["velocity"]

                    if torque == 0:
                        continue

                    result = self.run_mpat_json(
                        "--analysis", "max_torque", *args,
                        "--velocity", str(speed["velocity"]))
                    self.assertLimitingFactor(result, "back_emf")
                    self.assertAlmostEqual(result["torque"], torque, places=2)

    def test_loaded_max_velocity_with_gear_reduction(self):
        """The loaded velocity limit scales with the gear reduction."""
        args = ["--analysis", "max_velocity", "--controller", "moteus-r4",
                *self.LOADED_SPEED_MOTOR]
        direct = self.run_mpat_json(*args, "--torque", "0.37")
        geared = self.run_mpat_json(
            *args, "--torque", "3.7", "--gear_reduction", "10")
        self.assertLimitingFactor(geared, "back_emf")
        self.assertAlmostEqual(
            geared["velocity"] * 10, direct["velocity"], places=4)

    def test_operating_point_beyond_loaded_max_velocity(self):
        """An operating point between the loaded and unloaded velocity
        limits is infeasible, and one below the loaded limit is not."""
        args = ["--controller", "moteus-r4", *self.LOADED_SPEED_MOTOR,
                "--torque", "0.37"]
        limit = self.run_mpat_json(
            "--analysis", "max_velocity", *args)["velocity"]
        below = self.run_mpat_json(
            "--analysis", "operating_point", *args,
            "--velocity", str(limit - 0.5))
        above = self.run_mpat_json(
            "--analysis", "operating_point", *args,
            "--velocity", str(limit + 0.5))
        self.assertIsNone(below.get("infeasible_reason"))
        self.assertFieldEqual(above, "infeasible_reason", "back_emf")

    def test_loaded_max_velocity_torque_beyond_stall(self):
        """When the resistive drop alone exceeds the supply at a stall,
        the velocity limit is zero and flagged as infeasible."""
        data = self.run_mpat_json(
            "--analysis", "max_velocity", *self.IR_LIMITED_MOTOR,
            "--torque", "2")
        self.assertFieldEqual(data, "velocity", 0)
        self.assertIn("infeasible_reason", data)

    def test_max_velocity_overheating_torque_infeasible(self):
        """When the torque alone overheats something, no velocity is
        feasible.  The result is a velocity of zero, with the reason it
        is infeasible and no limiting factor.  This used to be the
        electrical limit."""
        motor = ["--motor", "model",
                 "--motor.kv", "300", "--motor.r", "0.063",
                 "--motor.l_d", "40e-6",
                 "--motor.thermal_c", "145", "--motor.poles", "28",
                 "--voltage", "24", "--torque", "0.37"]
        cases = [
            ("Controller temperature",
             ["--controller", "moteus-r4", "--motor.thermal_r", "2"]),
            ("Motor temperature",
             ["--controller", "moteus-r5", "--motor.thermal_r", "8"]),
            ("FET junction temperature",
             ["--controller", "moteus-r5", "--motor.thermal_r", "2",
              "--max_junction_temp", "70"]),
        ]
        for reason, args in cases:
            for fw in ["off", "on"]:
                with self.subTest(reason=reason, field_weakening=fw):
                    data = self.run_mpat_json(
                        "--analysis", "max_velocity", *motor, *args,
                        "--field_weakening", fw)
                    self.assertFieldEqual(data, "velocity", 0)
                    self.assertIn(reason, data.get("infeasible_reason", ""))
                    self.assertIsNone(data.get("limiting_factor"))

    def test_max_velocity_stall_over_controller_power_infeasible(self):
        """When the copper loss alone is over the controller power
        limit, no velocity is feasible."""
        for fw in ["off", "on"]:
            with self.subTest(field_weakening=fw):
                data = self.run_mpat_json(
                    "--analysis", "max_velocity", *self.POWER_LIMITED_MOTOR,
                    "--max_controller_temp", "5000",
                    "--max_motor_temp", "5000",
                    "--motor.r_tempco", "0",
                    "--torque", "1.4", "--field_weakening", fw)
                self.assertFieldEqual(data, "velocity", 0)
                self.assertIn("Controller power",
                              data.get("infeasible_reason", ""))
                self.assertIsNone(data.get("limiting_factor"))

    def test_move_time_with_idle_overheating(self):
        """move_time ignores thermals, so an ambient temperature at
        which the idle controller overheats still gives a finite time."""
        data = self.run_mpat_json(
            "--analysis", "move_time", "--controller", "moteus-r4",
            *self.LOADED_SPEED_MOTOR, "--controller_cooling", "none",
            "--load_inertia", "1e-4", "--move_distance", "1",
            "--ambient_temp", "55")
        self.assertIsNotNone(data)
        self.assertIsNotNone(data["time"])
        self.assertGreater(data["time"], 0)

    def test_max_torque_ignores_configured_torque(self):
        """max_torque solves for the torque, so one left over in the
        configuration does not change the result."""
        args = ["--analysis", "max_torque", "--controller", "moteus-r4",
                *self.LOADED_SPEED_MOTOR, "--velocity", "95"]
        base = self.run_mpat_json(*args)
        extra = self.run_mpat_json(*args, "--torque", "0.37")
        self.assertIsNotNone(base)
        self.assertEqual(base, extra)

    def test_torque_monotonically_decreases_with_speed(self):
        """The max torque should decrease monotonically with speed."""
        prev_torque = None
        for vel in [0, 10, 20, 30, 40, 50, 54, 56]:
            data = self.run_mpat_json(
                "--analysis", "max_torque",
                "--controller", "moteus-r4",
                "--motor", "mj5208",
                "--voltage", "14",
                "--velocity", str(vel))
            self.assertIsNotNone(data)
            if prev_torque is not None:
                self.assertLessEqual(data["torque"], prev_torque,
                    f"Torque increased from {prev_torque} to "
                    f"{data['torque']} at {vel} Hz")
            prev_torque = data["torque"]

    def test_higher_voltage_increases_high_speed_torque(self):
        """Higher bus voltage provides more voltage headroom, allowing
        more torque at high speed.  At 55 Hz the MJ5208 is deeply
        voltage-limited at 14V but has headroom at 24V."""
        low_v = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-r4",
            "--motor", "mj5208",
            "--voltage", "14",
            "--velocity", "55")
        high_v = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-r4",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "55")
        self.assertIsNotNone(low_v)
        self.assertIsNotNone(high_v)
        self.assertGreater(high_v["torque"], low_v["torque"])
        self.assertLimitingFactor(low_v, "back_emf")
        self.assertLimitingFactor(high_v, "max_motor_temp")


    # --- ODrive back-EMF limited velocity regression tests ---

    def test_odrive_max_velocity_regression(self):
        """ODrive controllers should match empirically validated
        back-EMF limited velocities at 12V, time=2."""
        cases = [
            ("odrive-pro", "mj5208", 54.72),
            ("odrive-pro", "mad8318", 21.60),
            ("odrive-pro", "be8108", 24.30),
            ("odrive-s1", "mj5208", 45.60),
            ("odrive-s1", "mad8318", 18.00),
            ("odrive-s1", "be8108", 20.25),
            ("odrive-micro", "mj5208", 45.60),
            ("odrive-micro", "mad8318", 18.00),
            ("odrive-micro", "be8108", 20.25),
        ]
        for ctrl, motor, expected_vel in cases:
            with self.subTest(controller=ctrl, motor=motor):
                data = self.run_mpat_json(
                    "--analysis", "max_velocity",
                    "--controller", ctrl,
                    "--motor", motor,
                    "--voltage", "12",
                    "--torque", "0",
                    "--time", "2")
                self.assertIsNotNone(data,
                    f"{ctrl} {motor}: returned null")
                self.assertAlmostEqual(
                    data["velocity"], expected_vel, places=1,
                    msg=f"{ctrl} {motor}: {data['velocity']:.2f} != {expected_vel}")
                self.assertLimitingFactor(data, "back_emf")


    # --- Gear reduction tests ---
    #
    # gear_reduction is the rotor-to-output ratio: output_vel =
    # rotor_vel / gear_reduction and output_torque = rotor_torque *
    # gear_reduction.  Motor parameters (Kv, R, L_d, poles, d0, d1)
    # and phase currents are rotor-space; the CLI's --velocity and
    # --torque are output-space.  The physics are identical at a
    # matched rotor operating point regardless of gear ratio, so a
    # configuration at (gear=N, out_vel=V, out_torque=N*T) should
    # report the same rotor-space quantities as (gear=1, out_vel=N*V,
    # out_torque=T).

    def test_gear_reduction_scales_max_velocity_inversely(self):
        """Zero-torque max_velocity (back-EMF limited) at gear=2 is
        half the direct-drive value."""
        direct = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--torque", "0",
            "--gear_reduction", "1",
            "--field_weakening", "off",
            "--motor_cooling", "max")
        geared = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--torque", "0",
            "--gear_reduction", "2",
            "--field_weakening", "off",
            "--motor_cooling", "max")
        self.assertIsNotNone(direct)
        self.assertIsNotNone(geared)
        self.assertAlmostEqual(
            geared["velocity"], direct["velocity"] / 2.0, places=3)
        self.assertLimitingFactor(direct, "back_emf")
        self.assertLimitingFactor(geared, "back_emf")

    def test_gear_reduction_rotor_invariance_below_base_speed(self):
        """Matched rotor conditions via different gear ratios produce
        identical phase currents and losses when operating below base
        speed (no field weakening engaged)."""
        direct = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "10",
            "--torque", "0.1",
            "--gear_reduction", "1",
            "--field_weakening", "on")
        geared = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "5",
            "--torque", "0.2",
            "--gear_reduction", "2",
            "--field_weakening", "on")
        self.assertIsNotNone(direct)
        self.assertIsNotNone(geared)
        # Rotor-space quantities must match exactly.
        self.assertAlmostEqual(
            geared["q_current"], direct["q_current"], places=6)
        self.assertEqual(geared["d_current"], 0)
        self.assertEqual(direct["d_current"], 0)
        self.assertAlmostEqual(
            geared["phase_current"], direct["phase_current"], places=6)
        self.assertAlmostEqual(
            geared["copper_loss"], direct["copper_loss"], places=6)
        self.assertAlmostEqual(
            geared["iron_loss"], direct["iron_loss"], places=6)

    def test_gear_reduction_scales_output_torque(self):
        """max_torque scales with gear_reduction at matched rotor
        speed (output torque equals rotor torque times gear ratio)."""
        direct = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "10",
            "--gear_reduction", "1",
            "--field_weakening", "off",
            "--motor_cooling", "max",
            "--time", "2")
        geared = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "48",
            "--velocity", "5",
            "--gear_reduction", "2",
            "--field_weakening", "off",
            "--motor_cooling", "max",
            "--time", "2")
        self.assertIsNotNone(direct)
        self.assertIsNotNone(geared)
        self.assertAlmostEqual(
            geared["torque"], 2.0 * direct["torque"], places=3)
        # Same phase current since the rotor is at an identical
        # operating point in both cases.
        self.assertAlmostEqual(
            geared["phase_current"], direct["phase_current"], places=6)
        self.assertLimitingFactor(direct, "max_controller_power")
        self.assertLimitingFactor(geared, "max_controller_power")

    def test_gear_reduction_fw_engages_at_scaled_output_velocity(self):
        """Field weakening onset is governed by rotor (not output)
        speed.  At output velocity 55 Hz with gear=2 the rotor is at
        110 Hz and FW engages; with gear=1 the rotor is only at 55 Hz
        and FW stays dormant."""
        direct = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "55",
            "--torque", "0.1",
            "--gear_reduction", "1",
            "--field_weakening", "on")
        geared = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "55",
            "--torque", "0.1",
            "--gear_reduction", "2",
            "--field_weakening", "on")
        self.assertFieldEqual(direct, "d_current", 0)
        self.assertFieldLess(geared, "d_current", 0)

    def test_gear_reduction_fw_rotor_invariance_above_base(self):
        """Matched rotor conditions above base speed yield identical
        d_current, q_current, and losses across gear ratios."""
        direct = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "120",
            "--torque", "0.1",
            "--gear_reduction", "1",
            "--field_weakening", "on")
        geared = self.run_mpat_json(
            "--analysis", "operating_point",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "60",
            "--torque", "0.2",
            "--gear_reduction", "2",
            "--field_weakening", "on")
        self.assertIsNotNone(direct)
        self.assertIsNotNone(geared)
        self.assertAlmostEqual(
            geared["q_current"], direct["q_current"], places=6)
        self.assertAlmostEqual(
            geared["d_current"], direct["d_current"], places=6)
        self.assertAlmostEqual(
            geared["phase_current"], direct["phase_current"], places=6)
        self.assertAlmostEqual(
            geared["copper_loss"], direct["copper_loss"], places=6)
        self.assertAlmostEqual(
            geared["iron_loss"], direct["iron_loss"], places=6)

    def test_gear_reduction_fw_off_above_base_null_regardless_of_gear(self):
        """With FW off, max_torque above the gear-scaled base speed
        returns null whether gear_reduction is 1 or 2."""
        direct = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "120",
            "--gear_reduction", "1",
            "--field_weakening", "off",
            "--motor_cooling", "max",
            "--time", "2")
        geared = self.run_mpat_json(
            "--analysis", "max_torque",
            "--controller", "moteus-x1",
            "--motor", "mj5208",
            "--voltage", "24",
            "--velocity", "60",
            "--gear_reduction", "2",
            "--field_weakening", "off",
            "--motor_cooling", "max",
            "--time", "2")
        self.assertIsNone(direct)
        self.assertIsNone(geared)

    def test_gear_reduction_max_velocity_rotor_invariance(self):
        """At matched rotor conditions, max_velocity_output scales as
        1/gear_reduction even when the non-FW analytical
        controller-power path in Motor.getVelocityFromThermalPowerAndTorque
        is evaluated (mad8318 at 24V, torque=3 on gear=1 is back-EMF
        limited at ~40.26 Hz; gear=2 at output_torque=6 must yield
        ~20.13 Hz)."""
        direct = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mad8318",
            "--voltage", "24",
            "--torque", "3",
            "--gear_reduction", "1",
            "--field_weakening", "off",
            "--motor_cooling", "max",
            "--time", "5")
        geared = self.run_mpat_json(
            "--analysis", "max_velocity",
            "--controller", "moteus-x1",
            "--motor", "mad8318",
            "--voltage", "24",
            "--torque", "6",
            "--gear_reduction", "2",
            "--field_weakening", "off",
            "--motor_cooling", "max",
            "--time", "5")
        self.assertIsNotNone(direct)
        self.assertIsNotNone(geared)
        self.assertAlmostEqual(
            geared["velocity"], direct["velocity"] / 2.0, places=2)
        self.assertLimitingFactor(direct, "back_emf")
        self.assertLimitingFactor(geared, "back_emf")


def _flatten(suite):
    for item in suite:
        if isinstance(item, unittest.TestSuite):
            yield from _flatten(item)
        else:
            yield item


def load_tests(loader, tests, pattern):
    """Run only this shard's subset of tests when bazel shards the
    test via shard_count."""
    status_file = os.environ.get("TEST_SHARD_STATUS_FILE")
    if status_file:
        open(status_file, "a").close()

    total_shards = int(os.environ.get("TEST_TOTAL_SHARDS", "1"))
    shard_index = int(os.environ.get("TEST_SHARD_INDEX", "0"))
    if total_shards <= 1:
        return tests

    return unittest.TestSuite(
        test for i, test in enumerate(_flatten(tests))
        if i % total_shards == shard_index)


if __name__ == "__main__":
    unittest.main()
