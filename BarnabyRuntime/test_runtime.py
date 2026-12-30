"""Offline only, including the armed path. Writes are captured in memory."""

import unittest
from unittest.mock import Mock, patch

import numpy as np
from control import Session, Stop
from feedback import READS, Calibration, Frame, packet, parse, sample
from motors import output, sync
from policy import HOME

CAL = Calibration(np.zeros(14), np.ones(14))
IMU = (np.zeros(3), np.array([0, 0, 9.81]), 1.0)


def fixture(q=HOME):
    return Frame(
        CAL.encode(q),
        q.copy(),
        np.zeros(14),
        np.full(14, 7.8),
        np.full(14, 25),
        np.zeros(14),
        np.zeros(14),
    )


def step(s, f, lb=False, a=False, b=False, fresh=lambda: None, feet=(1, 1)):
    return s.step(f, IMU, feet, (np.zeros(7), lb, a, b), fresh)


def armed(driver, mode="walk"):
    f = fixture()
    s = Session(mode, Mock(), driver)
    for _ in range(25):
        step(s, f)
    step(s, f, True)
    f.goals = driver.goals.copy()
    step(s, f, True)
    f.torque[:] = 1
    step(s, f, True)
    return s, f


class Tests(unittest.TestCase):
    def setUp(self):
        writes = patch("motors.os.write", side_effect=lambda fd, data: len(data))
        reads = patch("motors.read", return_value=b"\0")
        self.sent, self.read = writes.start(), reads.start()
        self.addCleanup(writes.stop)
        self.addCleanup(reads.stop)

    def test_reads(self):
        for (mid, reg, n), data in READS.items():
            self.assertEqual(data[2:7], bytes([mid, 4, 2, reg, n]))
            self.assertEqual(sum(data[2:]) % 256, 255)
        good = packet(bytes([10, 3, 0, 42]))
        self.assertEqual(parse(good, 10, 1), b"*")
        for bad in (
            good[:-1],
            good[:-1] + b"\0",
            packet(bytes([10, 3, 5, 42])),
            packet(bytes([11, 3, 0, 42])),
        ):
            with self.assertRaises(IOError):
                parse(bad, 10, 1)

    def test_layout(self):
        row = bytearray(26)
        row[2:4] = bytes([0x34, 0x08])
        row[16:20] = bytes([0, 8, 2, 128])
        row[22:24] = bytes([77, 26])
        with patch("feedback.read", return_value=row):
            f = sample(None, CAL)
            self.assertEqual((f.q[0], f.goals[0], f.volts[0], f.temp[0]), (0, 2100, 7.7, 26))
            self.assertLess(f.velocity[0], 0)
            row[25] = 5
            with self.assertRaises(IOError):
                sample(None, CAL)

    def test_only_voltage_bit_is_advisory(self):
        for status in range(256):
            reply = packet(bytes([10, 3, status, 0]))
            if status < 2:
                self.assertEqual(parse(reply,10,1),b"\x00")
            else:
                with self.assertRaises(OSError):
                    parse(reply,10,1)
            row = bytearray(26)
            row[22:26] = bytes([56,26,0,status])
            with patch("feedback.read",return_value=row):
                if status < 2:
                    sample(None,CAL).verify(False)
                else:
                    with self.assertRaises(OSError):
                        sample(None,CAL)

    def test_manual_release_cannot_be_verified(self):
        with self.assertRaisesRegex(RuntimeError, "TORQUE UNKNOWN"), output(None,CAL) as driver:
            s, f = armed(driver)
            self.read.return_value = b"\x01"
            self.sent.reset_mock()
            step(s,f,True,b=True)
        self.assertEqual([c.args[1] for c in self.sent.call_args_list], [sync(40,[0]*14)]*2)
        self.assertFalse(driver.released)

    def unverified(self, pads, tap=False):
        """Torque reads back ON until the last pad state, given as (LB, B) per poll."""
        seen = []
        def poll():
            seen.append(self.sent.call_count)
            if len(seen) == len(pads):
                self.read.return_value = b"\0"
            lb, b = pads[len(seen)-1]
            return np.zeros(7), lb, False, b
        sleeping = patch("motors.time.sleep")
        sleeping.start()
        self.addCleanup(sleeping.stop)
        return seen, output(None, CAL, poll=poll, tap=tap)

    def test_unverified_release_repeats_only_on_a_new_b_press(self):
        seen, session = self.unverified([(True,True), (True,True), (True,False), (True,True)])
        with self.assertRaisesRegex(Stop, "B pressed"), session as driver:
            s, f = armed(driver)
            self.read.return_value = b"\x01"
            self.sent.reset_mock()
            step(s, f, True, b=True)
        self.assertEqual(seen, [2]*4)  # A held B never sends torque-off again.
        self.assertEqual([c.args[1] for c in self.sent.call_args_list], [sync(40,[0]*14)]*3)
        self.assertTrue(driver.released)

    def test_unverified_hold_to_run_release_repeats_when_lb_is_let_go_again(self):
        seen, session = self.unverified([(False,False), (True,False), (True,False), (False,False)])
        with self.assertRaisesRegex(Stop, "LB released"), session as driver:
            s, f = armed(driver)
            self.read.return_value = b"\x01"
            self.sent.reset_mock()
            step(s, f, False)
        self.assertEqual(seen, [2]*4)
        self.assertEqual([c.args[1] for c in self.sent.call_args_list], [sync(40,[0]*14)]*3)
        self.assertTrue(driver.released)

    def test_unverified_tap_release_repeats_on_a_new_lb_tap(self):
        seen, session = self.unverified([(True,False), (False,False), (False,False), (True,False)], tap=True)
        with session as driver:
            armed(driver)
            self.read.return_value = b"\x01"
            self.sent.reset_mock()
            driver.release()
        self.assertEqual(seen, [2]*4)
        self.assertEqual([c.args[1] for c in self.sent.call_args_list], [sync(40,[0]*14)]*3)
        self.assertTrue(driver.released)

    def test_unverified_release_ends_when_the_controller_is_lost(self):
        poll = Mock(side_effect=RuntimeError("Xbox disconnected"))
        with self.assertRaisesRegex(RuntimeError, "TORQUE UNKNOWN"), output(None,CAL,poll=poll) as driver:
            s, f = armed(driver)
            self.read.return_value = b"\x01"
            self.sent.reset_mock()
            step(s,f,True,b=True)
        self.assertEqual([c.args[1] for c in self.sent.call_args_list], [sync(40,[0]*14)]*2)
        self.assertFalse(driver.released)
        poll.assert_called_once()

    def test_hold_to_run_keeps_torque_after_control_ends_until_operator_release(self):
        off = sync(40,[0]*14)
        for ending, pads in [(None, [(True,False)]*3 + [(False,False)]),
                             (Stop("signal 15"), [(True,False)]*3 + [(True,True)])]:
            with self.subTest(ending=ending, pads=pads[-1]):
                self.sent.reset_mock()
                seen = []
                def poll():
                    seen.append(off in [c.args[1] for c in self.sent.call_args_list])
                    return np.zeros(7), pads[len(seen)-1][0], False, pads[len(seen)-1][1]
                try:
                    with patch("motors.time.sleep"), output(None, CAL, poll=poll) as driver:
                        armed(driver)
                        if ending:
                            raise ending
                except Stop:
                    self.assertIsNotNone(ending)
                self.assertEqual(seen, [False]*4)  # Torque stays on while LB is held.
                self.assertEqual(self.sent.call_args_list[-1].args[1], off)
                self.assertTrue(driver.released)
                self.assertEqual(driver.recovery, "no new targets")

    def test_failed_input_flush_counts_as_a_failed_verification(self):
        import sys
        import types
        from motors import drain
        fake = types.SimpleNamespace(TCIFLUSH=0, error=type("error", (Exception,), {}))
        fake.tcflush = Mock(side_effect=fake.error(5, "Input/output error"))
        with patch.dict(sys.modules, {"termios": fake}), self.assertRaises(OSError):
            drain(3)

    def test_runtime_messages_survive_a_closed_terminal(self):
        import ast
        from pathlib import Path
        folder = Path(__file__).parent
        for name in ("control", "devices", "feedback", "first_steps", "motors", "supported_stand", "walk"):
            calls = [n.lineno for n in ast.walk(ast.parse((folder / f"{name}.py").read_text(encoding="utf-8")))
                     if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "print"]
            self.assertEqual(calls, [], f"{name}.py must report through policy.say")

    def test_closed_terminal_does_not_stop_a_scan_retry(self):
        row = bytearray(26)
        row[22:24] = bytes([75,26])
        with (patch("builtins.print", side_effect=OSError("closed")),
              patch("feedback.read", side_effect=[TimeoutError()]+[row]*14) as reads):
            sample(None,CAL).verify(False)
        self.assertEqual(reads.call_count,15)

    def test_low_does_not_retry_or_replace_first_voltage(self):
        for volts, temp in [(66, 26), (66, 82), (75, 82)]:
            row = bytearray(26)
            row[22:24] = bytes([75, 26])
            suspect = row.copy()
            suspect[22:24] = bytes([volts, temp])
            frames = [row] * 14
            frames[6] = suspect
            with patch("feedback.read", side_effect=frames+[row]) as reads:
                f = sample(None, CAL)
                f.verify(False)
                self.assertEqual(reads.call_count,15 if temp == 82 else 14)
                self.assertEqual((f.volts[6], f.temp[6]), (volts/10,26))

    def test_lost_confirmation_retries_whole_scan(self):
        row = bytearray(26)
        row[22:24] = bytes([75,26])
        suspect = row.copy()
        suspect[23] = 82
        with patch("feedback.read", side_effect=[suspect]+[row]*13+[TimeoutError()]+[row]*14) as reads:
            frame = sample(None,CAL)
            self.assertEqual(reads.call_count,29)
            frame.verify(False)

    def test_serial_retries_are_bounded(self):
        with patch("feedback.read", side_effect=TimeoutError()) as reads:
            with self.assertRaises(TimeoutError):
                sample(None,CAL)
            self.assertEqual(reads.call_count,3)

    def test_bad_reply_discards_partial_scan(self):
        from feedback import BadReply
        old, fresh = bytearray(26), bytearray(26)
        old[22:24], fresh[22:24] = bytes([63,26]), bytes([74,26])
        with patch("feedback.read", side_effect=[old,BadReply("checksum")]+[fresh]*14):
            f = sample(None,CAL)
        np.testing.assert_array_equal(f.volts,np.full(14,7.4))

    def test_voltage_alarm_is_not_retried(self):
        reply = bytearray(26)
        reply[22:26] = bytes([56,26,0,1])
        with patch("feedback.read", return_value=reply) as reads:
            frame = sample(None,CAL)
            frame.verify(False)
            self.assertEqual(reads.call_count,14)
            np.testing.assert_array_equal(frame.voltage_flags,2)
            np.testing.assert_allclose(frame.volts,5.6)

    def test_calibration(self):
        cal = Calibration(np.linspace(-0.11, 0.12, 14), np.array([1, -1] * 7))
        q, _ = cal.decode(cal.encode(HOME), np.zeros(14, dtype=int))
        np.testing.assert_allclose(q, HOME, atol=0.0008)

    def test_shadow(self):
        net = Mock()
        net.run.return_value = [np.ones((1, 14))]
        s = Session("shadow", net)
        obs, action, target = step(s, fixture(), True, True)
        np.testing.assert_allclose(obs[13:83], 0)
        np.testing.assert_allclose(obs[83:97], HOME)
        np.testing.assert_allclose(obs[97:99], [1, 1])
        self.assertLessEqual(max(abs(target - HOME)), 0.104801)
        np.testing.assert_allclose(step(s, fixture())[0][41:55], action)
        self.sent.assert_not_called()
        with self.assertRaises(ValueError):
            Session("shadow", net, Mock())

    def test_invalid_action(self):
        net = Mock()
        net.run.return_value = [np.full((1, 14), np.nan)]
        with self.assertRaises(ValueError):
            step(Session("shadow", net), fixture())

    def test_shadow_records_low(self):
        net = Mock()
        net.run.return_value = [np.zeros((1, 14))]
        s = Session("shadow", net)
        f = fixture()
        f.volts[2] = 6.6
        self.assertIsNotNone(step(s, f))
        self.sent.assert_not_called()

    def test_interlocks(self):
        with output(None, CAL) as driver:
            s = Session("walk", None, driver)
            for _ in range(30):
                step(s, fixture(), True)
            self.assertEqual(s.state, "neutral")
            f = fixture()
            f.q[6] = -1.42
            step(s, f)
            self.assertEqual(s.state,"wait")
            f = fixture()
            f.volts[2] = 8.6
            with self.assertRaisesRegex(RuntimeError, "Servo 22 overvoltage"):
                step(s, f)
        self.sent.assert_not_called()

    def test_auto_enable_and_relaxed_neck(self):
        with output(None, CAL) as driver:
            s = Session("stand", None, driver)
            q = HOME.copy()
            q[5] = -.45
            f = fixture(q)
            step(s, f)
            step(s, f, True)
            f.torque[:] = 1
            f.goals = driver.goals.copy()
            step(s, f, True)
            self.assertTrue(driver.enabled)
            step(s, f, True)
            self.assertAlmostEqual(s.target[5], -.439)

    def test_pause_resume_and_tracking_diagnostics(self):
        with output(None, CAL) as driver:
            s, f = armed(driver)
            s.policy.net.run.return_value = [np.zeros((1,14))]
            step(s, f, True)
            step(s, f, True, True, feet=(0,1))
            self.assertEqual(s.state,"hold")
            step(s, f, True)
            step(s, f, True, True)
            step(s, f, True)
            f.q = f.q.copy()
            f.q[0] += .5
            calls = self.sent.call_count
            step(s, f, True, True)
            step(s, f, True)
            self.assertEqual(s.state, "paused")
            self.assertEqual(self.sent.call_count, calls)
            step(s, f, True, True)
            self.assertEqual(s.state,"walking")
            self.assertTrue(driver.enabled)

    def test_fresh_press_and_release(self):
        with self.assertRaises(Stop), output(None, CAL) as driver:
            s, f = armed(driver)
            self.assertEqual(s.state, "hold")
            step(s, f, True)
            s.policy.net.run.return_value = [np.zeros((1, 14))]
            step(s, f, True, True)
            self.assertEqual(s.state, "walking")
            f.volts[:] = 6.6
            f.goals = driver.goals.copy()
            step(s, f, True)
            self.assertTrue(driver.enabled)
            step(s, f, False)
        data = [call.args[1] for call in self.sent.call_args_list]
        self.assertEqual(data[0][4:10], bytes([131, 42, 2, 20, 1, 8]))
        self.assertEqual(data[1], sync(40, [1] * 14))
        self.assertEqual(data[-1], sync(40, [0] * 14))
        self.assertEqual(self.read.call_count, 14)
        for msg in data:
            self.assertEqual(msg[3], len(msg) - 4)
            self.assertEqual(sum(msg[2:]) % 256, 255)

    def test_stand_never_walks(self):
        with output(None, CAL) as driver:
            s, f = armed(driver, "stand")
            step(s, f, True)
            step(s, f, True, True)
            self.assertEqual(s.state, "hold")
            s.policy.net.run.assert_not_called()

    def test_operator_stop_before_output(self):
        with self.assertRaises(Stop), output(None, CAL) as driver:
            s, f = armed(driver)
            step(s, f, True)
            s.policy.net.run.return_value = [np.zeros((1,14))]
            self.sent.reset_mock()
            step(s, f, True, a=True, fresh=Mock(side_effect=Stop("Interrupted")))
        self.sent.assert_not_called()

    def test_lost_goal(self):
        with self.assertRaisesRegex(RuntimeError, "goal mismatch"), output(None, CAL) as driver:
            s, f = armed(driver)
            f.goals[0] += 1
            step(s, f, True)
        self.assertNotIn(sync(40, [0] * 14), [c.args[1] for c in self.sent.call_args_list])

    def test_disconnect(self):
        with self.assertRaisesRegex(OSError, "USB gone"), output(None, CAL) as driver:
            armed(driver)
            self.sent.reset_mock()
            self.sent.side_effect = OSError("USB gone")
            raise OSError("USB gone")
        self.sent.assert_not_called()


if __name__ == "__main__":
    unittest.main()
