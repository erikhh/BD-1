"""Only simulated hardware."""
import unittest
from unittest.mock import patch

import numpy as np

import supported_stand as stand
from motors import output
from policy import HOME, IDS
from test_runtime import CAL, IMU

DROOP = np.radians([-10.7,26.1,-22,36,-18,23,-81.4,-2,2,0,0,16,31,-13])
LEFT_CONTACT = [0., .062, -.801, 1.14, .003, .040, .029, .678, .750, .325]
RIGHT_CONTACT = [-.001,.042,-.450,.730,-.309,-.001,-.003,.330,.666,-.290]
FEET_FREE = [.002,.134,-.468,1.237,-.784,-.003,-.063,.621,1.237,-.904]


class Supported(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.imu = IMU
        self.torque = 0
        self.limit = 1000
        self.working_limit = 150
        self.gains = dict.fromkeys(IDS, 32)
        self.gain_changes = []
        self.ticks = CAL.encode(DROOP)
        self.writes = []
        self.moves = []
        self.voltage = 77
        self.auto = False
        self.samples = {}
        self.temps = {}

    def sleep(self, duration):
        self.now += duration

    def read(self, fd, mid, reg, n):
        if (reg,n)==(16,8):
            return (1000).to_bytes(2,"little")+bytes([0,0,0,self.gains[mid],0,0])
        if reg == 40 and n == 1:
            return bytes([self.torque])
        self.assertEqual((reg,n),(40,26))
        raw = bytearray(26)
        raw[0] = 0 if self.auto == "mixed" and mid == 21 else self.torque
        raw[2:4] = raw[16:18] = int(self.ticks[IDS.index(mid)]).to_bytes(2,"little")
        raw[8:10] = int(self.limit).to_bytes(2,"little")
        raw[15] = 1
        raw[22:24] = bytes([self.voltage,26])
        if self.samples.get(mid):
            raw[22], raw[25] = self.samples[mid].pop(0)
        if self.temps.get(mid):
            raw[23] = self.temps[mid].pop(0)
        return raw

    def send(self, fd, data):
        self.assertEqual(data[:3], b"\xff\xff\xfe")
        self.assertEqual(data[3], len(data)-4)
        self.assertEqual(sum(data[2:])%256,255)
        op,reg,width = data[4:7]
        self.assertEqual(op,131)
        self.assertEqual(tuple(data[7:-1:width+1]),IDS)
        values = [int.from_bytes(data[i+1:i+1+width],"little") for i in range(7,len(data)-1,width+1)]
        self.writes.append(reg)
        if reg == 21:
            self.assertEqual(width,1)
            self.assertEqual(self.limit,1000)
            self.gains.update(zip(IDS,values,strict=True))
            self.gain_changes.append((self.torque,values))
        elif reg == 48:
            self.assertEqual(self.torque,0)
            expected = self.working_limit if self.limit == 1000 else 1000
            self.assertEqual(values,[expected]*14)
            self.limit = expected
        elif reg == 40:
            self.torque = values[0]
        elif reg == 42:
            self.assertEqual(self.limit,self.working_limit)
            if self.auto:
                self.torque = 1
            self.ticks = np.array(values)
            self.moves.append(self.ticks)
        else:
            self.fail("unexpected write")
        return len(data)

    def simulate(self, pad, feet=(0,0), transfer=None, cue=None, cancel=lambda t:False,
                 pad_bump=False, from_stand=False, trial=None, button_a=lambda t:False):
        with (patch("supported_stand.time.monotonic", lambda:self.now),
              patch("supported_stand.time.sleep",self.sleep),
              patch("supported_stand.read",self.read),
              patch("feedback.read",self.read),
              patch("motors.read",self.read),
              patch("motors.os.write",self.send),
              output(None,CAL) as driver):
            def sense():
                if self.now>65:
                    self.fail("Fake controller did not end session")
                contacts = feet(self.now) if callable(feet) else feet
                bump = pad_bump and self.now>1.5
                cmd = np.ones(7) if bump else np.zeros(7)
                return self.imu, contacts, (cmd,pad(self.now),bump or button_a(self.now),cancel(self.now))
            return stand.attempt(driver,sense,[],transfer=transfer,tap_cue=cue,
                                 from_stand=from_stand,trial=trial)

    def short_walk(self, button_a, cancel=lambda t:t>41, floor=8, release_lb=None, five_seconds=False,
                   limit_500=False):
        from first_steps import FirstSteps
        from unittest.mock import Mock
        q = HOME.copy()
        q[stand.LEGS] = RIGHT_CONTACT
        self.ticks = CAL.encode(q)
        self.working_limit = 500 if limit_500 else 350
        self.auto = True
        net = Mock()
        net.run.return_value = [np.full((1,14),.45)]
        trial = FirstSteps(net, five_seconds=five_seconds, limit_500=limit_500)
        result = self.simulate(lambda t:.7<t<.9 or (release_lb is not None and t>release_lb),
                               lambda t:(t>floor,t<2.8 or t>floor),
                               [],lambda n:None,from_stand=True,trial=trial,
                               button_a=button_a,cancel=cancel)
        self.assertEqual(self.torque,0)
        return result, trial

    def test_one_walk_and_return(self):
        result,trial = self.short_walk(lambda t:9<t<9.3 or 14<t<14.2)
        self.assertEqual(trial.phase,"done")
        self.assertEqual(result,"Operator stop")
        self.assertGreater(self.now,41)
        self.assertEqual(len(trial.rows),135)
        first = trial.rows[0][3]
        self.assertLessEqual(max(abs(first-HOME)),5.24*.02/20 + 1e-10)
        np.testing.assert_allclose(trial.rows[1][1][83:97],first)
        np.testing.assert_allclose([r[1][6] for r in trial.rows],[0]*27+[.12]*81+[0]*27)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))

    def test_five_seconds_forward_then_hold(self):
        result,trial = self.short_walk(lambda t:9<t<9.3 or 17<t<17.3,
                                       release_lb=19, five_seconds=True)
        self.assertEqual(result,"Second LB press")
        self.assertEqual(trial.phase,"done")
        np.testing.assert_allclose([r[1][6] for r in trial.rows],[0]*27+[.12]*250+[0]*27)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))

    def test_comparison_limit(self):
        from first_steps import FirstSteps
        with self.assertRaises(ValueError):
            FirstSteps(None, limit_500=True)
        result,trial = self.short_walk(lambda t:9<t<9.3, release_lb=19,
                                       five_seconds=True, limit_500=True)
        self.assertEqual(self.limit,500)
        self.assertEqual(result,"Second LB press")
        self.assertEqual(trial.phase,"done")
        np.testing.assert_allclose([r[1][6] for r in trial.rows],[0]*27+[.12]*250+[0]*27)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))

    def test_no_walk_from_preheld_a(self):
        _,trial = self.short_walk(lambda t:t>5)
        self.assertFalse(trial.rows)

    def test_late_a_then_manual_lb_release(self):
        result,trial = self.short_walk(lambda t:t>38,release_lb=43,cancel=lambda t:False)
        self.assertEqual(trial.phase,"done")
        self.assertEqual(result,"Second LB press")
        self.assertGreater(self.now,43)
        self.assertEqual(self.writes.count(40),1)

    def test_slow_frames_and_tilt_do_not_release(self):
        def tap(t):
            if t>8:
                self.imu = (*IMU[:2], .80)
            if 9<t<14:
                self.sleep(.075)
            return 9<t<9.3
        original = self.read
        def lag(fd, mid, reg, n):
            data = bytearray(original(fd, mid, reg, n))
            if n==26 and self.now>9 and mid==31:
                data[16:18] = (2600).to_bytes(2,"little")
            return data
        with patch.object(self,"read",lag):
            result,trial = self.short_walk(tap)
        self.assertEqual(trial.phase,"done")
        self.assertEqual(result,"Operator stop")
        self.assertEqual(self.writes.count(40),1)

    def test_longer_transfer(self):
        _,trial = self.short_walk(lambda t:t>22, floor=19)
        self.assertEqual(trial.phase,"done")

    def test_a_before_placement_then_retry(self):
        _,trial = self.short_walk(lambda t:7<t<10 or 12<t<13)
        self.assertEqual(trial.phase,"done")
        self.assertGreater(trial.rows[0][0],5)

    def test_no_walk_in_air(self):
        _,trial = self.short_walk(lambda t:9<t<9.4,floor=11)
        self.assertFalse(trial.rows)

    def test_b_during_walk(self):
        result,trial = self.short_walk(lambda t:9<t<9.3,cancel=lambda t:t>10)
        self.assertEqual(result,"Operator stop")
        self.assertTrue(0<len(trial.rows)<135)

    def test_trial_retains_failed_scan(self):
        from first_steps import FirstSteps
        trial = FirstSteps(None)
        self.working_limit = 350
        def pad(t):
            if t > 1.8:
                self.voltage = 86
            return .7<t<.9
        with self.assertRaisesRegex(RuntimeError, "overvoltage"):
            self.simulate(pad,(0,0),[],lambda n:None,from_stand=True,trial=trial)
        self.assertEqual(self.torque,1)
        np.testing.assert_allclose(trial.fault["last_volts"],8.6)

    def test_voltage_dip_after_first_policy_target_keeps_support(self):
        # Inject ID 31's reported value on the scan following A. Also
        # exercise simultaneous dips, then sustained low telemetry.
        injected = False
        def tap(t):
            nonlocal injected
            if t > 9 and not injected:
                injected = True
                self.samples[31] = [(66,0)] * 3
                self.samples[23] = [(65,0)] * 3
            if t > 9.1:
                self.voltage = 64
            return 9<t<9.3
        result,trial = self.short_walk(tap)
        self.assertEqual(trial.phase, "done")
        self.assertEqual(len(trial.rows),135)
        self.assertEqual(trial.rows[1][5][IDS.index(31)],6.6)
        self.assertEqual(trial.rows[1][5][IDS.index(23)],6.5)
        self.assertTrue(np.all(trial.rows[-1][5] == 6.4))
        self.assertEqual(result,"Operator stop")
        self.assertEqual(self.writes.count(40),1)
        self.assertEqual(self.writes[-1],40)

    def test_contact_independent_of_leg_template(self):
        self.on_stand(lambda t:(False,t<2.8))
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))

    def test_feet_free_approach(self):
        q = HOME.copy()
        q[stand.LEGS] = FEET_FREE
        q[5] = -.44180589
        self.ticks = CAL.encode(q)
        measured = self.ticks.copy()
        self.auto = True
        self.simulate(lambda t:.7<t<.9,(0,0),[],lambda n:None,from_stand=True)
        np.testing.assert_array_equal(self.moves[0],measured)
        self.assertTrue(np.all(np.diff(np.array(self.moves)[:,5])>=0))
        self.assertLessEqual(np.max(abs(np.diff(self.moves,axis=0))),6)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))
        self.assertEqual(self.torque,1)

    def on_stand(self, feet):
        q = HOME.copy()
        q[stand.LEGS] = LEFT_CONTACT
        self.ticks = CAL.encode(q)
        self.auto = True
        return self.simulate(lambda t:.7<t<.9,feet,[],lambda n:None,from_stand=True)

    def test_from_stand(self):
        result = self.on_stand(lambda t:(t<3.12 or t>9,t>9))
        self.assertIn("20 s",result)
        self.assertEqual(self.torque,1)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))
        self.assertLessEqual(np.max(abs(np.diff(self.moves,axis=0))),6)

    def test_still_loaded(self):
        with self.assertRaisesRegex(RuntimeError,"feet clear during ramp"):
            self.on_stand((1,0))
        self.assertEqual(self.torque,1)
        self.assertTrue(self.moves)

    def test_contact_again(self):
        with self.assertRaisesRegex(RuntimeError,"feet clear during ramp"):
            self.on_stand(lambda t:(t<2.8 or t>3,False))
        self.assertEqual(self.torque,1)
        self.assertLess(self.now,3.2)

    def test_other_leg_pose(self):
        self.simulate(lambda t:.7<t<.9,lambda t:(t<2.8,0),[],lambda n:None,from_stand=True)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))

    def test_right_foot_down(self):
        with self.assertRaises(TimeoutError):
            self.on_stand((1,1))
        self.assertFalse(self.writes)

    def test_tap_stand(self):
        events = []
        rows = []
        self.auto = True
        result = self.simulate(lambda t:.7<t<.9,lambda t:(t>7,t>7.5),rows,
                               lambda n:events.append((n,self.now)))
        self.assertIn("20 s",result)
        self.assertEqual([x[0] for x in events],[2,1,3])
        self.assertAlmostEqual(events[2][1]-events[1][1],15,delta=.04)
        self.assertAlmostEqual(self.now-events[2][1],5,delta=.05)
        self.assertGreater(len(rows),600)
        self.assertEqual(self.torque,1)

    def test_set_controller_down(self):
        result = self.simulate(lambda t:.7<t<.9, lambda t:(t>7,t>7), [],
                               lambda n:None, pad_bump=True)
        self.assertIn("20 s",result)
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))
        self.assertEqual(self.torque,1)

    def test_tap_cancel(self):
        self.assertEqual("Operator stop",self.simulate(lambda t:.7<t<.9,
                         transfer=[],cue=lambda n:None,cancel=lambda t:t>8))
        self.assertEqual(self.torque,0)

    def test_tap_again(self):
        self.assertEqual("Second LB press",self.simulate(lambda t:.7<t<.9 or t>4,
                         transfer=[],cue=lambda n:None))
        self.assertEqual(self.torque,0)

    def test_tap_invalid(self):
        for pad,feet in [(lambda t:True,(0,0)),(lambda t:t>.7,(0,0)),
                         (lambda t:.7<t<.9,(1,0))]:
            self.now=0
            with self.assertRaises((RuntimeError,TimeoutError)):
                self.simulate(pad,feet,[],lambda n:None)
            self.assertFalse(self.writes)

    def test_contact_does_not_queue_motion(self):
        events = []
        with self.assertRaisesRegex(TimeoutError,"waiting"):
            self.simulate(lambda t:.7<t<1.2,lambda t:(t<1,False),[],events.append)
        self.assertEqual(events,[2])
        self.assertFalse(self.writes)

    def test_retry_after_contact(self):
        events = []
        def pad(t):
            if t<2:
                self.assertFalse(self.writes)
            return .7<t<.9 or 2<t<2.2
        result = self.simulate(pad,lambda t:(.8<t<1.2,False),[],events.append)
        self.assertIn("20 s",result)
        self.assertEqual(events,[2,2,1,3])
        self.assertEqual(self.torque,1)

    def test_tap_still_stops_on_early_contact(self):
        with self.assertRaisesRegex(RuntimeError, "feet clear during ramp"):
            self.simulate(lambda t:.7<t<.9,lambda t:(t>2,False),[],lambda n:None)
        self.assertEqual(self.torque,1)
        self.assertTrue(self.moves)

    def test_weight_transfer(self):
        rows = []
        self.auto = True
        result = self.simulate(lambda t:.7<t<12,lambda t:(t>7,t>7.5),rows)
        self.assertEqual(result,"Operator stop")
        self.assertEqual(self.torque,0)
        self.assertTrue(len(rows)>150)
        self.assertIn("double contact 4.",stand.summarize(rows))
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))
        self.assertLess(len(self.moves),180)

    def test_weight_early_contact(self):
        with self.assertRaisesRegex(RuntimeError, "feet clear"):
            self.simulate(lambda t:t>.7,lambda t:(t>2,False),[])
        self.assertEqual(self.torque,1)

    def test_weight_timeout(self):
        rows = []
        self.assertIn("window ended",self.simulate(lambda t:t>.7,transfer=rows))
        self.assertEqual(stand.summarize(rows),"No double contact")
        self.assertEqual(self.torque,1)

    def test_weight_low_voltage_stays_in_hold(self):
        def pad(t):
            if t>8:
                self.voltage=64
            return t>.7
        rows = []
        self.assertIn("20 s", self.simulate(pad,lambda t:(t>7,t>7),rows))
        self.assertEqual(rows[-1][-1],6.4)
        self.assertEqual(self.torque,1)

    def test_move(self):
        self.assertIn("Crouch held",self.simulate(lambda t:t>.7))
        self.assertEqual(self.writes[:3],[48,42,40])
        self.assertEqual(self.torque,1)
        np.testing.assert_array_equal(self.moves[0],CAL.encode(DROOP))
        np.testing.assert_array_equal(self.moves[-1],CAL.encode(HOME))
        self.assertLessEqual(np.max(abs(np.diff(self.moves,axis=0))),6)
        np.testing.assert_array_equal(np.delete(self.moves[45],6), np.delete(self.moves[0],6))

    def test_foot(self):
        with self.assertRaises(RuntimeError):
            self.simulate(lambda t:t>.7,(1,0))
        self.assertFalse(self.writes)

    def test_auto_on(self):
        self.auto = True
        self.assertIn("Crouch held",self.simulate(lambda t:t>.7))
        self.assertNotIn(40,self.writes)  # preload enabled torque, no release requested
        self.assertEqual(self.torque,1)

    def test_mixed(self):
        self.auto = "mixed"
        with self.assertRaisesRegex(RuntimeError, "Mixed torque"):
            self.simulate(lambda t:t>.7)
        self.assertEqual(self.torque,1)
        self.assertEqual(len(self.moves),1)

    def test_lb_already_held(self):
        with self.assertRaises(RuntimeError):
            self.simulate(lambda t:True)
        self.assertFalse(self.writes)

    def test_press_while_settling(self):
        self.auto = True
        self.assertIn("Crouch held",self.simulate(lambda t:t>.03))
        self.assertEqual(self.torque,1)

    def test_cancel_while_settling(self):
        self.assertIn("Cancelled",self.simulate(lambda t:.03<t<.10))
        self.assertFalse(self.writes)

    def test_release(self):
        self.assertEqual("Operator stop",self.simulate(lambda t:.7<t<2))
        self.assertEqual(self.torque,0)
        self.assertGreater(len(self.moves),2)

    def test_low(self):
        def pad(t):
            if t > 1:
                self.voltage = 65
            return t>.7
        self.assertIn("Crouch held",self.simulate(pad))
        self.assertEqual(self.torque,1)

    def test_isolated_dip_during_motion(self):
        self.auto = True
        self.samples[21] = [(76,0)]*45 + [(64,0),(76,0)]
        self.assertIn("Crouch held",self.simulate(lambda t:t>.7))
        self.assertFalse(self.samples[21])
        self.assertEqual(self.torque,1)

    def test_low_twice(self):
        self.samples[21] = [(64,0),(65,0)]
        self.assertIn("Crouch held",self.simulate(lambda t:t>.7))
        self.assertFalse(self.samples[21])

    def test_placement_voltage_then_temperature_spike(self):
        # Reproduce the observed values during the transfer stage with a fake bus.
        self.auto = True
        self.samples[23] = [(76,0)]*180 + [(65,0),(75,0)]
        self.temps[31] = [26]*190 + [82,26]
        rows, cues = [], []
        result = self.simulate(lambda t:.7<t<.9, lambda t:(t>8,t>8), rows, cues.append)
        self.assertIn("20 s",result)
        self.assertFalse(self.samples[23] or self.temps[31])
        self.assertEqual(cues,[2,1,3])
        self.assertTrue(any(r[1] and r[2] for r in rows))
        self.assertEqual(self.torque,1)

    def test_confirmed_heat_stops(self):
        self.temps[31] = [26]*45 + [82,81]
        with self.assertRaisesRegex(RuntimeError, "Servo 31.*81 C"):
            self.simulate(lambda t:t>.7)
        self.assertEqual(self.torque,1)

    def test_temperature_alarm_on_either_read_stops(self):
        for flags in ([4], [0,4]):
            self.now = 0.
            self.temps[31] = [82,26]
            self.samples[31] = [(75,flag) for flag in flags]
            with self.assertRaisesRegex(OSError, "Servo 31 status 0x04"):
                self.simulate(lambda t:t>.7)
            self.assertFalse(self.writes)

    def test_several_outliers_need_confirmation(self):
        self.temps[31] = [82,26]
        self.temps[23] = [81,26]
        self.samples[24] = [(87,0),(75,0)]
        self.assertIn("Crouch held",self.simulate(lambda t:t>.7))
        self.assertFalse(self.temps[31] or self.temps[23] or self.samples[24])

    def test_voltage_status_kept_on_either_read(self):
        for samples in ([(64,1)], [(64,0),(76,1)]):
            self.now = 0.
            self.temps[21] = [82,26]
            self.samples[21] = samples
            with patch("feedback.read", self.read):
                frame = stand.scan(None,CAL,1000)
                frame.verify(False)
                self.assertEqual(frame.voltage_flags[IDS.index(21)], 2)
        self.assertFalse(self.writes)

    def test_changed_goal_during_recheck(self):
        original = self.read
        def changed(fd, mid, reg, n):
            raw = bytearray(original(fd, mid, reg, n))
            if mid == 21 and raw[22] == 76:
                raw[2] ^= 1
            return bytes(raw)
        self.samples[21] = [(64,0),(76,0)]
        self.temps[21] = [82,26]
        with patch("feedback.read",changed):
            with self.assertRaisesRegex(RuntimeError, "goal changed"):
                stand.scan(None,CAL,1000)

    def test_recover_outside_limits(self):
        for start in (stand.LOW-.15, stand.HIGH+.15, DROOP):
            previous = start
            for t in np.arange(0, 15, stand.PERIOD):
                current = stand.target_at(start, t, from_stand=True)
                stand.check_goal(previous,current)
                self.assertLessEqual(max(abs(current-previous)),.009001)
                previous = current
            np.testing.assert_allclose(previous,HOME)

    def test_bad_goals_and_invalid_readings(self):
        with self.assertRaises(RuntimeError):
            stand.check_goal(stand.LOW-.1, stand.LOW-.11)
        with self.assertRaises(RuntimeError):
            stand.check_goal(HOME,stand.HIGH+.01)
        for q in (np.zeros(13), np.full(14,np.nan), np.full(14,np.inf)):
            with self.assertRaises(RuntimeError):
                stand.check_start(q)

    def test_fully_bent_knee_does_not_bend_further(self):
        q = HOME.copy()
        q[3] = np.radians(99)
        self.assertEqual(stand.lift_pose(q)[3], q[3])

    def test_tnkr_trial(self):
        from first_steps import FirstSteps
        from unittest.mock import Mock
        self.working_limit=1000
        self.auto=True
        net=Mock()
        net.run.return_value=[np.zeros((1,14))]
        self.lifecycle(FirstSteps(net, five_seconds=True, tnkr=True))
        self.assertEqual(self.gain_changes,[(0,[2]*14),(1,[30]*5+[8]*4+[30]*5),(0,[32]*14)])
        self.assertNotIn(48,self.writes)
        self.assertEqual(self.writes[-2:],[40,21])
        np.testing.assert_array_equal(self.moves[1],CAL.encode(HOME))

    def test_heading_trial(self):
        from first_steps import FirstSteps
        from unittest.mock import Mock
        self.working_limit = 1000
        self.auto = True
        net = Mock()
        net.run.return_value = [np.zeros((1, 14))]
        trial = FirstSteps(net, five_seconds=True, tnkr=True, heading=True)
        self.lifecycle(trial)
        self.assertEqual(self.writes[-2:], [40, 21])
        self.assertNotIn(48, self.writes)
        self.assertEqual(trial.policy.heading, 0)

    def test_heading_feedback(self):
        from first_steps import HeadingPolicy
        from unittest.mock import Mock
        net = Mock()
        net.run.return_value = [np.zeros((1, 14))]
        for direction in (-1, 1):
            policy = HeadingPolicy(net, 2.)
            def tick(speed):
                obs, _, _ = policy.step(np.array([0, 0, direction]), np.zeros(3),
                                        [speed] + [0]*6, HOME, np.zeros(14), [1, 1])
                return obs[8]
            self.assertEqual(tick(0), 0)
            self.assertEqual(tick(.12), 0)
            self.assertAlmostEqual(tick(.12), -.008 * direction)
            for _ in range(248):
                tick(.12)
            self.assertAlmostEqual(policy.turn, -.5 * direction)
            self.assertEqual(tick(0), 0)
            self.assertEqual(tick(0), 0)
            self.assertAlmostEqual(policy.heading, 5 * direction)

    def test_drive_lifecycle(self):
        from first_steps import FirstSteps
        from unittest.mock import Mock
        self.working_limit = 1000
        self.auto = True
        net = Mock()
        net.run.return_value = [np.zeros((1, 14))]
        trial = FirstSteps(net, drive=True)
        self.lifecycle(trial, cancel=12)
        self.assertEqual(trial.phase, "policy")
        self.assertGreater(len(trial.rows), 304)
        self.assertEqual(self.writes[-2:], [40, 21])
        self.assertNotIn(48, self.writes)

    def test_drive_sticks_and_restart(self):
        from first_steps import FirstSteps
        from unittest.mock import Mock
        net = Mock()
        net.run.return_value = [np.full((1,14), .2)]
        trial = FirstSteps(net, drive=True)
        frame = Mock(q=HOME, velocity=np.zeros(14), volts=np.full(14,7.6))
        imu = (np.array([0,0,.1]), np.array([0,0,9.81]), 1.)
        def tick(a=False, x=0., y=0., turn=0.):
            self.now += .02
            trial.step(self.now, frame, imu, [1,1], a, command=np.array([x,y,turn,0,0,0,0]))
        tick()
        tick(True,.12)
        tick(True)
        self.assertEqual(trial.phase,"waiting")
        for _ in range(2):
            tick()
            tick(True)
            for i in range(26):
                tick(i < 4,.12)
            np.testing.assert_array_equal(trial.rows[-1][1][6:9],np.zeros(3))
            tick(x=.12)
            tick(x=.12)
            self.assertLess(trial.rows[-1][1][8],0)
            tick(x=-.1,y=.05,turn=.6)
            np.testing.assert_allclose(trial.rows[-1][1][6:9],[-.1,.05,.6])
            tick(x=-.1)
            self.assertEqual(trial.rows[-1][1][8],0)
            tick(y=.08)
            self.assertLess(trial.rows[-1][1][8],0)
            tick()
            self.assertEqual(trial.rows[-1][1][8],0)
            for i in range(27):
                tick(True,.12)
                np.testing.assert_array_equal(trial.rows[-1][1][6:9],np.zeros(3))
            self.assertEqual(trial.phase,"return")
            for i in range(50):
                tick(True)
            self.assertEqual(trial.phase,"waiting")
            np.testing.assert_allclose(trial.target,HOME)
        self.assertEqual(len(trial.commands),len(trial.rows))

    def test_tnkr_stop_during_startup(self):
        from first_steps import FirstSteps
        self.working_limit=1000
        self.lifecycle(FirstSteps(None, five_seconds=True, tnkr=True), cancel=2.2)
        self.assertEqual(self.gain_changes,[(0,[2]*14),(0,[32]*14)])
        self.assertEqual(self.writes[-2:],[40,21])

    def test_tnkr_mismatch_before_start(self):
        from first_steps import FirstSteps
        self.gains[13]=31
        with self.assertRaisesRegex(RuntimeError,"ID 13"):
            self.lifecycle(FirstSteps(None, five_seconds=True, tnkr=True))
        self.assertFalse(self.writes)

    def test_tnkr_rejects_unlocked_servo(self):
        original = self.read
        def unlocked(fd, mid, reg, n):
            raw = bytearray(original(fd, mid, reg, n))
            if n==26 and mid==13:
                raw[15]=0
            return raw
        with patch("feedback.read",unlocked),patch("motors.os.write",self.send):
            with self.assertRaisesRegex(RuntimeError,"unlocked"):
                stand.temporary_kp(None,CAL,stand.SOFT_KP)
        self.assertFalse(self.writes)

    def test_full_lifecycle(self):
        self.lifecycle()
        self.assertEqual(self.writes[-2:],[40,48])

    def drive_fixture(self):
        from first_steps import FirstSteps
        from unittest.mock import Mock
        self.working_limit = 1000
        self.auto = True
        net = Mock()
        net.run.return_value = [np.full((1, 14), .45)]
        return FirstSteps(net, drive=True)

    def test_voltage_packet_and_register_in_drive_log(self):
        from feedback import packet, parse
        from tempfile import TemporaryDirectory
        from pathlib import Path
        trial = self.drive_fixture()
        original = self.read
        def dip(fd, mid, reg, n):
            raw = original(fd, mid, reg, n)
            if mid == 24 and n == 26 and 6 < self.now < 7:
                raw[22] = 56
                raw[25] = int(self.now > 6.5)
                return parse(packet(bytes([mid, n+2, 1]) + raw), mid, n)
            return raw
        self.read = dip
        self.lifecycle(trial, cancel=10)
        with TemporaryDirectory() as folder, patch("first_steps.ROOT",Path(folder)):
            trial.save()
            with np.load(next(Path(folder).glob("runs/*.npz"))) as log:
                flags = log["voltage_flags"][:,IDS.index(24)]
                self.assertEqual(set(flags), {0, 1, 3})
                np.testing.assert_allclose(log["volts"][flags>0, IDS.index(24)], 5.6)
                self.assertGreater(len(flags) - np.flatnonzero(flags)[-1], 100)
        self.assertEqual(self.writes.count(40), 1)  # manual B at 10 s

    def test_controller_lost_in_stride(self):
        trial = self.drive_fixture()
        def pad():
            if self.now > 6:
                if not hasattr(self, "before_loss"):
                    self.before_loss = len(self.moves)
                raise RuntimeError("Xbox disconnected")
            return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, False
        with self.assertRaisesRegex(RuntimeError, "Xbox disconnected"):
            self.lifecycle(trial, controller=pad)
        ramp = np.array(self.moves[self.before_loss-1:])
        self.assertGreater(len(ramp), 4)
        self.assertLessEqual(np.max(abs(np.diff(ramp,axis=0))), 14)
        np.testing.assert_array_equal(ramp[-1], CAL.encode(HOME))
        self.assertEqual(self.torque,1)
        self.assertNotIn(40,self.writes)
        self.assertEqual(self.writes[-1],42)
        self.assertEqual(len(self.gain_changes),2)
        self.assertEqual(trial.fault["recovery"],"standing goals verified")
        self.assertFalse(trial.fault["release_verified"])

    def test_hangup_mid_stride_then_manual_b(self):
        trial = self.drive_fixture()
        def pad():
            if self.now > 6 and not hasattr(self,"before_loss"):
                self.before_loss = len(self.moves)
                self.handlers[stand.signal.SIGHUP](stand.signal.SIGHUP,None)
            return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, self.now>7
        self.lifecycle(trial, cancel=7, controller=pad)
        self.assertGreater(self.now,7)
        self.assertGreater(len(self.moves), self.before_loss)
        self.assertIn("Signal",trial.fault["failure"])
        self.assertEqual(trial.fault["recovery"],"standing goals verified")
        self.assertTrue(trial.fault["release_verified"])
        np.testing.assert_array_equal(self.ticks,CAL.encode(HOME))
        self.assertEqual(self.writes[-2:], [40,21])

    def test_timeout_on_bus_does_not_attempt_home(self):
        trial = self.drive_fixture()
        original = self.read
        def lost(fd, mid, reg, n):
            if self.now > 6 and n == 26 and mid == 24:
                if not hasattr(self,"before_loss"):
                    self.before_loss = len(self.moves)
                raise TimeoutError("no response")
            return original(fd,mid,reg,n)
        self.read = lost
        def pad():
            if self.now > 6.1:
                raise RuntimeError("Xbox disconnected")
            return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, False
        with self.assertRaisesRegex(TimeoutError,"no response"):
            self.lifecycle(trial,controller=pad)
        self.assertEqual(len(self.moves), self.before_loss)
        self.assertNotIn(40,self.writes)
        self.assertEqual(trial.fault["recovery"],"no new targets")

    def test_invalid_policy_returns_then_waits_for_b(self):
        trial = self.drive_fixture()
        def pad():
            if self.now > 6:
                trial.policy.net.run.return_value = [np.full((1,14),np.nan)]
            if self.now > 7:
                np.testing.assert_array_equal(self.ticks,CAL.encode(HOME))
                self.assertEqual(self.torque,1)
                self.assertNotIn(40,self.writes)
            return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, self.now>7
        with self.assertRaisesRegex(ValueError, "Invalid policy action"):
            self.lifecycle(trial, controller=pad)
        self.assertGreater(self.now,7)
        self.assertEqual(self.writes[-2:], [40,21])
        self.assertEqual(self.torque,0)

    def test_bad_bus_during_recovery_never_replays_or_releases(self):
        trial = self.drive_fixture()
        def pad():
            if self.now > 6:
                if not hasattr(self, "before_loss"):
                    self.before_loss = len(self.moves)
                    self.samples[24] = [(65,1),(65,5)]
                raise RuntimeError("Xbox disconnected")
            return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, False
        with self.assertRaisesRegex(RuntimeError, "Xbox disconnected"):
            self.lifecycle(trial, controller=pad)
        self.assertEqual(len(self.moves),self.before_loss+1)
        self.assertNotIn(40,self.writes)
        self.assertEqual(self.torque,1)

    def test_mixed_alarm_waits_for_explicit_second_lb(self):
        trial = self.drive_fixture()
        def pad():
            if self.now > 6 and not hasattr(self,"before_loss"):
                self.samples[24] = [(56,5)]
                self.before_loss = len(self.moves)
            if self.now > 6.5:
                self.assertEqual(len(self.moves),self.before_loss+1)
                self.assertNotIn(40,self.writes)
            return np.zeros(7), .7<self.now<.9 or self.now>7, 5<self.now<5.2, False
        with self.assertRaisesRegex(OSError, "status 0x05"):
            self.lifecycle(trial, controller=pad)
        self.assertGreater(self.now,7)
        self.assertEqual(self.writes[-2:], [40,21])

    def test_partial_position_write_does_not_trigger_more_writes(self):
        trial = self.drive_fixture()
        original = self.send
        def truncated(fd,data):
            if self.now > 6:
                self.writes.append(data[5])
                self.before_loss = len(self.moves)
                return len(data)-1
            return original(fd,data)
        self.send = truncated
        def pad():
            if hasattr(self,"before_loss"):
                raise RuntimeError("Xbox disconnected")
            return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, False
        with self.assertRaisesRegex(OSError, "Short motor packet"):
            self.lifecycle(trial, controller=pad)
        self.assertEqual(self.writes.count(42),len(self.moves)+1)
        self.assertNotIn(40,self.writes)
        self.assertEqual(self.torque,1)

    def live(self, pad, seconds=None, closed=lambda:False):
        """walk.py stand on simulated hardware. Returns the reason saved in its log."""
        import sys
        from argparse import Namespace
        from contextlib import nullcontext
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import Mock

        import walk

        fake = Mock()
        self.handlers = {}
        self.working_limit = 1000
        self.auto = True
        self.ticks = CAL.encode(HOME)
        fake.xbox.return_value = nullcontext(pad)
        pins = Mock()
        pins.get_values.return_value = [Mock(value=1), Mock(value=1)]
        fake.foot_inputs.return_value = nullcontext(pins)
        fake.servo_bus.return_value = nullcontext(None)
        fake.imu.return_value = nullcontext(None)
        fake.imu_read.return_value = IMU
        show = print
        def terminal(*args, **kwargs):
            if closed():
                raise OSError("Terminal closed")
            show(*args, **kwargs)
        with (TemporaryDirectory() as folder,
              patch.dict(sys.modules, {"devices":fake}),
              patch("walk.ROOT", Path(folder)),
              patch("walk.clock", lambda:self.now),
              patch("walk.time.monotonic", lambda:self.now),
              patch("walk.time.sleep", self.sleep),
              patch("walk.signal.signal", self.handlers.__setitem__),
              patch("walk.signal.SIGHUP", 1, create=True),
              patch("walk.Calibration.load", return_value=CAL),
              patch("builtins.print", terminal),
              patch("feedback.read", self.read),
              patch("motors.read", self.read),
              patch("motors.os.write", self.send)):
            walk.live(Namespace(mode="stand", arm=True, seconds=seconds), Mock())
            (log,) = Path(folder).glob("runs/*.npz")
            with np.load(log) as data:
                return str(data["reason"])

    def test_hold_to_run_time_limit_keeps_torque_until_lb_is_let_go(self):
        def pad():
            held = .5 < self.now < 3
            if self.now > 2.1 and held:
                self.assertEqual(self.torque, 1)
                self.assertNotIn(40, self.writes)
            return np.zeros(7), held, False, False
        self.assertEqual(self.live(pad, seconds=2), "time limit")
        self.assertGreater(self.now, 3)
        self.assertEqual(self.writes[-1], 40)
        self.assertEqual(self.torque, 0)

    def test_hangup_on_a_closed_terminal_keeps_torque_and_saves_the_walk_log(self):
        self.closed = False
        def pad():
            if self.now > 1.5 and not self.closed:
                self.closed = True
                self.handlers[1](1, None)
            held = .5 < self.now < 3
            if self.closed and held:
                self.assertEqual(self.torque, 1)
                self.assertNotIn(40, self.writes)
            return np.zeros(7), held, False, False
        self.assertEqual(self.live(pad, closed=lambda:self.closed), "signal 1")
        self.assertGreater(self.now, 3)
        self.assertEqual(self.writes[-1], 40)
        self.assertEqual(self.torque, 0)

    def lifecycle(self,trial=None,cancel=13,controller=None):
        import sys
        from contextlib import nullcontext
        from unittest.mock import Mock

        fake = Mock()
        self.handlers = {}
        def pad():
            if trial:
                return np.zeros(7), .7<self.now<.9, 5<self.now<5.2, self.now>cancel
            if self.now > cancel + 1:
                self.fail("Did not respond to manual release")
            return np.zeros(7), .7 < self.now < cancel, False, False
        fake.xbox.return_value = nullcontext(controller or pad)
        pins = Mock()
        pins.get_values.side_effect = lambda _: [Mock(value=int(bool(trial) and self.now>4)) for i in range(2)]
        fake.foot_inputs.return_value = nullcontext(pins)
        fake.servo_bus.return_value = nullcontext(None)
        fake.imu.return_value = nullcontext(None)
        fake.imu_read.return_value = IMU
        with (patch.dict(sys.modules, {"devices":fake}),
              patch("supported_stand.time.monotonic", lambda:self.now),
              patch("supported_stand.time.sleep", self.sleep),
              patch("supported_stand.signal.signal", self.handlers.__setitem__),
              patch("supported_stand.signal.SIGHUP", 1, create=True),
              patch("supported_stand.Calibration.load",return_value=CAL),
              patch("supported_stand.speaker",return_value=nullcontext(lambda n:None)),
              patch("supported_stand.read",self.read),
              patch("feedback.read",self.read),
              patch("motors.read",self.read),
              patch("motors.os.write",self.send)):
            if trial:
                stand.run(weight_test=True,tap=True,from_stand=True,trial=trial)
                if cancel>=13:
                    self.assertEqual(trial.phase,"done")
                    self.assertEqual(len(trial.rows),304)
            else:
                stand.run()
        self.assertEqual(self.limit,1000)
        self.assertEqual(self.torque,0)
