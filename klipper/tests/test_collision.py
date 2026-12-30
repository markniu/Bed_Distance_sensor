"""Nozzle/bed collision tests for BDsensor.py.

Runs without Klipper or hardware:

    python3 -m unittest discover -s klipper/tests

The real module is built through its real constructors. Only Klipper's side of
the interface and the sensor/bed are simulated. `Bed.nozzle` is the TRUE nozzle
height, `Bed.z` is what Klipper believes; a collision is a move that takes the
nozzle below the bed when nothing asked for contact.

Set BDSENSOR_PY to test another copy of the module.
"""
import collections
import importlib.util
import os
import sys
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
MODULE = os.environ.get('BDSENSOR_PY',
                        os.path.join(HERE, os.pardir, 'BDsensor.py'))

Z_OFFSET = -0.062
POSITION_ENDSTOP = 1.2
HOMING_SPEED = 5.
CONTACT_SPEED = 3.
OVERTRAVEL = 0.05       # how far a contact move presses before it stops
Z_HOP = 5.


class CommandError(Exception):
    pass


class FakeTrsync:
    REASON_ENDSTOP_HIT = 1
    REASON_HOST_REQUEST = 2
    REASON_COMMS_TIMEOUT = 4

    def __init__(self, mcu, trdispatch):
        self.mcu, self.steppers = mcu, []

    def get_mcu(self):
        return self.mcu

    def get_oid(self):
        return 0

    def add_stepper(self, stepper):
        self.steppers.append(stepper)

    def get_steppers(self):
        return self.steppers

    def get_command_queue(self):
        return None

    def start(self, *args):
        pass

    def set_home_end_time(self, t):
        pass

    def stop(self):
        return self.REASON_ENDSTOP_HIT


def load_module():
    ffi_main, ffi_lib = mock.MagicMock(), mock.MagicMock()
    stubs = {
        'chelper': types.SimpleNamespace(get_ffi=lambda: (ffi_main, ffi_lib)),
        'mcu': types.SimpleNamespace(MCU=object, MCU_trsync=FakeTrsync),
        'extras': types.ModuleType('extras'),
    }
    stubs['extras'].__path__ = []
    stubs['extras'].probe = types.ModuleType('extras.probe')
    stubs['extras'].manual_probe = types.SimpleNamespace(
        ProbeResult=collections.namedtuple('probe_result', [
            'bed_x', 'bed_y', 'bed_z', 'test_x', 'test_y', 'test_z']),
        verify_no_manual_probe=lambda printer: None,
        ManualProbeHelper=mock.MagicMock())
    with mock.patch.dict(sys.modules, stubs):
        spec = importlib.util.spec_from_file_location(
            'extras.BDsensor', MODULE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    module.time = types.SimpleNamespace(sleep=lambda t: None)
    return module


BD = load_module()


class Bed:
    """Toolhead, bed and sensor. Doubles as the toolhead's kinematics."""

    def __init__(self):
        self.x, self.y = 175., 154.5
        self.z = self.nozzle = 10.
        self.homed = 'xy'
        self.moves = 0
        self.lowest = self.nozzle
        self.raw_mode = False
        self.drift = 0.         # sensor reading error, cleared by calibration
        self.mcu = mock.MagicMock()

    # toolhead interface
    def get_position(self):
        return [self.x, self.y, self.z, 0.]

    def set_position(self, pos, homing_axes=''):
        self.z = pos[2]
        self.homed += homing_axes

    def manual_move(self, coord, speed):
        self.moves += 1
        if self.moves > 2000:
            raise AssertionError("runaway: over 2000 moves")
        coord = list(coord) + [None] * (3 - len(coord))
        self.x = self.x if coord[0] is None else coord[0]
        self.y = self.y if coord[1] is None else coord[1]
        if coord[2] is not None:
            self.nozzle += coord[2] - self.z
            self.z = coord[2]
            self.lowest = min(self.lowest, self.nozzle)

    def get_kinematics(self):
        return self

    def get_steppers(self):
        return []

    def get_status(self, eventtime):
        return {'homed_axes': self.homed}

    def get_last_move_time(self):
        return 0.

    def wait_moves(self):
        pass

    def dwell(self, delay):
        pass

    def register_lookahead_callback(self, callback):
        callback(0.)

    # sensor interface
    def i2c(self, cmd, data=0):
        if cmd == BD.CMD_DISTANCE_RAWDATA_TYPE:
            self.raw_mode = True
        elif cmd == BD.CMD_DISTANCE_MODE:
            self.raw_mode = False
        elif cmd == BD.CMD_END_CALIBRATE:
            self.drift = 0.
        elif cmd == BD.CMD_READ_DATA:
            # The reading stops changing once the nozzle rests on the bed
            height = max(self.nozzle, 0.)
            if self.raw_mode:
                return min(int(round(200 + height * 250)), 1023)
            return min(int(round((height + self.drift) * 100)), 390)
        return 0


class Config:
    def __init__(self, printer, name, values, sections=None):
        self.printer, self.name = printer, name
        self.values, self.sections = values, sections or {}

    def get_printer(self):
        return self.printer

    def get_name(self):
        return self.name

    def has_section(self, name):
        return name in self.sections

    def getsection(self, name):
        return Config(self.printer, name, self.sections[name])

    def get(self, key, *default, **kwargs):
        if key in self.values:
            return self.values[key]
        if not default:
            raise CommandError("missing option " + key)
        return default[0]

    def getfloat(self, key, *default, **kwargs):
        value = self.get(key, *default)
        return value if value is None else float(value)

    getint = getboolean = get

    def getchoice(self, key, choices, default=None):
        return choices[self.get(key, default)]


class Gcmd:
    error = CommandError

    def __init__(self, command, params=None):
        self.command, self.params = command, params or {}

    def get_command(self):
        return self.command

    def get_command_parameters(self):
        return self.params

    def get(self, key, default=None, **kwargs):
        return self.params.get(key, default)

    def get_float(self, key, default=None, **kwargs):
        value = self.params.get(key, default)
        return value if value is None else float(value)

    def get_int(self, key, default=None, **kwargs):
        value = self.params.get(key, default)
        return value if value is None else int(value)

    def respond_info(self, msg):
        pass

    respond_raw = respond_info


class Printer:
    """A printer with a BDsensor, driven the way old or new Klipper does it."""
    command_error = CommandError

    def __init__(self, new_klipper, **stepper_z):
        self.new_klipper = new_klipper
        self.bed = Bed()
        self.handlers = collections.defaultdict(list)
        self.commands, self.scripts, self.probing = {}, [], []
        self.fail_at = None
        self.objects = {
            'toolhead': self.bed, 'homing': self, 'gcode': self,
            'pins': self, 'gcode_move': mock.MagicMock()}
        z = dict(position_min=-2., homing_speed=HOMING_SPEED,
                 second_homing_speed=CONTACT_SPEED, homing_retract_dist=0.)
        z.update(stepper_z)
        self.rail = types.SimpleNamespace(
            homing_speed=z['homing_speed'],
            second_homing_speed=z['second_homing_speed'],
            homing_retract_dist=z['homing_retract_dist'],
            get_endstops=lambda: [(self.sensor, 'stepper_z')])
        self.chip = mock.MagicMock()
        self.chip.create_oid.return_value = 0
        self.chip.print_time_to_clock.return_value = 0
        self.chip.seconds_to_clock.return_value = 0
        self.chip.is_fileoutput.return_value = False
        config = Config(self, 'BDsensor', {
            'sda_pin': 'PB8', 'scl_pin': 'PB9', 'delay': '10',
            'z_offset': Z_OFFSET, 'y_offset': 20.5, 'no_stop_probe': '',
            'position_endstop': POSITION_ENDSTOP, 'collision_homing': 1,
            'collision_calibrate': 1, 'speed': 3., 'homing_cmd': 'G990028',
        }, {'stepper_z': z})
        self.sensor = BD.load_config(config)
        self.probe = self.objects['probe']
        self.sensor.I2C_BD_send = self.bed.i2c
        self.sensor._home_cmd = self.chip.home_cmd
        self.sensor.bdversion, self.sensor.switch_mode = 'V1.2b', 1

    # printer / gcode / pins / homing objects, as the module sees them
    def lookup_object(self, name, *default):
        return self.objects.get(name) or mock.MagicMock()

    def load_object(self, config, name):
        return self.lookup_object(name)

    def add_object(self, name, obj):
        self.objects[name] = obj

    def get_reactor(self):
        return mock.MagicMock()

    def register_event_handler(self, event, callback):
        self.handlers[event].append(callback)

    def send_event(self, event, *args):
        for callback in self.handlers[event]:
            callback(*args)

    def register_command(self, name, callback, desc=None):
        self.commands[name] = callback

    def create_gcode_command(self, command, line, params):
        return Gcmd(command, params)

    def respond_info(self, msg, log=True):
        pass

    def Coord(self, pos):
        return tuple(pos)

    def register_chip(self, name, chip):
        pass

    def lookup_pin(self, pin, **kwargs):
        return {'chip': self.chip, 'pin': pin, 'invert': 0}

    def run_script_from_command(self, script):
        self.scripts.append(script)
        if script == 'SET_KINEMATIC_POSITION Z=0':
            self.bed.set_position([0., 0., 0.], 'z')
        elif script == 'G1 Z0':
            self.bed.manual_move([None, None, 0.], 5.)
        elif script == 'M102 S-6':
            self.commands['M102'](Gcmd('M102', {'S': -6}))
        elif script.startswith('G990028'):
            self.home_z()
        elif script != 'BED_MESH_CLEAR':
            raise AssertionError("unexpected script " + script)

    def probing_move(self, sensor, pos, speed):
        """One descent. The MCU is told what to stop on via the last argument
        of BDendstop_home: 1 = nozzle contact, else a height in 0.01mm."""
        hmove = types.SimpleNamespace(get_mcu_endstops=lambda: [self.sensor])
        self.send_event('homing:homing_move_begin', hmove)
        self.sensor.home_start(0., 0., 0, 0.)
        stop_on = self.chip.home_cmd.send.call_args[0][0][-1]
        contact = stop_on == 1
        self.probing.append(('contact' if contact else 'contactless', speed))
        if self.fail_at is not None:
            self.bed.nozzle, self.fail_at = self.fail_at, None
            self.send_event('homing:homing_move_end', hmove)
            raise CommandError("No trigger on probe after full movement")
        target = -OVERTRAVEL if contact else stop_on / 100. - self.bed.drift
        self.bed.z += target - self.bed.nozzle
        self.bed.nozzle = target
        if not contact:
            self.bed.lowest = min(self.bed.lowest, target)
        self.sensor.home_wait(0.)
        self.send_event('homing:homing_move_end', hmove)
        return self.bed.get_position()

    # the two ways Klipper homes Z
    def home_z(self):
        if self.bed.z < Z_HOP and 'z' in self.bed.homed:
            self.bed.manual_move([None, None, Z_HOP], 15.)
        self.bed.set_position([0., 0., 464.], 'z')
        if self.new_klipper:
            self._home_z_via_probe_session()
        else:
            self._home_z_via_home_rails()
        self.after_home = (self.bed.z, self.bed.nozzle)
        if self.bed.z < Z_HOP:
            self.bed.manual_move([None, None, Z_HOP], 15.)

    def _home_z_via_probe_session(self):    # Klipper 5cbebdc3c (2026-05-25) on
        gcmd = Gcmd('G28', {'HOME_ATTEMPT_NUM': '1', 'SAMPLES': '1',
                            'PROBE_SPEED': str(self.rail.homing_speed)})
        session = self.probe.start_probe_session(gcmd)
        session.run_probe(gcmd)
        result = session.pull_probed_results()[0]
        pos = self.bed.get_position()
        pos[2] -= result.bed_z
        self.bed.set_position(pos)
        session.end_probe_session()

    def _home_z_via_home_rails(self):       # Klipper before that
        self.send_event('homing:home_rails_begin', None, [self.rail])
        self.probing_move(self.sensor, None, self.rail.homing_speed)
        self.bed.set_position([0., 0., POSITION_ENDSTOP])
        self.send_event('homing:home_rails_end', None, [self.rail])

    # user level actions
    def command(self, name, **params):
        """Run a command; errors are announced as Klipper's gcode.py does."""
        try:
            if name == 'G28_Z':
                self.home_z()
            else:
                self.commands[name](Gcmd(name, params))
        except CommandError:
            self.send_event('gcode:command_error')
            raise

    def g28(self):
        """The two pass G28 macro: contactless, then contact."""
        for collision in (0, 1):
            self.command('BDSENSOR_SET', COLLISION_HOMING=collision)
            self.command('G28_Z')

    def home_x(self):
        rail = types.SimpleNamespace(get_endstops=lambda: [(object(), 'x')])
        self.send_event('homing:home_rails_begin', None, [rail])
        self.send_event('homing:home_rails_end', None, [rail])

    def session(self, command, points=1):
        gcmd = Gcmd(command)
        session = self.probe.start_probe_session(gcmd)
        for _ in range(points):
            session.run_probe(gcmd)
        session.pull_probed_results()
        session.end_probe_session()

    def z_error(self):
        """Klipper Z minus true height; ideally the configured z_offset."""
        return self.bed.z - self.bed.nozzle


class CollisionCase:
    new_klipper = True

    def printer(self, **kwargs):
        return Printer(self.new_klipper, **kwargs)

    def assertHomed(self, printer, tolerance=0.03):
        self.assertAlmostEqual(printer.z_error(), Z_OFFSET, delta=tolerance)

    def reset_probing(self, printer):
        printer.probing.clear()
        printer.bed.lowest = printer.bed.nozzle

    def assertNoContact(self, printer):
        self.assertTrue(printer.probing)
        self.assertEqual({kind for kind, _ in printer.probing},
                         {'contactless'})
        self.assertGreater(printer.bed.lowest, 1.)


class HomingTests(CollisionCase):
    def test_contactless_pass_stays_off_the_bed(self):
        p = self.printer()
        p.command('BDSENSOR_SET', COLLISION_HOMING=0)
        p.command('G28_Z')
        self.assertEqual(p.probing, [('contactless', HOMING_SPEED)])
        self.assertGreater(p.bed.lowest, 1.)
        self.assertHomed(p)

    def test_contact_pass_is_slow_and_sets_z(self):
        p = self.printer()
        p.g28()
        self.assertEqual(p.probing, [('contactless', HOMING_SPEED),
                                     ('contact', CONTACT_SPEED)])
        self.assertHomed(p)

    def test_first_layer_height_after_g28(self):
        # Z off by position_endstop drove the nozzle ~1mm into the bed here
        p = self.printer()
        p.g28()
        self.reset_probing(p)
        p.bed.manual_move([None, None, 0.2], 5.)
        self.assertGreater(p.bed.nozzle, 0.15)
        self.assertLess(p.bed.nozzle, 0.35)

    def test_z_is_right_before_the_hop(self):
        p = self.printer()
        p.g28()
        z, nozzle = p.after_home
        self.assertAlmostEqual(nozzle, 0., delta=0.03)
        self.assertAlmostEqual(z, Z_OFFSET, delta=0.03)

    def test_previous_probe_command_does_not_break_homing(self):
        for command in ('QUAD_GANTRY_LEVEL', 'PROBE', 'BED_MESH_CALIBRATE'):
            p = self.printer()
            p.g28()
            p.session(command)
            p.g28()
            self.assertHomed(p)

    def test_repeated_homing_does_not_drift(self):
        p = self.printer()
        for _ in range(5):
            p.g28()
            self.assertHomed(p)

    def test_homing_speed_is_restored(self):
        p = self.printer()
        p.g28()
        p.g28()
        self.assertEqual([speed for _, speed in p.probing],
                         [HOMING_SPEED, CONTACT_SPEED] * 2)

    def test_retract_dist_disables_the_speed_swap(self):
        # Klipper then runs its own second pass at second_homing_speed
        p = self.printer(homing_retract_dist=5.)
        p.command('G28_Z')
        self.assertEqual(p.probing, [('contact', HOMING_SPEED)])


class ProbingTests(CollisionCase):
    """COLLISION_HOMING stays 1 after G28; probing must ignore it."""

    def test_probe_commands_never_touch_the_bed(self):
        for command in ('PROBE', 'PROBE_ACCURACY', 'PROBE_CALIBRATE'):
            p = self.printer()
            p.g28()
            self.reset_probing(p)
            p.command(command)
            self.assertNoContact(p)

    def test_moving_after_probe_does_not_drag_the_nozzle(self):
        p = self.printer()
        p.g28()
        p.command('PROBE')
        p.bed.manual_move([50., 50.], 100.)
        self.assertGreater(p.bed.nozzle, 1.)

    def test_probe_leaves_z_alone(self):
        p = self.printer()
        p.g28()
        before = p.z_error()
        p.command('PROBE')
        self.assertAlmostEqual(p.z_error(), before)

    def test_levelling_with_tilt_probe(self):
        for command in ('QUAD_GANTRY_LEVEL', 'Z_TILT_ADJUST'):
            p = self.printer()
            p.g28()
            p.command('BDSENSOR_SET', QGL_TILT_PROBE=1)
            self.reset_probing(p)
            p.session(command, points=4)
            self.assertNoContact(p)

    def test_unnamed_session(self):
        # Klipper's own PROBE_ACCURACY opens its session with an empty command
        p = self.printer()
        p.g28()
        self.reset_probing(p)
        p.session('', points=3)
        self.assertNoContact(p)

    def test_scans_do_not_move_z(self):
        for command in ('QUAD_GANTRY_LEVEL', 'BED_MESH_CALIBRATE'):
            p = self.printer()
            p.g28()
            p.command('BDSENSOR_SET', QGL_TILT_PROBE=0)
            p.bed.manual_move([None, None, 1.], 5.)
            self.reset_probing(p)
            p.session(command, points=4)
            self.assertEqual(p.probing, [])
            self.assertAlmostEqual(p.bed.z, 1.)
            self.assertHomed(p)

    def test_homing_xy_does_not_arm_contact_mode(self):
        p = self.printer()
        p.g28()
        p.home_x()
        self.reset_probing(p)
        p.command('PROBE')
        self.assertNoContact(p)
        self.assertHomed(p)


class CalibrationTests(CollisionCase):
    def test_calibrate_after_homing(self):
        p = self.printer()
        p.g28()
        p.command('M102', S=-6)
        self.assertAlmostEqual(p.bed.nozzle, 4., delta=0.1)
        p.g28()
        self.assertHomed(p)

    def test_calibrate_homes_z_by_contact_when_unhomed(self):
        p = self.printer()
        p.command('M102', S=-6)
        self.assertEqual(p.probing, [('contact', CONTACT_SPEED)])
        self.assertAlmostEqual(p.z_error(), 0., delta=0.03)

    def test_probe_after_calibration_is_contactless(self):
        p = self.printer()
        p.command('M102', S=-6)
        self.reset_probing(p)
        p.command('PROBE')
        self.assertNoContact(p)

    def test_changed_plate_triggers_recalibration(self):
        for drift in (0.2, -0.2):
            p = self.printer()
            p.bed.drift = drift
            p.g28()
            self.assertIn('M102 S-6', p.scripts)
            self.assertEqual(p.bed.drift, 0.)
            self.assertAlmostEqual(p.z_error(), 0., delta=0.03)
            p.scripts.clear()
            p.g28()
            self.assertNotIn('M102 S-6', p.scripts)
            self.assertHomed(p)


class ErrorTests(CollisionCase):
    def fail_home(self, p, nozzle):
        p.fail_at = nozzle
        with self.assertRaises(CommandError):
            p.command('G28_Z')

    def test_failed_homing_does_not_move_the_nozzle(self):
        for collision in (0, 1):
            for nozzle in (1., 20.):
                p = self.printer()
                p.command('BDSENSOR_SET', COLLISION_HOMING=collision)
                p.bed.moves = 0
                self.fail_home(p, nozzle)
                self.assertEqual(p.bed.moves, 0)
                self.assertAlmostEqual(p.bed.nozzle, nozzle)

    def test_probe_and_homing_recover_after_failed_homing(self):
        p = self.printer()
        p.g28()
        self.fail_home(p, 3.)
        p.g28()
        self.assertHomed(p)
        self.reset_probing(p)
        p.command('PROBE')
        self.assertNoContact(p)

    def test_failed_probe_does_not_move_the_nozzle(self):
        p = self.printer()
        p.g28()
        p.bed.moves, p.fail_at = 0, 2.
        with self.assertRaises(CommandError):
            p.command('PROBE')
        self.assertEqual(p.bed.moves, 0)

    def test_homing_and_probe_work_after_an_aborted_mesh(self):
        p = self.printer()
        p.g28()
        p.probe.start_probe_session(Gcmd('BED_MESH_CALIBRATE'))
        p.send_event('gcode:command_error')     # e.g. move out of range
        p.g28()
        self.assertHomed(p)
        self.reset_probing(p)
        p.command('PROBE')
        self.assertNoContact(p)

    def test_failed_calibration_does_not_leave_contact_mode_on(self):
        p = self.printer()
        p.fail_at = 3.
        with self.assertRaises(CommandError):
            p.command('M102', S=-6)
        p.probing.clear()
        p.command('BDSENSOR_SET', COLLISION_HOMING=0)
        p.command('G28_Z')
        # Older Klipper keeps the slower speed after a failed contact pass
        self.assertEqual([kind for kind, _ in p.probing], ['contactless'])


# Every test runs against both ways Klipper homes Z
for _tests in (HomingTests, ProbingTests, CalibrationTests, ErrorTests):
    for _klipper in ('New', 'Old'):
        _name = 'Test%s%sKlipper' % (_tests.__name__[:-5], _klipper)
        globals()[_name] = type(_name, (_tests, unittest.TestCase), {
            '__module__': __name__, 'new_klipper': _klipper == 'New'})


if __name__ == '__main__':
    unittest.main()
