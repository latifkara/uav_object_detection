import pytest
from pymavlink import mavutil

from uav_tracker.types import VelocityCommand
from uav_tracker.vehicle import create_vehicle
from uav_tracker.vehicle.dry_run import DryRunVehicle
from uav_tracker.vehicle.mavlink import VELOCITY_YAW_RATE_MASK, MavlinkVehicle

ml = mavutil.mavlink
COPTER_GUIDED = 4
COPTER_LOITER = 5


class FakeMav:
    def __init__(self):
        self.position_targets = []
        self.commands = []

    def set_position_target_local_ned_send(self, *args):
        self.position_targets.append(args)

    def command_long_send(self, *args):
        self.commands.append(args)


class FakeConnection:
    target_system = 1
    target_component = 1

    def __init__(self):
        self.mav = FakeMav()
        self.modes = []
        self.closed = False

    def set_mode(self, mode):
        self.modes.append(mode)

    def recv_match(self, **kwargs):
        return None

    def close(self):
        self.closed = True


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def heartbeat(custom_mode, armed=False, mav_type=ml.MAV_TYPE_QUADROTOR):
    base = ml.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (ml.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    return ml.MAVLink_heartbeat_message(
        mav_type, ml.MAV_AUTOPILOT_ARDUPILOTMEGA, base, custom_mode, ml.MAV_STATE_ACTIVE, 3
    )


def make_vehicle(mode=COPTER_GUIDED):
    conn, clock = FakeConnection(), Clock()
    vehicle = MavlinkVehicle(conn, clock=clock)
    vehicle.handle_message(heartbeat(mode))
    return vehicle, conn, clock


def test_dry_run_records_commands():
    v = DryRunVehicle()
    cmd = VelocityCommand(1, 2, 3, 0.1)
    assert v.send_velocity(cmd)
    assert v.sent == [cmd]
    assert v.mode == "GUIDED"


def test_heartbeat_sets_mode():
    vehicle, _, _ = make_vehicle(COPTER_GUIDED)
    assert vehicle.mode == "GUIDED"
    assert vehicle.link_alive


def test_gcs_heartbeat_ignored():
    vehicle, _, _ = make_vehicle(COPTER_GUIDED)
    vehicle.handle_message(heartbeat(0, mav_type=ml.MAV_TYPE_GCS))
    assert vehicle.mode == "GUIDED"


def test_mavlink_sends_body_velocity_with_yaw_rate():
    vehicle, conn, _ = make_vehicle()
    assert vehicle.send_velocity(VelocityCommand(1.0, 0.0, -0.5, 0.2))
    (args,) = conn.mav.position_targets
    assert args[1:3] == (1, 1)
    assert args[3] == ml.MAV_FRAME_BODY_OFFSET_NED
    assert args[4] == VELOCITY_YAW_RATE_MASK == 1479
    assert args[8:11] == (1.0, 0.0, -0.5)
    assert args[15] == 0.2


def test_mavlink_drops_commands_when_not_guided():
    vehicle, conn, _ = make_vehicle(COPTER_LOITER)
    assert vehicle.mode == "LOITER"
    assert not vehicle.send_velocity(VelocityCommand(1.0))
    assert conn.mav.position_targets == []


def test_mavlink_drops_commands_when_link_lost():
    vehicle, conn, clock = make_vehicle()
    clock.now += 3.5
    assert not vehicle.link_alive
    assert not vehicle.send_velocity(VelocityCommand(1.0))
    assert conn.mav.position_targets == []


def test_return_to_launch_sets_rtl_and_close_closes():
    vehicle, conn, _ = make_vehicle()
    vehicle.return_to_launch()
    vehicle.close()
    assert conn.modes == ["RTL"]
    assert conn.closed


def test_arm_and_takeoff_times_out_when_never_armed():
    vehicle, conn, _ = make_vehicle()
    with pytest.raises(TimeoutError):
        vehicle.arm_and_takeoff(8.0, timeout_s=0.3)
    assert conn.modes == ["GUIDED"]


def test_create_vehicle_dry_run():
    assert isinstance(create_vehicle("dry-run"), DryRunVehicle)


def test_request_position_stream_sets_message_interval():
    vehicle, conn, _ = make_vehicle()
    vehicle.request_position_stream(rate_hz=5)
    (args,) = conn.mav.commands
    assert args[2] == ml.MAV_CMD_SET_MESSAGE_INTERVAL
    assert args[4] == ml.MAVLINK_MSG_ID_GLOBAL_POSITION_INT
    assert args[5] == 200_000  # microseconds


def test_land_sets_land_mode():
    vehicle, conn, _ = make_vehicle()
    vehicle.land()
    assert conn.modes == ["LAND"]
