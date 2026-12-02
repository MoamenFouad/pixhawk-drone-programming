import argparse
import sys
import time

from pymavlink import mavutil


def connect(url, baud):
    print(f"Connecting to {url} ...")
    master = mavutil.mavlink_connection(url, baud=baud)
    hb = master.wait_heartbeat(timeout=30)
    if hb is None:
        sys.exit("No heartbeat in 30s. Check the connection string, cable, baud and MAVProxy --out.")
    print(f"Heartbeat from system {master.target_system}, component {master.target_component}")
    print(f"Autopilot: {mavutil.mavlink.enums['MAV_AUTOPILOT'][hb.autopilot].name}, "
          f"type: {mavutil.mavlink.enums['MAV_TYPE'][hb.type].name}, mode: {master.flightmode}")
    return master


def set_message_interval(master, msg_id, hz):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)


def monitor(master, seconds):
    for msg_id in (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
                   mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                   mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS):
        set_message_interval(master, msg_id, 2)

    end = time.time() + seconds
    while time.time() < end:
        msg = master.recv_match(type=["ATTITUDE", "GLOBAL_POSITION_INT", "SYS_STATUS", "HEARTBEAT"],
                                blocking=True, timeout=2)
        if msg is None:
            continue
        t = msg.get_type()
        if t == "ATTITUDE":
            print(f"ATTITUDE  roll={msg.roll * 57.3:6.1f}  pitch={msg.pitch * 57.3:6.1f}  yaw={msg.yaw * 57.3:6.1f} deg")
        elif t == "GLOBAL_POSITION_INT":
            print(f"POSITION  lat={msg.lat / 1e7:.7f}  lon={msg.lon / 1e7:.7f}  alt={msg.relative_alt / 1000:.1f} m")
        elif t == "SYS_STATUS":
            print(f"BATTERY   {msg.voltage_battery / 1000:.2f} V  {msg.battery_remaining}%")
        elif t == "HEARTBEAT" and msg.get_srcSystem() == master.target_system:
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            print(f"HEARTBEAT mode={master.flightmode}  armed={armed}")


def read_param(master, name):
    master.mav.param_request_read_send(master.target_system, master.target_component, name.encode(), -1)
    msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
    if msg is None:
        print(f"No reply for {name}")
    else:
        print(f"{msg.param_id} = {msg.param_value}")


def set_mode(master, mode):
    if mode not in master.mode_mapping():
        sys.exit(f"Unknown mode {mode}. Options: {list(master.mode_mapping())}")
    master.set_mode(master.mode_mapping()[mode])
    while master.flightmode != mode:
        master.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
    print(f"Mode is now {mode}")


def wait_ack(master, command, timeout=5):
    end = time.time() + timeout
    while time.time() < end:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
        if ack and ack.command == command:
            result = mavutil.mavlink.enums["MAV_RESULT"][ack.result].name
            print(f"ACK {mavutil.mavlink.enums['MAV_CMD'][command].name}: {result}")
            return ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
    print("No ACK received")
    return False


def takeoff_and_land(master, altitude):
    set_mode(master, "GUIDED")
    master.arducopter_arm()
    master.motors_armed_wait()
    print("Armed")

    master.mav.command_long_send(master.target_system, master.target_component,
                                 mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, altitude)
    if not wait_ack(master, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF):
        sys.exit("Takeoff rejected (GPS lock? pre-arm checks?)")

    while True:
        pos = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=3)
        if pos:
            alt = pos.relative_alt / 1000
            print(f"  altitude {alt:.1f} m")
            if alt >= altitude * 0.95:
                break

    print("Reached target, landing")
    set_mode(master, "LAND")
    master.motors_disarmed_wait()
    print("Landed and disarmed")


def main():
    p = argparse.ArgumentParser(description="Pymavlink practice: talk to a Pixhawk or SITL")
    p.add_argument("--connect", default="udpin:0.0.0.0:14551",
                   help="e.g. udpin:0.0.0.0:14551 (from MAVProxy --out), /dev/ttyACM0, tcp:127.0.0.1:5760")
    p.add_argument("--baud", type=int, default=115200)
    sub = p.add_subparsers(dest="cmd", required=True)
    m = sub.add_parser("monitor", help="print attitude, position, battery, mode")
    m.add_argument("--seconds", type=int, default=15)
    pr = sub.add_parser("param", help="read one parameter")
    pr.add_argument("name")
    t = sub.add_parser("takeoff", help="SITL ONLY: GUIDED, arm, take off, land")
    t.add_argument("--alt", type=float, default=10)
    args = p.parse_args()

    master = connect(args.connect, args.baud)
    if args.cmd == "monitor":
        monitor(master, args.seconds)
    elif args.cmd == "param":
        read_param(master, args.name)
    elif args.cmd == "takeoff":
        takeoff_and_land(master, args.alt)


if __name__ == "__main__":
    main()
