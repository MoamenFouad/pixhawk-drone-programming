# Pixhawk, MAVProxy and Pymavlink

Learning how to talk to a Pixhawk flight controller (ArduPilot) from a laptop, using MAVProxy as the ground station and pymavlink for Python scripts, with a companion computer (SoC) in the middle.

## Definition of Done

- [x] Check the Drone Programming Course (Simulation, MAVProxy and Pymavlink parts)
- [x] Read the MAVProxy and Pymavlink docs
- [ ] Connect to the Pixhawk from my laptop via MAVProxy, with the SoC in the middle (setup ready, waiting on hardware)
- [x] Document my learning journey (this file)

## Files

- `drone_mavlink.py`: pymavlink script with three commands: `monitor`, `param`, `takeoff` (SITL only)
- `README.md`: this documentation

## The setup

```
 Laptop  <--- WiFi / UDP --->  SoC (Raspberry Pi)  <--- UART --->  Pixhawk
 MAVProxy (GCS)                MAVProxy (router)                   ArduPilot
 drone_mavlink.py              --master serial                     TELEM2
```

The Pixhawk only talks MAVLink over serial. The SoC reads that serial link with MAVProxy and forwards it over the network to the laptop. This is the same layout used on a real drone, where the companion computer runs the mission code on board.

### 1. Wiring (Pixhawk TELEM2 to Raspberry Pi)

| Pixhawk TELEM2 | Raspberry Pi |
|---|---|
| TX | RX (GPIO15, pin 10) |
| RX | TX (GPIO14, pin 8) |
| GND | GND (pin 6) |

TX goes to RX and RX goes to TX. The Pi is powered from its own 5V supply, not from the TELEM port.

### 2. Pixhawk parameters (set once from a GCS over USB)

```
SERIAL2_PROTOCOL = 2      # MAVLink 2
SERIAL2_BAUD     = 921    # 921600 baud
```

### 3. Raspberry Pi

```bash
sudo raspi-config         # Interface Options > Serial: login shell = No, serial hardware = Yes, then reboot
pip install MAVProxy pymavlink

mavproxy.py --master=/dev/serial0 --baudrate 921600 \
            --out udp:<LAPTOP_IP>:14550 \
            --out udp:<LAPTOP_IP>:14551
```

Port 14550 is for the ground station, 14551 is for my Python script, so both can run at the same time.

### 4. Laptop

```bash
pip install MAVProxy pymavlink
mavproxy.py --master=udpin:0.0.0.0:14550 --console --map    # ground station
python3 drone_mavlink.py --connect udpin:0.0.0.0:14551 monitor
python3 drone_mavlink.py --connect udpin:0.0.0.0:14551 param SERIAL2_BAUD
```

### Simulation first (SITL)

Before touching the real Pixhawk I practised on ArduPilot's simulator:

```bash
cd ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter --console --map
```

Then in another terminal:

```bash
python3 drone_mavlink.py --connect udpin:0.0.0.0:14551 takeoff --alt 10
```

The `takeoff` command arms the motors, so it is for SITL only. On the real drone only `monitor` and `param` are used, with the propellers removed.

## What I learnt

### MAVLink

1. **MAVLink is the language, not a program.** It is a small binary message protocol. Every message has a type (`HEARTBEAT`, `ATTITUDE`, `GLOBAL_POSITION_INT`, `COMMAND_LONG`, ...) and comes from a system ID and component ID.
2. **The heartbeat comes first.** Every MAVLink device sends a `HEARTBEAT` about once a second. Waiting for it tells you the link works and which system and component to talk to.
3. **Commands get an ACK.** A `COMMAND_LONG` (arm, takeoff, set message interval) is answered with a `COMMAND_ACK` whose result is `ACCEPTED`, `DENIED`, `FAILED`, and so on. Always check it.
4. **Units are raw.** Latitude and longitude are degrees × 1e7, altitude is in millimetres, voltage in millivolts, and attitude in radians.

### MAVProxy

5. **MAVProxy is a command line ground station and a router.** `--master` is where the vehicle is, `--out` sends a copy of the stream somewhere else. That is what makes the SoC in the middle work.
6. **Useful commands:** `mode GUIDED`, `arm throttle`, `takeoff 10`, `mode LAND`, `param show SERIAL2*`, `param set NAME VALUE`, `module load console`, `module load map`, `link`.
7. **Pre-arm checks are your friend.** If arming fails, MAVProxy prints the reason (no GPS lock, compass not calibrated, RC not calibrated).

### Pymavlink

8. **Connect:** `mavutil.mavlink_connection(url, baud=...)`. The URL decides the transport: `/dev/ttyACM0` (USB), `/dev/serial0` (UART), `udpin:0.0.0.0:14551` (listen for MAVProxy `--out`), `tcp:127.0.0.1:5760` (SITL).
9. **Read:** `recv_match(type=[...], blocking=True, timeout=...)` filters the stream to the messages I want. Without a timeout it can block forever.
10. **Ask for data:** ArduPilot does not stream everything by default. `MAV_CMD_SET_MESSAGE_INTERVAL` sets the rate of a message in microseconds (2 Hz = 500000 µs).
11. **Helpers save time:** `master.flightmode`, `master.mode_mapping()`, `master.set_mode()`, `master.arducopter_arm()`, `master.motors_armed_wait()`.

### Hardware and the SoC

12. **TX to RX, RX to TX**, common ground, and the same baud rate on both sides (`SERIAL2_BAUD = 921` means 921600).
13. **The Pi's serial console must be off**, otherwise the Linux login shell uses the UART and MAVProxy reads garbage.
14. **USB vs TELEM:** USB is fine on the desk, but on the drone the companion computer uses a TELEM port so it keeps working with the battery connected.
15. **Lua scripts** run on the Pixhawk itself and are only needed to add a custom sensor, so I skipped that part for this task.

### Lessons from doing it

- **Simulator first, hardware second.** SITL let me break things (bad modes, arming with no GPS) without risking the real drone.
- **"No heartbeat" usually means a wrong connection string, crossed TX/RX, a wrong baud rate, or a firewall blocking UDP**, in that order.
- **Props off** for every test on the bench.

## Testing the script

I tested `monitor` and `param` against a local MAVLink sender that imitates ArduCopter (heartbeat, attitude, position, battery and a parameter reply):

```
Heartbeat from system 1, component 0
Autopilot: MAV_AUTOPILOT_ARDUPILOTMEGA, type: MAV_TYPE_QUADROTOR, mode: STABILIZE
ATTITUDE  roll=   1.4  pitch=   1.1  yaw=  68.8 deg
POSITION  lat=31.1234567  lon=29.9876543  alt=0.0 m
BATTERY   12.60 V  87%
HEARTBEAT mode=STABILIZE  armed=False
SERIAL2_BAUD = 921.0
```

## References

- [MAVProxy documentation](https://ardupilot.org/mavproxy/)
- [Pymavlink GitBook (ArduSub)](https://williangalvani.github.io/ardusub-gitbook/developers/pymavlink.html)
- [MAVLink: How to request and stream messages](https://mavlink.io/en/mavgen_python/howto_requestmessages.html)
- [ArduPilot: Communicating with Raspberry Pi via MAVLink](https://ardupilot.org/dev/docs/raspberry-pi-via-mavlink.html)
- [pymavlink examples on GitHub](https://github.com/ArduPilot/pymavlink/tree/master/examples)
