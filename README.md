# Pixhawk Drone Programming

My learning tasks on talking to a Pixhawk flight controller (ArduPilot) from Python: MAVProxy, pymavlink, the ArduPilot simulator (SITL), flying with a game controller and reading the IMU.

## Tasks

| # | Task | Folder |
|---|---|---|
| 1 | Pixhawk, MAVProxy and pymavlink: connect, read telemetry and parameters, SoC-in-the-middle setup | [`01-mavproxy-pymavlink`](01-mavproxy-pymavlink) |
| 2 | Fly SITL with a game controller and read the IMU | [`02-controller-sitl-imu`](02-controller-sitl-imu) |

Each folder has its own README with the setup, what I learnt and a one-page Franco cheat sheet (PDF).

## Setup

```bash
pip install -r requirements.txt
```

ArduPilot SITL (for task 2 and for testing task 1 without hardware):

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
./waf configure --board sitl && ./waf copter
cd ArduCopter && sim_vehicle.py -v ArduCopter --console --map
```

## Author

Moamen A. Fouad Ali, E-JUST
