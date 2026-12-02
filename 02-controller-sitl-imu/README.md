# Controller → SITL + IMU Readings

Flying an ArduCopter in ArduPilot's simulator (SITL) with a game controller, and reading the IMU (accelerometer, gyroscope, magnetometer) and attitude while it flies. Builds on the previous Pixhawk/MAVProxy/pymavlink task and the pygame controller task.

## Definition of Done

- [x] Control the simulator with the controller
- [x] Read the IMU readings
- [x] Document what I did (this file)

## Files

- `controller_imu.py`: reads the controller, sends the sticks to the drone, shows and logs the IMU live
- `plot_imu.py`: turns the log into a graph
- `imu_log.csv`: log from a test flight in SITL
- `imu_plot.png`: graph of that flight
- `screenshot.png`: the live window during that flight

## How it works

```
Controller --pygame--> controller_imu.py --RC_CHANNELS_OVERRIDE--> MAVProxy --> SITL (ArduCopter)
                          ^------------ RAW_IMU / ATTITUDE / position ----------------'
```

The script acts like an RC transmitter. Every frame (20 Hz) it reads the sticks, turns them into PWM values (1000 to 2000) and sends them to ArduPilot as an RC override. At the same time it asks ArduPilot to stream the IMU and attitude at 10 Hz, shows them in a window and writes them to a CSV file.

### Controls (Mode 2)

| Input | Does | RC channel |
|---|---|---|
| Right stick left/right | Roll | CH1 |
| Right stick up/down | Pitch (up = forward) | CH2 |
| Left stick up/down | Throttle (climb / descend) | CH3 |
| Left stick left/right | Yaw (turn) | CH4 |
| A / Cross | Arm | |
| B / Circle | Disarm | |
| X / Square | ALT_HOLD mode | |
| Y / Triangle | LOITER mode | |
| LB / L1 | LAND | |
| RB / R1 | RTL (return to launch) | |

ALT_HOLD is the easiest mode for a controller: with the left stick in the middle the drone holds its height. LOITER also holds its position using GPS.

## Run it

**1. Start the simulator** (ArduPilot repo, built once with `./waf configure --board sitl && ./waf copter`):

```bash
cd ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter --console --map
```

`sim_vehicle.py` starts MAVProxy, which sends the vehicle to UDP ports 14550 and 14551. Wait until the console shows `EKF3 IMU0 is using GPS`.

**2. Plug in the controller and run the script:**

```bash
pip install pymavlink pygame matplotlib
python3 controller_imu.py                 # connects to udpin:0.0.0.0:14551
```

Press **X/Square** (ALT_HOLD), then **A/Cross** (arm), then push the left stick up to take off. Press **P** to save a screenshot and **Esc** to quit.

**3. Plot the flight:**

```bash
python3 plot_imu.py imu_log.csv
```

`--demo` runs the same pipeline with scripted stick inputs instead of a controller, which is useful to check the setup.

## Test flight

I tested the full pipeline in SITL with `--demo`: ALT_HOLD, arm, climb, yaw, pitch forward, roll right, then LAND.

![Live window](screenshot.png)

![IMU during the flight](imu_plot.png)

What the readings show:

| Moment | What happened | IMU / attitude |
|---|---|---|
| On the ground | Not moving | Accel z = **-9.82 m/s²**, gyro ≈ 0 |
| Throttle up | Climbed to **15.9 m** | Accel z spikes when the motors push up, then back to -9.8 |
| Yaw stick right | Turned in place | Gyro z ≈ **+167 deg/s** while turning |
| Pitch stick up | Flew forward | Pitch **-23.7°**, short gyro y spike when tilting |
| Roll stick right | Flew right | Roll **+24°**, gyro x spike when tilting |
| LAND | Came down and disarmed | All back to rest values |

## What I learnt

### Controlling the drone

1. **RC override is the way to "be the remote".** `RC_CHANNELS_OVERRIDE` sends PWM values for channels 1 to 8. A value of 0 gives that channel back to the real RC.
2. **The override must be sent continuously.** ArduPilot drops it after `RC_OVERRIDE_TIME` (3 s by default), so I send at 20 Hz.
3. **Throttle is inverted.** Pushing a stick up gives -1 in pygame, but it should give high throttle, so the script uses `-LY`.
4. **Arming needs the throttle at minimum.** My first try failed with `Arm: Throttle (RC3) is not neutral`. ArduPilot checks that the throttle is at the bottom before arming, so when ARM is pressed the script holds the throttle at 1000 for 2 seconds, then sends the arm command.
5. **Deadzone.** Sticks never rest at exactly 0, so values under 0.1 are treated as 0.

### Reading the IMU

6. **`RAW_IMU`** gives the first IMU: accel in mG, gyro in mrad/s, mag in mGauss. I convert to m/s² and deg/s.
7. **The accelerometer reads -9.8 m/s² on z when still**, not 0. It measures the force holding it up (specific force), and in ArduPilot's body frame z points down.
8. **Gyro = rotation speed, attitude = angle.** The gyro shows a spike only while the drone is tilting, while `ATTITUDE` (calculated by the EKF from gyro, accel and mag) holds the angle the whole time.
9. **`SET_MESSAGE_INTERVAL`** asks for a message at a given rate (100000 µs = 10 Hz).
10. **`recv_match(blocking=False)`** reads everything waiting without stopping the loop, so the controller and the window stay smooth.

### Lessons

- **Read the STATUSTEXT messages.** The arming problem was solved by reading what the flight controller said, not by guessing.
- **The same code works on the real Pixhawk.** SITL runs the real ArduPilot firmware, so only the connection string changes.
- **On macOS** I reused the polling approach from the controller task (joystick events blocked) and set `SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS=1` so the controller still works when another window is in front.

## References

- [ArduPilot: SITL simulator](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html)
- [ArduPilot: Setting up SITL on Linux / macOS](https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html)
- [MAVLink RC_CHANNELS_OVERRIDE](https://mavlink.io/en/messages/common.html#RC_CHANNELS_OVERRIDE)
- [MAVLink RAW_IMU](https://mavlink.io/en/messages/common.html#RAW_IMU)
- [MAVLink: Request and stream messages](https://mavlink.io/en/mavgen_python/howto_requestmessages.html)
- [ArduCopter ALT_HOLD mode](https://ardupilot.org/copter/docs/altholdmode.html)
- [pygame joystick documentation](https://www.pygame.org/docs/ref/joystick.html)
