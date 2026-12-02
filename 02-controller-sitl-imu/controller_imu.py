import argparse
import csv
import math
import os
import sys
import time

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")

import pygame
from pymavlink import mavutil

DEADZONE = 0.10
SEND_HZ = 20
G = 9.80665

AXIS = {"LX": 0, "LY": 1, "RX": 2, "RY": 3}

BUTTONS = {
    0: ("ARM", None),
    1: ("DISARM", None),
    2: ("MODE", "ALT_HOLD"),
    3: ("MODE", "LOITER"),
    4: ("MODE", "LAND"),
    5: ("MODE", "RTL"),
}
PS4_BUTTONS = {0: ("ARM", None), 1: ("DISARM", None), 2: ("MODE", "ALT_HOLD"),
               3: ("MODE", "LOITER"), 9: ("MODE", "LAND"), 10: ("MODE", "RTL")}

IMU_MSGS = ("RAW_IMU", "SCALED_IMU2", "ATTITUDE", "GLOBAL_POSITION_INT", "VFR_HUD")


def dz(v):
    return 0.0 if abs(v) < DEADZONE else v


def to_pwm(v):
    return int(max(1000, min(2000, 1500 + v * 500)))


class GamepadInput:
    def __init__(self):
        pygame.joystick.init()
        pygame.event.set_blocked([pygame.JOYAXISMOTION, pygame.JOYBUTTONDOWN, pygame.JOYBUTTONUP,
                                  pygame.JOYHATMOTION, pygame.JOYBALLMOTION,
                                  pygame.JOYDEVICEADDED, pygame.JOYDEVICEREMOVED])
        self.js = None
        self.buttons = BUTTONS
        self.last_check = 0
        self.prev = []
        self.name = "no controller"

    def _connect(self):
        if self.js is None and pygame.joystick.get_count() > 0:
            self.js = pygame.joystick.Joystick(0)
            self.js.init()
            self.name = self.js.get_name()
            is_ps = any(k in self.name.lower() for k in ("ps4", "ps5", "dualshock", "dualsense", "wireless controller"))
            self.buttons = PS4_BUTTONS if is_ps else BUTTONS
            self.prev = [0] * self.js.get_numbuttons()
            print(f"Controller: {self.name} | axes {self.js.get_numaxes()} | buttons {self.js.get_numbuttons()}")

    def read(self, t):
        if time.time() - self.last_check > 1:
            self.last_check = time.time()
            self._connect()
        if self.js is None:
            return {k: 0.0 for k in AXIS}, []
        sticks = {k: dz(self.js.get_axis(i)) for k, i in AXIS.items()}
        pressed = []
        for b in range(self.js.get_numbuttons()):
            now = self.js.get_button(b)
            if now and not self.prev[b]:
                print(f"button {b}")
                if b in self.buttons:
                    pressed.append(self.buttons[b])
            self.prev[b] = now
        return sticks, pressed


class DemoInput:
    """Scripted stick inputs to test the full pipeline in SITL without a controller."""
    PLAN = [
        (0, 3, {}, [("MODE", "ALT_HOLD")]),
        (3, 6, {}, [("ARM", None)]),
        (6, 14, {"LY": -0.9}, []),
        (14, 17, {}, []),
        (17, 21, {"LX": 0.8}, []),
        (21, 25, {"RY": -0.8}, []),
        (25, 29, {"RX": 0.8}, []),
        (29, 32, {}, [("MODE", "LAND")]),
    ]

    name = "DEMO (scripted input, no controller)"

    def __init__(self):
        self.fired = set()
        self.armed_at = None

    def read(self, t):
        sticks = {k: 0.0 for k in AXIS}
        pressed = []
        for i, (a, b, s, btn) in enumerate(self.PLAN):
            if a <= t < b:
                sticks.update(s)
                if btn and i not in self.fired:
                    self.fired.add(i)
                    pressed += btn
        return sticks, pressed


class Vehicle:
    def __init__(self, url, baud):
        print(f"Connecting to {url} ...")
        self.m = mavutil.mavlink_connection(url, baud=baud)
        if self.m.wait_heartbeat(timeout=30) is None:
            sys.exit("No heartbeat. Is SITL / MAVProxy running and sending to this port?")
        print(f"Heartbeat from system {self.m.target_system}, mode {self.m.flightmode}")
        for name in IMU_MSGS:
            msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}")
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, 100000, 0, 0, 0, 0, 0)
        self.d = {}
        self.armed = False
        self.status = ""
        self.thr_low_until = 0

    def poll(self):
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                return
            t = msg.get_type()
            if t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system and msg.get_srcComponent() == 1:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == "RAW_IMU":
                self.d.update(ax=msg.xacc / 1000 * G, ay=msg.yacc / 1000 * G, az=msg.zacc / 1000 * G,
                              gx=math.degrees(msg.xgyro / 1000), gy=math.degrees(msg.ygyro / 1000),
                              gz=math.degrees(msg.zgyro / 1000),
                              mx=msg.xmag, my=msg.ymag, mz=msg.zmag)
            elif t == "ATTITUDE":
                self.d.update(roll=math.degrees(msg.roll), pitch=math.degrees(msg.pitch),
                              yaw=math.degrees(msg.yaw))
            elif t == "GLOBAL_POSITION_INT":
                self.d.update(alt=msg.relative_alt / 1000)
            elif t == "VFR_HUD":
                self.d.update(hdg=msg.heading, climb=msg.climb, gs=msg.groundspeed)
            elif t == "STATUSTEXT":
                self.status = msg.text
                print(f"[FC] {msg.text}")

    def action(self, kind, value):
        if kind == "ARM":
            self.thr_low_until = time.time() + 2
            self.arm_sent = False
        elif kind == "DISARM":
            self.m.arducopter_disarm()
        elif kind == "MODE":
            self.m.set_mode(self.m.mode_mapping()[value])
        print(f">> {kind} {value or ''}")

    def send_sticks(self, s):
        ch = [to_pwm(s["RX"]), to_pwm(s["RY"]), to_pwm(-s["LY"]), to_pwm(s["LX"])]
        if time.time() < self.thr_low_until:
            ch = [1500, 1500, 1000, 1500]
            if not getattr(self, "arm_sent", True) and self.thr_low_until - time.time() < 1.5:
                self.m.arducopter_arm()
                self.arm_sent = True
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component,
                                             *ch, 0, 0, 0, 0)
        return ch

    def release(self):
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component,
                                             *([0] * 8))


def draw(screen, font, big, src_name, veh, sticks, ch):
    BG, FG, DIM, ACC = (16, 20, 28), (225, 230, 240), (120, 130, 150), (110, 160, 255)
    screen.fill(BG)
    screen.blit(big.render("Controller -> SITL | IMU readings", True, FG), (20, 14))
    screen.blit(font.render(f"Input: {src_name}", True, DIM), (20, 48))

    for cx, label, x, y in ((120, "L: throttle / yaw", sticks["LX"], sticks["LY"]),
                             (300, "R: roll / pitch", sticks["RX"], sticks["RY"])):
        pygame.draw.circle(screen, DIM, (cx, 170), 70, 2)
        pygame.draw.circle(screen, ACC, (int(cx + x * 62), int(170 + y * 62)), 10)
        screen.blit(font.render(label, True, DIM), (cx - 70, 250))
    screen.blit(font.render(f"RC  roll {ch[0]}  pitch {ch[1]}  thr {ch[2]}  yaw {ch[3]}", True, FG), (20, 285))

    state = f"{veh.m.flightmode}   {'ARMED' if veh.armed else 'disarmed'}"
    screen.blit(big.render(state, True, (120, 220, 150) if veh.armed else FG), (20, 320))
    d = veh.d
    g = lambda k: d.get(k, float("nan"))
    lines = [
        f"Alt {g('alt'):6.1f} m   Climb {g('climb'):5.1f} m/s   Hdg {g('hdg'):5.0f}   GS {g('gs'):4.1f} m/s",
        "",
        "IMU (RAW_IMU)",
        f"  Accel  x {g('ax'):7.2f}   y {g('ay'):7.2f}   z {g('az'):7.2f}  m/s^2",
        f"  Gyro   x {g('gx'):7.2f}   y {g('gy'):7.2f}   z {g('gz'):7.2f}  deg/s",
        f"  Mag    x {g('mx'):7.0f}   y {g('my'):7.0f}   z {g('mz'):7.0f}  mGauss",
        "",
        "Attitude (ATTITUDE)",
        f"  Roll {g('roll'):7.2f}   Pitch {g('pitch'):7.2f}   Yaw {g('yaw'):7.2f}  deg",
        "",
        f"FC: {veh.status[:70]}",
    ]
    for i, line in enumerate(lines):
        screen.blit(font.render(line, True, ACC if line.endswith(")") else FG), (430, 90 + i * 24))
    pygame.display.flip()


def main():
    p = argparse.ArgumentParser(description="Fly ArduPilot SITL with a game controller and log IMU readings")
    p.add_argument("--connect", default="udpin:0.0.0.0:14551")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--demo", action="store_true", help="scripted inputs instead of a controller")
    p.add_argument("--log", default="imu_log.csv")
    p.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = until window closed)")
    p.add_argument("--screenshot-at", type=float, default=-1, help="save screenshot.png at this time (s)")
    args = p.parse_args()

    pygame.init()
    screen = pygame.display.set_mode((1040, 420))
    pygame.display.set_caption("Controller -> SITL")
    font = pygame.font.SysFont("menlo,consolas,dejavusansmono,monospace", 15)
    big = pygame.font.SysFont("menlo,consolas,dejavusansmono,monospace", 20, bold=True)

    src = DemoInput() if args.demo else GamepadInput()
    veh = Vehicle(args.connect, args.baud)

    f = open(args.log, "w", newline="")
    cols = ["t", "mode", "armed", "rc_roll", "rc_pitch", "rc_thr", "rc_yaw",
            "ax", "ay", "az", "gx", "gy", "gz", "mx", "my", "mz", "roll", "pitch", "yaw", "alt", "climb"]
    w = csv.writer(f)
    w.writerow(cols)

    clock = pygame.time.Clock()
    t0 = time.time()
    shot_done = False
    running = True
    try:
        while running:
            for e in pygame.event.get():
                if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE):
                    running = False
                elif e.type == pygame.KEYDOWN and e.key == pygame.K_p:
                    pygame.image.save(screen, "screenshot.png")
                    print("Saved screenshot.png")
            t = time.time() - t0
            veh.poll()
            sticks, pressed = src.read(t)
            for kind, value in pressed:
                veh.action(kind, value)
            ch = veh.send_sticks(sticks)
            draw(screen, font, big, src.name, veh, sticks, ch)

            d = veh.d
            w.writerow([f"{t:.2f}", veh.m.flightmode, int(veh.armed), *ch] +
                       [f"{d.get(k, float('nan')):.3f}" for k in cols[7:]])

            if args.screenshot_at >= 0 and t >= args.screenshot_at and not shot_done:
                pygame.image.save(screen, "screenshot.png")
                shot_done = True
            if args.seconds and t >= args.seconds:
                running = False
            clock.tick(SEND_HZ)
    finally:
        veh.release()
        f.close()
        pygame.quit()
        print(f"IMU log saved to {args.log}")


if __name__ == "__main__":
    main()
