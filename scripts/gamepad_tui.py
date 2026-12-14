#!/usr/bin/env python3
"""
Keyboard gamepad TUI for hyper_2.

Publishes robot_control_msgs/ControlTarget to /pattern_generator/control_target.

The initial target height (world_z) is the floating base height taken from the first message on
/mujoco/robot_state (robot_control_msgs/RobotState). Nothing is published before that message arrives.
Remap the topic with e.g. `--ros-args -r /mujoco/robot_state:=/my_robot/robot_state`.

  ↑ / ↓      Increase / decrease body_x_dot by one step (persists)
  ← / →      Increase / decrease hybrid_theta_dot by one step (persists)
  Space       Stop — reset all velocities to zero
  + / -       Increase / decrease linear speed step
  [ / ]       Increase / decrease angular speed step
  w / s       Raise / lower world_z (body height)
  q           Quit
"""

import curses
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from robot_control_msgs.msg import ControlTarget, RobotState

ROBOT_STATE_TOPIC = '/mujoco/robot_state'


class GamepadPublisher(Node):
    def __init__(self):
        super().__init__('keyboard_gamepad')
        self.pub = self.create_publisher(ControlTarget, '/pattern_generator/control_target', 1)
        self.initial_base_height = None   # set once from the first robot state
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.robot_state_sub = self.create_subscription(RobotState, ROBOT_STATE_TOPIC, self._robot_state_cb, qos)

    def _robot_state_cb(self, msg: RobotState):
        if self.initial_base_height is None:
            self.initial_base_height = msg.floating_base_state.pose.position.z

    def publish(self, msg: ControlTarget):
        self.pub.publish(msg)


_HELP = [
    ("↑ / ↓",    "Increase / Decrease forward speed  (body_x_dot)"),
    ("← / →",    "Increase / Decrease turn rate       (hybrid_theta_dot)"),
    ("a / d",    "Strafe left / right                 (body_y_dot)"),
    ("Space",    "Stop — reset all velocities to zero"),
    ("+ / -",    "Increase / Decrease linear speed step"),
    ("[ / ]",    "Increase / Decrease angular speed step"),
    ("w / s",    "Raise / Lower height (world_z)"),
    ("q",        "Quit"),
]

_PAD_ROWS = [
    "        [ ↑ ]        ",
    "   [ ← ]   [ → ]    ",
    "        [ ↓ ]        ",
]
# (pad_row, col_start, col_end) for each direction highlight
_PAD_HIGHLIGHT = {
    'forward':  (0, 8,  13),
    'backward': (2, 8,  13),
    'left':     (1, 3,  8),
    'right':    (1, 11, 16),
}


def _active_directions(vx, vtheta):
    dirs = set()
    if vx > 0:
        dirs.add('forward')
    elif vx < 0:
        dirs.add('backward')
    if vtheta > 0:
        dirs.add('left')
    elif vtheta < 0:
        dirs.add('right')
    return dirs


def _safe_addstr(stdscr, row, col, text, attr=None):
    h, w = stdscr.getmaxyx()
    if row < 0 or row >= h or col < 0 or col >= w:
        return
    text = text[:max(0, w - col - 1)]
    try:
        if attr is not None:
            stdscr.addstr(row, col, text, attr)
        else:
            stdscr.addstr(row, col, text)
    except curses.error:
        pass


def _draw_waiting(stdscr):
    stdscr.erase()
    _safe_addstr(stdscr, 0, 2, f"Waiting for robot state on {ROBOT_STATE_TOPIC} ...", curses.A_BOLD)
    _safe_addstr(stdscr, 2, 2, "q  Quit")
    stdscr.refresh()


def _draw(stdscr, vx, vtheta, msg, lin_speed, ang_speed):
    stdscr.erase()
    h, w = stdscr.getmaxyx()

    C_ACTIVE  = curses.color_pair(1) | curses.A_BOLD
    C_VALUE   = curses.color_pair(3)
    C_SETTING = curses.color_pair(2)

    title = "[ Hyper-2 Keyboard Gamepad ]"
    _safe_addstr(stdscr, 0, max(0, (w - len(title)) // 2), title, curses.A_BOLD)

    # Arrow pad
    row0 = 2
    for i, line in enumerate(_PAD_ROWS):
        _safe_addstr(stdscr, row0 + i, 2, line)

    for d in _active_directions(vx, vtheta):
        r, c0, c1 = _PAD_HIGHLIGHT[d]
        segment = _PAD_ROWS[r][c0:c1]
        _safe_addstr(stdscr, row0 + r, 2 + c0, segment, C_ACTIVE)

    # Published values
    val_row = row0 + len(_PAD_ROWS) + 1
    _safe_addstr(stdscr, val_row, 2, "Published values:", curses.A_UNDERLINE)
    fields = [
        ("body_x_dot",       f"{msg.body_x_dot:+.3f} m/s"),
        ("body_y_dot",       f"{msg.body_y_dot:+.3f} m/s"),
        ("hybrid_theta_dot", f"{msg.hybrid_theta_dot:+.3f} rad/s"),
        ("world_z",          f"{msg.world_z:.3f} m"),
        ("pitch",            f"{msg.pitch:.3f} rad"),
        ("roll",             f"{msg.roll:.3f} rad"),
    ]
    for i, (name, val) in enumerate(fields):
        _safe_addstr(stdscr, val_row + 1 + i, 4, f"{name:<22} {val}", C_VALUE)

    # Settings
    set_row = val_row + len(fields) + 2
    _safe_addstr(stdscr, set_row, 2, "Settings:", curses.A_UNDERLINE)
    _safe_addstr(stdscr, set_row + 1, 4, f"Linear speed step  : {lin_speed:.3f} m/s", C_SETTING)
    _safe_addstr(stdscr, set_row + 2, 4, f"Angular speed step : {ang_speed:.3f} rad/s", C_SETTING)

    # Help
    hlp_row = set_row + 4
    _safe_addstr(stdscr, hlp_row, 2, "Keys:", curses.A_UNDERLINE)
    for i, (keys, desc) in enumerate(_HELP):
        _safe_addstr(stdscr, hlp_row + 1 + i, 4, f"{keys:<10}  {desc}")

    stdscr.refresh()


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


def _run(stdscr):
    rclpy.init()
    node = GamepadPublisher()
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    curses.curs_set(0)
    curses.start_color()
    curses.use_default_colors()
    curses.init_pair(1, curses.COLOR_GREEN,  -1)   # active direction
    curses.init_pair(2, curses.COLOR_YELLOW, -1)   # settings
    curses.init_pair(3, curses.COLOR_CYAN,   -1)   # values

    # 50 ms timeout → ~20 Hz publish rate; returns ERR when no key arrives
    stdscr.timeout(50)

    lin_speed = 0.05   # m/s  — step per arrow-key press
    ang_speed = 0.1    # rad/s — step per arrow-key press

    vx     = 0.0   # body_x_dot  — persists between key presses
    vy     = 0.0   # body_y_dot
    vtheta = 0.0   # hybrid_theta_dot

    msg = ControlTarget()

    try:
        # Read the initial target height from the robot state
        while node.initial_base_height is None:
            if stdscr.getch() == ord('q'):
                return
            _draw_waiting(stdscr)
        world_z = round(node.initial_base_height, 3)
        msg.world_z = world_z

        while True:
            key = stdscr.getch()

            if key == ord('q'):
                break
            elif key in (ord('+'), ord('=')):
                lin_speed = _clamp(round(lin_speed + 0.01, 3), 0.01, 0.5)
            elif key in (ord('-'), ord('_')):
                lin_speed = _clamp(round(lin_speed - 0.01, 3), 0.01, 0.5)
            elif key == ord(']'):
                ang_speed = _clamp(round(ang_speed + 0.01, 3), 0.01, 2.0)
            elif key == ord('['):
                ang_speed = _clamp(round(ang_speed - 0.01, 3), 0.01, 2.0)
            elif key == ord('w'):
                world_z = _clamp(round(world_z + 0.01, 3), 0.3, 1.2)
                msg.world_z = world_z
            elif key == ord('s'):
                world_z = _clamp(round(world_z - 0.01, 3), 0.3, 1.0)
                msg.world_z = world_z
            elif key == curses.KEY_UP:
                vx = _clamp(round(vx + lin_speed, 3), -0.8, 0.8)
            elif key == curses.KEY_DOWN:
                vx = _clamp(round(vx - lin_speed, 3), -0.8, 0.8)
            elif key == curses.KEY_LEFT:
                vtheta = _clamp(round(vtheta + ang_speed, 3), -2.0, 2.0)
            elif key == curses.KEY_RIGHT:
                vtheta = _clamp(round(vtheta - ang_speed, 3), -2.0, 2.0)
            elif key == ord('a'):
                vy = _clamp(round(vy + lin_speed, 3), -0.5, 0.5)
            elif key == ord('d'):
                vy = _clamp(round(vy - lin_speed, 3), -0.5, 0.5)
            elif key == ord(' '):
                vx = 0.0
                vy = 0.0
                vtheta = 0.0

            msg.body_x_dot       = vx
            msg.body_y_dot       = vy
            msg.hybrid_theta_dot = vtheta

            node.publish(msg)
            _draw(stdscr, vx, vtheta, msg, lin_speed, ang_speed)

    finally:
        # Publish a stop message before exiting (only if anything has been published yet)
        if node.initial_base_height is not None:
            msg.body_x_dot = 0.0
            msg.body_y_dot = 0.0
            msg.hybrid_theta_dot = 0.0
            node.publish(msg)
        rclpy.shutdown()


if __name__ == '__main__':
    curses.wrapper(_run)
