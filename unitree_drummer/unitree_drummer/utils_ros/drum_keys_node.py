"""Keyboard UI: press a key in this terminal to make the robot hit a drum.

Publishes the drum name on /drum_key and shows the drummer node's replies
from /drum_key_status. Run the drummer with keyboard:=true (see KEYBOARD_UI.md).
"""
import curses
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

# key -> (drum frame, label). Laid out roughly like the kit seen from the drummer's seat.
KEYS = {
    'c': ('crash_head', 'Crash'),
    'h': ('hi_hat_head', 'Hi-hat'),
    's': ('snare_head', 'Snare'),
    't': ('left_rack_tom_head', 'Tom 1 (left rack)'),
    'y': ('right_rack_tom_head', 'Tom 2 (right rack)'),
    'f': ('floor_tom_head', 'Floor tom'),
    'r': ('ride_head', 'Ride'),
}
SPACE_DRUM = 'snare_head'   # the space bar is a second snare key
JOKE_KEY = 'b'              # "ba dum tss": snare, snare, crash
JOKE_COMMAND = 'ba_dum_tss'  # the drummer plays it as eighth, eighth, quarter at 60 BPM
HISTORY = 10                # lines of history shown


class DrumKeys(Node):
    def __init__(self):
        super().__init__('drum_keys')
        self.pubkey = self.create_publisher(String, 'drum_key', 10)
        self.create_subscription(String, 'drum_key_status', self.on_status, 10)
        self.history = []

    def hit(self, drum):
        self.pubkey.publish(String(data=drum))
        self.log(f'sent   {drum}')

    def on_status(self, message):
        self.log(f'robot  {message.data}')

    def log(self, text):
        self.history.append(f'{time.strftime("%H:%M:%S")}  {text}')
        del self.history[:-HISTORY]


def draw(screen, node):
    screen.erase()
    rows = [
        'Drum keyboard  -  press a key to hit that drum, q to quit',
        '',
        *(f'   {key}   {label}' for key, (_, label) in KEYS.items()),
        '   space   Snare',
        f'   {JOKE_KEY}   Ba dum tss (snare, snare, crash)',
        '',
        f'Robot listening: {"yes" if node.pubkey.get_subscription_count() else "NO - start the drummer with keyboard:=true"}',
        '',
        'History:',
        *node.history,
    ]
    height, width = screen.getmaxyx()
    for row, text in enumerate(rows[:height - 1]):
        screen.addstr(row, 0, text[:width - 1])
    screen.refresh()


def run(screen, node):
    curses.curs_set(0)
    screen.timeout(20)              # getch waits at most 20 ms, so ROS keeps spinning
    while rclpy.ok():
        draw(screen, node)
        key = screen.getch()
        if key in (ord('q'), ord('Q'), 27):     # q or Esc
            return
        if key == ord(' '):
            node.hit(SPACE_DRUM)
        elif 0 <= key < 256 and chr(key).lower() == JOKE_KEY:
            node.hit(JOKE_COMMAND)
        elif 0 <= key < 256 and chr(key).lower() in KEYS:
            node.hit(KEYS[chr(key).lower()][0])
        rclpy.spin_once(node, timeout_sec=0.0)


def main(args=None):
    if not sys.stdin.isatty():
        sys.exit('drum_keys needs a terminal: run it with "ros2 run unitree_drummer drum_keys", '
                 'not from a launch file.')
    rclpy.init(args=args)
    node = DrumKeys()
    try:
        curses.wrapper(run, node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
