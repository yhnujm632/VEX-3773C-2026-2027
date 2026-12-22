import turtle
import _tkinter
from math import sin, cos, pi
import time
import pathlib
import queue
from queue import Queue

from VEXLib.Geometry.Translation1d import Translation1d
from VEXLib.Geometry.Rotation2d import Rotation2d
from VEXLib.Geometry.Translation2d import Translation2d
from VEXLib.Geometry.Pose2d import Pose2d
import src.Constants as Constants

ROBOT_MAP = pathlib.Path(__file__).parent.parent.parent / "assets" / "robot_map.png"

class Canvas:
    def __init__(self):
        self.screen = turtle.Screen()
        self.screen.setup(450, 450)
        self.player = turtle.Turtle()
        self.player.hideturtle()
        self.poses = Queue()
        self.current_pose = Pose2d(Translation2d(Translation1d.from_centimeters(0), Translation1d.from_centimeters(0)), Rotation2d.from_degrees(0))
        try:
            print(str(ROBOT_MAP))
            self.screen.bgpic(str(ROBOT_MAP))
        except (_tkinter.TclError, turtle.Terminator):
            print("Warning: robot_map.png not found in parent Assets folder. Using a plain white background.")

    def pause_screen(self):
        self.player.getscreen().tracer(0)

    def update_screen(self):
        self.player.getscreen().update()

    def enqueue(self, pose: Pose2d):
        self.poses.put(pose)

    def animate(self):
        try:
            robot_pose = self.poses.get_nowait()
        except queue.Empty:
            robot_pose = self.current_pose
        self.current_pose = robot_pose
        self.draw_robot(robot_pose)
        self.screen.ontimer(self.animate, 5)

    def draw_robot(self, pose: Pose2d):
        print("Drawing robot ")

        self.pause_screen()
        self.player.clear()
        self.player.color("#0f0")
        self.player.penup()

        x_position, y_position, rotation = pose.translation.x_component.to_centimeters(), pose.translation.y_component.to_centimeters(), pose.rotation.to_radians()
        width, length = Constants.DrivetrainProperties.ROBOT_WIDTH.to_centimeters(), Constants.DrivetrainProperties.ROBOT_LENGTH.to_centimeters()

        robot_bounds = {
            "left_width": (width * sin(-rotation) / 2, width * cos(rotation) / 2),
            "right_width": (width * sin(-rotation + pi) / 2, width * cos(rotation + pi) / 2),
            "top_height": (length * cos(-rotation) / 2, length * sin(rotation) / 2),
            "bottom_height": (length * cos(-rotation + pi) / 2, length * sin(rotation + pi) / 2),
        }

        robot_corners = [
            (x_position + robot_bounds["right_width"][0] + robot_bounds["bottom_height"][0], y_position + robot_bounds["right_width"][1] + robot_bounds["bottom_height"][1]),
            (x_position + robot_bounds["left_width"][0] + robot_bounds["bottom_height"][0], y_position + robot_bounds["left_width"][1] + robot_bounds["bottom_height"][1]),
            (x_position + robot_bounds["left_width"][0] + robot_bounds["top_height"][0], y_position + robot_bounds["left_width"][1] + robot_bounds["top_height"][1]),
            (x_position + robot_bounds["right_width"][0] + robot_bounds["top_height"][0], y_position + robot_bounds["right_width"][1] + robot_bounds["top_height"][1]),
        ]

        self.player.goto(robot_corners[0])

        self.player.pendown()
        self.player.begin_fill()

        for _ in range(len(robot_corners)):
            self.player.goto(robot_corners[_])

        self.player.end_fill()

        self.player.penup()
        self.player.color("#000")
        self.player.goto(x_position, y_position)
        self.player.pendown()
        self.player.begin_fill()

        for _ in range(2):
            self.player.goto(robot_corners[_])

        self.player.end_fill()

        self.update_screen()






# h = Canvas()
# r = 0
# for r in range(0, 600):
#     h.draw_robot(Pose2d(Translation2d(Translation1d.from_centimeters(0), Translation1d.from_centimeters(0)), Rotation2d.from_degrees(r)))
#     r += 1
#     time.sleep(0.01)
# #h.draw_robot(Pose2d(Translation2d(Translation1d.from_centimeters(0), Translation1d.from_centimeters(0)), Rotation2d.from_degrees(r)))
# g = input("sdfdf")