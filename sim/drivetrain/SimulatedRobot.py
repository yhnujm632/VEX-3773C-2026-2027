from Geometry.Pose2d import Pose2d
from Geometry.Rotation2d import Rotation2d
from Geometry.Translation1d import Translation1d
from Geometry.Translation2d import Translation2d
from sim.drivetrain.SimulatedBrain import SimulatedBrain
from CompetitionRobot import Robot
import Constants
from math import sin, cos


class SimulatedRobot(Robot):
    def __init__(self, enqueue=None):
        super().__init__(SimulatedBrain())
        self.enqueue = enqueue
        self.x = 0
        self.y = 0
        self.theta = 0

    def set_enqueue(self, enqueue):
        self.enqueue = enqueue

    def update_velocities(self, left_velocity: int | float, right_velocity: int | float, dt: int | float):
        """
        Updates the position and rotation of the robot based on the new velocities on the left and right sides of the drivetrain

        Args:
            left_velocity: The speed of the left side of the drivetrain (example unit: meters/second)
            right_velocity: The speed of the right side of the drivetrain (example unit: meters/second)
            dt: The change in time (example unit: seconds)

        Returns:
            nothing (as of right now)

        """
        rate_of_rotation = (right_velocity - left_velocity) / Constants.DrivetrainProperties.TRACK_WIDTH.to_meters()
        velocity = (left_velocity + right_velocity) / 2

        d_theta = rate_of_rotation * dt
        dx = velocity * cos(d_theta) * dt
        dy = velocity * sin(d_theta) * dt

        self.x += dx
        self.y += dy
        self.theta += d_theta

        print(type(Translation1d.from_meters(self.x)))
        j = Translation2d(Translation1d.from_meters(self.x), Translation1d.from_meters(self.y))
        print(j)
        print(Pose2d(Translation2d(Translation1d.from_meters(self.x), Translation1d.from_meters(self.y)), Rotation2d.from_radians(self.theta)))

        self.enqueue()
