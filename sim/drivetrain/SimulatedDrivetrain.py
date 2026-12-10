import time

from Algorithms.TrapezoidProfile import TrapezoidProfile, Constraints, State
from Geometry.Rotation2d import Rotation2d
from Geometry.Translation1d import Translation1d
from Math import MathUtil
from Motor import Motor
from Units import Units
from Constants import DrivetrainProperties
from TankDrivetrain import Drivetrain
from sim.drivetrain import SimulatedInertial
from vex import Ports


class SimulatedDrivetrain(Drivetrain):
    def __init__(self, *args, update_velocities):
        super().__init__(*args)
        self.left_distance = Translation1d.from_centimeters(0)
        self.right_distance = Translation1d.from_centimeters(0)
        self.update_velocities = update_velocities

    def get_left_distance(self) -> Translation1d:
        return self.left_distance

    def get_right_distance(self) -> Translation1d:
        return self.right_distance

    def move_distance_towards_direction_trap(
            self,
            distance: Translation1d,
            direction_degrees,
            turn_first=True,
            turn_correct=True,
            stop_immediately=False,
            commands=None,
            max_extra_time=DrivetrainProperties.MOVEMENT_MAX_EXTRA_TIME,
            dont_stop=False,
            end_velocity=None,
    ):
        self.log.trace("Entering move_distance_towards_direction_trap")
        self.log.debug(
            "Driving",
            ("forwards" if distance.to_meters() > 0 else "backwards"),
            distance.to_inches(),
            "in at",
            direction_degrees,
            "degrees",
        )

        if commands is None:
            commands = []

        self.left_drivetrain_PID.reset(self.get_left_distance().to_meters())
        self.right_drivetrain_PID.reset(self.get_right_distance().to_meters())
        self.rotation_PID.reset(self.odometry.get_rotation().to_radians())

        if turn_first:
            self.turn_to(Rotation2d.from_degrees(direction_degrees))
        else:
            self.rotation_PID.setpoint = self.rotation_PID.setpoint + MathUtil.smallest_angular_difference(self.rotation_PID.setpoint, Units.degrees_to_radians(direction_degrees))

        self.left_drivetrain_PID.reset(self.get_left_distance().to_meters())
        self.right_drivetrain_PID.reset(self.get_right_distance().to_meters())
        self.rotation_PID.reset(self.odometry.get_rotation().to_radians())

        left_start_position = self.get_left_distance().to_meters()
        right_start_position = self.get_right_distance().to_meters()

        self.left_trapezoidal_profile = TrapezoidProfile(
            Constraints(
                DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * self.velocity_scalar,
                DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * self.acceleration_scalar,
                )
        )

        self.right_trapezoidal_profile = TrapezoidProfile(
            Constraints(
                DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * self.velocity_scalar,
                DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * self.acceleration_scalar,
                )
        )

        left_initial_state = State(left_start_position, MathUtil.average(self.get_left_speed().to_meters_per_second(), self.get_right_speed().to_meters_per_second()))
        right_initial_state = State(right_start_position, MathUtil.average(self.get_left_speed().to_meters_per_second(), self.get_right_speed().to_meters_per_second()))

        if dont_stop:
            left_goal_state = State(left_start_position + distance.to_meters(), DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * self.velocity_scalar)
            right_goal_state = State(right_start_position + distance.to_meters(), DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * self.velocity_scalar)
        else:
            left_goal_state = State(left_start_position + distance.to_meters(), 0)
            right_goal_state = State(right_start_position + distance.to_meters(), 0)

        if end_velocity is not None:
            left_goal_state = State(left_start_position + distance.to_meters(), DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * end_velocity)
            right_goal_state = State(right_start_position + distance.to_meters(), DrivetrainProperties.MAX_ACHIEVABLE_SPEED.to_meters_per_second() * end_velocity)


        start_time = time.time()

        self.left_trapezoidal_profile.calculate(0, left_initial_state, left_goal_state)
        self.right_trapezoidal_profile.calculate(0, right_initial_state, right_goal_state)

        total_time = max(self.left_trapezoidal_profile.total_time(), self.right_trapezoidal_profile.total_time())

        elapsed_time = 0
        left_output_speed = 0
        right_output_speed = 0
        while True:
            time_interval = time.time() - elapsed_time - start_time

            self.update_velocities(left_output_speed, right_output_speed, time_interval)
            self.left_distance += Translation1d.from_meters(time_interval * left_output_speed)
            self.right_distance += Translation1d.from_meters(time_interval * right_output_speed)

            elapsed_time = time.time() - start_time
            left_target_state = self.left_trapezoidal_profile.calculate(
                elapsed_time, left_initial_state, left_goal_state
            )
            right_target_state = self.right_trapezoidal_profile.calculate(
                elapsed_time, right_initial_state, right_goal_state
            )



            remaining_time = total_time - elapsed_time

            for command in commands:
                if command.time >= 0:
                    # Reference from start of movement
                    if command.time <= elapsed_time:
                        command.execute_once()

                else:
                    # Reference from end of movement
                    if (-command.time) >= remaining_time:
                        command.execute_once()

            left_position = self.get_left_distance().to_meters()
            right_position = self.get_right_distance().to_meters()

            self.left_position_pid.setpoint = left_target_state.position
            self.right_position_pid.setpoint = right_target_state.position

            left_output_speed = self.left_position_pid.update(left_position)
            right_output_speed = self.right_position_pid.update(right_position)

            if turn_correct:
                rotation_output = (
                        -self.rotation_PID.update(self.odometry.get_rotation().to_radians())
                        * DrivetrainProperties.TURN_CORRECTION_SCALAR_WHILE_MOVING
                )
            else:
                rotation_output = 0

            self.set_speed_zero_to_one(
                left_output_speed, right_output_speed - (rotation_output * 2)
            )
            self.update_powers()
            self.update_odometry()

            is_near_end = MathUtil.is_near(left_position, left_goal_state.position, DrivetrainProperties.MOVEMENT_DISTANCE_THRESHOLD.to_meters()) and MathUtil.is_near(right_position, right_goal_state.position, DrivetrainProperties.MOVEMENT_DISTANCE_THRESHOLD.to_meters())

            if stop_immediately:
                time_exceeded = (
                        elapsed_time >= total_time
                )
            else:
                time_exceeded = (
                        elapsed_time >= total_time + max_extra_time
                )
            if is_near_end or time_exceeded:
                if time_exceeded:
                    self.log.warn("time_exceeded")
                elif is_near_end:
                    pass
                    #print("isnearend")
                else:
                    pass
                    #print(elapsed_time >= total_time)
                break
            time.sleep(0.01)
        if not dont_stop:
            self.set_speed_zero_to_one(0, 0)
            self.set_powers(0, 0)
            self.left_drivetrain_PID.reset(self.get_left_distance().to_meters())
            self.right_drivetrain_PID.reset(self.get_right_distance().to_meters())
            self.rotation_PID.reset(self.odometry.get_rotation().to_radians())