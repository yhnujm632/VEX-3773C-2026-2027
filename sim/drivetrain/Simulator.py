import sys
import threading

from sim.drivetrain.Canvas import Canvas
from pathlib import Path

from sim.drivetrain.SimulatedInertial import SimulatedInertial
from vex import Ports

src_path = Path(__file__).resolve().parents[2] / "src"
sys.path.insert(0, str(src_path))

import Constants

Constants.LoggingPreferences.STARTUP_COUNT_LOG_PATH = "sim/drivetrain/logs/startup_count.csv"
Constants.LoggingPreferences.DRIVETRAIN_LOG_PATH = "sim/drivetrain/logs/Drivetrain"
Constants.LoggingPreferences.DEBUG_LOG_PATH = "sim/drivetrain/logs/DrivetrainDebug"
Constants.IS_SIMULATING = True
sys.modules['Constants'] = Constants
import Intake, Vision
sys.modules['Intake'], sys.modules['Vision'] = Intake, Vision
import TankDrivetrain
sys.modules['TankDrivetrain'] = TankDrivetrain


from CompetitionRobot import Robot
sys.modules['Robot'] = Robot
from sim.drivetrain.SimulatedDrivetrain import SimulatedDrivetrain
from AutonomousRoutines import *
from sim.drivetrain.SimulatedRobot import SimulatedRobot
from sim.drivetrain.SimulatedBrain import SimulatedBrain


class Simulator:
    def __init__(self, autonomous_routine: AutonomousRoutine):
        self.autonomous_routine = autonomous_routine
        #self.autonomous_routine.robot = SimulatedRobot(SimulatedBrain())
        self.canvas = Canvas()
        self.autonomous_routine.robot.set_enqueue(self.canvas.enqueue)
        self.autonomous_routine.robot.set_startup_angle(autonomous_routine.startup_angle().to_radians())
        self.autonomous_routine.robot.drivetrain = SimulatedDrivetrain([], [], SimulatedInertial(Ports.PORT20), update_velocities=self.autonomous_routine.robot.update_velocities)


        self.canvas.animate()

    def execute(self):
        print("Loading...")
        self.autonomous_routine.execute()
        print("Calculations finished, beginning animation")

class Test(AutonomousRoutine):
    name = "Test"
    def __init__(self, robot: Robot):
        super().__init__(robot)

    @staticmethod
    def startup_angle():
        return Rotation2d.from_degrees(0)

    def execute(self):
        self.robot.drivetrain.move_distance_towards_direction_trap(Translation1d.from_meters(1), 0)
        #self.robot.drivetrain.turn_to(Rotation2d.from_degrees(90))
        self.robot.drivetrain.move_distance_towards_direction_trap(Translation1d.from_meters(-3), 0)


sim_robot = SimulatedRobot()
sim = Simulator(Square(sim_robot))

autonomous_thread = threading.Thread(target=sim.execute)
autonomous_thread.start()
autonomous_thread.join()

#h.draw_robot(Pose2d(Translation2d(Translation1d.from_centimeters(0), Translation1d.from_centimeters(0)), Rotation2d.from_degrees(r)))

sim.canvas.screen.mainloop()
#g.execute()