import sys

from src import Constants
Constants.LoggingPreferences.STARTUP_COUNT_LOG_PATH = "sim/drivetrain/logs/startup_count.csv"
Constants.LoggingPreferences.DRIVETRAIN_LOG_PATH = "sim/drivetrain/logs/Drivetrain"
Constants.LoggingPreferences.DEBUG_LOG_PATH = "sim/drivetrain/logs/DrivetrainDebug"
sys.modules['Constants'] = Constants
from src import Intake, Vision
sys.modules['Intake'], sys.modules['Vision'] = Intake, Vision
from src import TankDrivetrain
sys.modules['TankDrivetrain'] = TankDrivetrain
from src.CompetitionRobot import Robot
sys.modules['Robot'] = Robot
from sim.drivetrain.SimulatedDrivetrain import SimulatedDrivetrain
from src.AutonomousRoutines import *
from sim.drivetrain.SimulatedRobot import SimulatedRobot
from sim.drivetrain.SimulatedBrain import SimulatedBrain


class Simulator:
    def __init__(self, autonomous_routine: AutonomousRoutine):
        self.autonomous_routine = autonomous_routine
        self.autonomous_routine.robot = SimulatedRobot(SimulatedBrain())
        self.autonomous_routine.robot.drivetrain = SimulatedDrivetrain()

    def set_autonomous_routine(self, autonomous_routine: AutonomousRoutine):
        autonomous_routine.robot = SimulatedRobot(SimulatedBrain())
        self.autonomous_routine = autonomous_routine
        self.autonomous_routine.robot.drivetrain = SimulatedDrivetrain()

    def execute(self):
        self.autonomous_routine.execute()

class Test(AutonomousRoutine):
    name = "Test"
    def __init__(self, robot: Robot):
        super().__init__(robot)

    @staticmethod
    def startup_angle():
        return Rotation2d.from_degrees(0)

    def execute(self):
        self.robot.drivetrain.move_distance_towards_direction_trap(Translation1d.from_inches(24), 0)

g = Simulator(Test)
g.execute()