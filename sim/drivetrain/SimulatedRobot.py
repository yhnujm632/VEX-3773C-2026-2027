import sys

from src import Constants
sys.modules['Constants'] = Constants
from src import Intake, Vision
sys.modules['Intake'], sys.modules['Vision'] = Intake, Vision

from sim.drivetrain.SimulatedBrain import SimulatedBrain
from src.CompetitionRobot import Robot


class SimulatedRobot(Robot):
    def __init__(self, brain: SimulatedBrain):
        super().__init__(brain)

SimulatedRobot(SimulatedBrain())