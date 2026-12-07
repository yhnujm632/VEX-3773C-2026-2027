from vex import Brain, FontType, vexnumber, Color, Event, TemperaturePercentUnits, PercentUnits, VoltageUnits, \
    CurrentUnits, Timer, Triport, Ports
from typing import Any, Callable


class SimulatedBrain(Brain):
    """ Brain class

    The Brain class creates a number of instances of internal classes that allow access\\
    to the screen, battery, 3wire ports and sd card on the V5 brain.

     Arguments:
        None

     Returns:
        An instance of the Brain class

     Examples:
        brain = Brain()
    """

    # noinspection PyMethodMayBeStatic
    class SimulatedLcd(Brain.Lcd):
        """Brain.Lcd class

        A class used to access to screen on the V5 for drawing and receiving touch events.
        """

        def print(self, *args, sep=" ", precision=4):
            """ print text on the screen using current curser position.

             Arguments:
                Optional keyword arguments:
                sep : string inserted between values, default a space.
                precision : the number of decimal places to display when printing simple numbers, default is 2

             Returns:
                None

             Examples:
                # print the number 1 on the screen at current cursor position\\
                brain.screen.print(1)

                # print the numbers 1, 2, 3 and 4 on the screen at current cursor position separated by a '-'\\
                brain.screen.print(1, 2, 3, 4, sep='-')

                # print motor1 velocity on the screen using a format string\\
                brain.screen.print("motor  1 : % 7.2f" %(motor1.velocity()))
            """
            print(args, sep=sep)

        def print_at(self, x, y, sep=" ", precision=4, opaque=True):
            """ print text on the screen at x and coordinates.

             Arguments:
                Required keyword arguments
                x : The x position of the text referenced to the screen origin.
                y : The y position of the text referenced to the screen origin.

                Optional keyword arguments:
                sep : string inserted between values, default a space.
                precision : the number of decimal places to display when printing simple numbers, default is 2
                opaque : text does not clear background pixels if set to False. default is True.

             Returns:
                None

             Examples:
                # print the number 1 on the screen at position x=100, y=40\\
                brain.screen.print_at(1, x=100, y=40)

                # print the numbers 1, 2, 3 and 4 on the screen at position x=100, y=40\\
                brain.screen.print_at(1, 2, 3, 4, x=100, y=40)

                # print motor1 velocity on the screen using a format string at position x=100, y=40\\
                brain.screen.print_at("motor  1 : % 7.2f" %(motor1.velocity()), x=100, y=40)
            """
            print("print_at was called")

    def __init__(self, *args):
        super().__init__(*args)
        self.screen = self.SimulatedLcd()