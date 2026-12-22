from vex import Inertial, RotationUnits, AxisType

class SimulatedInertial(Inertial):
    """Inertial class - a class for working with the inertial sensor

    Arguments:
       port : The smart port this device is attached to

    Returns:
       An instance of the Inertial class

    Examples:
       imu1 = Inertial(Ports.PORT1)
    """

    def __init__(self, port):
        super().__init__(port)
        self._index = port
        self.rotation_value = 0


    def rotation(self, units=RotationUnits.DEG):
        """ read the current rotation of the inertial sensor

        rotation is not limited, it can be both positive and negative and shows the absolute angle of the gps.

         Arguments:
            units (optional) : The units to return the rotation in, default is DEGREES

         Returns:
            A value for heading in the range that is specified by the units.

         Examples:
            # get the current rotation for the inertial sensor\\
            value = imu1.rotation()
        """
        return self.rotation_value

# I haven't overridden any of the below functions, but I have them here
# in case in the future I need to. I just selected the functions that I
# thought I might ever need to override and threw them here.

    def timestamp(self):
        """Request the timestamp of last received message from the sensor

        Returns:
           timestamp of the last status packet in mS
        """
        return 0

    def set_heading(self, value, units=RotationUnits.DEG):
        """ set the inertial sensor heading to a new value

        The new value for heading should be in the range 0 - 359.99 degrees.

         Arguments:
            value : The new value to use for heading.
            units (optional) : The rotation units type for value, the default is DEGREES

         Returns:
            None

         Examples:
            # set the value of heading to 180 degrees\\
            imu1.set_heading(180)
        """
        pass

    def reset_heading(self):
        """Reset the inertial sensor heading to 0

        Returns:
           None
        """
        pass

    def heading(self, units=RotationUnits.DEG):
        """ read the current heading of the inertial sensor

        heading will be returned in the range 0 - 359.99 degrees

         Arguments:
            units (optional) : The units to return the heading in, default is DEGREES

         Returns:
            A value for heading in the range that is specified by the units.

         Examples:
            # get the current heading for the inertial sensor\\
            value = imu1.heading()
        """
        return 20

    def set_rotation(self, value, units=RotationUnits.DEG):
        """ set the inertial sensor rotation to a new value

         Arguments:
            value : The new value to use for rotation.
            units (optional) : The rotation units type for value, the default is DEGREES

         Returns:
            None

         Examples:
            # set the value of rotation to 180 degrees\\
            imu1.set_rotation(180)
        """
        pass

    def reset_rotation(self):
        """Reset the inertial sensor rotation to 0

        Returns:
           None
        """
        pass

    def is_calibrating(self):
        """ check the calibration status of the inertial sensor

        Calibration should be done when the inertial sensor is not moving.


         Returns:
            True when the inertial sensor is calibrating

         Examples:
            # start calibration\\
            imu1.calibrate()\\
            # wait for completion\\
            while imu1.is_calibrating():\\
                sleep(50, MSEC)
        """
        return False

    def acceleration(self, axis: AxisType.AxisType):
        """ read the acceleration for one axis of the inertial sensor

         Arguments:
            axis : The axis to read

         Returns:
            A value for the acceleration of the axis in units of gravity.

         Examples:
            # get the acceleration for the Z axis of the inertial sensor\\
            zaccel = imu1.acceleration(ZAXIS)
        """
        return 0.0