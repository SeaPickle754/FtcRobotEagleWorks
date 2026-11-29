# Documentation for EagleWorks codebase

Updated 11/29/2026 by SeaPickle754

## Components

# Motor Controller

File: Components/MotorController.java
This file provides the custom motor API we use.
This makes it easier and more readable to control motors.
Initialization:

```new MotorController(hardwareMap, name, DcMotorSimple.Direction direction)```

hardwareMap: robot's hardwareMap object.
name: Name of the robot. Configured inside of the robot controller, where you set peripherals.
direction: Either FORWARD or REVERSE. which way the motor runs with a positive velocity.

This function sets the mode to RUN_USING_ENCODER by default.

Methods
--------

-set_mode(DcMotor.RunMode mode)

Sets the mode of the motor. RUN_USING_ENCODER by default, usually no reason to change it.
