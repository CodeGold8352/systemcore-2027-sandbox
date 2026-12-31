// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Drive-only version: just swerve on an Xbox controller.
 * No autos, no PathPlanner, no vision (those live on the main branch).
 */
public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    private final SwerveTelemetry logger = new SwerveTelemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.run(this::driveWithJoystick)
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.run(drivetrain::stopMotors).ignoringDisable(true)
        );

        // Hold A: lock the wheels in an X so the robot is hard to push
        joystick.a().whileTrue(drivetrain.run(drivetrain::brake));
        // Hold B: point all wheels the way the left stick points (good for checking module offsets)
        joystick.b().whileTrue(drivetrain.run(() ->
            drivetrain.pointWheels(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // Left bumper: "this way is forward now" (resets the field-centric heading)
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    /** Left stick drives relative to the field, right stick turns. */
    private void driveWithJoystick() {
        double forward = -joystick.getLeftY() * MaxSpeed; // stick forward is negative Y
        double left = -joystick.getLeftX() * MaxSpeed; // stick left is negative X
        double rotationRate = -joystick.getRightX() * MaxAngularRate; // stick left turns counterclockwise

        // 2027: the controller already ignores the first 10% of stick movement, so no deadband is needed here
        drivetrain.driveFieldCentric(forward, left, rotationRate);
    }

    public Command getAutonomousCommand() {
        /* No autos in the drive-only version; autonomous does nothing */
        return null;
    }
}
