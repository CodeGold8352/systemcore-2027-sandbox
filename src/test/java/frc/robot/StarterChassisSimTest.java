package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;
import org.wpilib.units.measure.Distance;

import frc.robot.generated.TunerConstants;

/**
 * Drives the simulated robot with a pretend Xbox controller and checks that it moves the right way.
 * Run with: ./gradlew test
 *
 * <p>CTRE's simulated motors run in real time, so this takes about 30 seconds.
 */
class StarterChassisSimTest {
    /** WPILib ignores the first 10% of the stick and stretches out the rest, so half stick is 44%. */
    private static final double HALF_STICK = (0.5 - 0.1) / (1 - 0.1);

    private static RobotContainer robot;
    private static XboxControllerSim controller;

    @BeforeAll
    static void startRobot() {
        assertTrue(HAL.initialize());
        controller = new XboxControllerSim(0);
        robot = new RobotContainer();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        runFor(2.0); // let the simulated motors wake up
    }

    @AfterAll
    static void stopRobot() {
        DriverStationSim.setEnabled(false);
        CommandScheduler.getInstance().cancelAll();
        robot.drivetrain.close();
    }

    @BeforeEach
    void stopAndResetPose() {
        releaseController();
        setAlliance(AllianceStationID.BLUE_1);
        runFor(1.0);
        robot.drivetrain.resetPose(Pose2d.ZERO);
        runFor(0.1);
    }

    @Test
    void gearRatiosMatchTheSdsChart() {
        Distance wheelRadius = Inches.of(2);
        assertEquals(7.03, Mk5iRatio.R1.driveRatio, 0.005);
        assertEquals(6.03, Mk5iRatio.R2.driveRatio, 0.005);
        assertEquals(5.27, Mk5iRatio.R3.driveRatio, 0.005);
        // SDS lists Kraken X60 FOC free speeds in feet per second
        assertEquals(14.4, Mk5iRatio.R1.freeSpeed(wheelRadius).in(FeetPerSecond), 0.05);
        assertEquals(16.8, Mk5iRatio.R2.freeSpeed(wheelRadius).in(FeetPerSecond), 0.05);
        assertEquals(19.2, Mk5iRatio.R3.freeSpeed(wheelRadius).in(FeetPerSecond), 0.05);
    }

    @Test
    void stickForwardDrivesAwayFromDriver() {
        controller.setLeftY(-0.5);
        runFor(2.0);
        double expected = HALF_STICK * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
        report("forward");
        // Open loop, so friction makes it a little slower than asked
        assertEquals(expected, state().Velocity.vx, 0.15);
        assertTrue(state().Pose.getX() > 2.0);
        assertEquals(0, state().Pose.getY(), 0.1);
        assertEquals(0, state().Pose.getRotation().getDegrees(), 2);
    }

    @Test
    void stickLeftDrivesLeft() {
        controller.setLeftX(-0.5);
        runFor(2.0);
        report("left");
        assertTrue(state().Pose.getY() > 2.0);
        assertEquals(0, state().Pose.getX(), 0.15);
    }

    @Test
    void rightStickTurnsAndImuSeesIt() {
        controller.setRightX(-0.5); // stick left = counterclockwise
        runFor(1.0);
        double before = state().RawHeading.getRadians();
        runFor(0.5);
        double imuRate = new Rotation2d(state().RawHeading.getRadians() - before).getRadians() / 0.5;
        report("turn");
        double asked = HALF_STICK * RotationsPerSecond.of(0.75).in(RadiansPerSecond);
        assertEquals(asked, imuRate, 0.35);
        assertEquals(imuRate, state().Velocity.omega, 0.35); // the IMU and the wheels agree
        assertEquals(0, state().Pose.getTranslation().getNorm(), 0.1); // turned in place
    }

    @Test
    void forwardIsStillAwayFromDriverAfterTurning() {
        controller.setRightX(-0.5);
        runFor(0.8);
        controller.setRightX(0);
        runFor(0.7);
        assertTrue(Math.abs(state().Pose.getRotation().getDegrees()) > 45, "should have turned a lot");
        Pose2d start = state().Pose;
        controller.setLeftY(-0.5);
        runFor(1.5);
        report("forward after turn");
        assertTrue(state().Pose.getX() - start.getX() > 1.5);
        assertEquals(start.getY(), state().Pose.getY(), 0.3);
    }

    @Test
    void redAllianceDrivesTheOtherWay() {
        // The driver's side can only change while disabled
        DriverStationSim.setEnabled(false);
        setAlliance(AllianceStationID.RED_1);
        runFor(0.2);
        DriverStationSim.setEnabled(true);
        runFor(0.2);
        controller.setLeftY(-0.5);
        runFor(1.5);
        report("red forward");
        assertTrue(state().Pose.getX() < -1.5);

        controller.setLeftY(0);
        DriverStationSim.setEnabled(false);
        setAlliance(AllianceStationID.BLUE_1);
        runFor(0.2);
        DriverStationSim.setEnabled(true);
    }

    @Test
    void leftBumperMakesThisWayForward() {
        controller.setRightX(-0.5);
        runFor(1.0);
        controller.setRightX(0);
        runFor(0.7);
        controller.setLeftBumperButton(true);
        runFor(0.1);
        controller.setLeftBumperButton(false);
        runFor(0.1);
        assertEquals(0, state().Pose.getRotation().getDegrees(), 2);
    }

    @Test
    void holdingAMakesAnX() {
        controller.setAButton(true);
        runFor(1.0);
        report("brake");
        // Front left and back right point along one diagonal, the other two along the other
        double diagonal = Math.toDegrees(Math.atan2(9.875, 10.375));
        double[] expected = {diagonal, -diagonal, -diagonal, diagonal};
        for (int i = 0; i < 4; i++) {
            assertSameLine(expected[i], state().ModuleVelocities[i]);
        }
    }

    @Test
    void holdingBPointsWheelsWhereTheStickPoints() {
        controller.setBButton(true);
        controller.setLeftY(-0.7);
        controller.setLeftX(-0.7); // forward and left = 45 degrees
        runFor(1.0);
        report("point");
        for (SwerveModuleVelocity module : state().ModuleVelocities) {
            assertSameLine(45, module);
        }
        // Steering alone must not look like driving (checks the coupling ratio)
        assertEquals(0, state().Pose.getTranslation().getNorm(), 0.05);
    }

    /** A wheel pointing at 45 degrees and one at 225 degrees are on the same line. */
    private static void assertSameLine(double expectedDegrees, SwerveModuleVelocity module) {
        double error = module.angle.minus(Rotation2d.fromDegrees(expectedDegrees)).getRadians();
        assertEquals(0, Math.toDegrees(Math.asin(Math.abs(Math.sin(error)))), 3);
    }

    private static SwerveDriveState state() {
        return robot.drivetrain.getState();
    }

    private static void setAlliance(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
    }

    private static void releaseController() {
        controller.setLeftX(0);
        controller.setLeftY(0);
        controller.setRightX(0);
        controller.setAButton(false);
        controller.setBButton(false);
        controller.setLeftBumperButton(false);
    }

    /** Runs the robot loop every 20 ms, like the real robot does. */
    private static void runFor(double seconds) {
        long loops = Math.round(seconds / 0.02);
        long next = System.nanoTime();
        for (long i = 0; i < loops; i++) {
            controller.notifyNewData();
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            next += 20_000_000;
            long wait = (next - System.nanoTime()) / 1_000_000;
            if (wait > 0) {
                try {
                    Thread.sleep(wait);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    return;
                }
            }
        }
    }

    private static void report(String name) {
        System.out.printf("%-20s pose=%s speed=%s%n", name, state().Pose, state().Velocity);
    }
}
