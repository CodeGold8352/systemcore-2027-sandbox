package frc.robot.subsystems;

import java.util.Arrays;
import java.util.function.Consumer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.imu.OnboardIMU.MountOrientation;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.OnboardIMUSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;

/**
 * Our swerve drivetrain, using the gyro (IMU) built into SystemCore.
 *
 * <p>2027: this used to extend CTRE's SwerveDrivetrain, but that class only works with a CTRE Pigeon
 * gyro on the CAN bus, and this robot doesn't have one. So we do the same job here with WPILib's
 * swerve math. Each loop: read the wheels and gyro, update where we think the robot is (odometry),
 * then turn "drive this way" into a speed and angle for each wheel (kinematics).
 */
public class CommandSwerveDrivetrain extends SubsystemBase {
    /**
     * How SystemCore is bolted to the robot: FLAT (lying down), LANDSCAPE (standing on its long edge)
     * or PORTRAIT (standing on its short edge). If this is wrong, the robot won't see itself turning.
     * On the 2027 starter chassis it is mounted flat.
     */
    private static final MountOrientation kImuMount = MountOrientation.FLAT;

    private static final double kLoopSeconds = 0.02; // the robot loop runs every 20 ms
    private static final double kSimLoopSeconds = 0.004; // simulated physics runs every 4 ms

    /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
    private static final Rotation2d kBlueForward = Rotation2d.ZERO;
    /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
    private static final Rotation2d kRedForward = Rotation2d.k180deg;

    private final Mk5iModule[] m_modules;
    private final BaseStatusSignal[] m_signals;
    private final double m_maxWheelSpeed;
    private final OnboardIMU m_imu = new OnboardIMU(kImuMount);

    private final SwerveDriveKinematics m_kinematics;
    private final SwerveDriveOdometry m_odometry;

    private final SwerveDriveState m_state;
    private Consumer<SwerveDriveState> m_telemetry = state -> {};

    /** The direction the driver is facing, so pushing the stick away always drives away from them. */
    private Rotation2d m_operatorForward = kBlueForward;
    private boolean m_hasAppliedOperatorForward = false;

    @SafeVarargs
    public CommandSwerveDrivetrain(
        CANBus canBus,
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>... modules
    ) {
        m_modules = Arrays.stream(modules).map(c -> new Mk5iModule(c, canBus)).toArray(Mk5iModule[]::new);
        m_signals = Arrays.stream(m_modules)
            .flatMap(module -> Arrays.stream(module.getSignals()))
            .toArray(BaseStatusSignal[]::new);
        m_maxWheelSpeed = modules[0].SpeedAt12Volts;

        Translation2d[] locations = Arrays.stream(modules)
            .map(c -> new Translation2d(c.LocationX, c.LocationY))
            .toArray(Translation2d[]::new);
        m_kinematics = new SwerveDriveKinematics(locations);

        m_state = new SwerveDriveState(modules.length);
        // Wait for the first real wheel angles so odometry starts from good numbers
        BaseStatusSignal.waitForAll(0.5, m_signals);
        m_odometry = new SwerveDriveOdometry(m_kinematics, m_imu.getRotation2d(), getModulePositions());

        if (Utils.isSimulation()) {
            startSimulation(new SwerveDriveKinematics(locations));
        }
    }

    /* ---------- Driving. Call one of these every loop (inside a run() command). ---------- */

    /**
     * Drives relative to the field: "forward" is away from the driver no matter which way the robot faces.
     *
     * @param forward speed away from the driver, in m/s
     * @param left speed to the driver's left, in m/s
     * @param rotationRate turning speed in radians per second, counterclockwise positive
     */
    public void driveFieldCentric(double forward, double left, double rotationRate) {
        // How far the robot is turned compared to the way the driver is facing
        Rotation2d robotAngleFromDriver = getPose().getRotation().minus(m_operatorForward);
        ChassisVelocities velocity = new ChassisVelocities(forward, left, rotationRate)
            .toRobotRelative(robotAngleFromDriver)
            // Corrects for turning during the 20 ms until the next loop, so we don't curve off the line
            .discretize(kLoopSeconds);

        // If a wheel would have to go too fast, slow them all down together to keep the same direction
        setModules(SwerveDriveKinematics.desaturateWheelVelocities(
            m_kinematics.toSwerveModuleVelocities(velocity), m_maxWheelSpeed));
    }

    /** Points the wheels in an X so the robot is hard to push. */
    public void brake() {
        Translation2d[] locations = m_kinematics.getModules();
        SwerveModuleVelocity[] targets = new SwerveModuleVelocity[locations.length];
        for (int i = 0; i < targets.length; i++) {
            targets[i] = new SwerveModuleVelocity(0, new Rotation2d(locations[i].getX(), locations[i].getY()));
        }
        setModules(targets);
    }

    /** Points every wheel the same way (relative to the robot) without driving. */
    public void pointWheels(Rotation2d direction) {
        SwerveModuleVelocity[] targets = new SwerveModuleVelocity[m_modules.length];
        Arrays.setAll(targets, i -> new SwerveModuleVelocity(0, direction));
        setModules(targets);
    }

    /** Stops powering the motors. */
    public void stopMotors() {
        for (Mk5iModule module : m_modules) {
            module.setNeutral();
        }
    }

    private void setModules(SwerveModuleVelocity[] targets) {
        for (int i = 0; i < m_modules.length; i++) {
            m_modules[i].setTarget(targets[i]);
        }
    }

    /* ---------- Where the robot is ---------- */

    /** The robot's estimated position and heading on the field. */
    public Pose2d getPose() {
        return m_odometry.getPose();
    }

    /** The latest drivetrain measurements: pose, speed, and every module. */
    public SwerveDriveState getState() {
        return m_state;
    }

    /** Makes the way the robot is facing right now "forward" for the driver. */
    public void seedFieldCentric() {
        resetPose(new Pose2d(getPose().getTranslation(), m_operatorForward));
    }

    /** Tells the robot where it is on the field. */
    public void resetPose(Pose2d pose) {
        m_odometry.resetPosition(m_imu.getRotation2d(), getModulePositions(), pose);
    }

    /** Sets a function to call every loop with the latest state (used for dashboards and logging). */
    public void registerTelemetry(Consumer<SwerveDriveState> telemetry) {
        m_telemetry = telemetry;
    }

    private SwerveModulePosition[] getModulePositions() {
        return Arrays.stream(m_modules).map(Mk5iModule::getPosition).toArray(SwerveModulePosition[]::new);
    }

    @Override
    public void periodic() {
        updateOperatorForward();

        StatusCode status = BaseStatusSignal.refreshAll(m_signals);
        Rotation2d heading = m_imu.getRotation2d();
        SwerveModulePosition[] positions = getModulePositions();

        m_state.Pose = m_odometry.update(heading, positions);
        m_state.RawHeading = heading;
        m_state.ModulePositions = positions;
        m_state.ModuleVelocities =
            Arrays.stream(m_modules).map(Mk5iModule::getVelocity).toArray(SwerveModuleVelocity[]::new);
        m_state.ModuleTargets =
            Arrays.stream(m_modules).map(Mk5iModule::getTarget).toArray(SwerveModuleVelocity[]::new);
        m_state.Velocity = m_kinematics.toChassisVelocities(m_state.ModuleVelocities);
        double now = Utils.getCurrentTimeSeconds();
        m_state.OdometryPeriod = now - m_state.Timestamp;
        m_state.Timestamp = now;
        if (status.isOK()) {
            m_state.SuccessfulDaqs++;
        } else {
            m_state.FailedDaqs++;
        }

        m_telemetry.accept(m_state);
    }

    /**
     * Sets "forward" from our alliance color. After the first time, it only changes while disabled,
     * so the controls can't flip while someone is driving.
     */
    private void updateOperatorForward() {
        if (!m_hasAppliedOperatorForward || RobotState.isDisabled()) {
            MatchState.getAlliance().ifPresent(alliance -> {
                m_operatorForward = alliance == Alliance.RED ? kRedForward : kBlueForward;
                m_hasAppliedOperatorForward = true;
            });
        }
    }

    /* ---------- Simulation only below here ---------- */

    private Notifier m_simNotifier;
    private double m_simYawRadians = 0;
    private double m_lastSimTime;

    private void startSimulation(SwerveDriveKinematics simKinematics) {
        m_lastSimTime = Utils.getCurrentTimeSeconds();
        m_simNotifier = new Notifier(() -> {
            double now = Utils.getCurrentTimeSeconds();
            double dt = now - m_lastSimTime;
            m_lastSimTime = now;

            double batteryVolts = RobotController.getBatteryVoltage();
            SwerveModuleVelocity[] wheels = new SwerveModuleVelocity[m_modules.length];
            Arrays.setAll(wheels, i -> m_modules[i].updateSimulation(dt, batteryVolts));

            // The wheels decide how fast the pretend robot turns; the pretend IMU measures it
            double yawRate = simKinematics.toChassisVelocities(wheels).omega;
            m_simYawRadians += yawRate * dt;
            OnboardIMUSim.setYaw(m_simYawRadians);
            OnboardIMUSim.setAngleZ(m_simYawRadians);
            OnboardIMUSim.setGyroRateZ(yawRate);
        });
        m_simNotifier.startPeriodic(kSimLoopSeconds);
    }

    /** Frees the motors and stops the simulation. Only tests need this. */
    public void close() {
        if (m_simNotifier != null) {
            m_simNotifier.close();
        }
        for (Mk5iModule module : m_modules) {
            module.close();
        }
    }
}
