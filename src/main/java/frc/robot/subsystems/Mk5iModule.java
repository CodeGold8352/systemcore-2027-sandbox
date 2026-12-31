package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import java.util.function.Supplier;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * One swerve module: a Kraken that drives the wheel, a Kraken that steers it, and a CANcoder that
 * measures which way the wheel points.
 *
 * <p>All the numbers (IDs, gear ratios, gains...) come from TunerConstants.
 */
class Mk5iModule {
    /** How often the motors report position and velocity. Faster than our 50 Hz loop so data is fresh. */
    private static final double kSignalFrequencyHz = 100;

    private final SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m_constants;
    /** Drive motor turns for each meter the robot moves. */
    private final double m_motorRotationsPerMeter;

    private final TalonFX m_drive;
    private final TalonFX m_steer;
    private final CANcoder m_encoder;

    private final StatusSignal<Angle> m_drivePosition;
    private final StatusSignal<AngularVelocity> m_driveVelocity;
    private final StatusSignal<Angle> m_steerPosition;
    private final StatusSignal<AngularVelocity> m_steerVelocity;

    private final VoltageOut m_driveRequest = new VoltageOut(0);
    private final PositionVoltage m_steerRequest = new PositionVoltage(0);
    private final NeutralOut m_neutralRequest = new NeutralOut();

    private SwerveModuleVelocity m_target = new SwerveModuleVelocity();

    Mk5iModule(
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants,
        CANBus canBus
    ) {
        m_constants = constants;
        m_motorRotationsPerMeter = constants.DriveMotorGearRatio / (2 * Math.PI * constants.WheelRadius);

        m_drive = new TalonFX(constants.DriveMotorId, canBus);
        m_steer = new TalonFX(constants.SteerMotorId, canBus);
        m_encoder = new CANcoder(constants.EncoderId, canBus);
        configureDevices();

        m_drivePosition = m_drive.getPosition();
        m_driveVelocity = m_drive.getVelocity();
        m_steerPosition = m_steer.getPosition();
        m_steerVelocity = m_steer.getVelocity();
        BaseStatusSignal.setUpdateFrequencyForAll(kSignalFrequencyHz, getSignals());

        m_simulation = new Simulation();
    }

    private void configureDevices() {
        CANcoderConfiguration encoderConfigs = m_constants.EncoderInitialConfigs.clone();
        encoderConfigs.MagnetSensor.MagnetOffset = m_constants.EncoderOffset;
        encoderConfigs.MagnetSensor.SensorDirection = m_constants.EncoderInverted
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
        applyConfigs("CANcoder " + m_constants.EncoderId, () -> m_encoder.getConfigurator().apply(encoderConfigs));

        TalonFXConfiguration driveConfigs = m_constants.DriveMotorInitialConfigs.clone();
        driveConfigs.Slot0 = m_constants.DriveMotorGains;
        driveConfigs.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfigs.MotorOutput.Inverted = inverted(m_constants.DriveMotorInverted);
        // More current than this just spins the wheels
        driveConfigs.CurrentLimits.StatorCurrentLimit = m_constants.SlipCurrent;
        driveConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
        applyConfigs("Drive motor " + m_constants.DriveMotorId, () -> m_drive.getConfigurator().apply(driveConfigs));

        TalonFXConfiguration steerConfigs = m_constants.SteerMotorInitialConfigs.clone();
        steerConfigs.Slot0 = m_constants.SteerMotorGains;
        steerConfigs.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        steerConfigs.MotorOutput.Inverted = inverted(m_constants.SteerMotorInverted);
        // Steer using the CANcoder, so "position" is the real wheel angle in rotations
        steerConfigs.Feedback.withFusedCANcoder(m_encoder).withRotorToSensorRatio(m_constants.SteerMotorGearRatio);
        // 0.9 rotations and -0.1 rotations are the same direction; take the short way
        steerConfigs.ClosedLoopGeneral.ContinuousWrap = true;
        applyConfigs("Steer motor " + m_constants.SteerMotorId, () -> m_steer.getConfigurator().apply(steerConfigs));
    }

    private static InvertedValue inverted(boolean isInverted) {
        return isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    }

    /** Tries a few times, because a device can miss a message while the robot is booting. */
    private static void applyConfigs(String deviceName, Supplier<StatusCode> apply) {
        StatusCode status = StatusCode.StatusCodeNotInitialized;
        for (int i = 0; i < 5 && !status.isOK(); i++) {
            status = apply.get();
        }
        if (!status.isOK()) {
            DriverStationErrors.reportError(deviceName + " did not accept its configs: " + status, false);
        }
    }

    /** The sensor readings the drivetrain needs to refresh before it reads this module. */
    BaseStatusSignal[] getSignals() {
        return new BaseStatusSignal[] {m_drivePosition, m_driveVelocity, m_steerPosition, m_steerVelocity};
    }

    private Rotation2d getAngle() {
        return Rotation2d.fromRotations(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(m_steerPosition, m_steerVelocity));
    }

    /** How far the wheel has rolled (meters) and which way it points. */
    SwerveModulePosition getPosition() {
        double steerRotations = BaseStatusSignal.getLatencyCompensatedValueAsDouble(m_steerPosition, m_steerVelocity);
        double driveRotations = BaseStatusSignal.getLatencyCompensatedValueAsDouble(m_drivePosition, m_driveVelocity);
        // Steering also turns the drive motor a little; that part isn't the wheel rolling
        driveRotations -= steerRotations * m_constants.CouplingGearRatio;
        return new SwerveModulePosition(
            driveRotations / m_motorRotationsPerMeter, Rotation2d.fromRotations(steerRotations));
    }

    /** How fast the wheel is rolling (m/s) and which way it points. */
    SwerveModuleVelocity getVelocity() {
        double driveRps = m_driveVelocity.getValueAsDouble()
            - m_steerVelocity.getValueAsDouble() * m_constants.CouplingGearRatio;
        return new SwerveModuleVelocity(driveRps / m_motorRotationsPerMeter, getAngle());
    }

    SwerveModuleVelocity getTarget() {
        return m_target;
    }

    /** Steers to the target angle and drives at the target speed (open loop: speed -> voltage). */
    void setTarget(SwerveModuleVelocity target) {
        Rotation2d angle = getAngle();
        // Never turn more than 90 degrees: reverse the wheel instead.
        // Then slow the wheel down while it is still pointing the wrong way.
        m_target = target.optimize(angle);
        double wheelSpeed = m_target.cosineScale(angle).velocity;

        double motorRps = wheelSpeed * m_motorRotationsPerMeter
            + m_steerVelocity.getValueAsDouble() * m_constants.CouplingGearRatio;
        double motorRpsAt12Volts = m_constants.SpeedAt12Volts * m_motorRotationsPerMeter;

        m_steer.setControl(m_steerRequest.withPosition(m_target.angle.getRotations()));
        m_drive.setControl(m_driveRequest.withOutput(motorRps / motorRpsAt12Volts * 12.0));
    }

    /** Stops powering both motors. */
    void setNeutral() {
        m_target = new SwerveModuleVelocity(0, getAngle());
        m_drive.setControl(m_neutralRequest);
        m_steer.setControl(m_neutralRequest);
    }

    void close() {
        m_drive.close();
        m_steer.close();
        m_encoder.close();
    }

    /* ---------- Simulation only below here ---------- */

    private final Simulation m_simulation;

    /** Moves the pretend motors and returns what the wheel is really doing. */
    SwerveModuleVelocity updateSimulation(double dtSeconds, double batteryVolts) {
        return m_simulation.update(dtSeconds, batteryVolts);
    }

    /** Pretend physics for one module. */
    private class Simulation {
        private final DCMotor m_motor = DCMotor.getKrakenX60Foc(1);
        private final DCMotorSim m_wheel = new DCMotorSim(
            Models.angularPositionFromPhysicalConstants(
                m_motor, m_constants.DriveInertia, m_constants.DriveMotorGearRatio), m_motor);
        private final DCMotorSim m_azimuth = new DCMotorSim(
            Models.angularPositionFromPhysicalConstants(
                m_motor, m_constants.SteerInertia, m_constants.SteerMotorGearRatio), m_motor);

        private final TalonFXSimState m_driveSim = m_drive.getSimState();
        private final TalonFXSimState m_steerSim = m_steer.getSimState();
        private final CANcoderSimState m_encoderSim = m_encoder.getSimState();

        Simulation() {
            m_driveSim.Orientation = orientation(m_constants.DriveMotorInverted);
            m_steerSim.Orientation = orientation(m_constants.SteerMotorInverted);
            m_encoderSim.Orientation = orientation(m_constants.EncoderInverted);
        }

        private ChassisReference orientation(boolean isInverted) {
            return isInverted ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
        }

        SwerveModuleVelocity update(double dtSeconds, double batteryVolts) {
            m_driveSim.setSupplyVoltage(batteryVolts);
            m_steerSim.setSupplyVoltage(batteryVolts);
            m_encoderSim.setSupplyVoltage(batteryVolts);

            m_azimuth.setInputVoltage(applyFriction(m_steerSim.getMotorVoltage(), m_constants.SteerFrictionVoltage));
            m_azimuth.update(dtSeconds);
            double steerRotations = UnitConversions.radiansToRotations(m_azimuth.getAngularPosition());
            double steerRps = UnitConversions.radiansToRotations(m_azimuth.getAngularVelocity());

            // Steering spins the drive motor too, which uses up some of its voltage (back-EMF)
            double couplingRps = steerRps * m_constants.CouplingGearRatio;
            double couplingVolts = UnitConversions.rotationsToRadians(couplingRps) / m_motor.Kv;
            m_wheel.setInputVoltage(
                applyFriction(m_driveSim.getMotorVoltage() - couplingVolts, m_constants.DriveFrictionVoltage));
            m_wheel.update(dtSeconds);
            double wheelRotations = UnitConversions.radiansToRotations(m_wheel.getAngularPosition());
            double wheelRps = UnitConversions.radiansToRotations(m_wheel.getAngularVelocity());

            // Tell the pretend sensors what happened
            m_steerSim.setRawRotorPosition(steerRotations * m_constants.SteerMotorGearRatio);
            m_steerSim.setRotorVelocity(steerRps * m_constants.SteerMotorGearRatio);
            m_encoderSim.setRawPosition(steerRotations - m_constants.EncoderOffset);
            m_encoderSim.setVelocity(steerRps);
            m_driveSim.setRawRotorPosition(
                wheelRotations * m_constants.DriveMotorGearRatio + steerRotations * m_constants.CouplingGearRatio);
            m_driveSim.setRotorVelocity(wheelRps * m_constants.DriveMotorGearRatio + couplingRps);

            return new SwerveModuleVelocity(
                wheelRps * 2 * Math.PI * m_constants.WheelRadius, Rotation2d.fromRotations(steerRotations));
        }

        /** Friction eats a little voltage, and never pushes the motor backwards. */
        private double applyFriction(double volts, double frictionVolts) {
            return Math.abs(volts) < frictionVolts ? 0 : volts - Math.copySign(frictionVolts, volts);
        }
    }
}
