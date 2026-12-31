package frc.robot;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * The three drive gear ratios that come in the box with an SDS MK5i swerve module.
 *
 * <p>The only part that changes between them is the pinion (the small gear on the drive motor),
 * so count its teeth to find out which one a module has. All four modules must match.
 *
 * <p>Gear teeth are from the chart on SDS's product page:
 * https://www.swervedrivespecialties.com/products/mk5i-swerve-module
 */
public enum Mk5iRatio {
    /** 7.03:1 - slowest, hardest push. About 4.39 m/s with a Kraken X60. */
    R1(12),
    /** 6.03:1 - middle. About 5.12 m/s with a Kraken X60. */
    R2(14),
    /** 5.27:1 - fastest, easiest to brown out. About 5.85 m/s with a Kraken X60. */
    R3(16);

    /** Steering gear ratio. The same for every MK5i. */
    public static final double STEER_RATIO = 26.0;

    /** Kraken X60 free speed with FOC (5800 RPM), in rotations per second. */
    private static final double KRAKEN_X60_FOC_FREE_SPEED_RPS = 5800.0 / 60.0;

    /** Drive motor turns for one wheel turn. */
    public final double driveRatio;

    /**
     * Drive motor turns caused by one full turn of the steering. When a module steers, the wheel
     * rolls around the first drive gear a little, so the code has to subtract this back out.
     */
    public final double coupleRatio;

    Mk5iRatio(int pinionTeeth) {
        // Each stage is (driven teeth / driving teeth); multiply the stages together
        coupleRatio = 54.0 / pinionTeeth;
        driveRatio = (54.0 / pinionTeeth) * (25.0 / 32.0) * (30.0 / 15.0);
    }

    /** Theoretical top speed: motor speed / gear ratio * wheel circumference. */
    public LinearVelocity freeSpeed(Distance wheelRadius) {
        return MetersPerSecond.of(
            KRAKEN_X60_FOC_FREE_SPEED_RPS / driveRatio * 2 * Math.PI * wheelRadius.in(Meters));
    }
}
