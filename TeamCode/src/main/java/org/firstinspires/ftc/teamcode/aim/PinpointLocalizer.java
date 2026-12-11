package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Thin wrapper around the goBILDA Pinpoint that gives field-frame position, velocity,
 * (filtered) acceleration and turn rate in inches / radians / seconds.
 *
 * About velocity: you suggested differencing the position between loops. That works, but
 * the Pinpoint already computes velocity internally from its encoders at a much higher rate
 * than our loop, so its getVelX/getVelY/getHeadingVelocity are less noisy. We use those, and
 * difference only the velocity to get acceleration (which IS noisy, so it is low-pass filtered).
 *
 * configure() applies the team's Pinpoint setup from the Pedro Pathing Constants file.
 */
public class PinpointLocalizer {

    public final GoBildaPinpointDriver pinpoint;

    // latest state, field frame
    public double x, y, headingRad;          // in, in, rad
    public double vx, vy, omega;             // in/s, in/s, rad/s
    public double ax, ay, alpha;             // in/s^2, in/s^2, rad/s^2 (filtered)

    private double lastVx, lastVy, lastOmega;
    private long lastNanos = 0;

    public PinpointLocalizer(HardwareMap hw) {
        pinpoint = hw.get(GoBildaPinpointDriver.class, PINPOINT);
    }

    /**
     * Pinpoint setup, matching Constants.localizerConfig in the Pedro Pathing project:
     *   name "pinpoint" (AimConfig.PINPOINT), goBILDA 4-bar pods, both encoders FORWARD,
     *   offsets and distances in inches.
     * The pod offsets here (-1.77, -1.44) are the re-measured ones. Pedro's Constants still had
     * the old values (-0.055, -0.030): copy these into Constants so both stay in sync.
     */
    public void configure() {
        pinpoint.setOffsets(-1.77, -1.44, DistanceUnit.INCH);   // x pod offset, y pod offset
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                      GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // Re-calibrate the gyro now. Without this the Pinpoint keeps the calibration it took at
        // power-on, and if the robot was moving or bumped then, the heading creeps even when the
        // robot is still. THE ROBOT MUST BE STILL DURING INIT (about half a second).
        pinpoint.resetPosAndIMU();
        long start = System.nanoTime();
        sleepMs(300);
        while ((System.nanoTime() - start) * 1e-9 < 1.0) {      // wait (max 1 s) until it is READY
            pinpoint.update();
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) break;
            sleepMs(20);
        }
    }

    private static void sleepMs(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Starting pose must be in the SAME field coordinates you use for the goal position. */
    public void setPose(double xIn, double yIn, double headingDeg) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg));
        headingTrimRad = 0;
        wasStill = false;
    }

    /** Pinpoint status, for telemetry (READY is good; anything else = check wiring / init). */
    public String status() {
        return String.valueOf(pinpoint.getDeviceStatus());
    }

    // heading-drift guard (see AimConfig HOLD_HEADING_WHEN_STILL)
    private double headingTrimRad = 0;   // added to the Pinpoint heading
    private boolean wasStill = false;
    private double heldHeadingRad = 0;

    /** Call exactly once per loop, before anything that reads the pose. */
    public void update() {
        pinpoint.update();
        Pose2D p = pinpoint.getPosition();
        x = p.getX(DistanceUnit.INCH);
        y = p.getY(DistanceUnit.INCH);
        double rawHeading = p.getHeading(AngleUnit.RADIANS);
        headingRad = ShotSolver.wrapRad(rawHeading + headingTrimRad);

        double rvx = pinpoint.getVelX(DistanceUnit.INCH);
        double rvy = pinpoint.getVelY(DistanceUnit.INCH);
        omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        if (PINPOINT_VEL_IS_FIELD_FRAME) {
            vx = rvx;
            vy = rvy;
        } else { // rotate robot-frame velocity into the field frame
            double c = Math.cos(headingRad), s = Math.sin(headingRad);
            vx = rvx * c - rvy * s;
            vy = rvx * s + rvy * c;
        }

        // --- heading-drift guard: while clearly still, hold the heading and report no turning
        boolean still = HOLD_HEADING_WHEN_STILL
                && Math.hypot(vx, vy) < STILL_MAX_SPEED_IN_S
                && Math.abs(Math.toDegrees(omega)) < STILL_MAX_TURN_DPS;
        if (still) {
            if (!wasStill) heldHeadingRad = headingRad;
            headingTrimRad = ShotSolver.wrapRad(heldHeadingRad - rawHeading);
            headingRad = heldHeadingRad;
            omega = 0;
        } else if (wasStill && Math.abs(headingTrimRad) > Math.toRadians(0.1)) {
            // moving again: write the held heading back into the Pinpoint so its x / y tracking
            // uses the corrected heading too (it moves the way the robot is really facing)
            setPose(x, y, Math.toDegrees(headingRad));
        }
        wasStill = still;

        long now = System.nanoTime();
        if (lastNanos != 0) {
            double dt = (now - lastNanos) * 1e-9;
            if (dt > 1e-4 && dt < 0.2) {
                double k = ACCEL_FILTER;
                ax    = k * ax    + (1 - k) * (vx - lastVx) / dt;
                ay    = k * ay    + (1 - k) * (vy - lastVy) / dt;
                alpha = k * alpha + (1 - k) * (omega - lastOmega) / dt;
            }
        }
        lastNanos = now;
        lastVx = vx;
        lastVy = vy;
        lastOmega = omega;
    }

    public double speed() {
        return Math.hypot(vx, vy);
    }
}
