package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.List;

/**
 * Test TeleOp for shoot-on-the-move.
 *
 * INIT:  B = red goal (default), X = blue goal.
 * Drive: left stick = move, right stick x = turn (robot-centric: "forward" is the robot's front).
 * Right trigger: transfer intakes (runs forward, power follows the trigger). While it is pressed
 *        past halfway, the gate opens ONLY while readyToFire() is true, so balls go out as fast
 *        as the flywheel recovers, each one fired when it is predicted to go in.
 * Left trigger: transfer runs in reverse (gate stays closed).
 * Left bumper: auto-aim off (turret holds, flywheel off), e.g. while intaking.
 * Back: re-zero heading if the Pinpoint has drifted (robot must face the field +x direction).
 * Y (match mode, TESTING = false): switch between our alliance's goal 1 and goal 2 (Goals.java).
 * B: odometry reset: park the robot on the reset spot, press B -> x, y = (54.5, 12.2), heading kept.
 * Left stick button: turret re-zero: HOLD it (turret goes limp), turn the turret by hand to face
 *        the robot's front, RELEASE -> that is turret angle 0.
 * On INIT the hood servo goes to position 0 so it can be re-zeroed.
 *
 * Calibration (see AimCalibration), ONLY when TESTING = true: stand still at a spot and shoot.
 *   Dpad up / down     flywheel speed +/- 1 %   (short -> up, long -> down)
 *   Dpad left / right  turret aim left / right 0.5 deg
 *   Right bumper       hold with the right trigger to fire even when not READY (testing only)
 *   Y                  SAVE this spot: the trims become part of the auto aim at this distance,
 *                      written to /sdcard/FIRST/aim_calibration_v2.csv and loaded every run
 *                      (also when TESTING = false: the match TeleOp USES the saved points)
 *   A                  reset the live trims to 0 (nothing saved)
 *   X                  delete the saved point nearest this distance
 *
 * Replace the drive and feeder sections with your team's own code if you already have it.
 */
@TeleOp(name = "Auto Aim TeleOp", group = "aim")
public class AutoAimTeleOp extends LinearOpMode {

    /**
     * true  = testing mode: dpad speed / turret trims, Y save, A reset, X delete, RB force fire,
     *         and the calibration telemetry.
     * false = match mode: those buttons do nothing (no accidental saves or forced shots). The saved
     *         calibration is still used. >>> SET false BEFORE A MATCH <<<
     */
    public static boolean TESTING = true;

    // Goal positions: see Goals.java (red/blue, goal 1 / goal 2).
    // Where the robot starts, same coordinates. Heading 0 = robot facing the field +x direction.
    // (7.0875, 8.75) = robot in the corner with its 17.5 in length along y, so it faces +y (90 deg).
    public static double START_X = 7.0875, START_Y = 8.75, START_HEADING_DEG = 90;
    // B during the match: the robot is on this spot facing +y -> odometry x, y AND heading reset.
    public static double RESET_X = 54.5, RESET_Y = 12.2, RESET_HEADING_DEG = 90;
    /** Left stick button must be held at least this long (s) to re-zero the turret (no accidental clicks). */
    public static double TURRET_ZERO_HOLD_S = 0.3;

    private DcMotor fl, fr, bl, br;
    private Feeder feeder;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        AutoAim aim = new AutoAim(hardwareMap);
        aim.loc.configure();
        aim.loc.setPose(START_X, START_Y, START_HEADING_DEG);
        feeder = new Feeder(hardwareMap);

        // ---- drive (replace with yours)
        // Names and directions match Constants.drivetrainConfig (pedro/Constants.java).
        fl = hardwareMap.get(DcMotor.class, "LF");
        fr = hardwareMap.get(DcMotor.class, "RF");
        bl = hardwareMap.get(DcMotor.class, "LB");
        br = hardwareMap.get(DcMotor.class, "RB");
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{fl, fr, bl, br})
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        String calMsg = AimCalibration.load();
        ShotModel.speedTrim = 1.0;

        boolean red = true;
        while (opModeInInit()) {
            telemetry.addData("Calibration", calMsg);
            telemetry.addData("Mode", TESTING ? "TESTING (calibration buttons ON)" : "match");
            if (gamepad1.x) red = false;
            if (gamepad1.b) red = true;
            telemetry.addData("Alliance", red ? "RED  (X = blue)" : "BLUE  (B = red)");
            telemetry.addData("Starts aiming at", Goals.name(red, 1));
            telemetry.addData("Turret", "line it up on the zero mark before starting");
            telemetry.update();
        }
        int goalNumber = 1;
        aim.setGoal(red, goalNumber);

        long last = System.nanoTime();
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastY = false, lastA = false, lastX = false, lastB = false, lastRStick = false;
        long turretZeroStart = 0;
        int turretHoldTicks = 0;
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // ---- calibration trims (edge-triggered, one step per press), TESTING mode only
            if (TESTING) {
                if (gamepad1.dpad_up && !lastUp)       ShotModel.speedTrim += AimConfig.TRIM_SPEED_STEP;
                if (gamepad1.dpad_down && !lastDown)   ShotModel.speedTrim -= AimConfig.TRIM_SPEED_STEP;
                if (gamepad1.dpad_left && !lastLeft)   aim.turretTrimDeg += AimConfig.TRIM_TURRET_STEP_DEG;
                if (gamepad1.dpad_right && !lastRight) aim.turretTrimDeg -= AimConfig.TRIM_TURRET_STEP_DEG;
                ShotModel.speedTrim = ShotModel.clamp(ShotModel.speedTrim, 0.7, 1.3);
                if (gamepad1.a && !lastA) { ShotModel.speedTrim = 1.0; aim.turretTrimDeg = 0; calMsg = "trims reset"; }
                if (gamepad1.y && !lastY) calMsg = aim.saveCalibrationPoint();
                if (gamepad1.x && !lastX) calMsg = aim.deleteCalibrationPoint();
                // Y saves here, so the goal switch is on the right stick button in testing mode
                if (gamepad1.right_stick_button && !lastRStick) {
                    goalNumber = goalNumber == 1 ? 2 : 1;
                    aim.setGoal(red, goalNumber);
                    calMsg = "now aiming at " + Goals.name(red, goalNumber);
                }
            } else {
                // ---- match mode: Y switches between our alliance's two goals
                if (gamepad1.y && !lastY) {
                    goalNumber = goalNumber == 1 ? 2 : 1;
                    aim.setGoal(red, goalNumber);
                    calMsg = "now aiming at " + Goals.name(red, goalNumber);
                }
            }
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;
            lastY = gamepad1.y; lastA = gamepad1.a; lastX = gamepad1.x;
            lastRStick = gamepad1.right_stick_button;

            aim.setEnabled(!gamepad1.left_bumper);
            aim.update();

            if (gamepad1.back) aim.loc.setPose(aim.loc.x, aim.loc.y, 0);

            // ---- B: robot is on the reset spot facing +y -> odometry = (RESET_X, RESET_Y, 90°)
            if (gamepad1.b && !lastB) {
                aim.loc.setPose(RESET_X, RESET_Y, RESET_HEADING_DEG);
                calMsg = String.format("odometry reset to (%.1f, %.1f, %.0f°)", RESET_X, RESET_Y, RESET_HEADING_DEG);
            }
            lastB = gamepad1.b;

            // ---- Left stick button: HOLD = turret motor off so it can be turned by hand; line it up
            //      facing the robot's front, then RELEASE = that is turret angle 0.
            if (gamepad1.left_stick_button) {
                if (turretZeroStart == 0) {
                    turretZeroStart = System.nanoTime();
                    turretHoldTicks = aim.turret.ticks();
                }
                aim.turret.goLimp();                       // overrides the power aim.update() just set
                // Measuring ticks per degree: start the hold facing FRONT, turn exactly 180° by hand
                // to face the BACK and read this, then turn back to the front and release.
                int turned = aim.turret.ticks() - turretHoldTicks;
                telemetry.addData("TURRET MEASURE", "%d ticks turned = %.1f° by the code's math (%.3f ticks/°)",
                        turned, turned / Turret.ticksPerDeg(), Turret.ticksPerDeg());
                telemetry.addData("  if you turned exactly 180°", "TURRET_TICKS_PER_MOTOR_REV should be %.1f",
                        Math.abs(turned) * 2.0 / AimConfig.TURRET_GEAR_RATIO);
            } else if (turretZeroStart != 0) {
                if ((System.nanoTime() - turretZeroStart) * 1e-9 >= TURRET_ZERO_HOLD_S) {
                    aim.turret.zeroHere(0);
                    calMsg = "turret zeroed: facing front";
                }
                aim.turret.holdAgain();
                turretZeroStart = 0;
            }

            // ---- robot-centric mecanum (same math as "2827 Test Robot"). It does not use the
            //      Pinpoint heading, so the sticks drive the robot even if odometry is wrong.
            double axial = -gamepad1.left_stick_y, lateral = gamepad1.left_stick_x, yaw = gamepad1.right_stick_x;
            double flP = axial + lateral + yaw;
            double frP = axial - lateral - yaw;
            double blP = axial - lateral + yaw;
            double brP = axial + lateral - yaw;
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(flP), Math.abs(frP)),
                                                Math.max(Math.abs(blP), Math.abs(brP))));
            fl.setPower(flP / max);
            fr.setPower(frP / max);
            bl.setPower(blP / max);
            br.setPower(brP / max);

            // ---- transfer: right trigger intakes (forward), left trigger reverses.
            //      The gate opens only while the right trigger is held past halfway AND the shot
            //      is predicted good.
            double transferPower = AimConfig.TRANSFER_POWER
                    * (gamepad1.right_trigger - gamepad1.left_trigger);
            boolean wantShoot = gamepad1.right_trigger > 0.5 && gamepad1.left_trigger < 0.1;
            // Outside the scoring zone the gate stays CLOSED and BackTransfer stays on HOLD.
            // Right bumper overrides READY / the zone for calibration test shots.
            boolean forceFire = TESTING && gamepad1.right_bumper && !gamepad1.left_bumper;
            feeder.set(transferPower, wantShoot && (forceFire || (aim.inZone() && aim.readyToFire())));

            long now = System.nanoTime();
            if (TESTING) {
                telemetry.addData("MODE", "TESTING (set AutoAimTeleOp.TESTING = false for matches)");
                telemetry.addData("CALIBRATE", "dist %.0f in | speed trim %+.0f%% | turret trim %+.1f° (total %+.1f°)",
                        aim.calibrationDistance(), (ShotModel.speedTrim - 1) * 100,
                        aim.turretTrimDeg, aim.turretOffsetDeg());
                telemetry.addData("  keys", "dpad up/dn speed, left/rt turret, Y save, A reset, X delete, RB force fire, R-stick switch goal | B odo reset, hold L-stick turret zero");
                telemetry.addData("  SPEED_BIAS_TABLE", AimCalibration.asJava(AimConfig.SPEED_BIAS_TABLE));
                telemetry.addData("  TURRET_TRIM_TABLE", AimCalibration.asJava(AimConfig.TURRET_TRIM_TABLE));
            } else {
                telemetry.addData("MODE", "match (Y switch goal, B odo reset, hold L-stick turret zero)");
            }
            telemetry.addData("  last", calMsg);
            telemetry.addData("GOAL", Goals.name(red, goalNumber) + (TESTING ? "  (R-stick = switch)" : "  (Y = switch)"));
            telemetry.addData("gamepad1 sticks LX / LY / RX", "%.2f / %.2f / %.2f",
                    gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
            telemetry.addData("drive power fl/fr/bl/br", "%.2f / %.2f / %.2f / %.2f",
                    flP / max, frP / max, blP / max, brP / max);
            telemetry.addData("transfer power", "%.2f", transferPower);
            telemetry.addData("loop", "%.1f ms", (now - last) * 1e-6);
            last = now;
            aim.addTelemetry(telemetry);
            telemetry.update();
        }
        aim.stop();
        feeder.stop();
    }
}
