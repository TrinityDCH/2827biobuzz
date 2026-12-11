package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.AutoAimRunner;

@TeleOp(name="Test1", group="Linear OpMode")
public class teleop extends LinearOpMode {

    // Declare OpMode members
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor transfer = null;
    private Servo LeftArm;
    private Servo RightArm;

    // Toggle state variables (true = ON, false = OFF)
    private boolean transferOn = false;
    private boolean armToggle = false;

    // Previous button state variables (for edge detection)
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean shootNow = true;
    boolean lastXState = true;
    boolean lastYState = true;
    private final Pose resetPose = new Pose(54.5, 12.2, Math.toRadians(90));
    private Follower follower;
    private boolean goal;

    @Override
    public void runOpMode() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "LF");
        backLeftDrive = hardwareMap.get(DcMotor.class, "LB");
        frontRightDrive = hardwareMap.get(DcMotor.class, "RF");
        backRightDrive = hardwareMap.get(DcMotor.class, "RB");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        LeftArm = hardwareMap.get(Servo.class, "LeftArm");
        RightArm = hardwareMap.get(Servo.class, "RightArm");

        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        AutoAimRunner.init(hardwareMap, true, 7.0875, 8.75, 90);  // red, start pose — during INIT

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            // --- Mecanum Drive Logic ---
            double max;
            double axial   = -gamepad1.left_stick_y;
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            double raw = gamepad1.right_trigger - gamepad1.left_trigger;
            double transferPower = 0.0;

            if (Math.abs(raw) > 0.08) {
                transferPower = Math.copySign(raw * raw, raw);
            }

            transfer.setPower(transferPower);

            telemetry.update();

            // --- Button Toggle Logic ---
            // Button X -> Shooter
            boolean currentXState = gamepad1.x;

            AutoAimRunner.update(shootNow);
            if (currentXState && !lastXState) {
                shootNow = !shootNow;
            }
            lastXState = currentXState;

            boolean currentYState = gamepad1.y;
            if (currentYState && !lastYState) {
                goal = !goal;
            }
            lastYState = currentYState;




            // Button A -> Transfer
            boolean currentA = gamepad1.a;
            if (currentA && !prevA) {
                transferOn = !transferOn;
            }
            prevA = currentA;
            transfer.setPower(transferOn ? 1.0 : 0.0);

            // Button B -> Arm position toggle
            boolean currentB = gamepad1.b;
            if (currentB && !prevB) {
                armToggle = !armToggle;
            }
            prevB = currentB;

            Arm.armPosition(armToggle, LeftArm, RightArm);

            if(gamepad1.yWasPressed())
            {
                follower.setPose(resetPose);
            }

            // --- Telemetry ---
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front Left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back Left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Toggles", "AutoAim: %b | Transfer: %b | Arm: %b | Goal: %b", shootNow, transferOn, armToggle, goal);
            telemetry.addData("Arm Servos", "L: %.2f | R: %.2f");
            telemetry.addData("Transfer Power", "%.2f", transferPower);
            telemetry.addData("X:", follower.pose().x());
            telemetry.addData("Y:", follower.pose().y());
            telemetry.addData("Heading:", follower.pose().heading());
            telemetry.update();
        }
    }
}