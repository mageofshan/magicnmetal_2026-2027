package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * MOTOR TEST: our driver-controlled (TeleOp) program
 *
 * Gamepad 1 (mechanisms)
 *   R1        shooter motor on/off
 *   L1        big shooter motor on/off
 *   R2 (hold) left feeder
 *   L2 (hold) right feeder
 *   Square    (hold) right feeder backwards
 *   A / B     servos straight / turned
 *
 * Gamepad 2 (driving)
 *   Left stick   drive forward/back and slide left/right
 *   Right stick  turn
 *   Circle       arm out 180 degrees / back to rest
 */
@TeleOp(name = "Motor Test ARM", group = "Test")
public class MotorTestArm extends LinearOpMode {

    // Shooter and feeder motors
    private DcMotor motor;
    private DcMotor bigMotor;
    private DcMotor feederLeft;
    private DcMotor feederRight;

    // Drive wheels. DcMotorEx also lets us read how much current each one draws.
    private DcMotorEx frontLeft, frontRight, backLeft, backRight;

    private ServoImplEx servoRight;
    private ServoImplEx servoLeft;
    private ServoImplEx arm;

    // Lets us read the battery voltage
    private VoltageSensor battery;

    // Servo settings (all positions are in degrees, 0 to 300)
    private static final double SERVO_RANGE_DEG = 300;   // goBILDA dual mode servo travel
    private static final double SERVO_STRAIGHT_DEG = 210;  // "about straight"
    // goBILDA servos turn clockwise as the angle increases, so counterclockwise is lower
    private static final double SERVO_CW_DEG = 249;

    // servo_left settings (tune separately from servo_right)
    private static final double SERVO_LEFT_STRAIGHT_DEG = 150;
    private static final double SERVO_LEFT_CCW_DEG = 180;

    // Arm positions in degrees (0 to 300)
    private static final double ARM_REST_DEG = 180;
    private static final double ARM_OUT_DEG = 10;

    // Wheel current limit
    private static final double WHEEL_CURRENT_LIMIT_AMPS = 6.0;  // tune this

    // Converts degrees (0-300) to the 0.0-1.0 value the servo needs
    private double degToPos(double degrees) {
        return degrees / SERVO_RANGE_DEG;
    }

    // Cuts a wheel's power down when it draws more than the limit.
    // Example: drawing 12 A with a 6 A limit gives half power.
    private double limitCurrent(DcMotorEx m, double power) {
        double amps = m.getCurrent(CurrentUnit.AMPS);
        if (amps > WHEEL_CURRENT_LIMIT_AMPS) {
            return power * (WHEEL_CURRENT_LIMIT_AMPS / amps);
        }
        return power;
    }

    // Power for motor and big_motor based on battery voltage (lower battery = more power)
    // This helps keep the shots consistent as the battery drains.
    private double batteryPower() {
        double v = battery.getVoltage();
        if (v > 14.0) {
            return 0.415;
        } else if (v >= 13.55) {
            return 0.43;
        } else if (v >= 13.0) {
            return 0.46;
        } else if (v >= 12.5) {
            return 0.49;
        } else {
            return 0.52;
        }
    }

    @Override
    public void runOpMode() {
        // ================= SETUP (runs when we press INIT) =================

        // ---- Mechanisms (Control Hub) ----
        // Names in quotes must match the Driver Station configuration.
        motor = hardwareMap.get(DcMotor.class, "motor");
        motor.setDirection(DcMotor.Direction.REVERSE);
        bigMotor = hardwareMap.get(DcMotor.class, "big_motor");
        feederLeft = hardwareMap.get(DcMotor.class, "feeder_left");
        feederRight = hardwareMap.get(DcMotor.class, "feeder_right");

        // BRAKE: resist coasting when power is 0.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bigMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feederLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feederRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Run on raw power, without encoder speed control.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bigMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feederLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feederRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // If one feeder spins counterclockwise, flip its direction here.
        feederLeft.setDirection(DcMotor.Direction.FORWARD);
        feederRight.setDirection(DcMotor.Direction.FORWARD);

        // If big_motor spins counterclockwise, change this to REVERSE.
        bigMotor.setDirection(DcMotor.Direction.FORWARD);

        // ---- Drivetrain (Expansion Hub) ----
        frontLeft = hardwareMap.get(DcMotorEx.class, "front_left");
        frontRight = hardwareMap.get(DcMotorEx.class, "front_right");
        backLeft = hardwareMap.get(DcMotorEx.class, "back_left");
        backRight = hardwareMap.get(DcMotorEx.class, "back_right");

        // If the robot drives wrong, flip these.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ---- Servo ----
        // Both servos start in the straight position.
        servoRight = hardwareMap.get(ServoImplEx.class, "servo_right");
        servoRight.setPwmRange(new PwmRange(500, 2500));  // full 300 degrees
        servoRight.setPosition(degToPos(SERVO_STRAIGHT_DEG));

        servoLeft = hardwareMap.get(ServoImplEx.class, "servo_left");
        servoLeft.setPwmRange(new PwmRange(500, 2500));  // full 300 degrees
        servoLeft.setPosition(degToPos(SERVO_LEFT_STRAIGHT_DEG));

        // The arm starts at rest.
        arm = hardwareMap.get(ServoImplEx.class, "arm");
        arm.setPwmRange(new PwmRange(500, 2500));  // full 300 degrees
        arm.setPosition(degToPos(ARM_REST_DEG));

        // ---- Battery ----
        battery = hardwareMap.voltageSensor.iterator().next();

        // Remember whether each shooter motor is on, and whether its
        // button was already pressed on the previous loop.
        boolean motorOn = false;
        boolean bigMotorOn = false;
        boolean lastR1 = false;
        boolean lastL1 = false;

        // Same idea for the arm and the Circle button on gamepad 2
        boolean armOut = false;
        boolean lastCircle = false;

        telemetry.addData("Status", "Initialized");
        telemetry.addData("arm (pad2circle, toggle", armOut ? "OUT" : "REST");
        telemetry.addData("pad 2 circle pressed", gamepad2.circle);
        telemetry.update();

        waitForStart();

        // This loop repeats many times a second until we press STOP.
        while (opModeIsActive()) {
            // ================= GAMEPAD 1: MECHANISMS =================

            // M1 presses L1 and R2 together, so ignore that combo
            boolean m1Glitch = gamepad1.left_bumper && gamepad1.right_trigger > 0.5;

            // Motor: toggle on each press of R1
            // (only when it was NOT pressed last loop, so holding it flips once)
            if (gamepad1.right_bumper && !lastR1) {
                motorOn = !motorOn;
            }
            lastR1 = gamepad1.right_bumper;

            // Big motor: toggle on each press of L1 (ignored during M1)
            if (gamepad1.left_bumper && !lastL1 && !m1Glitch) {
                bigMotorOn = !bigMotorOn;
            }
            lastL1 = gamepad1.left_bumper;

            // Feeders: run only while held (feeder_left ignored during M1)
            boolean leftFeederOn = gamepad1.right_trigger > 0.5 && !m1Glitch;   // R2
            boolean rightFeederOn = gamepad1.left_trigger > 0.5;                // L2
            boolean rightFeederBack = gamepad1.square;

            double shooterPower = batteryPower();
            motor.setPower(motorOn ? shooterPower : 0);
            bigMotor.setPower(bigMotorOn ? shooterPower : 0);
            feederLeft.setPower(leftFeederOn ? 1.0 : 0);

            // One setPower for feeder_right; Square (reverse) takes priority
            if (rightFeederBack) {
                feederRight.setPower(-1.0);
            } else if (rightFeederOn) {
                feederRight.setPower(1.0);
            } else {
                feederRight.setPower(0);
            }

            // Servo: A = straight, B = turn
            // (on a PlayStation controller, A is Cross and B is Circle)
            if (gamepad1.a) {
                servoRight.setPosition(degToPos(SERVO_STRAIGHT_DEG));
                servoLeft.setPosition(degToPos(SERVO_LEFT_STRAIGHT_DEG));
            } else if (gamepad1.b) {
                servoRight.setPosition(degToPos(SERVO_CW_DEG));
                servoLeft.setPosition(degToPos(SERVO_LEFT_CCW_DEG));
            }

            // ================= GAMEPAD 2: DRIVE =================

            // Arm: each press of Circle switches between rest and 180 degrees
            // (ignored while Options/Start is held, so pairing the gamepad doesn't move it)
            if (gamepad2.xWasPressed()) {
                armOut = !armOut;
                arm.setPosition(degToPos(armOut ? ARM_OUT_DEG : ARM_REST_DEG));
            }

            // The stick's y value is negative when pushed up, so we flip it.
            double drive = -gamepad2.left_stick_y;  // forward/back
            double strafe = -gamepad2.left_stick_x;  // left/right (+ is left)
            double turn = gamepad2.right_stick_x * 0.7;   // rotate (half speed)

            // Mecanum mixing: combine the three motions for each wheel.
            double fl = drive + strafe + turn;
            double fr = drive - strafe - turn;
            double bl = drive - strafe + turn;
            double br = drive + strafe - turn;

            // Keep all powers within -1 to 1 without changing the ratios
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))));

            frontLeft.setPower(limitCurrent(frontLeft, fl / max));
            frontRight.setPower(limitCurrent(frontRight, fr / max));
            backLeft.setPower(limitCurrent(backLeft, bl / max));
            backRight.setPower(limitCurrent(backRight, br / max));

            // ================= TELEMETRY =================
            // Telemetry is the live information shown on the Driver Station.
            // addData("label", value) adds one line, and update() at the
            // end sends all the lines to the screen. It's useful for checking
            // what the code thinks is happening when something seems wrong.

            // ---- Are the mechanisms on? ----
            // These show what the CODE is telling each motor to do. They
            // don't prove the motor is actually spinning.
            telemetry.addData("Motor (R1, toggle)", motorOn ? "ON" : "OFF");
            telemetry.addData("Big Motor (L1, toggle)", bigMotorOn ? "ON" : "OFF");
            telemetry.addData("Feeder Left (R2, hold)", leftFeederOn ? "ON" : "OFF");
            // If Square is also held, this can say ON while the feeder
            // is really running backwards.
            telemetry.addData("Feeder Right (L2, hold)", rightFeederOn ? "ON" : "OFF");
            telemetry.addData("Feeder Right Back (Square, hold)", rightFeederBack ? "ON" : "OFF");
            // true = L1 and R2 are pressed together, so both are being ignored
            telemetry.addData("M1 ignored", m1Glitch);
            telemetry.addData("Arm (pad 2 Circle, toggle)", armOut ? "OUT" : "REST");

            // ---- Battery and shooter power ----
            telemetry.addData("Battery V", battery.getVoltage());
            // The power the shooters get when on (shown even when they're off)
            telemetry.addData("Motor Power", shooterPower);

            // ---- Servo positions ----
            // This is the angle we asked for, not a measurement of the servo.
            telemetry.addData("Servo Right (deg)", servoRight.getPosition() * SERVO_RANGE_DEG);
            telemetry.addData("Servo Left (deg)", servoLeft.getPosition() * SERVO_RANGE_DEG);
            telemetry.addData("Arm (deg)", arm.getPosition() * SERVO_RANGE_DEG);

            // ---- Wheel current ----
            // How hard each wheel is working. Above 6 A we cut its power.
            // One wheel much higher than the rest may mean it's binding.
            telemetry.addData("FL amps", frontLeft.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("FR amps", frontRight.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("BL amps", backLeft.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("BR amps", backRight.getCurrent(CurrentUnit.AMPS));

            // ---- Joystick inputs (-1 to 1; turn is -0.5 to 0.5) ----
            telemetry.addData("Drive", drive);    // + forward, - backward
            telemetry.addData("Strafe", strafe);  // + left, - right
            telemetry.addData("Turn", turn);      // + clockwise, - counterclockwise

            // Send everything above to the screen.
            telemetry.update();
        }

        // ================= STOP =================
        // Turn every motor off when the program ends.
        motor.setPower(0);
        bigMotor.setPower(0);
        feederLeft.setPower(0);
        feederRight.setPower(0);
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}

