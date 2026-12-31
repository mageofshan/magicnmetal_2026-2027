package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

/*
 * AUTON FAR: what the robot does on its own
 *
 *   1. Drive forward and turn around
 *   2. Shoot
 *   3. Move away, run the left feeder to collect more, and come back
 *   4. Shoot again
 *   5. Drive to the parking spot
 *
 * All driving is TIME-BASED: we run the wheels at a set power for a set number
 * of milliseconds (1000 ms = 1 second). We don't measure distance, so battery
 * level and floor grip can change where the robot ends up.
 *
 * WARNING: the timed steps add up to about 31.7 seconds, which is longer than the
 * 30-second autonomous period, so parking would get cut off.
 */
@Autonomous(name = "Auton Far", group = "Test")
public class AutonFar extends LinearOpMode {

    // Naming pattern: _POWER is motor power (0 to 1.0), _MS is time.

    // ----- Power settings -----
    private static final double DRIVE_POWER = 0.5;          // forward
    private static final double STRAFE_POWER = 0.5;         // sideways
    private static final double TURN_POWER = 0.5;           // turning
    private static final double STRAFE_CORRECTION_POWER = 0.0175; // keeps park slide straight
    private static final double PICKUP_CORRECTION_POWER = 0.015;  // keeps pickup slides straight
    private static final double SHOOTER_POWER = 0.5;
    private static final double BIG_SHOOTER_POWER = 0.5;
    private static final double FEEDER_POWER = 1.0;

    // ----- Step 1 times: drive forward and turn around -----
    private static final long APPROACH_FORWARD_MS = 3100;
    private static final long TURN_AROUND_MS = 2800;        // estimate for 180 degrees: tune on the robot

    // ----- Steps 2 and 4 times: shoot -----
    private static final long SPIN_UP_MS = 3000;            // shooter gets up to speed
    private static final long FEED_MS = 5000;               // both feeders run

    // ----- Step 3 times: collect more -----
    private static final long PICKUP_RIGHT_MS = 2000;
    private static final long PICKUP_BACK_MS = 400;
    private static final long PICKUP_WAIT_MS = 1000;        // left feeder keeps running
    private static final long PICKUP_FORWARD_MS = 300;
    private static final long PICKUP_LEFT_MS = 2000;

    // ----- Step 5 times: park -----
    private static final long PARK_RIGHT_1_MS = 1350;
    private static final long PARK_FORWARD_MS = 2500;
    private static final long PARK_RIGHT_2_MS = 200;

    // ----- Motors -----
    private DcMotor shooter, bigShooter;
    private DcMotor feederLeft, feederRight;
    private DcMotor frontLeft, frontRight, backLeft, backRight;

    @Override
    public void runOpMode() {
        // ----- Setup: runs when we press INIT -----
        // Names in quotes must match the Driver Station configuration.
        shooter = hardwareMap.get(DcMotor.class, "motor");
        bigShooter = hardwareMap.get(DcMotor.class, "big_motor");
        feederLeft = hardwareMap.get(DcMotor.class, "feeder_left");
        feederRight = hardwareMap.get(DcMotor.class, "feeder_right");
        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        shooter.setDirection(DcMotor.Direction.REVERSE);
        bigShooter.setDirection(DcMotor.Direction.FORWARD);
        feederLeft.setDirection(DcMotor.Direction.FORWARD);
        feederRight.setDirection(DcMotor.Direction.FORWARD);

        // Left wheels are mirrored, so they're reversed.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        DcMotor[] allMotors = {
                shooter, bigShooter, feederLeft, feederRight,
                frontLeft, frontRight, backLeft, backRight
        };

        for (DcMotor m : allMotors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        // ----- Step 1: drive forward and turn around -----
        // move(forward, sideways, turn, time)
        //   forward:  + is forward, - is backward
        //   sideways: + is right, - is left
        //   turn:     + is clockwise, - is counterclockwise
        telemetry.addData("Step", "Driving to shooting spot");
        telemetry.update();
        move(DRIVE_POWER, 0, 0, APPROACH_FORWARD_MS);
        move(0, 0, TURN_POWER, TURN_AROUND_MS);   // turn around

        // ----- Step 2: shoot -----
        if (opModeIsActive()) {
            telemetry.addData("Step", "Shooting");
            telemetry.update();
            launch();
        }

        // ----- Step 3: collect more -----
        // Only the left feeder runs here, while backing up and waiting.
        if (opModeIsActive()) {
            telemetry.addData("Step", "Collecting");
            telemetry.update();

            move(0, STRAFE_POWER, -PICKUP_CORRECTION_POWER, PICKUP_RIGHT_MS);

            feederLeft.setPower(FEEDER_POWER);
            move(-DRIVE_POWER, 0, 0, PICKUP_BACK_MS);
            waitMs(PICKUP_WAIT_MS);
            feederLeft.setPower(0);

            move(DRIVE_POWER, 0, 0, PICKUP_FORWARD_MS);
            move(0, -STRAFE_POWER, PICKUP_CORRECTION_POWER, PICKUP_LEFT_MS);
        }

        // ----- Step 4: shoot again -----
        if (opModeIsActive()) {
            telemetry.addData("Step", "Shooting");
            telemetry.update();
            launch();
        }

        // ----- Step 5: park -----
        if (opModeIsActive()) {
            telemetry.addData("Step", "Parking");
            telemetry.update();

            move(0, STRAFE_POWER, -STRAFE_CORRECTION_POWER, PARK_RIGHT_1_MS);
            move(DRIVE_POWER, 0, 0, PARK_FORWARD_MS);
            move(0, STRAFE_POWER, 0, PARK_RIGHT_2_MS);
        }

        stopEverything();
        telemetry.addData("Step", "Done");
        telemetry.update();
    }

    private void launch() {
        shooter.setPower(SHOOTER_POWER);
        bigShooter.setPower(BIG_SHOOTER_POWER);
        waitMs(SPIN_UP_MS);

        if (opModeIsActive()) {
            feederLeft.setPower(FEEDER_POWER);
            feederRight.setPower(FEEDER_POWER);
            waitMs(FEED_MS);
        }

        shooter.setPower(0);
        bigShooter.setPower(0);
        feederLeft.setPower(0);
        feederRight.setPower(0);
    }

    // Drives for a set time, then stops the wheels.
    private void move(double forward, double sideways, double turn, long ms) {
        if (ms <= 0 || !opModeIsActive()) return;

        // Mecanum mixing: combine the three motions for each wheel.
        double fl = forward + sideways + turn;
        double fr = forward - sideways - turn;
        double bl = forward - sideways + turn;
        double br = forward + sideways - turn;

        // Scale down if any wheel would go over 1.0.
        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))));

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);

        waitMs(ms);

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    // Waits for the given time, but quits early if STOP is pressed.
    private void waitMs(long ms) {
        long end = System.currentTimeMillis() + ms;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            idle();
        }
    }

    // Sets all 8 motors to zero power.
    private void stopEverything() {
        shooter.setPower(0);
        bigShooter.setPower(0);
        feederLeft.setPower(0);
        feederRight.setPower(0);
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}