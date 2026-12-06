package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "driveLaunchParkCodeRed", group = "Auto")
public class driveLaunchParkCodeRed extends LinearOpMode {

    // ---- Tune these to your robot ----
    static final double COUNTS_PER_MOTOR_REV  = 537.7;        // goBILDA 5203 312 RPM. REV HD 20:1 = 560, Core Hex = 288
    static final double DRIVE_GEAR_REDUCTION  = 1.0;          // >1 if geared down after the motor
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;  // 96 mm goBILDA mecanum = 3.78 in
    static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI);
    static final double STRAFE_CORRECTION = 1.1;  // mecanum wheels slip sideways; raise if strafes come up short

    static final double DRIVE_SPEED    = 0.5;
    // ---- Turning (no IMU) ----
    // Encoder turns by default: each wheel drives an exact count, so the angle doesn't change with the battery.
    static final boolean USE_TIMED_TURNS  = false;
    static final double  TURN_SPEED       = 0.4;
    static final double  TURN_DIAMETER_IN = 24.0;  // ENCODER: was 20 (turned 150 of 180); if a 180 turn goes X degrees, multiply this by 180 / X
    // TIMED fallback, fitted to your tests at 0.4 power (1.5 s turned 90, 3.0 s turned 240):
    static final double  TURN_STARTUP_S   = 0.6;   // time before the robot is turning at full speed
    static final double  TURN_DEG_PER_SEC = 100;   // turn rate once it's going

    static final double LAUNCHER_POWER   = 0.61;
    static final double LAUNCHER_SECONDS = 8.0;
    static final double FEED_START_DELAY = 3.0;   // seconds after launcher starts
    static final double FEEDER_POWER     = -1.0;  // reversed; flip back to 1.0 if it feeds the wrong way
    static final double INTAKE_POWER     = 1.0;   // flip to -1.0 if it pushes balls out
    static final double INTAKE_REVERSE_EVERY = 2.0;  // while shooting: every 2 s of feeding...
    static final double INTAKE_REVERSE_FOR   = 0.5;  // ...run the intake backward for 0.5 s (unjams balls)

    private DcMotor leftFront, rightFront, leftBack, rightBack, launcherMotor, intakeMotor;
    private CRServo feederServo;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private String lastTurn = "none yet";   // shown on the Driver Station to help tune turns

    @Override
    public void runOpMode() {
        // Names must match the Robot Configuration on the Driver Station
        leftFront     = hardwareMap.get(DcMotor.class, "front_left_motor");
        rightFront    = hardwareMap.get(DcMotor.class, "front_right_motor");
        leftBack      = hardwareMap.get(DcMotor.class, "back_left_motor");
        rightBack     = hardwareMap.get(DcMotor.class, "back_right_motor");
        launcherMotor = hardwareMap.get(DcMotor.class, "launcherMotor");
        intakeMotor   = hardwareMap.get(DcMotor.class, "intakeMotor");
        feederServo   = hardwareMap.get(CRServo.class, "feederServo");

        // Flip these if the robot drives the wrong way or spins in place
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : driveMotors()) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feederServo.setPower(0);

        telemetry.addData("Status", "Ready");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        // ===== STEP 1: Spin launcher for 8 seconds, robot stays in place =====
        //   0 s : launcher on
        //   3 s : feeder + intake on
        //         intake runs backward for 0.5 s every 2 s (at 5 s and 7 s)
        //   8 s : all three off
        launcherMotor.setPower(LAUNCHER_POWER);
        stepTimer.reset();
        boolean feeding = false, reversing = false;
        while (opModeIsActive() && stepTimer.seconds() < LAUNCHER_SECONDS) {
            double now = stepTimer.seconds();
            if (!feeding && now >= FEED_START_DELAY) {
                feederServo.setPower(FEEDER_POWER);
                feeding = true;
            }
            if (feeding) {
                double fed = now - FEED_START_DELAY;
                reversing = fed >= INTAKE_REVERSE_EVERY && (fed % INTAKE_REVERSE_EVERY) < INTAKE_REVERSE_FOR;
                intakeMotor.setPower(reversing ? -INTAKE_POWER : INTAKE_POWER);
            }
            telemetry.addData("Step", !feeding ? "1 - Launcher spinning up"
                    : reversing ? "1 - Launching + intake reversing" : "1 - Launching + feeding");
            telemetry.addData("Launcher time", "%.1f / %.1f s", stepTimer.seconds(), LAUNCHER_SECONDS);
            telemetry.update();
        }
        launcherMotor.setPower(0);
        feederServo.setPower(0);
        intakeMotor.setPower(0);

        // Turns + straight drives only (no strafes, no IMU). Turns use encoders; set USE_TIMED_TURNS for timed.
        // ===== STEP 2: Back away from the red wall 6 inches (room to turn) =====
        step("2 - Backward 6 in");
        drive(-6);

        // ===== STEP 3: Turn right 95 degrees (now facing the far wall; 5 extra degrees right) =====
        step("3 - Turn right 95");
        turnRight(95);

        // ===== STEP 4: Drive forward 32 inches (toward the far wall) =====
        step("4 - Forward 32 in");
        drive(32);

        // ===== STEP 5: Turn right 90 degrees (now facing the blue wall) =====
        step("5 - Turn right 90");
        turnRight(90);

        // ===== STEP 6: Drive forward 90 inches (toward the blue side) =====
        step("6 - Forward 90 in");
        drive(90);

        // ===== STEP 7: Drive forward 4 inches =====
        step("7 - Forward 4 in");
        drive(4);

        // ===== STEP 8: Turn left 90 degrees (now facing the far wall) =====
        step("8 - Turn left 90");
        turnLeft(90);

        // ===== STEP 9: Drive forward 12 inches (into the loading zone) =====
        step("9 - Forward 12 in");
        drive(12);

        // ===== STEP 10: Stop everything =====
        launcherMotor.setPower(0);
        intakeMotor.setPower(0);
        feederServo.setPower(0);
        stopDrive();
        step("10 - Done");
    }

    // ---------- Movement helpers ----------

    /** Positive inches = forward, negative = backward. */
    private void drive(double inches) {
        int t = (int) Math.round(inches * COUNTS_PER_INCH);
        runToPosition(t, t, t, t, Math.abs(inches), DRIVE_SPEED);
    }

    private void strafeLeft(double inches) {
        int t = (int) Math.round(inches * COUNTS_PER_INCH * STRAFE_CORRECTION);
        // Mecanum strafe left: FL back, FR forward, BL forward, BR back
        runToPosition(-t, t, t, -t, Math.abs(inches), DRIVE_SPEED);
    }

    private void strafeRight(double inches) {
        int t = (int) Math.round(inches * COUNTS_PER_INCH * STRAFE_CORRECTION);
        // Mecanum strafe right: FL forward, FR back, BL back, BR forward
        runToPosition(t, -t, -t, t, Math.abs(inches), DRIVE_SPEED);
    }

    private void runToPosition(int fl, int fr, int bl, int br, double inches, double speed) {
        leftFront.setTargetPosition(leftFront.getCurrentPosition() + fl);
        rightFront.setTargetPosition(rightFront.getCurrentPosition() + fr);
        leftBack.setTargetPosition(leftBack.getCurrentPosition() + bl);
        rightBack.setTargetPosition(rightBack.getCurrentPosition() + br);

        for (DcMotor m : driveMotors()) m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        for (DcMotor m : driveMotors()) m.setPower(speed);

        double timeoutS = 2.0 + inches / 10.0;  // scales with distance
        stepTimer.reset();
        // Keep going until every wheel reaches its target (or time runs out).
        // Stopping when the first wheel arrives cut turns short.
        while (opModeIsActive() && stepTimer.seconds() < timeoutS
                && (leftFront.isBusy() || rightFront.isBusy()
                    || leftBack.isBusy() || rightBack.isBusy())) {
            telemetry.addData("LF / RF", "%d / %d", leftFront.getCurrentPosition(), rightFront.getCurrentPosition());
            telemetry.addData("LB / RB", "%d / %d", leftBack.getCurrentPosition(), rightBack.getCurrentPosition());
            telemetry.update();
        }

        stopDrive();
        for (DcMotor m : driveMotors()) m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Turn in place. Positive = left (counter-clockwise). Uses encoders unless USE_TIMED_TURNS is true. */
    private void turnBy(double degrees) {
        if (!USE_TIMED_TURNS) {
            // Each wheel travels an arc of the turning circle: (degrees / 360) x pi x diameter
            double arc = Math.abs(degrees) / 360.0 * Math.PI * TURN_DIAMETER_IN;
            int t = (int) Math.round(arc * COUNTS_PER_INCH);
            int s = degrees > 0 ? 1 : -1;   // left turn: left wheels back, right wheels forward
            int[] before = {leftFront.getCurrentPosition(), rightFront.getCurrentPosition(),
                            leftBack.getCurrentPosition(), rightBack.getCurrentPosition()};
            runToPosition(-s * t, s * t, -s * t, s * t, arc, TURN_SPEED);
            lastTurn = String.format("%.0f deg: target %d per wheel, moved FL %d FR %d BL %d BR %d",
                    degrees, t,
                    Math.abs(leftFront.getCurrentPosition() - before[0]), Math.abs(rightFront.getCurrentPosition() - before[1]),
                    Math.abs(leftBack.getCurrentPosition() - before[2]), Math.abs(rightBack.getCurrentPosition() - before[3]));
            sleep(100);  // let the robot settle before the next move
            return;
        }
        double p = Math.copySign(TURN_SPEED, degrees);
        double seconds = TURN_STARTUP_S + Math.abs(degrees) / TURN_DEG_PER_SEC;
        leftFront.setPower(-p);
        leftBack.setPower(-p);
        rightFront.setPower(p);
        rightBack.setPower(p);
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            telemetry.addData("Turning", "%.2f / %.2f s", stepTimer.seconds(), seconds);
            telemetry.update();
        }
        stopDrive();
        sleep(100);  // let the robot stop before the next move
    }
    private void turnRight(double degrees) { turnBy(-degrees); }
    private void turnLeft(double degrees)  { turnBy(degrees); }

    private void stopDrive() {
        for (DcMotor m : driveMotors()) m.setPower(0);
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{leftFront, rightFront, leftBack, rightBack};
    }

    private void step(String name) {
        telemetry.addData("Step", name);
        telemetry.addData("Last turn", lastTurn);
        telemetry.update();
    }
}
