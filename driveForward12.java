package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Drives straight forward 9 inches, then stops.
 * Change DISTANCE_IN to go a different distance (negative = backward).
 */
@Autonomous(name = "driveForward12", group = "Auto")
public class driveForward12 extends LinearOpMode {

    static final double DISTANCE_IN = 12.0;

    // ---- Same settings as the match autos ----
    static final double COUNTS_PER_MOTOR_REV  = 537.7;        // goBILDA 5203 312 RPM
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;  // 96 mm goBILDA mecanum
    static final double COUNTS_PER_INCH = COUNTS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);
    static final double DRIVE_SPEED = 0.8;
    static final double SETTLE_S    = 0.4;   // stop waiting this long after the first wheel arrives

    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        leftFront  = hardwareMap.get(DcMotor.class, "front_left_motor");
        rightFront = hardwareMap.get(DcMotor.class, "front_right_motor");
        leftBack   = hardwareMap.get(DcMotor.class, "back_left_motor");
        rightBack  = hardwareMap.get(DcMotor.class, "back_right_motor");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        DcMotor[] wheels = {leftFront, rightFront, leftBack, rightBack};
        for (DcMotor m : wheels) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        telemetry.addData("Status", "Ready - will drive %.1f in", DISTANCE_IN);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        int counts = (int) Math.round(DISTANCE_IN * COUNTS_PER_INCH);
        for (DcMotor m : wheels) {
            m.setTargetPosition(m.getCurrentPosition() + counts);
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(DRIVE_SPEED);
        }

        double timeoutS = 2.0 + Math.abs(DISTANCE_IN) / 10.0;
        double firstDone = -1;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < timeoutS
                && (leftFront.isBusy() || rightFront.isBusy() || leftBack.isBusy() || rightBack.isBusy())) {
            boolean anyDone = !leftFront.isBusy() || !rightFront.isBusy()
                    || !leftBack.isBusy() || !rightBack.isBusy();
            if (anyDone && firstDone < 0) firstDone = timer.seconds();
            if (firstDone >= 0 && timer.seconds() - firstDone > SETTLE_S) break;
            telemetry.addData("Target", "%d counts", counts);
            telemetry.addData("LF / RF", "%d / %d", leftFront.getCurrentPosition(), rightFront.getCurrentPosition());
            telemetry.addData("LB / RB", "%d / %d", leftBack.getCurrentPosition(), rightBack.getCurrentPosition());
            telemetry.update();
        }

        for (DcMotor m : wheels) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        telemetry.addData("Status", "Done");
        telemetry.addData("Moved (counts)", "LF %d RF %d LB %d RB %d",
                leftFront.getCurrentPosition(), rightFront.getCurrentPosition(),
                leftBack.getCurrentPosition(), rightBack.getCurrentPosition());
        telemetry.update();
        while (opModeIsActive()) sleep(50);   // keep the result on screen until Stop
    }
}
