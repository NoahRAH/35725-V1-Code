package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * CONTROLS (gamepad1)
 *   Left stick Y ...... Drive forward / backward
 *   Left stick X ...... Strafe left / right
 *   Right stick X ..... Rotate
 *   Left trigger ...... Slow mode (hold)
 *   Y ................. Toggle flywheels on/off (speed set by distance table)
 *   Right bumper ...... Intake + transfer together (hold)
 *   Left bumper ....... Intake only (hold)
 *   A ................. Reverse intake + transfer (unjam, hold)
 *   B ................. Toggle pushBack servo between POS_A and POS_B
 *   X ................. Toggle turret auto-aim / manual
 *   D-pad left ........ Increase turret trim
 *   D-pad right ....... Decrease turret trim
 *   D-pad down ........ Zero turret trim
 *   Touchpad (center) . Re-localize: set robot pose to START_X/Y/H
 *
 * HARDWARE: launcher1/launcher2 = flywheels, intake1 = intake, intake2 = transfer.
 *
 * SHOOTER TABLE: flywheel velocity (ticks/sec) is linearly interpolated from
 * the distance to the goal using SHOOTER_DIST_IN / SHOOTER_VELOCITY_TPS below.
 *
 * TURRET WRAP-AROUND: if the target moves outside the turret's reachable
 * window (e.g. the robot spins), the turret flips to the equivalent angle
 * on the other side (+/-360 deg) and keeps tracking. This only works if
 * the window below matches what the turret can REALLY do - see the
 * TURRET_MIN_POS / TURRET_MAX_POS calibration notes.
 *
 * FIELD FRAME: heading 0 = driver's "forward" = +X, +Y = left.
 * OTOS is zeroed at the START pose, so the goal coordinates below are
 * measured from where the robot starts, in inches.
 */
@TeleOp(name = "Competition TeleOp", group = "TeleOp")
public class CompetitionTeleOp extends LinearOpMode {

    // =====================================================================
    //  TUNABLE CONSTANTS  (edit these first!)
    // =====================================================================

    // --- Where the robot starts (inches / degrees) and where the goal is ---
    private static final double START_X = 42.7;
    private static final double START_Y = 8.1;
    private static final double START_H = 90;
    private static final double GOAL_A_X = 58.8, GOAL_A_Y = 55.5;
    private static final double GOAL_B_X = 58.8, GOAL_B_Y = 85.0;
    private static final double FIELD_CENTER_Y = 70.75;
    private static final double SIDE_SWITCH_HYST_IN = 2.0;
    private boolean aimAtB = false;

    // --- OTOS mounting offset from robot center (in, in, deg) ---
    // x = forward, y = left, h = rotation of the sensor
    private static final double OTOS_OFFSET_X = 0.0;
    private static final double OTOS_OFFSET_Y = 0.0;
    private static final double OTOS_OFFSET_H = 0;
    private static final double OTOS_LINEAR_SCALAR = 1.0;   // calibrate: see SparkFun docs
    private static final double OTOS_ANGULAR_SCALAR = 1.0;


    // --- Turret pivot position relative to robot center (in) ---
    private static final double TURRET_OFFSET_X = 0.0;      // forward
    private static final double TURRET_OFFSET_Y = 0.0;      // left

    // --- Turret servo setup ---
    // Total turret rotation for servo position 0 -> 1, in degrees, INCLUDING
    // your gear ratio (servo range x ratio). Example: 355 deg Axon with a
    // 1:1 turret = 355; with a 2:1 reduction = 177.5.
    // If this is >= 360 the turret never has a dead zone and wraps freely.
    private static final double TURRET_RANGE_DEG = 477.273;
    // Servo position at which the turret points robot-forward.
    private static final double TURRET_FORWARD_POS = 0.586;
    private static final double TURRET_DIRECTION = 1.0;     // set to -1.0 if turret turns the wrong way
    // Servo positions at the turret's REAL mechanical stops (cable/hard stop).
    // CALIBRATE: switch to manual (X), hold D-pad left/right until the turret
    // reaches each stop, and read "Servo Pos" in telemetry. Back off ~0.02.
    // These decide where the turret flips, so they must be honest.
    private static final double TURRET_MIN_POS = 0.133;
    private static final double TURRET_MAX_POS = 0.880;
    // Max speed the commanded turret angle may move. Stops the code from
    // slamming the servos 355 deg in one loop (which can stall/trip their
    // overload protection). Lower this if the servos still cut out.
    private static final double TURRET_MAX_SPEED_DEG_PER_SEC = 600.0;
    // Only switch sides in the dead zone once the target is this far past
    // the switch point, so it can't chatter back and forth.
    private static final double DEAD_ZONE_HYSTERESIS_DEG = 10.0;
    // Pulse range so the Axons can use their FULL travel (default FTC range is narrower).
    private static final double SERVO_PWM_MIN_US = 500;
    private static final double SERVO_PWM_MAX_US = 2500;
    private static final boolean RIGHT_SERVO_REVERSED = false; // true if servos are mirrored
    private static final double TURRET_TRIM_RATE_DEG_PER_SEC = 60.0;

    // --- pushBack servo (button B toggles it between two positions, 0..1) ---
    private static final double PUSHBACK_POS_A = 0.0;   // start / resting position
    private static final double PUSHBACK_POS_B = 0.5;   // PLACEHOLDER - set to the pushed position

    // --- Shooter interpolation table ---
    // Distance from turret to goal (inches) -> flywheel velocity (encoder ticks/sec).
    // Must be sorted by increasing distance, same length. Distances outside the
    // table clamp to the first/last entry.
    // PLACEHOLDER: the distances are evenly spaced between 12 and 96 in. Replace
    // them with the distances where you actually tuned each velocity.
    // Velocities must be below your flywheel motor's maximum ticks/sec.
    private static final double[] SHOOTER_DIST_IN =       {12.0, 33.0, 54.0, 75.0, 96.0};
    private static final double[] SHOOTER_VELOCITY_TPS =  {600.0, 800.0, 1000.0, 1200.0, 1400.0};
    // Original flywheel power was -1.0, so the flywheels spin in the negative
    // direction. Keep this at -1.0 to preserve that. (Table values stay positive.)
    private static final double FLYWHEEL_DIRECTION = -1.0;

    // --- Mechanisms ---
    private static final double TRANSFER_POWER = -1.0;
    private static final double INTAKE_POWER = -1.0;

    // --- Driving ---
    private static final double DEADBAND = 0.05;
    private static final double SLOW_MODE_SCALE = 0.35;
    private static final double STRAFE_COMPENSATION = 1.1;
    // false = robot-centric driving, true = field-centric (uses OTOS heading).
    // The turret auto-aim uses the OTOS either way.
    private static final boolean FIELD_CENTRIC = true;

    // =====================================================================

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx launcher1, launcher2;
    private DcMotor intake;     // config name "intake1"
    private DcMotor transfer;   // config name "intake2"
    private ServoImplEx turretLeft, turretRight;
    private Servo pushBack;
    private SparkFunOTOS otos;

    private boolean flywheelOn = false;
    private boolean autoAim = true;
    private double turretTrimDeg = 0.0;
    private double currentTurretDeg = 0.0;      // where the turret is commanded (robot-relative)
    private double turretMinDeg, turretMaxDeg;  // reachable window from servo 0..1
    private boolean parkedAtMin = true;         // which limit the dead zone is holding

    private boolean pushBackAtB = false;

    private boolean prevY = false, prevB = false, prevX = false, prevTouchpad = false;

    @Override
    public void runOpMode() {

        // ---------------- Drive motors ----------------
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        // CORRECTED: the standard mecanum equations below assume that a positive
        // power on ANY wheel rolls the robot forward. On a normal chassis that
        // means both LEFT motors share one direction and both RIGHT motors share
        // the opposite one. The original (FL=REV, BL=FWD, FR=FWD, BR=REV) was a
        // diagonal pattern, which makes forward spin two wheels backward.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // ---------------- Launcher / intake ----------------
        launcher1 = hardwareMap.get(DcMotorEx.class, "launcher1");
        launcher2 = hardwareMap.get(DcMotorEx.class, "launcher2");
        intake = hardwareMap.get(DcMotor.class, "intake1");     // intake motor
        transfer = hardwareMap.get(DcMotor.class, "intake2");   // transfer motor

        launcher1.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher2.setDirection(DcMotorSimple.Direction.REVERSE);
        // Directions stay attached to the physical motors (config names) as in the original:
        intake.setDirection(DcMotorSimple.Direction.FORWARD);    // intake1
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);  // intake2

        for (DcMotor m : new DcMotor[]{launcher1, launcher2, transfer, intake}) {
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // ---------------- Turret servos ----------------
        turretLeft = hardwareMap.get(ServoImplEx.class, "turretLeft");
        turretRight = hardwareMap.get(ServoImplEx.class, "turretRight");

        // Unlock the full servo travel
        PwmControl.PwmRange fullRange =
                new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US);
        turretLeft.setPwmRange(fullRange);
        turretRight.setPwmRange(fullRange);

        // Reachable turret angles (robot-relative) at servo 0 and servo 1
        double a0 = TURRET_DIRECTION * (TURRET_MIN_POS - TURRET_FORWARD_POS) * TURRET_RANGE_DEG;
        double a1 = TURRET_DIRECTION * (TURRET_MAX_POS - TURRET_FORWARD_POS) * TURRET_RANGE_DEG;
        turretMinDeg = Math.min(a0, a1);
        turretMaxDeg = Math.max(a0, a1);

        currentTurretDeg = 0.0;
        setTurretServos(TURRET_FORWARD_POS);

        // ---------------- pushBack servo ----------------
        pushBack = hardwareMap.get(Servo.class, "pushBack");
        pushBack.setPosition(PUSHBACK_POS_A);

        // ---------------- SparkFun OTOS ----------------
        // The config name must match your Robot Configuration.
        otos = hardwareMap.get(SparkFunOTOS.class, "otos");
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.DEGREES);
        otos.setOffset(new SparkFunOTOS.Pose2D(OTOS_OFFSET_X, OTOS_OFFSET_Y, OTOS_OFFSET_H));
        otos.setLinearScalar(OTOS_LINEAR_SCALAR);
        otos.setAngularScalar(OTOS_ANGULAR_SCALAR);
        otos.calibrateImu();   // keep the robot still during this
        otos.resetTracking();
        resetPose();

        telemetry.addLine("Ready - robot must be at START pose");
        telemetry.addLine((FIELD_CENTRIC ? "Field-centric" : "Robot-centric") + " drive + turret auto-aim");
        telemetry.update();

        waitForStart();
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {

            double dt = loopTimer.seconds();
            loopTimer.reset();

            // ---------- Localization ----------
            SparkFunOTOS.Pose2D pose = otos.getPosition();
            double headingDeg = pose.h;
            double headingRad = Math.toRadians(headingDeg);

            // Re-localize on center touchpad press (edge-detected)
            boolean touchpad = gamepad1.touchpad;
            if (touchpad && !prevTouchpad) {
                resetPose();
                pose = otos.getPosition();
                headingDeg = pose.h;
                headingRad = Math.toRadians(headingDeg);
            }
            prevTouchpad = touchpad;

            // ---------- Drive ----------
            double y = -gamepad1.left_stick_y;   // forward = positive
            double x = gamepad1.left_stick_x;    // right = positive
            double rx = gamepad1.right_stick_x;  // clockwise = positive

            if (Math.abs(y) < DEADBAND) y = 0;
            if (Math.abs(x) < DEADBAND) x = 0;
            if (Math.abs(rx) < DEADBAND) rx = 0;

            double rotX = x;
            double rotY = y;
            if (FIELD_CENTRIC) {
                rotX = x * Math.cos(-headingRad) - y * Math.sin(-headingRad);
                rotY = x * Math.sin(-headingRad) + y * Math.cos(-headingRad);
            }
            rotX *= STRAFE_COMPENSATION;

            double flPower = rotY + rotX + rx;
            double blPower = rotY - rotX + rx;
            double frPower = rotY - rotX - rx;
            double brPower = rotY + rotX - rx;

            double maxPower = Math.max(1.0,
                    Math.max(Math.max(Math.abs(flPower), Math.abs(blPower)),
                            Math.max(Math.abs(frPower), Math.abs(brPower))));

            double speed = gamepad1.left_trigger > 0.1 ? SLOW_MODE_SCALE : 1.0;

            double flOut = flPower / maxPower * speed;
            double blOut = blPower / maxPower * speed;
            double frOut = frPower / maxPower * speed;
            double brOut = brPower / maxPower * speed;

            frontLeft.setPower(flOut);
            backLeft.setPower(blOut);
            frontRight.setPower(frOut);
            backRight.setPower(brOut);

            // ---------- Turret pivot position and distance to goal ----------
            // Computed every loop (not only in auto-aim) so the shooter table
            // also works with the turret in manual mode.
            double c = Math.cos(headingRad);
            double s = Math.sin(headingRad);
            double turretX = pose.x + TURRET_OFFSET_X * c - TURRET_OFFSET_Y * s;
            double turretY = pose.y + TURRET_OFFSET_X * s + TURRET_OFFSET_Y * c;
            if (!aimAtB && pose.y > FIELD_CENTER_Y + SIDE_SWITCH_HYST_IN) aimAtB = true;
            else if (aimAtB && pose.y < FIELD_CENTER_Y - SIDE_SWITCH_HYST_IN) aimAtB = false;
            double dx = (aimAtB ? GOAL_B_X : GOAL_A_X) - turretX;
            double dy = (aimAtB ? GOAL_B_Y : GOAL_A_Y) - turretY;
            double distanceToGoal = Math.hypot(dx, dy);

            // ---------- Turret ----------
            if (gamepad1.x && !prevX) autoAim = !autoAim;
            prevX = gamepad1.x;

            if (gamepad1.dpad_right) turretTrimDeg -= TURRET_TRIM_RATE_DEG_PER_SEC * dt;
            if (gamepad1.dpad_left)  turretTrimDeg += TURRET_TRIM_RATE_DEG_PER_SEC * dt;
            if (gamepad1.dpad_down)  turretTrimDeg = 0;
            turretTrimDeg = Math.max(turretMinDeg, Math.min(turretMaxDeg, turretTrimDeg));

            double aimAngleDeg = 0;     // computed angle relative to robot-forward

            if (autoAim) {
                double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
                aimAngleDeg = wrapDeg(fieldAngleDeg - headingDeg);
            }

            // Desired direction, then pick the reachable equivalent (+/-360 deg)
            // so the turret flips around instead of running into its limit.
            double desiredDeg = aimAngleDeg + turretTrimDeg;
            double turretGoalDeg = selectTurretAngle(desiredDeg);
            boolean wrapped = Math.abs(turretGoalDeg - wrapDeg(desiredDeg)) > 1.0;
            boolean inDeadZone = Math.abs(wrapDeg(turretGoalDeg - desiredDeg)) > 1.0;

            // Slew-limit the command so a flip is a fast sweep, not a jump.
            double maxStep = TURRET_MAX_SPEED_DEG_PER_SEC * dt;
            double delta = turretGoalDeg - currentTurretDeg;
            currentTurretDeg += Math.max(-maxStep, Math.min(maxStep, delta));

            double turretTargetDeg = currentTurretDeg;
            setTurretServos(angleToServoPos(currentTurretDeg));

            // ---------- pushBack servo (B toggles) ----------
            if (gamepad1.b && !prevB) {
                pushBackAtB = !pushBackAtB;
                pushBack.setPosition(pushBackAtB ? PUSHBACK_POS_B : PUSHBACK_POS_A);
            }
            prevB = gamepad1.b;

            // ---------- Flywheels (Y toggles) ----------
            if (gamepad1.y && !prevY) flywheelOn = !flywheelOn;
            prevY = gamepad1.y;

            // Target velocity from the distance table (ticks/sec, signed).
            double shooterTargetVel = flywheelOn
                    ? FLYWHEEL_DIRECTION * interpolateShooterVelocity(distanceToGoal)
                    : 0.0;
            if (flywheelOn) {
                launcher1.setVelocity(shooterTargetVel);
                launcher2.setVelocity(shooterTargetVel);
            } else {
                launcher1.setPower(0);
                launcher2.setPower(0);
            }

            // ---------- Intake / transfer ----------
            // One power value per motor per loop, so commands never conflict.
            //   RB held -> intake + transfer
            //   LB held -> intake only
            //   A held  -> reverse both (unjam), overrides the above
            boolean rbHeld = gamepad1.right_bumper;
            boolean lbHeld = gamepad1.left_bumper;
            boolean reverse = gamepad1.a;

            double intakePower = reverse ? -INTAKE_POWER
                    : ((rbHeld || lbHeld) ? INTAKE_POWER : 0.0);
            double transferPower = reverse ? -TRANSFER_POWER
                    : (rbHeld ? TRANSFER_POWER : 0.0);

            intake.setPower(intakePower);
            transfer.setPower(transferPower);

            // ---------- Telemetry ----------
            telemetry.addData("Pose (in, in, deg)", "%.1f, %.1f, %.1f", pose.x, pose.y, headingDeg);
            telemetry.addData("Drive Input (y, x, rx)", "%.2f, %.2f, %.2f", y, x, rx);
            telemetry.addData("Drive FL / FR", "%.2f / %.2f", flOut, frOut);
            telemetry.addData("Drive BL / BR", "%.2f / %.2f", blOut, brOut);
            telemetry.addData("Drive Speed", speed < 1.0 ? "Slow" : "Full");
            telemetry.addData("Turret Mode", autoAim ? "AUTO AIM" : "MANUAL");
            telemetry.addData("Turret Target (deg)", "%.1f%s%s", turretTargetDeg,
                    wrapped ? "  (FLIPPED)" : "",
                    inDeadZone ? "  (DEAD ZONE)" : "");
            telemetry.addData("Turret Trim (deg)", "%.1f", turretTrimDeg);
            telemetry.addData("Servo Pos", "%.3f", angleToServoPos(turretTargetDeg));
            telemetry.addData("Turret Window (deg)", "%.0f to %.0f  (span %.0f)",
                    turretMinDeg, turretMaxDeg, turretMaxDeg - turretMinDeg);
            telemetry.addData("Distance to Goal (in)", "%.1f", distanceToGoal);
            telemetry.addData("Flywheels", flywheelOn ? "ON" : "OFF");
            telemetry.addData("Shooter Target Vel (ticks/s)", "%.0f", shooterTargetVel);
            telemetry.addData("Shooter Actual L1 / L2 (ticks/s)", "%.0f / %.0f",
                    launcher1.getVelocity(), launcher2.getVelocity());
            telemetry.addData("Intake (intake1) / Transfer (intake2)", "%.1f / %.1f",
                    intakePower, transferPower);
            telemetry.addData("pushBack", pushBackAtB ? "POS B" : "POS A");
            telemetry.update();
        }

        // Stop everything
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        launcher1.setPower(0);
        launcher2.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    private void resetPose() {
        otos.setPosition(new SparkFunOTOS.Pose2D(START_X, START_Y, START_H));
    }

    /**
     * Linearly interpolate flywheel velocity (ticks/sec, positive) from the
     * distance to the goal. Clamps to the first/last table entry outside the range.
     */
    private static double interpolateShooterVelocity(double distanceIn) {
        int last = SHOOTER_DIST_IN.length - 1;
        if (distanceIn <= SHOOTER_DIST_IN[0]) return SHOOTER_VELOCITY_TPS[0];
        if (distanceIn >= SHOOTER_DIST_IN[last]) return SHOOTER_VELOCITY_TPS[last];

        for (int i = 0; i < last; i++) {
            double d0 = SHOOTER_DIST_IN[i];
            double d1 = SHOOTER_DIST_IN[i + 1];
            if (distanceIn <= d1) {
                double t = (distanceIn - d0) / (d1 - d0);
                return SHOOTER_VELOCITY_TPS[i]
                        + t * (SHOOTER_VELOCITY_TPS[i + 1] - SHOOTER_VELOCITY_TPS[i]);
            }
        }
        return SHOOTER_VELOCITY_TPS[last];
    }

    /** Robot-relative turret angle -> servo position (0..1). */
    private double angleToServoPos(double angleDeg) {
        return TURRET_FORWARD_POS + TURRET_DIRECTION * (angleDeg / TURRET_RANGE_DEG);
    }

    /**
     * Among desired + k*360 deg, pick the angle the turret can actually reach.
     * If several are reachable (range > 360), pick the one closest to the
     * current turret angle so it only flips when it has to. If none are
     * reachable (range < 360 dead zone), go to the nearest limit.
     */
    private double selectTurretAngle(double desiredDeg) {
        int kMin = (int) Math.ceil((turretMinDeg - desiredDeg) / 360.0);
        int kMax = (int) Math.floor((turretMaxDeg - desiredDeg) / 360.0);

        double best = Double.NaN;
        double bestDist = Double.MAX_VALUE;
        for (int k = kMin; k <= kMax; k++) {
            double candidate = desiredDeg + 360.0 * k;
            double dist = Math.abs(candidate - currentTurretDeg);
            if (dist < bestDist) {
                bestDist = dist;
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) return best;

        // Dead zone: hold the current limit; only switch once the other limit
        // is clearly closer (hysteresis prevents chattering between the stops).
        double dMin = Math.abs(wrapDeg(desiredDeg - turretMinDeg));
        double dMax = Math.abs(wrapDeg(desiredDeg - turretMaxDeg));
        double dHold = parkedAtMin ? dMin : dMax;
        double dOther = parkedAtMin ? dMax : dMin;
        if (dOther + DEAD_ZONE_HYSTERESIS_DEG < dHold) parkedAtMin = !parkedAtMin;
        return parkedAtMin ? turretMinDeg : turretMaxDeg;
    }

    private void setTurretServos(double pos) {
        pos = Math.max(TURRET_MIN_POS, Math.min(TURRET_MAX_POS, pos));
        turretLeft.setPosition(pos);
        turretRight.setPosition(RIGHT_SERVO_REVERSED ? 1.0 - pos : pos);
    }

    /** Wrap an angle into [-180, 180). */
    private static double wrapDeg(double deg) {
        while (deg >= 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }
}