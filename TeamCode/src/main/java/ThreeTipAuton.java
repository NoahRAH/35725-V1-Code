import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class ThreeTipAuton  extends LinearOpMode {

    // =====================================================================
    //  TUNABLE CONSTANTS
    // =====================================================================

    // --- Red side aim points (Pedro field coordinates, inches) ---
    private static final double GOAL_A_X = 58.8, GOAL_A_Y = 55.5;  // robot on the low-y side
    private static final double GOAL_B_X = 58.8, GOAL_B_Y = 85.0;  // robot on the high-y side
    private static final double FIELD_CENTER_Y = 70.75;
    private static final double SIDE_SWITCH_HYST_IN = 2.0;         // dead band around center

    // --- Routine timing / speed ---
    private static final int SHOOT_FEED_MS = 2500;          // feed time per burst (guess - tune)
    private static final int PATH3_INTAKE_WAIT_MS = 3000;   // "wait a few seconds" at path 3
    private static final double SPINUP_TIMEOUT_SEC = 2.0;   // feed anyway after this long
    private static final double SLOW_PATH_SPEED = 0.35;     // paths 1 and 6 (0..1)

    // --- Shooter (copy your tuned table from CompetitionTeleOp) ---
    private static final double[] SHOOTER_DIST_IN = {12.0, 33.0, 54.0, 75.0, 96.0};
    private static final double[] SHOOTER_VELOCITY_TPS = {1200.0, 1400.0, 1600.0, 1800.0, 2000.0};
    private static final double SHOOTER_TOLERANCE_TPS = 50.0;
    private static final double FLYWHEEL_DIRECTION = -1.0;
    private static final double INTAKE_POWER = -1.0;
    private static final double TRANSFER_POWER = -1.0;

    // --- pushBack ("flower mechanism"): up = POS_A, down = POS_B in the TeleOp ---
    private static final double PUSHBACK_UP_POS = 0.0;
    private static final double PUSHBACK_DOWN_POS = 0.5;

    // --- Turret (copy these from CompetitionTeleOp) ---
    private static final double TURRET_OFFSET_X = 0.0;
    private static final double TURRET_OFFSET_Y = 0.0;
    private static final double SERVO_RANGE_DEG = 477.273;
    private static final double TURRET_GEAR_RATIO = (20.0 / 8.0) * (35.0 / 66.0);
    private static final double TURRET_RANGE_DEG = SERVO_RANGE_DEG * TURRET_GEAR_RATIO;
    private static final double TURRET_FORWARD_POS = 0.586;
    private static final double TURRET_DIRECTION = 1.0;
    private static final double TURRET_MIN_POS = 0.133;
    private static final double TURRET_MAX_POS = .880;
    private static final double TURRET_MAX_SPEED_DEG_PER_SEC = 600.0;
    private static final double DEAD_ZONE_HYSTERESIS_DEG = 10.0;
    private static final double SERVO_PWM_MIN_US = 500;
    private static final double SERVO_PWM_MAX_US = 2500;
    private static final boolean RIGHT_SERVO_REVERSED = false;

    // =====================================================================

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(31, 8, 180);
    private final Pose point1 = poseFactory.of(8, 8, 180);
    private final Pose point2 = poseFactory.of(25, 116, 180);
    private final Pose point2Control1 = poseFactory.of(42.0712, 27.4639, 0);
    private final Pose point3 = poseFactory.of(45.3029, 126.1058, 80.5256);
    private final Pose point3Control1 = poseFactory.of(40.9139, 99.8063, 0);
    private final Pose point4Start = poseFactory.of(45.3029, 126.1058, 90);
    private final Pose point4 = poseFactory.of(21.6234, 128.1422, 90);
    private final Pose point4Control1 = poseFactory.of(45.9959, 96.7948, 0);
    private final Pose point5Start = poseFactory.of(21.6234, 128.1422, 90);
    private final Pose point5 = poseFactory.of(8.946, 65.6068, 90);
    private final Pose point5Control1 = poseFactory.of(30.033, 117.0692, 0);
    private final Pose point5Control2 = poseFactory.of(52.2441, 52.2354, 0);
    private final Pose point6 = poseFactory.of(7.3947, 100.3172, 92.559);
    private final Pose point7 = poseFactory.of(37.6649, 17.2071, 90);
    private final Pose point7Control1 = poseFactory.of(22.0222, 78.3182, 0);
    private final Pose point8 = poseFactory.of(12.1896, 41.2872, 161.4531);
    private final Pose point8Control1 = poseFactory.of(30.9989, 34.9766, 0);
    private final Pose point9 = poseFactory.of(45.5428, 20.3317, 147.8592);
    private final Pose point10 = poseFactory.of(9.5039, 95.733, 102.1425);
    private final Pose point10Control1 = poseFactory.of(19.095, 51.1558, 0);

    // Mechanisms
    private DcMotorEx launcher1, launcher2;
    private DcMotor intake;      // config name "intake1"
    private DcMotor transfer;    // config name "intake2"
    private ServoImplEx turretLeft, turretRight;
    private Servo pushBack;

    // State
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime burstTimer = new ElapsedTime();
    private boolean shooterOn = false;
    private double shooterTargetTps = 0.0;
    private boolean aimAtB = false;
    private double distToGoal = 0.0;
    private double aimFieldAngleDeg = 0.0;
    private double currentTurretDeg = 0.0;
    private double turretMinDeg, turretMaxDeg;
    private boolean parkedAtMin = true;

    // =====================================================================
    //  AUTONOMOUS ROUTINE
    // =====================================================================

    public Command autoRoutine() {
        return sequential(
                // ---- Start: spin up and shoot the 4 preloaded ----
                instant(() -> startShooter()),
                shootBurst(),

                // ---- Path 1: slowly intake the first 4 along the wall ----
                instant(() -> setIntake(true)),
                follow(follower, path1()),

                // ---- Path 2: cross the field and shoot into the far goal ----
                follow(follower, path2()),
                hold(follower, point2),
                shootBurst(),

                // ---- Path 3: pushBack down, intake, wait a few seconds ----
                instant(() -> pushBack.setPosition(PUSHBACK_DOWN_POS)),
                instant(() -> setIntake(true)),
                follow(follower, path3()),
                hold(follower, point3),
                waitMs(PATH3_INTAKE_WAIT_MS),

                // ---- Path 4: drive away from the goal shooting, pushBack back up ----
                parallel(
                        follow(follower, path4()),
                        sequential(
                                instant(() -> pushBack.setPosition(PUSHBACK_UP_POS)),
                                shootBurst()
                        )
                ),

                // ---- Paths 5 + 6: drive over, then slowly intake ----
                follow(follower, path5()),
                instant(() -> setIntake(true)),
                follow(follower, path6()),

                // ---- Path 7: back to the starting goal and shoot ----
                follow(follower, path7()),
                hold(follower, point7),
                shootBurst(),

                // ---- Path 8: pushBack down, intake ----
                instant(() -> pushBack.setPosition(PUSHBACK_DOWN_POS)),
                instant(() -> setIntake(true)),
                follow(follower, path8()),

                // ---- Path 9: pushBack up while driving, then shoot ----
                parallel(
                        follow(follower, path9()),
                        instant(() -> pushBack.setPosition(PUSHBACK_UP_POS))
                ),
                hold(follower, point9),
                shootBurst(),

                // ---- Path 10: park ----
                instant(() -> stopShooter()),
                follow(follower, path10())
        );
    }

    // Wait for the flywheel (or timeout), then feed intake + transfer.
    private Command shootBurst() {
        return sequential(
                instant(() -> burstTimer.reset()),
                waitUntil(() -> shooterReady()),
                instant(() -> setFeed(true)),
                waitMs(SHOOT_FEED_MS),
                instant(() -> setFeed(false))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        initMechanisms();

        // Init loop: keep the pose fresh and pre-aim the turret.
        loopTimer.reset();
        while (!isStarted() && !isStopRequested()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            follower.update();
            Pose pose = follower.pose();
            updateAimGeometry(pose);
            updateTurret(pose, dt);
            telemetry.addLine("Ready - robot must be at the start pose");
            telemetry.addData("x", pose.x());
            telemetry.addData("y", pose.y());
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
            telemetry.update();
        }

        waitForStart();
        autoTimer.reset();
        loopTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            follower.update();
            Scheduler.execute();

            Pose pose = follower.pose();
            updateAimGeometry(pose);
            updateTurret(pose, dt);
            updateShooter();

            telemetry.addData("Auto time (s)", "%.1f", autoTimer.seconds());
            telemetry.addData("x", pose.x());
            telemetry.addData("y", pose.y());
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
            telemetry.addData("Aim point", aimAtB ? "B (58.8, 85)" : "A (58.8, 55.5)");
            telemetry.addData("Distance to goal (in)", "%.1f", distToGoal);
            telemetry.addData("Turret angle (deg)", "%.1f", currentTurretDeg);
            telemetry.addData("Shooter target / actual (tps)", "%.0f / %.0f",
                    shooterTargetTps, Math.abs(launcher1.getVelocity()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        stopAll();
    }

    // =====================================================================
    //  MECHANISMS
    // =====================================================================

    private void initMechanisms() {
        launcher1 = hardwareMap.get(DcMotorEx.class, "launcher1");
        launcher2 = hardwareMap.get(DcMotorEx.class, "launcher2");
        intake = hardwareMap.get(DcMotor.class, "intake1");     // intake motor
        transfer = hardwareMap.get(DcMotor.class, "intake2");   // transfer motor

        launcher1.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher2.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{launcher1, launcher2, intake, transfer}) {
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        pushBack = hardwareMap.get(Servo.class, "pushBack");
        pushBack.setPosition(PUSHBACK_UP_POS);

        turretLeft = hardwareMap.get(ServoImplEx.class, "turretLeft");
        turretRight = hardwareMap.get(ServoImplEx.class, "turretRight");
        PwmControl.PwmRange fullRange = new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US);
        turretLeft.setPwmRange(fullRange);
        turretRight.setPwmRange(fullRange);

        double a0 = TURRET_DIRECTION * (TURRET_MIN_POS - TURRET_FORWARD_POS) * TURRET_RANGE_DEG;
        double a1 = TURRET_DIRECTION * (TURRET_MAX_POS - TURRET_FORWARD_POS) * TURRET_RANGE_DEG;
        turretMinDeg = Math.min(a0, a1);
        turretMaxDeg = Math.max(a0, a1);
        currentTurretDeg = 0.0;
        setTurretServos(TURRET_FORWARD_POS);
    }

    private void startShooter() {
        shooterOn = true;
    }

    private void stopShooter() {
        shooterOn = false;
        launcher1.setPower(0);   // coast, don't brake
        launcher2.setPower(0);
    }

    // Velocity comes from the distance table every loop while the flywheel is on.
    private void updateShooter() {
        shooterTargetTps = interpolateShooterVelocity(distToGoal);
        if (shooterOn) {
            double v = FLYWHEEL_DIRECTION * shooterTargetTps;
            launcher1.setVelocity(v);
            launcher2.setVelocity(v);
        }
    }

    private boolean shooterReady() {
        boolean atSpeed = Math.abs(Math.abs(launcher1.getVelocity()) - shooterTargetTps)
                <= SHOOTER_TOLERANCE_TPS;
        return shooterOn && (atSpeed || burstTimer.seconds() > SPINUP_TIMEOUT_SEC);
    }

    private void setIntake(boolean on) {
        intake.setPower(on ? INTAKE_POWER : 0.0);
    }

    private void setFeed(boolean on) {
        intake.setPower(on ? INTAKE_POWER : 0.0);
        transfer.setPower(on ? TRANSFER_POWER : 0.0);
    }

    private void stopAll() {
        stopShooter();
        intake.setPower(0);
        transfer.setPower(0);
    }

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

    // =====================================================================
    //  TURRET AIM (switches aim point when the robot crosses field center)
    // =====================================================================

    private void updateAimGeometry(Pose pose) {
        double y = pose.y();
        if (!aimAtB && y > FIELD_CENTER_Y + SIDE_SWITCH_HYST_IN) aimAtB = true;
        else if (aimAtB && y < FIELD_CENTER_Y - SIDE_SWITCH_HYST_IN) aimAtB = false;

        double goalX = aimAtB ? GOAL_B_X : GOAL_A_X;
        double goalY = aimAtB ? GOAL_B_Y : GOAL_A_Y;

        double h = pose.heading();   // radians
        double c = Math.cos(h);
        double s = Math.sin(h);
        double pivotX = pose.x() + TURRET_OFFSET_X * c - TURRET_OFFSET_Y * s;
        double pivotY = pose.y() + TURRET_OFFSET_X * s + TURRET_OFFSET_Y * c;

        double dx = goalX - pivotX;
        double dy = goalY - pivotY;
        distToGoal = Math.hypot(dx, dy);
        aimFieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
    }

    private void updateTurret(Pose pose, double dt) {
        double headingDeg = Math.toDegrees(pose.heading());
        double desiredDeg = wrapDeg(aimFieldAngleDeg - headingDeg);
        double goalDeg = selectTurretAngle(desiredDeg);

        double maxStep = TURRET_MAX_SPEED_DEG_PER_SEC * dt;
        double delta = goalDeg - currentTurretDeg;
        currentTurretDeg += Math.max(-maxStep, Math.min(maxStep, delta));

        setTurretServos(angleToServoPos(currentTurretDeg));
    }

    private double angleToServoPos(double angleDeg) {
        return TURRET_FORWARD_POS + TURRET_DIRECTION * (angleDeg / TURRET_RANGE_DEG);
    }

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

    private static double wrapDeg(double deg) {
        while (deg >= 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    // =====================================================================
    //  PATHS (from the visualizer; paths 1 and 6 are slowed)
    // =====================================================================

    public Path path1() {
        return Paths.line(start, point1).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_PATH_SPEED));
    }

    public Path path2() {
        return Paths.curve(point1, point2Control1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).tangent();
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5Control2, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_PATH_SPEED));
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).constant(point7);
    }

    public Path path8() {
        return Paths.curve(point7, point8Control1, point8).tangent();
    }

    public Path path9() {
        return Paths.line(point8, point9).reverseTangent();
    }

    public Path path10() {
        return Paths.curve(point9, point10Control1, point10).tangent();
    }
}