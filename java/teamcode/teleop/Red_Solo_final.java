package teamcode.teleop;

import static com.sun.tools.doclint.Entity.Pi;
import static teamcode.common.panelsConst.BLUE_GOAL;
import static teamcode.common.panelsConst.RED_GOAL;
import static teamcode.common.panelsConst.TELE_RED_RESTART;
import static teamcode.common.panelsConst.TELE_START;

import static teamcode.common.robotConstants.autoEndH;
import static teamcode.common.robotConstants.autoEndX;
import static teamcode.common.robotConstants.autoEndY;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayDeque;
import java.util.Deque;

import teamcode.subsystem.Intake;
import teamcode.subsystem.SuperDrivetrain;
import teamcode.subsystem.SuperShooter;
import teamcode.subsystem.Transfer;
//This code package is developed fully by the programming team of 8347 (namely under the leadership and contribution of Charlie Yang)
//and has ** nothing to do with the other parts of the team or with other teams **.
//The copyright is reserved for the programmer and can only be viewed by a limited group of open-source audience.

//@Configurable
@TeleOp(name = "Red_Solo_final")

public class Red_Solo_final extends LinearOpMode {
    private final SuperDrivetrain drivetrain = new SuperDrivetrain();
    private Intake intake;
    private SuperShooter shooter;
    private Transfer transfer;
    private JoinedTelemetry joinedTelemetry;

    private boolean aimBlue = true;
    private boolean shooterEnabled = false;
    private boolean firing = false;
    private int queuedShots = 0;
    private int shotsFired = 0;
    private final ElapsedTime shotTimer = new ElapsedTime();

    private double targetX = RED_GOAL.getX();
    private double targetY = RED_GOAL.getY();
    private double targetHeadingDeg = 90;

    private double shooterVelocity = 0;
    private double hoodAngle = 0.5;
    public static double shooterVelTrim = 0;
    public static double hoodTrim = 0;
    public static double velocityTrim1 = 20;
    public static double velocityTrim2 = 20;
    private boolean intakeON = true;
    private int intertimeMs = 200;
    public static double ms = 20;
    private double voltage = 0;

    //private int baseVel=500;
    //private double baseAng=0.95;
    private int baseVel=0;
    private double baseAng=0.0;

    private double smoothvelocity = 0.0;
    private static final int SMOOTH_WINDOW = 8;
    private final Deque<Double> VelocityQueue = new ArrayDeque<>(SMOOTH_WINDOW);

    private double distanceInches = 0;
    private double distanceMeters = 0;
    private static final double FIELD_SIZE = 144.0;

    @Override
    public void runOpMode() {
        drivetrain.init(hardwareMap);

        intake = new Intake(
                hardwareMap.get(DcMotor.class, "intake_motor"),
                hardwareMap.get(Servo.class, "servo1"),
                hardwareMap.get(Servo.class, "servo2"));

        shooter = new SuperShooter(
                hardwareMap.get(DcMotorEx.class, "shooter_motor1"),
                hardwareMap.get(DcMotorEx.class, "shooter_motor2"),
                hardwareMap.get(Servo.class, "gate_servo"),
                hardwareMap.get(Servo.class, "baffle_servo"));

        transfer = new Transfer(
                hardwareMap.get(DcMotor.class, "transfer_motor"),
                hardwareMap.get(DigitalChannel.class, "switch1"),
                hardwareMap.get(DigitalChannel.class, "switch2"),
                gamepad1.dpad_left);

        VoltageSensor voltageSensor = hardwareMap.voltageSensor.get("Control Hub");

        shooter.closeGate();
        shooter.switchBaffle(1.0);

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        telemetry.addData(">", "INITIALIZED! Press 'Start' button to begin");
        telemetry.update();

        waitForStart();

        drivetrain.pinPoint.setPosition(new Pose2D(
                DistanceUnit.INCH, autoEndX, autoEndY, AngleUnit.RADIANS, autoEndH));

        while (opModeIsActive()) {
            voltage = voltageSensor.getVoltage();
            Pose2D current = drivetrain.getPosition();
            targetHeadingDeg = Math.toDegrees(Math.atan2(
                    targetY - current.getY(DistanceUnit.INCH),
                    targetX - current.getX(DistanceUnit.INCH)));
            distanceInches = Math.hypot(
                    targetY - current.getY(DistanceUnit.INCH),
                    targetX - current.getX(DistanceUnit.INCH));
            distanceMeters = distanceInches * 0.0254;

            drivetrain.driveFieldOriented(gamepad1, shooterEnabled, targetHeadingDeg,false);

            maintainShooterAutoByDistance(distanceMeters,distanceInches);
            processShotQueue();
            handleAllianceSwap();
            handleResetPose();
            ShooterToggle();
            handleIntakeControl();
            smoothvelocity = getSmoothedVelocity();
            transfer.transferBall(gamepad1.dpad_right || gamepad2.dpad_right, firing);
            transfer.update();

            pushTelemetry(current);
            sleep(10);
        }
    }

    private void handleAllianceSwap() {
        if (gamepad1.crossWasPressed()) {
            aimBlue = !aimBlue;
            if (aimBlue) {
                targetX = RED_GOAL.getX();
                targetY = RED_GOAL.getY();
            } else {
                targetX = 144-RED_GOAL.getX();
                targetY = 144-RED_GOAL.getY();
            }
        }

        if(transfer.ballcontain >= 3){
            if(distanceMeters >= 3.0){
                baseVel = Range.clip((int) SuperShooter.l(471.01449, 318.98551, distanceMeters),500,2000)-100-(int)(voltage-12.0)*20;
                baseAng = 0.7;
            }else{
                baseVel = Range.clip((int) SuperShooter.f(84.12564, -53.68704, 1261.19676, distanceMeters),500,2000) + 20;
                baseAng = Range.clip(SuperShooter.f(-0.343275, 1.63899, -1.55764, distanceMeters),0.00,1.00);
            }
            shooterVelocity = Range.clip(baseVel + shooterVelTrim, 750, 20000);
            hoodAngle = Range.clip(baseAng + hoodTrim, 0.00, 1.00);
            intertimeMs = computeIntertimeMs(distanceMeters);

            shooter.setShooter(shooterVelocity);
            shooter.switchBaffle(hoodAngle);
        }
    }

    private void handleResetPose() {
        if (gamepad1.startWasPressed()) {
            drivetrain.pinPoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, autoEndX, autoEndY, AngleUnit.RADIANS, autoEndH));
        }
        if (gamepad1.b) {
            drivetrain.pinPoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, TELE_RED_RESTART.getX(), TELE_RED_RESTART.getY(), AngleUnit.DEGREES, TELE_RED_RESTART.getHeading()));
        }
    }

    private void ShooterToggle() {
        if (gamepad1.right_trigger >= 0.5 || gamepad2.right_trigger >= 0.5) {
            shooterEnabled = true;
            firing = false;
            shotsFired = 0;
            shooter.openGate();
        }
        if (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed()){
            queuedShots = 3;
        }
    }

    private void handleIntakeControl() {
        if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) {
            intakeON = !intakeON;
        }
        if(intakeON) {//intake 开关
            if(!gamepad1.left_bumper&&!gamepad2.left_bumper&&!shooterEnabled){intake.ballintake();}
            else if(gamepad1.left_bumper&&gamepad2.left_bumper){intake.ballouttake();}
            else{intake.stop();}
        } else if(gamepad1.left_bumper||gamepad2.left_bumper){
            intake.ballouttake();
        } else {
            intake.stop();
        }
    }

    private void maintainShooterAutoByDistance(double distanceMeters,double distanceInches) {
        if (shooterEnabled) {
            if(distanceMeters >= 3.0){
                baseVel = Range.clip((int) SuperShooter.l(471.01449, 318.98551, distanceMeters),500,2000)-100-(int)(voltage-12.0)*2;
                baseAng = 0.7;
            }else{
                baseVel = Range.clip((int) SuperShooter.f(84.12564, -53.68704, 1261.19676, distanceMeters),500,2000) + 20;
                baseAng = Range.clip(SuperShooter.f(-0.343275, 1.63899, -1.55764, distanceMeters),0.00,1.00);
            }
            shooterVelocity = Range.clip(baseVel + shooterVelTrim, 750, 20000);
            hoodAngle = Range.clip(baseAng + hoodTrim, 0.00, 1.00);
            intertimeMs = computeIntertimeMs(distanceMeters);

            shooter.setShooter(shooterVelocity);
            shooter.switchBaffle(hoodAngle);

        } else {
            shooter.setShooter(0);
            shotsFired = 0;
        }
    }

    private void processShotQueue() {
        if (!shooterEnabled) {
            firing = false;
            queuedShots = 0;
            shotsFired = 0;
            return;
        }

        if (firing) {
            if (shotTimer.milliseconds() > intertimeMs) {
                firing = false;
                if (queuedShots == 0) {
                    shotsFired = 0;
                }
            }
            return;
        }

        if (queuedShots <= 0){
            return;
        }

        double targetVelForShot = shooterVelocity;
        int nextIndex = shotsFired + 1;

        if (nextIndex == 1) {
            if(distanceMeters <= 3.0){
                shooter.switchBaffle(hoodAngle-0.1);
            }
        }
        if (nextIndex == 2) {
            if(distanceMeters <= 3.0){
                shooter.switchBaffle(hoodAngle-0.4);
            }
            targetVelForShot += velocityTrim1;
        }
        if (nextIndex >= 3){
            if(distanceMeters <= 3.0){
                shooter.switchBaffle(0.0);
                targetVelForShot += 2*velocityTrim2+2000;
                sleep(10);
            }else{
                shooter.switchBaffle(hoodAngle-0.15);
                targetVelForShot += velocityTrim2;
            }
        }


        if (Math.abs(shooter.getAverageVelocity() - targetVelForShot) > 60) {
            shooter.setShooter(targetVelForShot);
        }
        if (shotsFired == 0) {
            shooter.switchBaffle(hoodAngle);
        }

        transfer.pushOnce();
        shotTimer.reset();
        firing = true;
        queuedShots--;
        shotsFired++;
        if(shotsFired == 3){
            shooterEnabled = false;
            intakeON = true;
            shooter.closeGate();
        }
    }

    private int computeIntertimeMs(double distanceMeters) {

        if (distanceMeters <= 3.0) {
            // 1.3m -> 30ms, 3.0m -> 150ms
            double slope = (30.0 - 20.0) / (3.0 - 1.3);
            ms = 20.0 + slope * (distanceMeters - 1.3);
            velocityTrim1 = SuperShooter.f(1210.88831,-5114.79221,6329.71883,distanceMeters);
            velocityTrim2 = SuperShooter.f(3737.30959,-16815.2023,20372.589,distanceMeters);
        } else {
            ms = 200;
            velocityTrim1 = SuperShooter.l(22282.6087,-69632.6087,distanceMeters);
            velocityTrim2 = SuperShooter.l(50724.6377,-160724.638,distanceMeters)+1000;
            /*
            double slope = (300.0 - 200.0) / (3.38 - 3.0);
            ms = 200.0 + slope * (distanceMeters - 3.0);
            velocityTrim1 = 0.0;
            velocityTrim2 = 0.0;
             */
        }
        return (int) Math.round(Range.clip(ms, 40, 350));
    }
    public double getSmoothedVelocity() {
        VelocityQueue.addLast(shooter.getAverageVelocity());
        if (VelocityQueue.size() > SMOOTH_WINDOW) {
            VelocityQueue.removeFirst();
        }
        double sum = 0;
        for (double d : VelocityQueue) {
            sum += d;
        }
        double smoothed = sum / VelocityQueue.size();
        return smoothed;
    }
    private void pushTelemetry(Pose2D current) {
        joinedTelemetry.addData("ShooterEnabled", shooterEnabled);
        joinedTelemetry.addData("QueuedShots", queuedShots);
        joinedTelemetry.addData("Firing", firing);
        joinedTelemetry.addData("ShooterVelTarget", shooterVelocity);
        joinedTelemetry.addData("Motor1Velo", shooter.getMotor1Velocity());
        joinedTelemetry.addData("Motor2Velo", shooter.getMotor2Velocity());
        joinedTelemetry.addData("distanceInches", distanceInches);
        joinedTelemetry.addData("distanceMeters", distanceMeters);
        joinedTelemetry.addData("hoodAngle", hoodAngle);
        joinedTelemetry.addData("heading", current.getHeading(AngleUnit.DEGREES));
        joinedTelemetry.addData("targetHeading", targetHeadingDeg);
        joinedTelemetry.addData("headingError", targetHeadingDeg - current.getHeading(AngleUnit.DEGREES));
        joinedTelemetry.update();

        telemetry.addData("BallCount", transfer.ballcontain);
        telemetry.addData("Queue", queuedShots);
        telemetry.addData("Firing", firing);
        telemetry.addData("distanceMeters", distanceMeters);
        telemetry.addData("x", current.getX(DistanceUnit.INCH));
        telemetry.addData("y", current.getY(DistanceUnit.INCH));
        telemetry.addData("EndX", autoEndX);
        telemetry.addData("EndY", autoEndY);
        telemetry.addData("EndH", autoEndH);
        telemetry.update();
    }
}