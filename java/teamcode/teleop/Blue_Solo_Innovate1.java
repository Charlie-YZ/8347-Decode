package teamcode.teleop;

import static teamcode.common.panelsConst.BLUE_GOAL;
import static teamcode.common.panelsConst.TELE_START;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import teamcode.subsystem.Intake;
import teamcode.subsystem.SuperDrivetrain;
import teamcode.subsystem.SuperShooter;
import teamcode.subsystem.Transfer;
//This code package is developed fully by the programming team of 8347 (namely under the leadership and contribution of Charlie Yang)
//and has ** nothing to do with the other parts of the team or with other teams **.
//The copyright is reserved for the programmer and can only be viewed by a limited group of open-source audience.
@Configurable
@TeleOp(name = "Blue_Solo_Innovate")

public class Blue_Solo_Innovate1 extends LinearOpMode {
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

    private double targetX = BLUE_GOAL.getX();
    private double targetY = BLUE_GOAL.getY();
    private double targetHeadingDeg = 90;

    private double shooterVelocity = 0;
    private double hoodAngle = 0.5;
    public static double shooterVelTrim = 0;
    public static double hoodTrim = 0;
    public static double velocityTrim1 = 20;
    public static double velocityTrim2 = 20;
    private int intertimeMs = 200;
    public static double ms = 20;

    //private int baseVel=500;
    //private double baseAng=0.95;
    private int baseVel=0;
    private double baseAng=0.0;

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

        shooter.closeGate();

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        telemetry.addData(">", "INITIALIZED! Press 'Start' button to begin");
        telemetry.update();

        waitForStart();

        drivetrain.pinPoint.setPosition(new Pose2D(
                DistanceUnit.INCH, TELE_START.getX(), TELE_START.getY(), AngleUnit.DEGREES, TELE_START.getHeading()));

        while (opModeIsActive()) {
            Pose2D current = drivetrain.getPosition();
            targetHeadingDeg = Math.toDegrees(Math.atan2(
                    targetY - current.getY(DistanceUnit.INCH),
                    targetX - current.getX(DistanceUnit.INCH)));
            distanceInches = Math.hypot(
                    targetY - current.getY(DistanceUnit.INCH),
                    targetX - current.getX(DistanceUnit.INCH));
            distanceMeters = distanceInches * 0.0254;

            drivetrain.driveFieldOriented(gamepad1, shooterEnabled, targetHeadingDeg,true);

            maintainShooterAutoByDistance(distanceMeters,distanceInches);
            processShotQueue();

            handleAllianceSwap();   // 检查是否按下X，是的话切换瞄准目标
            handleResetPose();      // 按下开始，重制位置和姿态
            handleShooterToggle();  // 检查按钮，切换自瞄
            handleIntakeControl();  //
            handleShootQueue();     // 射球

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
                targetX = BLUE_GOAL.getX();
                targetY = BLUE_GOAL.getY();
            } else {
                targetX = FIELD_SIZE - BLUE_GOAL.getX();
                targetY = BLUE_GOAL.getY();
            }
        }
    }

    private void handleResetPose() {
        if (gamepad1.startWasPressed()) {
            drivetrain.pinPoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, TELE_START.getX(), TELE_START.getY(), AngleUnit.DEGREES, TELE_START.getHeading()));
        }

    }

    private void handleShooterToggle() {
        if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) {
            shooterEnabled = !shooterEnabled;
            firing = false;
            queuedShots = 0;
            shotsFired = 0;
            shooter.closeGate();
        }
    }

    private void handleIntakeControl() {
        boolean intakeIn = gamepad1.right_trigger > 0.05 || gamepad2.right_trigger > 0.05;
        boolean intakeOut = gamepad1.left_trigger > 0.05 || gamepad2.left_trigger > 0.05;

        if (intakeOut) {
            intake.ballouttake();
        } else {
            intake.ballintake();}
    }

    private void handleShootQueue() {
        if (shooterEnabled && (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed())) {
            // one press => queue a 3-ball burst
            if (!firing && queuedShots == 0) {
                queuedShots = 3;
                shotsFired = 0;
            }
        }
        if (gamepad1.dpad_up) hoodTrim += 0.003;
        if (gamepad1.dpad_down) hoodTrim -= 0.003;
        if (gamepad1.dpadLeftWasPressed()) shooterVelTrim -= 20;
        if (gamepad1.dpadRightWasPressed()) shooterVelTrim += 20;
    }

    private void maintainShooterAutoByDistance(double distanceMeters,double distanceInches) {
        if (shooterEnabled) {
            if(distanceMeters >= 3.0){
                baseVel = Range.clip((int) SuperShooter.l(471.01449, 318.98551, distanceMeters),500,2000);
                baseAng = 0.7;
            }else{
                baseVel = Range.clip((int) SuperShooter.f(84.12564, -53.68704, 1261.19676, distanceMeters),500,2000);
                baseAng = Range.clip(SuperShooter.f(-0.343275, 1.63899, -1.55764, distanceMeters),0.00,1.00);
            }
            shooterVelocity = Range.clip(baseVel + shooterVelTrim, 750, 20000);
            hoodAngle = Range.clip(baseAng + hoodTrim, 0.00, 1.00);
            intertimeMs = computeIntertimeMs(distanceMeters);

            shooter.setShooter(shooterVelocity);
            shooter.switchBaffle(hoodAngle);
            shooter.openGate();
        } else {
            shooter.setShooter(0);
            shooter.closeGate();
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

        if (queuedShots <= 0) return;

        double targetVelForShot = shooterVelocity;
        int nextIndex = shotsFired + 1;
        if (nextIndex == 2) targetVelForShot += velocityTrim1;
        if (nextIndex >= 3) targetVelForShot += velocityTrim2;

        if (Math.abs(shooter.getAverageVelocity() - targetVelForShot) > 60) {
            shooter.setShooter(targetVelForShot);
            //return;
        }

        if (shotsFired == 0) {
            shooter.switchBaffle(hoodAngle);
        }

        transfer.pushOnce();
        shotTimer.reset();
        firing = true;
        queuedShots--;
        shotsFired++;
    }

    private int computeIntertimeMs(double distanceMeters) {

        if (distanceMeters <= 3.0) {
            // 1.3m -> 30ms, 3.0m -> 150ms
            double slope = (30.0 - 20.0) / (3.0 - 1.3);
            ms = 20.0 + slope * (distanceMeters - 1.3);
            velocityTrim1 = SuperShooter.f(1210.88831,-5114.79221,6329.71883,distanceMeters);
            velocityTrim2 = SuperShooter.f(3737.30959,-16815.2023,20372.589,distanceMeters);
        } else {
            ms = SuperShooter.l(72.46377,-132.46377,distanceMeters);
            velocityTrim1 = SuperShooter.l(22282.6087,-69632.6087,distanceMeters);
            velocityTrim2 = SuperShooter.l(50724.6377,-160724.638,distanceMeters);
            /*
            double slope = (300.0 - 200.0) / (3.38 - 3.0);
            ms = 200.0 + slope * (distanceMeters - 3.0);
            velocityTrim1 = 0.0;
            velocityTrim2 = 0.0;
             */
        }
        return (int) Math.round(Range.clip(ms, 30, 350));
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
        telemetry.update();
    }
}