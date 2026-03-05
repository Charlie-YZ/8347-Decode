package pedroPathing.Auto;

import static android.os.SystemClock.sleep;
import static teamcode.common.robotConstants.autoEndH;
import static teamcode.common.robotConstants.autoEndX;
import static teamcode.common.robotConstants.autoEndY;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import pedroPathing.Constants.Constants;
import teamcode.subsystem.AutoVision;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.SuperShooter;
import teamcode.subsystem.Transfer;

/// 加结束
@Autonomous
public class Blue_Front_12release9 extends OpMode {
    ///加
    private int tagID = 3;
    private int RID = 3;
    private boolean transfer1 = false;
    private Drivetrain drivetrain;
    private Intake intake;
    private SuperShooter shooter;
    private Transfer transfer;
    private AutoVision autovision;
    private boolean lastRBState = false;
    private boolean lastLBState = false;
    private boolean shooterON = true;
    private boolean intakeON = false;
    private boolean transferAuto = true;
    private int DEBOUNCE_TIME = 200;
    private boolean isStopRequested =false;
    public int remainingShots = 0;
    public int remainingTurns = 0;
    public double shooterVelocity = 0;
    public double hoodangle = 0;
    public double Velocity1 = 0;
    public double Velocity2 = 0;
    public int intertime = 10;
    private boolean shooting = false;


    private boolean readyToGo = false;
    ///加结束
    private Follower follower;
    private Timer pathTimer, actionTimer, OpmodeTimer;
    private int pathState;

    public PathChain Path1;//扫tag
    public PathChain Path2;//发射
    public PathChain Path3;//到一号位
    public PathChain Path4;//吸一号球
    public PathChain Path5;//回发射位置，发射
    public PathChain Path6;//到二号位
    public PathChain Path7;//吸二号球
    public PathChain Path8;//吸二号球
    public PathChain Path9;//结束
    public PathChain Path10;//吸一号球继续
    public PathChain Path11;//吸二号球继续
    public PathChain Path12;//到发射位，发射
    public PathChain Path13;//到发射位，发射
    public PathChain Path14;//到发射位，发射

    private void rapidFireSet(){
        shooterVelocity = 1240;
        intertime = 20;
        hoodangle = 0.05;
        Velocity1 = 100;
        Velocity2 = 200;
        shooting = true;
    }
    private void accurateFireSet(){
        shooterVelocity = 1300;
        intertime = 20;
        hoodangle = 0.05;
        Velocity1 = 100;
        Velocity2 = 200;
        shooting = true;
    }

    private void autoShootBall(){
        shooter.setShooter(Math.max(shooterVelocity,500));
        shooter.openGate();
        intake.stop();
        sleep(300);
        //autoAlign()
        while(remainingShots > 0){
            transfer.pushOnce();
            //transfer.update();
            if (remainingShots==2){
                shooter.setShooter(shooterVelocity+Velocity1);}
            if (remainingShots==1){
                shooter.setShooter(shooterVelocity+Velocity2);}
            if(!transfer.isRunning()){
                remainingShots--;
                sleep( intertime);
            }
        }
        sleep(400);
        intakeON = true;
        shooter.closeGate();
        shooter.setShooter(500);
        shooterON = false;
    }
    private void autoTransfer(int position){
        //shooter.setShooter(shooterVelocity-0.30);
        if(tagID <= 3){
            if(tagID == 0){RID = 2;}
            else if(tagID == 1){RID = 1;}
            else if(tagID == 2){RID = 0;}

            remainingTurns = RID - position;
            if(remainingTurns<0){remainingTurns+=3;}
            if(remainingTurns>=3){remainingTurns-=3;}

            while(remainingTurns > 0){
                transfer.pushOnce();
                //transfer.update();
                if(!transfer.isRunning()){
                    remainingTurns--;
                }
            }
            shooter.setShooter(shooterVelocity+0.02);
        }
    }


    private void buildPath() {
        Path1 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-116.725, 132.418),
                                new Pose(144-95.791, 120.769),
                                new Pose(144-90.302, 97.968)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-216.5+360), Math.toRadians(140))

                .build();

        Path2 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-90.302, 97.968),
                                new Pose(144-89.164, 85.937),
                                new Pose(144-97.148, 85.148)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(140), Math.toRadians(180))

                .build();

        Path3 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-97.148, 85.148),

                                new Pose(144-119.715, 84.894)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))

                .build();

        Path4 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-119.715, 84.894),
                                new Pose(144-97.451, 80.544),
                                new Pose(144-119.407, 73.195)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))

                .build();

        Path5 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-119.407, 73.195),

                                new Pose(144-90.032, 97.998)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(140))

                .build();

        Path6 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-90.032, 97.998),
                                new Pose(144-80.315, 62.982),
                                new Pose(144-96.872, 61.267)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(140), Math.toRadians(182))

                .build();

        Path7 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-96.872, 61.267),

                                new Pose(144-126.258, 60.690)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(182), Math.toRadians(180))

                .build();

        Path13 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-126.258, 60.690),
                                new Pose(144-104.081, 66.265),
                                new Pose(144-119.151, 72.538)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))

                .build();

        Path8 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-119.151, 72.538),

                                new Pose(144-90.015, 97.848)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(140))

                .build();

        Path9 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-90.015, 97.848),
                                new Pose(144-75.443, 39.317),
                                new Pose(144-97.437, 36.981)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(140), Math.toRadians(185))

                .build();

        Path10 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-97.437, 36.981),

                                new Pose(144-126.113, 36.679)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(185), Math.toRadians(180))

                .build();

        Path14 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-126.113, 36.679),
                                new Pose(144-101.661, 68.484),
                                new Pose(144-119.515, 72.511)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))

                .build();

        Path11 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-119.515, 72.511),

                                new Pose(144-90.073, 97.736)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(140))

                .build();

        Path12 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-90.073, 97.736),

                                new Pose(144-113.758, 70.121)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(140), Math.toRadians(180))

                .build();
    }



    public void autonomousPathUpdate(){
        switch (pathState){
            case 0 ://T1R1
                follower.followPath(Path1);
                /// 准备
                rapidFireSet();
                ///
                shooter.setShooter(shooterVelocity);
                shooter.switchBaffle(hoodangle);
                intake.stop();
                setPathState(1);
                break;

            case 1 ://S1
                shooterON = true;
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        sleep(700);
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(2);
                    break;
                }

            case 2:
                if(!shooterON) {
                    shooting = false;
                    follower.followPath(Path2);
                    setPathState(3);
                }
                break;


            case 3 ://T2
                if(!follower.isBusy()){
                    intake.autoballintake();
                    follower.followPath(Path3);
                    setPathState(4);
                }
                break;


            case 4 ://Z1
                if(!follower.isBusy()){
                    follower.followPath(Path4);
                    setPathState(5);
                }
                break;

            case 5 ://R2
                if(!follower.isBusy()){
                    follower.followPath(Path5);
                    intake.stop();
                    /// 分色
                    accurateFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    setPathState(6);
                }
                break;

            case 6 ://S2
                shooterON = true;
                if(!follower.isBusy() && !transfer.isRunning()){
                    /*
                    sleep(2000);
                     */
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(7);
                    break;
                }

            case 7 :
                if(!shooterON){
                    shooting = false;
                    follower.followPath(Path6);
                    setPathState(8);
                }
                break;

            case 8://T3
                if(!follower.isBusy()){
                    intake.autoballintake();
                    follower.followPath(Path7);
                    setPathState(40);
                }
                break;

            case 40://Z2
                if(!follower.isBusy()){
                    intake.autoballintake();
                    follower.followPath(Path13);
                    setPathState(9);
                }
                break;

            case 9://R3
                if(!follower.isBusy()){
                    follower.followPath(Path8);
                    intake.stop();
                    /// 分色
                    accurateFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    setPathState(10);
                }
                break;

            case 10 ://S3
                shooterON = true;
                if(!follower.isBusy() && !transfer.isRunning()){
                    /*
                    sleep(2000);
                     */
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(11);
                    break;
                }

            case 11 :
                if(!shooterON) {
                    shooting = false;
                    follower.followPath(Path9);
                    setPathState(12);
                }
                break;

            case 12 ://T4
                if(!follower.isBusy()) {
                    intake.autoballintake();
                    follower.followPath(Path10);
                    setPathState(41);
                }
                break;

            case 41://Z3
                if(!follower.isBusy()) {
                    intake.autoballintake();
                    follower.followPath(Path14);
                    setPathState(14);
                }
                break;

            case 14 ://R4
                if(!follower.isBusy()) {
                    follower.followPath(Path11);
                    intake.stop();
                    /// 分色
                    accurateFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    setPathState(15);
                }
                break;

            case 15 ://S4
                shooterON = true;
                if(!follower.isBusy() && !transfer.isRunning()){
                    /*
                    sleep(2000);
                     */
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(16);
                    break;
                }

            case 16 :
                if(!shooterON) {
                    shooting = false;
                    follower.followPath(Path12);
                    setPathState(-1);
                }
                break;

        }
    }

    public void setPathState(int pstate) {
        pathState = pstate;
        pathTimer.resetTimer();
    }

    @Override
    public void loop() {
        follower.update();
        autonomousPathUpdate();

        autoEndX = follower.getPose().getX();
        autoEndY = follower.getPose().getY();
        autoEndH = follower.getPose().getHeading();

        telemetry.addData("Path State",pathState);
        telemetry.addData("autoEndX",autoEndX);
        telemetry.addData("autoEndY",autoEndY);
        telemetry.addData("autoEndH",autoEndH);
        telemetry.addData("Tag ID",tagID+21);
        telemetry.update();
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        OpmodeTimer = new Timer();
        OpmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(144-116.81532147742818, 131.98358413132695, Math.toRadians(180-216.5+360)));
        buildPath();
        drivetrain = new Drivetrain(
                hardwareMap.get(DcMotor.class, "front_left_drive"),
                hardwareMap.get(DcMotor.class, "front_right_drive"),
                hardwareMap.get(DcMotor.class, "back_left_drive"),
                hardwareMap.get(DcMotor.class, "back_right_drive"),
                hardwareMap.get(IMU.class, "imu"));

        intake   = new Intake(hardwareMap.get(DcMotor.class, "intake_motor"),
                hardwareMap.get(Servo.class, "servo1"),
                hardwareMap.get(Servo.class, "servo2"));

        shooter  = new SuperShooter(hardwareMap.get(DcMotorEx.class, "shooter_motor1"),
                hardwareMap.get(DcMotorEx.class, "shooter_motor2"),
                hardwareMap.get(Servo.class, "gate_servo"),
                hardwareMap.get(Servo.class, "baffle_servo"));

        transfer = new Transfer(hardwareMap.get(DcMotor.class, "transfer_motor"),
                hardwareMap.get(DigitalChannel.class, "switch1"),
                hardwareMap.get(DigitalChannel.class, "switch2"),
                gamepad2.dpad_left);

        autovision   = new AutoVision(hardwareMap.get(Limelight3A.class, "limelight"));
    }

    @Override
    public void start(){

        OpmodeTimer.resetTimer();

        shooter.closeGate();

        setPathState(0);

        new Thread(() -> {
            while (!isStopRequested) {  // 使用 !isStopRequested() 检查 OpMode 是否活跃
                transfer.transferBall1(gamepad2.dpad_right, shooterON);
                sleep(20);  // 每 20ms 休眠一次
            }
        }).start();
        new Thread(() -> {
            while (!isStopRequested) {  // 使用 !isStopRequested() 检查 OpMode 是否活跃
                tagID = Math.min(autovision.getID(),tagID);
                sleep(20);  // 每 20ms 休眠一次
            }
        }).start();
    }
    @Override
    public void stop(){
        isStopRequested = true;
        follower.breakFollowing();
        autoEndX = follower.getPose().getX();
        autoEndY = follower.getPose().getY();
        autoEndH = follower.getPose().getHeading();
    }
}