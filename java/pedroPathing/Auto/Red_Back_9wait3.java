package pedroPathing.Auto;

import static android.os.SystemClock.sleep;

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
import com.qualcomm.robotcore.util.ElapsedTime;

import pedroPathing.Constants.Constants;
import teamcode.subsystem.AutoVision;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.SuperShooter;
import teamcode.subsystem.Transfer;

/// 加结束
@Autonomous
public class Red_Back_9wait3 extends OpMode {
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
    public int intertime = 300;
    private boolean shooting = false;
    private ElapsedTime waitTimer = new ElapsedTime();

    private boolean nextStep = false;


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
    public PathChain Path14;//吸一号球继续
    public PathChain Path15;//吸二号球继续
    public PathChain Path16;//到发射位，发射
    public PathChain Path17;//到发射位，发射
    public PathChain Path18;//到发射位，发射
    public PathChain Path19;//到发射位，发射
    public PathChain Path20;//到发射位，发射
    public PathChain Path21;//到发射位，发射
    public PathChain Path22;//到发射位，发射


    private void rapidFireSet(){
        shooterVelocity = 1900;
        intertime = 300;
        hoodangle = 0.7;
        Velocity1 = 0;
        Velocity2 = 0;
        shooting = true;
    }
    private void accurateFireSet(){
        shooterVelocity = 1900;
        intertime = 300;
        hoodangle = 0.7;
        Velocity1 = 0;
        Velocity2 = 0;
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
                        new BezierLine(
                                new Pose(79.678, 9.381),

                                new Pose(84.899, 14.551)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(75))

                .build();

        Path2 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(84.899, 14.551),

                                new Pose(127.876, 25.183)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(75), Math.toRadians(-90))

                .build();

        Path3 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(127.876, 25.183),
                                new Pose(135.401, 25.149),
                                new Pose(134.892, 10.512)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(-90), Math.toRadians(-90))

                .build();

        Path4 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(134.892, 10.512),

                                new Pose(101.134, 15.479)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))

                .build();

        Path5 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(101.134, 15.479),

                                new Pose(84.918, 14.381)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(60))

                .build();

        Path6 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(84.918, 14.381),
                                new Pose(92.055, 36.042),
                                new Pose(104.276, 36.984)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(60), Math.toRadians(0))

                .build();

        Path7 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(104.276, 36.984),

                                new Pose(123.187, 37.088)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path8 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(123.187, 37.088),

                                new Pose(84.731, 14.397)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(67))

                .build();

        Path9 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(84.731, 14.397),

                                new Pose(129.272, 33.232)
                        )
                ).setConstantHeadingInterpolation(Math.toRadians(67))

                .build();

        Path10 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(129.272, 33.232),

                                new Pose(84.717, 14.507)
                        )
                ).setConstantHeadingInterpolation(Math.toRadians(67))

                .build();

        Path11 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(84.717, 14.507),

                                new Pose(99.331, 28.147)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(67), Math.toRadians(90))

                .build();

    }



    public void autonomousPathUpdate(){
        switch (pathState){
            /*
            case 0 :
                follower.followPath(Path1);
                /// 准备
                rapidFireSet();
                shooter.setShooter(shooterVelocity);
                shooter.switchBaffle(hoodangle);
                intake.ballouttake();
                ///
                setPathState(1);
                break;
            case 1 ://第一次发射
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        sleep(500);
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


            case 3 :
                if(!follower.isBusy()){
                    follower.followPath(Path3);
                    setPathState(4);
                }
                break;


            case 4 :
                if(!follower.isBusy()){
                    follower.followPath(Path4);
                    setPathState(5);
                }
                break;

            case 5 :
                if(!follower.isBusy()){
                    follower.followPath(Path5);
                    setPathState(6);
                }
                break;

            case 6 :
                if(!follower.isBusy()){
                    follower.followPath(Path6);
                    setPathState(7);
                }
                break;

            case 7 :
                if(!follower.isBusy()){
                    follower.followPath(Path7);
                    setPathState(8);
                }
                break;
            case 8 :
                if(!follower.isBusy()){
                    follower.followPath(Path8);
                    setPathState(9);
                }
                break;
            case 8 :
                if(!follower.isBusy()){
                    follower.followPath(Path8);
                    setPathState(9);
                }
                break;


            case 5 :
                if(!follower.isBusy()){
                    autoTransfer(2);
                    follower.followPath(Path5);
                    intake.stop();
                    /// 分色
                    accurateFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    setPathState(6);
                }
                break;

            case 6 ://第二次发射
                shooterON = true;
                if(!follower.isBusy() && !transfer.isRunning()){

                    sleep(2000);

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

            case 8:
                if(!follower.isBusy()){
                    follower.followPath(Path7);
                    setPathState(9);
                }
                break;*/

            case 0://R1
                follower.followPath(Path1);
                /// 准备
                rapidFireSet();
                shooter.setShooter(shooterVelocity);
                shooter.switchBaffle(hoodangle);
                sleep(1000);
                ///
                setPathState(30);
                break;

            case 30://S1
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(1);
                }
                break;

            case 1:
                if(!shooterON){
                    follower.followPath(Path2);
                    setPathState(2);
                }
                break;
            case 2://T1
                intake.autoballintake();
                if(!follower.isBusy()){
                    follower.followPath(Path3);
                    setPathState(3);
                }
                break;
            case 3://R2
                if(!follower.isBusy()){
                    follower.followPath(Path4);
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    ///
                    setPathState(4);
                }
                break;
            case 4:
                if(!follower.isBusy()){
                    follower.followPath(Path5);
                    setPathState(31);
                }
                break;
            case 31://S2
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(5);
                }
                break;
            case 5:
                if(!shooterON){
                    follower.followPath(Path6);
                    setPathState(6);
                }
                break;
            case 6:
                if(!follower.isBusy()){
                    follower.followPath(Path7);
                    setPathState(7);
                }
                break;

            case 7:
                if(!follower.isBusy()){
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    ///
                    follower.followPath(Path8);
                    setPathState(32);
                }
                break;
            case 32://S3
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(8);
                }
                break;
            case 8:
                if(!shooterON){
                    follower.followPath(Path9);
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
        if(pathTimer.getElapsedTimeSeconds() > 5.0){
            nextStep = true;
        }else{
            nextStep = false;
        }
        follower.update();
        autonomousPathUpdate();
        /// 加



        telemetry.addData("Path State",pathState);
        telemetry.addData("x",follower.getPose().getX());
        telemetry.addData("y",follower.getPose().getY());
        telemetry.addData("Heading",follower.getPose().getHeading());
        telemetry.addData("Tag ID",tagID+21);
        telemetry.addData("Timer",pathTimer.getElapsedTimeSeconds());
        telemetry.addData("Next",nextStep);
        telemetry.update();
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        OpmodeTimer = new Timer();
        OpmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(79.67793860840541, 9.380821917808232, Math.toRadians(90)));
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
    public void stop(){isStopRequested = true;}}
