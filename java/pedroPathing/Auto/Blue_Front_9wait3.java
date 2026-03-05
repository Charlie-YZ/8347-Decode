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
import com.qualcomm.robotcore.util.ElapsedTime;

import pedroPathing.Constants.Constants;
import teamcode.subsystem.AutoVision;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.SuperShooter;
import teamcode.subsystem.Transfer;


/// 加结束
@Autonomous
public class Blue_Front_9wait3 extends OpMode {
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
    private ElapsedTime waitTimer = new ElapsedTime();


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
                        new BezierLine(
                                new Pose(144-116.756, 132.077),

                                new Pose(144-92.657, 96.492)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-36.5), Math.toRadians(180-44))

                .build();

        Path2 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-92.657, 96.492),
                                new Pose(144-81.555, 61.618),
                                new Pose(144-96.375, 59.417)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-44), Math.toRadians(180))

                .build();

        Path3 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-96.375, 59.417),

                                new Pose(144-127.049, 60.097)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))

                .build();

        Path4 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-127.049, 60.097),
                                new Pose(144-93.821, 61.067),
                                new Pose(144-123.219, 71.126)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))

                .build();

        Path5 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-123.219, 71.126),
                                new Pose(144-90.347, 71.725),
                                new Pose(144-92.178, 95.926)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180-43))

                .build();

        Path6 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-92.178, 95.926),
                                new Pose(144-91.755, 71.232),
                                new Pose(144-123.668, 71.208)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-43), Math.toRadians(180))

                .build();

        Path7 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-123.668, 71.208),
                                new Pose(144-118.392, 62.605),
                                new Pose(144-130.239, 51.879)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180-40))

                .build();

        Path8 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-130.239, 51.879),
                                new Pose(144-92.896, 57.348),
                                new Pose(144-92.121, 95.862)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-40), Math.toRadians(180-40))

                .build();

        Path9 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(144-92.121, 95.862),
                                new Pose(144-93.733, 85.317),
                                new Pose(144-99.819, 85.020),
                                new Pose(144-127.263, 84.462)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-40), Math.toRadians(180))

                .build();

        Path10 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-127.263, 84.462),

                                new Pose(144-92.212, 95.565)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180-40))

                .build();

        Path11 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(144-92.212, 95.565),

                                new Pose(144-111.669, 72.237)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(180-40), Math.toRadians(180))

                .build();
        /*
        Path17 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(124.658, 85.751),

                                new Pose(97.773, 97.044)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path18 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(97.773, 97.044),

                                new Pose(99.559, 98.833)
                        )
                ).setConstantHeadingInterpolation(Math.toRadians(0))

                .build();

        Path19 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(99.559, 98.833),

                                new Pose(108.964, 88.918)
                        )
                ).setConstantHeadingInterpolation(Math.toRadians(0))

                .build();

         */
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
                ///
                setPathState(30);
                break;

            case 30://S1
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
            case 3:
                if(!follower.isBusy()){
                    follower.followPath(Path4);
                    setPathState(4);
                }
                break;
            case 4://R1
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
            case 6://T2
                if(!follower.isBusy()&&pathTimer.getElapsedTimeSeconds()>1.5){
                    intake.autoballintake();
                    follower.followPath(Path7);
                    setPathState(7);
                }
                break;
            case 7:
                if(!follower.isBusy()&&pathTimer.getElapsedTimeSeconds()>3.0){
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    intake.ballouttake();
                    ///
                    follower.followPath(Path8);
                    intake.ballouttake();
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
                if(!follower.isBusy()){
                    intake.autoballintake();
                    follower.followPath(Path9);
                    setPathState(9);
                }
                break;

            case 9://R2
                if(!follower.isBusy()){
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    ///
                    follower.followPath(Path10);
                    setPathState(33);
                    intake.ballouttake();
                }
                break;

            case 33://S4
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(10);
                }
                break;

            case 10:
                if(!shooterON){
                    follower.followPath(Path11);
                    setPathState(-1);
                }
                break;
                /*
            case 11://T3
                if(!follower.isBusy()&&pathTimer.getElapsedTimeSeconds()>1.5){
                    intake.autoballintake();
                    follower.followPath(Path12);
                    setPathState(13);
                }
                break;


            case 12:
                if(!follower.isBusy()&&pathTimer.getElapsedTimeSeconds()>3.0){
                    intake.autoballintake();
                    follower.followPath(Path13);
                    setPathState(13);
                }
                break;
            case 13:
                if(!follower.isBusy()&&pathTimer.getElapsedTimeSeconds()>3.0){
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    intake.ballouttake();
                    ///
                    follower.followPath(Path14);
                    setPathState(14);
                }
                break;
            case 14://R3
                if(!follower.isBusy()){
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    intake.ballouttake();
                    ///
                    follower.followPath(Path15);
                    setPathState(33);
                }
                break;

            case 33://S4
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(15);
                }
                break;
            case 15://T4
                if(!shooterON){
                    intake.autoballintake();
                    follower.followPath(Path16);
                    setPathState(16);
                }
                break;
            case 16:
                if(!follower.isBusy()){
                    follower.followPath(Path17);
                    setPathState(17);
                }
                break;
            case 17://R4
                if(!follower.isBusy()){
                    /// 准备
                    rapidFireSet();
                    shooter.setShooter(shooterVelocity);
                    shooter.switchBaffle(hoodangle);
                    intake.ballouttake();
                    ///
                    follower.followPath(Path18);
                    setPathState(34);
                }
                break;
            case 34://S5
                shooterON = true;
                intake.stop();
                if(!follower.isBusy() ){
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(18);
                }
                break;

            case 18:
                if(!shooterON){
                    follower.followPath(Path19);
                    setPathState(19);
                }
                break;*/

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
        /// 加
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
        waitTimer.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(144-116.75616438356161, 132.07671232876714, Math.toRadians(180-36.5)));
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