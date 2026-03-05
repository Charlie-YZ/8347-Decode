package teamcode.common;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;

//未测试 未使用
@Configurable
public class panelsConst {
    public static double SHOOTER_KS = 0.06;
    public static double SHOOTER_KV = 0.000365;
    public static double SHOOTER_KP = 32;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.95;
    public static double SHOOTER_KF = 12.5;
    public static Pose TELE_START = new Pose(41,19, 180);
    public static Pose TELE_RED_RESTART = new Pose(-64,-64, 0);
    public static Pose TELE_BLUE_RESTART = new Pose(134.17,144-134.33, 180);

    public static Pose BLUE_GOAL = new Pose(8, 138);
    public static Pose RED_GOAL = new Pose(144-8, 138);

    public static Pose AUTO_END = new Pose();

}
