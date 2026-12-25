package frc.robot;

import com.marswars.logging.MwLog;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.localization.LocalizationSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class Mechanism3dViz {

    private static final Pose3d HOOD_POSE_OFFSET =
            new Pose3d(-0.177, 0.0, 0.579, new Rotation3d(0.0, 0.0, 0.0));
    private static final double HOOD_HOME_POSITION = Units.degreesToRadians(81.170);

    private static final Pose3d INTAKE_POSE_OFFSET =
            new Pose3d(0.0, 0.0, 0.0, new Rotation3d(0.0, 0.0, 0.0));
    private static final double INTAKE_HOME_POSITION = Units.degreesToRadians(11.0);
    private static final double INTAKE_STORE_POSITION = Units.degreesToRadians(95.0);
    private static final double INTAKE_RANGE = INTAKE_STORE_POSITION - INTAKE_HOME_POSITION;

    // Moving parts of the Robot_2026_Championship model: pivot points in meters from the center of
    // the robot on the floor, matching the model's config.json. In AdvantageScope, give the robot
    // one component source, Mechanism3dViz/ChampsComponents. The poses above are for the older
    // Robot_2026_Mainbot model.
    private static final Translation3d CHAMPS_INTAKE_PIVOT =
            new Translation3d(0.2946, 0.3350, 0.1921);
    private static final Translation3d CHAMPS_HOOD_PIVOT =
            new Translation3d(-0.2667, -0.3327, 0.4890);
    private static final Translation3d CHAMPS_HOPPER_OUT =
            new Translation3d(0.0971, 0.3620, 0.4128);
    private static final double CHAMPS_HOOD_HOME = Units.degreesToRadians(90.0);
    // The intake arm pushes the hopper walls back as it stores
    private static final double CHAMPS_HOPPER_ARM = 0.318;
    private static final double CHAMPS_HOPPER_TRAVEL = 0.299;

    static Pose3d robot_pose_ = new Pose3d();
    static Pose3d hood_pose_ = HOOD_POSE_OFFSET;
    static Pose3d intake_pose_ = new Pose3d();
    static Pose3d climber_pose_ = new Pose3d();
    static Pose3d[] champs_poses_ = new Pose3d[0];

    /**
     * Publishes the current poses of the robot and mechanisms to DogLog for visualization in
     * AdvantageScope 3D Field
     */
    public static void publish() {
        updateRobotPose();
        updateHoodPose();
        updateIntakePose();
        updateChampsPoses();

        MwLog.log("Mechanism3dViz/BasePose", robot_pose_);
        MwLog.log("Mechanism3dViz/HoodPose", hood_pose_);
        MwLog.log("Mechanism3dViz/IntakePose", intake_pose_);
        MwLog.log("Mechanism3dViz/ClimberPose", climber_pose_);
        MwLog.log("Mechanism3dViz/ChampsComponents", champs_poses_);
    }

    /**
     * Updates the pose of the robot based on its current field pose. The pitch of the robot will
     * change as the climber flip joint moves.
     */
    private static void updateRobotPose() {
        // Apply 5 degree deadband - robot doesn't start to flip until after 5 degrees
        robot_pose_ = new Pose3d(LocalizationSubsystem.getInstance().getFieldPose());
    }

    /** Updates the pose of the hood mechanism based on its current angle. */
    private static void updateHoodPose() {
        double hood_angle = ShooterSubsystem.getInstance().getLaunchAngle() - HOOD_HOME_POSITION;
        hood_pose_ =
                new Pose3d(HOOD_POSE_OFFSET.getTranslation(), new Rotation3d(0.0, hood_angle, 0.0));
    }

    /** Updates the pose of the intake mechanism based on its current position. */
    private static void updateIntakePose() {
        double intake_angle = IntakeSubsystem.getInstance().getPivotAngle() - INTAKE_HOME_POSITION;
        double intake_ratio = intake_angle / INTAKE_RANGE;
        intake_pose_ =
                INTAKE_POSE_OFFSET.transformBy(
                        new Transform3d(-0.3 * intake_ratio, 0.0, 0.0, Rotation3d.kZero));
    }

    /**
     * Updates the moving parts of the Championship robot's model, in the order its config.json
     * lists them: intake, hood, hopper walls.
     */
    private static void updateChampsPoses() {
        double intake_angle = IntakeSubsystem.getInstance().getPivotAngle();
        double hood_angle = ShooterSubsystem.getInstance().getLaunchAngle() - CHAMPS_HOOD_HOME;
        double hopper_pushed_in =
                Math.min(CHAMPS_HOPPER_TRAVEL, CHAMPS_HOPPER_ARM * (1.0 - Math.cos(intake_angle)));
        champs_poses_ =
                new Pose3d[] {
                    new Pose3d(CHAMPS_INTAKE_PIVOT, new Rotation3d(0.0, -intake_angle, 0.0)),
                    new Pose3d(CHAMPS_HOOD_PIVOT, new Rotation3d(0.0, hood_angle, 0.0)),
                    new Pose3d(
                            CHAMPS_HOPPER_OUT.minus(new Translation3d(hopper_pushed_in, 0.0, 0.0)),
                            Rotation3d.kZero)
                };
    }
}
