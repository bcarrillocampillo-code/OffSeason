package frc.robot.subsystems.SwerveDrive;

import static edu.wpi.first.units.Units.Microseconds;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.Robot;

import java.awt.Desktop;
import java.time.Period;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.PhotonUtils;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import swervelib.SwerveDrive;
import swervelib.telemetry.SwerveDriveTelemetry;


/**
 * Example PhotonVision class to aid in the pursuit of accurate odometry. Taken from
 * https://gitlab.com/ironclad_code/ironclad-2024/-/blob/master/src/main/java/frc/robot/vision/Vision.java?ref_type=heads
 */
public class Vision extends SubsystemBase
{

  NetworkTableEntry v_limelightx;
  NetworkTableEntry v_limelightValidTarget;
  NetworkTableEntry v_limelightTargetID;
  private final SwerveDrive         swerveDrive;

  Pose2d aprilPose;

  private final SwerveSubsystem swerveSubsystem;

  public Vision (SwerveSubsystem swerveSubsystem) {

    this.swerveSubsystem = swerveSubsystem;

    NetworkTable limeLighTable = NetworkTableInstance.getDefault().getTable("limelight");
    v_limelightx = limeLighTable.getEntry("tx");
    v_limelightValidTarget = limeLighTable.getEntry("tv");
    v_limelightTargetID = limeLighTable.getEntry("priorityid");
    limeLighTable.getEntry("pipeline").setNumber(0);

    swerveDrive = swerveSubsystem.getSwerveDrive();

  }

  public int aprilid () {
    return (int) NetworkTableInstance.getDefault().getTable("limelight").getEntry("tid").getDouble(0);
  }

  public int tvlime () {
    return (int) NetworkTableInstance.getDefault().getTable("limelight").getEntry("tv").getDouble(0.0);
  }

  public void tagpose () {
    if (aprilid() > 0){
      aprilPose = Constants.layout.getTagPose(aprilid()).get().toPose2d();
    } else {
      aprilPose = Constants.layout.getTagPose(10).get().toPose2d();
    }
  }

  public double yawRobot() {
    return swerveDrive.getYaw().getDegrees();

  }

  public Pose2d finalpose() {
    Translation2d offset = new Translation2d(-1.0, 0.0);
    Translation2d targetPosition = aprilPose.getTranslation().plus(offset);
    return new Pose2d(targetPosition, Rotation2d.fromDegrees(yawRobot()));
  }

  public void periodic () {
    tagpose();
    imprimir();
    
  }

  

  public Pose2d poseSwe () {
    return swerveDrive.getPose();
  }

  public void imprimir () {

    double dontSee = 0;


    if (aprilid() > 0) {
      SmartDashboard.putNumber("id april", aprilid());
      SmartDashboard.putNumber("X april", finalpose().getX());
      SmartDashboard.putNumber("Y april", finalpose().getY());
    } else {
      SmartDashboard.putNumber("no se detecta a", dontSee);
      SmartDashboard.putNumber("no se detecta ax", dontSee);
      SmartDashboard.putNumber("no se deteca ay ", dontSee);
    }

  }



}

