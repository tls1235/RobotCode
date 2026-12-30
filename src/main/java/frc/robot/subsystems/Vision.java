package frc.robot.subsystems;

import java.util.Arrays;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;

import frc.robot.Constants;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Vision extends SubsystemBase {
  private static Vision instance = new Vision();

  // Must match the camera nickname in the PhotonVision UI
  private final PhotonCamera m_camera = new PhotonCamera("TESTCAMERA");
  private final PhotonPoseEstimator m_estimator = new PhotonPoseEstimator(Constants.VisionConstants.kTagLayout, Constants.VisionConstants.kRobotToCam);
  private final Field2d m_field = new Field2d();

  private boolean m_hasTarget = false;
  private double m_yawDegrees = 0;
  private boolean m_hasPose = false;
  private Pose2d m_fieldPose = new Pose2d();
  private int generalCounter = 0;
  private int frameBuffer = 3;
  private double[][] positions = new double[frameBuffer][2];
  private double[] averagePosition = new double[2];

  private Vision() {
    SmartDashboard.putData("Vision/Field", m_field);
    Arrays.fill(positions, 0);
  }

  public static Vision getInstance() {
    if (instance == null) {
      instance = new Vision();
    }
    return instance;
  }

  @Override
  public void periodic() {
    // Process every frame received since the last loop, oldest first (the last one is the newest)
    for (var result : m_camera.getAllUnreadResults()) {
      // Target info for aiming
      m_hasTarget = result.hasTargets();
      if (m_hasTarget) {
        m_yawDegrees = result.getBestTarget().getYaw();
      }

      // Field position: try the multi-tag estimate first, fall back to a single tag
      Optional<EstimatedRobotPose> estimate = m_estimator.estimateCoprocMultiTagPose(result);
      if (estimate.isEmpty()) {
        estimate = m_estimator.estimateLowestAmbiguityPose(result);
      }
      if (estimate.isPresent()) {
        m_fieldPose = estimate.get().estimatedPose.toPose2d();
        m_hasPose = true;
        m_field.setRobotPose(m_fieldPose);
      }
    }

    positions[generalCounter][0] = m_fieldPose.getX();
    positions[generalCounter][1] = m_fieldPose.getY();
    if (generalCounter < frameBuffer) {
      generalCounter++;
    } else {
      generalCounter = 0;
    }

    averagePosition[0] = 0;
    averagePosition[1] = 0;

    for (int i = 0; i < generalCounter; i++) {
      averagePosition[0] += positions[i][0];
      averagePosition[1] += positions[i][1];
    }

    averagePosition[0] /= frameBuffer;
    averagePosition[1] /= frameBuffer;

    SmartDashboard.putBoolean("Vision/Camera Connected", m_camera.isConnected());
    SmartDashboard.putBoolean("Vision/Has Target", hasTarget());
    SmartDashboard.putNumber("Vision/Yaw (deg)", m_yawDegrees);
    SmartDashboard.putBoolean("Vision/Has Pose", m_hasPose);
    SmartDashboard.putNumber("Vision/Pose X (m)", m_fieldPose.getX());
    SmartDashboard.putNumber("Vision/Pose Y (m)", m_fieldPose.getY());
    SmartDashboard.putNumber("Vision/Pose Heading (deg)", m_fieldPose.getRotation().getDegrees());
    SmartDashboard.putNumber("Vision/Pose X (m) average", averagePosition[0]);
    SmartDashboard.putNumber("Vision/Pose Y (m) average", averagePosition[1]);
  }

  /** True only if the camera is connected and the latest frame contained a target. */
  public boolean hasTarget() {
    return m_hasTarget && m_camera.isConnected();
  }

  public double getYawDegrees() {
    return m_yawDegrees;
  }

  /** True once at least one field pose has been estimated since boot. */
  public boolean hasPose() {
    return m_hasPose;
  }

  /** Last field pose estimated from the tags (vision only; stale if no tag is currently visible). */
  public Pose2d getFieldPose() {
    return m_fieldPose;
  }
}
