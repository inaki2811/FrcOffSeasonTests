// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swerve;

import java.util.Optional;

import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.Kinematics;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.utils.CollisionDetector;
import frc.robot.utils.PoseConfidenceTracker;
import frc.robot.utils.LimelightHelpers.PoseEstimate;

/** Add your docs here. */
public class PoseTracker {

private Rotation2d virtualGyro;

private SwerveDrivePoseEstimator swervePoseEstimator;

private SwerveModulePosition[] previousPositions;

private final SwerveDriveKinematics swerveKinematics;

private final StructPublisher<Pose2d> posePublisher = 
            NetworkTableInstance.getDefault()
                    .getStructTopic("RobotPoseStruct", Pose2d.struct)
                    .publish();

private final PoseConfidenceTracker confidenceTracker = new PoseConfidenceTracker();

private final CollisionDetector collisionDetector = new CollisionDetector();    

private boolean initialPoseFromVision = false;  

private boolean visionOn = true;

Swerve swerve;

public PoseTracker(SwerveModulePosition[] initialPosition, SwerveDriveKinematics swerveDriveKinematics){
    this.virtualGyro = new Rotation2d();
    this.previousPositions = initialPosition;    
    this.swerveKinematics = swerveDriveKinematics;
        this.swervePoseEstimator = new SwerveDrivePoseEstimator(
        swerveDriveKinematics,
        virtualGyro,
        initialPosition,
        new Pose2d()
    ); 
}

public void update(SwerveModulePosition[] currentPosition){

    Twist2d twist = swerveKinematics.toTwist2d(previousPositions, currentPosition);

    virtualGyro = virtualGyro.plus(new Rotation2d(twist.dtheta));
    previousPositions = currentPosition;

    swervePoseEstimator.update(virtualGyro, currentPosition);
   
    Pose2d currentPose = getPose2d();


    
    SmartDashboard.putNumber("Robot Position X meters: ", currentPose.getX());
    SmartDashboard.putNumber("Robot Position Y meters: ", currentPose.getY());
    SmartDashboard.putNumber("Robot Heading Degrees: ", currentPose.getRotation().getDegrees());

}

public Pose2d getPose2d(){
    return swervePoseEstimator.getEstimatedPosition();
}

public void resetOdometry(Pose2d newPose){
    swervePoseEstimator.resetPosition(
        virtualGyro, 
        previousPositions, 
        newPose
    );
}
/*
public void forceVisionUpdate(String limelight){

    Optional<PoseEstimate> vision = getVisionEstimate(limelight);

    if (vision.isEmpty()) {
        DriverStation.reportWarning(
            "No se ha podido obtener una posicion de: " + limelight + "para forzar la odometria", 
            false
        );
        return;

    }

    PoseEstimate poseEstimate = vision.get();

    Pose2d pose = new Pose2d(swervePoseEstimator.getEstimatedPosition().getTranslation(), swerve.getRotation2d());

    resetOdometry(pose);

    initialPoseFromVision = true;

    SmartDashboard.putString(
       "Force Reset Pose Source",
            limelight
    );}
*/


}
