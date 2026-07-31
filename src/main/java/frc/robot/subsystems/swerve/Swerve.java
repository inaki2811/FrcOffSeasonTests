// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swerve;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.BuiltInAccelerometer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Swerve extends SubsystemBase {

    private PoseTracker poseTracker;
     
    private final SwerveModule frontLeftModule =
      new SwerveModule(SwerveConstants.FL_PWR, SwerveConstants.FL_TUR);
    
    private final SwerveModule frontRightModule =
      new SwerveModule(SwerveConstants.FR_PWR, SwerveConstants.FR_TUR);
    
    private final SwerveModule backLeftModule =
      new SwerveModule(SwerveConstants.BL_PWR, SwerveConstants.BL_TUR);
  
    private final SwerveModule backRightModule =
      new SwerveModule(SwerveConstants.BR_PWR, SwerveConstants.BR_TUR);
    

    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      new Translation2d(SwerveConstants.WHEELS_BASE_METERS / 2.0, SwerveConstants.WHEELS_WIDTH_METERS / 2.0),
      new Translation2d(SwerveConstants.WHEELS_BASE_METERS / 2.0, -SwerveConstants.WHEELS_WIDTH_METERS / 2.0),
      new Translation2d(-SwerveConstants.WHEELS_BASE_METERS / 2.0, SwerveConstants.WHEELS_WIDTH_METERS / 2.0),
      new Translation2d(-SwerveConstants.WHEELS_BASE_METERS / 2.0, -SwerveConstants.WHEELS_WIDTH_METERS / 2.0)
      );


    private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);

    private final StructArrayPublisher<SwerveModuleState> swervePublisher =
            NetworkTableInstance.getDefault()
                    .getStructArrayTopic("Detected module states", SwerveModuleState.struct)
                    .publish();

    private final StructArrayPublisher<SwerveModuleState> swerveDesiredStatePublisher =
            NetworkTableInstance.getDefault()
                    .getStructArrayTopic("desiredStates", SwerveModuleState.struct)
                    .publish();

    private Pose2d robotPose = new Pose2d();

    private final BuiltInAccelerometer accelerometer = new BuiltInAccelerometer(); 
    

  
  public Swerve() {
    poseTracker = new PoseTracker(getSwerveModulePositions(), kinematics);

  }


  @Override
  public void periodic() {
    poseTracker.update(getSwerveModulePositions());
    robotPose = poseTracker.getPose2d();

    swervePublisher.set(getSwerveModuleStates());

  } 


  public  SwerveModulePosition[] getSwerveModulePositions(){
      return new SwerveModulePosition[]{
        frontLeftModule.getPosition(),
        frontRightModule.getPosition(),
        backLeftModule.getPosition(),
        backRightModule.getPosition(),
      
 
      };
  }

  public SwerveModuleState[] getSwerveModuleStates (){
    return new SwerveModuleState[]{
      frontLeftModule.getState(),
      frontRightModule.getState(),
      backLeftModule.getState(),
      backRightModule.getState(),
    };


  }

  public Rotation2d getRotation2d(){
    return Rotation2d.fromDegrees(getYaw());
  }

  public double getAccelX() {
        
    return accelerometer.getX() * 9.80665;

  }

  public double getAccelY() {
      return accelerometer.getY() * 9.80665;
  }

  public double getAccelZ() {
    return accelerometer.getZ() * 9.80665;
  }

  public double getLinearAcceleration() {
      double ax = getAccelX();
      double ay = getAccelY();
      double az = getAccelZ();
      return Math.sqrt(ax * ax + ay * ay + az * az);
  }



  public double getAverageWheelSpeed() {
    SwerveModuleState[] states = getSwerveModuleStates();
    double sum = 0.0;
    for (SwerveModuleState state : states) {
        sum += state.speedMetersPerSecond;
    }
    return sum / states.length;
  }

  public ChassisSpeeds getChassisSpeed(){
    return kinematics.toChassisSpeeds(getSwerveModuleStates());
  }
  
  public double getChassisSpeedX() {
    return kinematics.toChassisSpeeds(getSwerveModuleStates()).vxMetersPerSecond;
  }

  public double getChassisSpeedY() {
    return kinematics.toChassisSpeeds(getSwerveModuleStates()).vyMetersPerSecond;
  }

  public double getChassisSpeedRotation() {
    return kinematics.toChassisSpeeds(getSwerveModuleStates()).omegaRadiansPerSecond;
  }

    public double getChassisSpeedMagnitude() {
      ChassisSpeeds speeds = kinematics.toChassisSpeeds(getSwerveModuleStates());

       return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
  }


  public void resetGyro(){
    gyro.reset(); 
  }
  
  public double getYaw(){
    return -gyro.getAngle();
  }

  public double getPitch(){
    return gyro.getPitch();
  }

  public double getRoll(){
    return gyro.getRoll();
  }

  public double getGyroRate(){
    return gyro.getRate();
  }

  public double getPitchRate(){
    return gyro.getRawGyroY();
  }

  public double getRollRate(){
    return gyro.getRawGyroX();
  }









  public void stopModules(){
    frontLeftModule.stop();
    frontRightModule.stop();
    backLeftModule.stop();
    backRightModule.stop();
  }

  public void driveFieldRelative(double xSpeed, double ySpeed, double rotSpeed){
    ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, getRotation2d());
    drive(speeds);
  }

  public void drive(ChassisSpeeds speeds){
    SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds);

    setStates(moduleStates);
    swerveDesiredStatePublisher.set(moduleStates);
  }

  public void setStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates,  SwerveConstants.MAX_SPEED_MPS);
  
    frontLeftModule.setDesiredState(desiredStates[0]);
    frontRightModule.setDesiredState(desiredStates[1]);
    backLeftModule.setDesiredState(desiredStates[2]);
    backRightModule.setDesiredState(desiredStates[3]);
    
  }



}