// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils;

import frc.robot.subsystems.swerve.Swerve;

/** Add your docs here. */
public class PoseConfidenceTracker {

    private boolean skidding = false;

    private static final double SKID_SPEED_DIFFERENCE_THRESHOLD = 0.5; 
    
    public void update(Swerve swerve) { 
        double avgWheelSpeed = swerve.getAverageWheelSpeed();
        double chassisSpeed = swerve.getChassisSpeedMagnitude();

        skidding = Math.abs(avgWheelSpeed - chassisSpeed) > SKID_SPEED_DIFFERENCE_THRESHOLD;
    }

    public boolean isSkidding() {
        return skidding;
    }
}
