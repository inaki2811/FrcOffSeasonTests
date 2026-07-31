// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils;

import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveConstants;

/** Add your docs here. */
public class CollisionDetector {


    private static final double COLLISION_THRESHOLD = 
        SwerveConstants.MAX_ACCEL + 1;

    private boolean collisionDetected = false;

    private int freezeCounter = 0;

    public boolean detectImpact(Swerve swerve){

        double accel = swerve.getLinearAcceleration();
        
        if (Math.abs(accel) > COLLISION_THRESHOLD) {
            collisionDetected = true;
            freezeCounter = 5; 
        } 

        return collisionDetected;
        
    }

    public void freeze() {
        if (freezeCounter > 0) {
            freezeCounter--;
        } else {
            collisionDetected = false;
        }
    }
}