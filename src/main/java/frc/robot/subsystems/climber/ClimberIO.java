// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.climber;

import com.ctre.phoenix6.hardware.TalonFX;

import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveIO;

/** Add your docs here. */
public class ClimberIO {

    private final TalonFX climberMotor;


    public ClimberIO(){

        this.climberMotor = new TalonFX(10);
        
        
    }


    public double getElevatorPosition(){
        return climberMotor.getPosition().getValueAsDouble();
    }

    public void stopMotor(){
        climberMotor.stopMotor();;
    }

    public TalonFX getMotor(){
        
        return climberMotor;
    }

}
