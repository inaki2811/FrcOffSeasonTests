// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.climber;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.motorcontrol.Talon;

/** Add your docs here. */
public class ClimberController {

    private final TalonFX climberMotor;

    private final TalonFXConfiguration climberMotorConfig;

    private final PositionVoltage climberPosition;

    public ClimberController(TalonFX climberMotor) {
        this.climberMotor = new TalonFX(10);
        this.climberMotorConfig = new TalonFXConfiguration();
        this.climberPosition = new PositionVoltage(0.0);
        configureMotor();
        configureClimberGains();
        climberMotor.getConfigurator().apply(climberMotorConfig);

    }

    private void configureMotor() {

        climberMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;   
        climberMotorConfig.CurrentLimits.SupplyCurrentLimit = 30; 
        climberMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        climberMotorConfig.CurrentLimits.StatorCurrentLimit = 90;

        climberMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;


    }

    public void configureClimberGains(){
        
        climberMotorConfig.Slot0.kP = 0.1;
        climberMotorConfig.Slot0.kI = 0.0;
        climberMotorConfig.Slot0.kD = 0.0;

    }

    public void setMotorVelocity(double velocity) {
        climberMotor.set(velocity);
    }

    public void setPositionElevator(double position) {
    if (Math.abs(position - climberMotor.getPosition().getValueAsDouble()) > 0.05){
           
        climberMotor.setControl(climberPosition.withPosition(position));
    
    } else {
        climberMotor.stopMotor();


    }

    }
}
