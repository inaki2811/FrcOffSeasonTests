// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.turret;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.motorcontrol.Talon;

/** Add your docs here. */
public class TurretController {

    private final TalonFX turretMotor;

    private final TalonFXConfiguration turretMotorConfig;

    public TurretController(TalonFX turretMotor) {
        this.turretMotor = new TalonFX(11);
        this.turretMotorConfig = new TalonFXConfiguration();
        configureMotor();
        configureTurretGains();
        configureSoftLimits();
        turretMotor.getConfigurator().apply(turretMotorConfig);

    }

    public void configureMotor() {

        turretMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        turretMotorConfig.CurrentLimits.SupplyCurrentLimit = 30;
        turretMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        turretMotorConfig.CurrentLimits.StatorCurrentLimit = 90;
        turretMotorConfig.Feedback.SensorToMechanismRatio = 1.0;

        turretMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        turretMotorConfig.Feedback.RotorToSensorRatio = 0.25;

    }

    public void configureTurretGains() {

        turretMotorConfig.Slot0.kP = 0.1;
        turretMotorConfig.Slot0.kI = 0.0;
        turretMotorConfig.Slot0.kD = 0.0;

    }

    public void configureSoftLimits() {

        turretMotorConfig.SoftLimit.ForwardEnable = true;
        turretMotorConfig.SoftLimit.ForwardThreshold = 10000.0; 
        turretMotorConfig.SoftLimit.ReverseThreshold = -10000.0; 
    }


}
