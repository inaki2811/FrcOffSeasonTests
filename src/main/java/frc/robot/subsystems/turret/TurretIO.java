// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.turret;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.motorcontrol.Talon;

/** Add your docs here. */
public class TurretIO {

    private final TalonFX turretMotor;

    public TurretIO() {

        this.turretMotor = new TalonFX(11);

    }

    public double getTurretPosition() {
        return turretMotor.get();
    }

    public void stopMotor() {
        turretMotor.stopMotor();
    }

    public TalonFX getMotor() {
        return turretMotor;
    }
}
