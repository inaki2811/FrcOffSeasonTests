// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.climber;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Climber extends SubsystemBase {
  /** Creates a new Climber. */
  private final ClimberIO io;
  private final ClimberController controller;
  public Climber() {

    this.io = new ClimberIO();
    this.controller = new ClimberController(io.getMotor());
  }

  public ClimberController getController() {
        return this.controller;
    }

    /** Permite obtener el IO desde fuera del subsistema */
    public ClimberIO getIo() {
        return this.io;
    }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elevator position", io.getElevatorPosition()); 
  }
}
