  // Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.climber.command;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberController;
import frc.robot.subsystems.climber.ClimberIO;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ClimberJoystick extends Command {
  /** Creates a new ClimberJoystick. */

  private final Climber climber;
  private final ClimberIO climberIO;
  private final ClimberController controller;
  private final DoubleSupplier speedSupplier;

  public ClimberJoystick(Climber climber, ClimberIO climberIO, ClimberController controller, DoubleSupplier speedSupplier) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.climber = climber;
    this.climberIO = climberIO;
    this.controller = controller;
    this.speedSupplier = speedSupplier;

    addRequirements(climber);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    double speed = speedSupplier.getAsDouble();
    // Enviamos el porcentaje de velocidad al motor (DutyCycle)
    controller.setMotorVelocity(speed);
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {

    climberIO.stopMotor();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
