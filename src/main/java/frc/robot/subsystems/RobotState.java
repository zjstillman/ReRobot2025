// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotState extends SubsystemBase {
  private boolean algaeMode;

  /** Creates a new ExampleSubsystem. */
  public RobotState() {
    algaeMode = false;
  }

  public Command SetAlgaeModeCommand() {
    return runOnce(
        () -> {
          algaeMode = true;
        });
  }

  public Command SetCoralModeCommand() {
    return runOnce(
        () -> {
          algaeMode = false;
        });
  }

  public Command ToggleAlgaeCoralModeCommand() {
    return runOnce(
        () -> {
          algaeMode = !algaeMode;
        });
  }

  public Trigger inAlgaeMode = new Trigger(this::inAlgaeMode);
  public Trigger inCoralMode = new Trigger(this::inAlgaeMode).negate();

  public BooleanSupplier inAlgaeModeSupplier() {
    return () -> inAlgaeMode();
  }

  public BooleanSupplier inCoralModeSupplier() {
    return () -> !inAlgaeMode();
  }

  private boolean inAlgaeMode() {
    return algaeMode;
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("In Algae Mode", algaeMode);
    SmartDashboard.putBoolean("In Coral Mode", !algaeMode);
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
