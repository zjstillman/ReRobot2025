// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.Constants;
import frc.robot.util.Constants.CoralWheelsConstants;

public class CoralWheels extends SubsystemBase {

    private final SparkMax rightMotor;
    private final SparkMax leftMotor;

  /** Creates a new CoralWheels subsystem. */
  public CoralWheels() {
    rightMotor = new SparkMax(CoralWheelsConstants.rightCoralID,MotorType.kBrushless);
    leftMotor = new SparkMax(CoralWheelsConstants.leftCoralID,MotorType.kBrushless);

    SparkMaxConfig configL = new SparkMaxConfig();

    configL
        .idleMode(IdleMode.kBrake);

    leftMotor.configure(configL, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    
    SparkMaxConfig configR = new SparkMaxConfig();

     // Setup left motor to follow right motor, but inverted
    configR
        .idleMode(IdleMode.kBrake)
        .follow(rightMotor, true);

    rightMotor.configure(configR, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

 /**
   * Intakes Coral
   *
   * @return a command
   */
  public Command IntakeCommand() {
    return RunAtSpeed(CoralWheelsConstants.coralIntakeSpeed)
            .finallyDo(
              () -> {
                leftMotor.set(0);
              })
              .until(intakeFinished)
                .andThen(HoldAlgaeCommand());
  }

  public Command HoldAlgaeCommand() {
    return RunAtSpeed(CoralWheelsConstants.coralHoldSpeed);
  }

  /**
   * Ejects Coral
   *
   * @return a command
   */
  public Command EjectCommand() {
    return startEnd(
        () -> {
          leftMotor.set(CoralWheelsConstants.coralEjectSpeed);
        },
        () -> {
          leftMotor.set(0);
        });
  }

  private Command RunAtSpeed(double speed) {
    return run(
      () -> {
        leftMotor.set(speed);
      });
  }

  private final Trigger intakeFinished = new Trigger(this::intakeFinished).debounce(Constants.debounce_time, DebounceType.kBoth);

  private boolean intakeFinished() {
    return rightMotor.getOutputCurrent() > CoralWheelsConstants.coralCurrent &&
           leftMotor.getOutputCurrent() > CoralWheelsConstants.coralCurrent;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
