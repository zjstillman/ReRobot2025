// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.Constants.AlgaeEndEffectorConstants;

public class AlgaeEndEffector extends SubsystemBase {

    private final SparkMax leftMotor;
    private final SparkMax rightMotor;

  /** Creates a new ExampleSubsystem. */
  public AlgaeEndEffector() {
    leftMotor = new SparkMax(AlgaeEndEffectorConstants.leftAlgaeID, MotorType.kBrushless);
    rightMotor = new SparkMax(AlgaeEndEffectorConstants.rightAlgaeID, MotorType.kBrushless);
    
    SparkMaxConfig configL = new SparkMaxConfig();

    configL
        .smartCurrentLimit(AlgaeEndEffectorConstants.algaeCurrentLimit)
        .idleMode(IdleMode.kBrake);

    leftMotor.configure(configL, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    
    SparkMaxConfig configR = new SparkMaxConfig();

    // Setup right motor to follow left motor, but inverted
    configR
        .smartCurrentLimit(AlgaeEndEffectorConstants.algaeCurrentLimit)
        .idleMode(IdleMode.kBrake)
        .follow(leftMotor, true);

    rightMotor.configure(configR, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  /**
   * Intakes Algae
   *
   * @return a command
   */
  public Command IntakeCommand() {
    return startEnd(
        () -> {
          leftMotor.set(AlgaeEndEffectorConstants.algaeIntakeSpeed);
        },
        () -> {
          leftMotor.set(0);
        });
  }

  public Command HoldAlgaeCommand() {
    return runOnce(
        () -> {
          leftMotor.set(AlgaeEndEffectorConstants.algaeHoldSpeed);
        });
  }

  /**
   * Ejects Algae
   *
   * @return a command
   */
  public Command EjectCommand() {
    return startEnd(
        () -> {
          leftMotor.set(AlgaeEndEffectorConstants.algaeEjectSpeed);
        },
        () -> {
          leftMotor.set(0);
        });
  }

  public final Trigger hasAlgae = new Trigger(this::hasAlgae);

  private boolean hasAlgae() {
    return leftMotor.getOutputCurrent() > 35; // Find number when intake starts stalling due to having an algae
  }


  @Override
  public void periodic() {
    SmartDashboard.putNumber("Algae End Effector Speed", leftMotor.get());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
