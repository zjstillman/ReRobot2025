// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.Constants.CoralWristConstants;

public class CoralWrist extends SubsystemBase {
  private final SparkMax pivotMotor;
  private final AbsoluteEncoder pivotEncoder;

  private final SparkClosedLoopController controller;
  private double setAngle = 0;
  /** Creates a new ExampleSubsystem. */
  public CoralWrist() {
    pivotMotor = new SparkMax(CoralWristConstants.pivotCoralID, MotorType.kBrushless);
    pivotEncoder = pivotMotor.getAbsoluteEncoder();

    SparkMaxConfig config = new SparkMaxConfig();
    config
          .idleMode(CoralWristConstants.pivotIdleMode)
          .smartCurrentLimit(CoralWristConstants.pivotCurrentLimit)
          .secondaryCurrentLimit(CoralWristConstants.pivotCurrentLimit+1)
          .closedLoop
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
            .pidf(CoralWristConstants.pivotP,
                  CoralWristConstants.pivotI,
                  CoralWristConstants.pivotD,
                  CoralWristConstants.pivotFF)
            .outputRange(CoralWristConstants.pivotOutputMin, 
                         CoralWristConstants.pivotOutputMax);
    
    pivotMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    controller = pivotMotor.getClosedLoopController();
  }

  public Command goToTroughAngleCommand() {
    return goToAngleCommand(() -> CoralWristConstants.troughAngle);
  }

  public Command goToLevel2AngleCommand() {
    return goToAngleCommand(() -> CoralWristConstants.level2Angle);
  }

  public Command goToLevel3AngleCommand() {
    return goToAngleCommand(() -> CoralWristConstants.level3Angle);
  }

  public Command goToLevel4AngleCommand() {
    return goToAngleCommand(() -> CoralWristConstants.level4Angle);
  }

  public Command goToStationAngleCommand() {
    return goToAngleCommand(() -> CoralWristConstants.stationAngle);
  }

  public Command goToStowAngleCommand() {
    return goToAngleCommand(() -> CoralWristConstants.stowAngle);
  }

  public final Trigger nearPos = new Trigger(this::nearPos);
  public final Trigger extended = new Trigger(this::extended);

  private Command goToAngleCommand(DoubleSupplier angle) {
    return runOnce(
      () -> toAngle(angle.getAsDouble())
    );
  }

  private void toAngle(double angle) {
    setAngle = angle;
    controller.setReference(angleToPos(angle), ControlType.kPosition);
  }

  private double angleToPos(double angle) {
    return angle / 360.0;
  }

  private boolean extended() {
    return pivotEncoder.getPosition() > CoralWristConstants.extendedAngle;
  }

  private boolean nearPos() {
    return Math.abs(pivotEncoder.getPosition() - angleToPos(setAngle)) <= CoralWristConstants.nearAngle;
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
