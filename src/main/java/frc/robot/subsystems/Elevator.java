// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.Constants.ElevatorConstants;

public class Elevator extends SubsystemBase {

  private final SparkMax elevMotor1;
  private final RelativeEncoder elevEncoder;

  private final SparkClosedLoopController controller;
  private double setPos = 0;
  
  /** Creates a new ExampleSubsystem. */
  public Elevator() {
    elevMotor1 = new SparkMax(ElevatorConstants.elevID1, MotorType.kBrushless);
    elevEncoder = elevMotor1.getEncoder();

    SparkMaxConfig config = new SparkMaxConfig();
    config
          .idleMode(ElevatorConstants.elevIdleMode)
          .smartCurrentLimit(ElevatorConstants.elevCurrentLimit)
          .secondaryCurrentLimit(ElevatorConstants.elevCurrentLimit+1)
          .closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pidf(ElevatorConstants.elevP,
                  ElevatorConstants.elevI,
                  ElevatorConstants.elevD,
                  ElevatorConstants.elevFF)
            .outputRange(ElevatorConstants.elevMin, 
                          ElevatorConstants.elevMax)
            .maxMotion
              .maxVelocity(ElevatorConstants.maxVel)
              .maxAcceleration(ElevatorConstants.maxAccel)
              .allowedClosedLoopError(ElevatorConstants.allowedErr);
    
    config
          .encoder
            .positionConversionFactor(ElevatorConstants.elevEncoderPositionConversion)
            .velocityConversionFactor(ElevatorConstants.elevEncoderVelocityConversion);

    
    elevMotor1.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    elevEncoder.setPosition(0);

    controller = elevMotor1.getClosedLoopController();
    controller.setReference(0, ControlType.kPosition);
  }


  // Command Factories

  public Command goToGroundCommand() {
    return goToPosCommand(() -> ElevatorConstants.groundPos);
  }

  public Command goToTroughCommand() {
    return goToPosCommand(() -> ElevatorConstants.troughPos);
  }

  public Command goToCoralLevel2Command() {
    return goToPosCommand(() -> ElevatorConstants.coralLevel2Pos);
  }

  public Command goToAlgaeLevel2Command() {
    return goToPosCommand(() -> ElevatorConstants.algaeLevel2Pos);
  }

  public Command goToCoralLevel3Command() {
    return goToPosCommand(() -> ElevatorConstants.coralLevel3Pos);
  }

  public Command goToAlgaeLevel3Command() {
    return goToPosCommand(() -> ElevatorConstants.algaeLevel3Pos);
  }

  public Command goToCoralLevel4Command() {
    return goToPosCommand(() -> ElevatorConstants.coralLevel4Pos);
  }

  public Command goToStationCommand() {
    return goToPosCommand(() -> ElevatorConstants.stationPos);
  }


  public final Trigger inPos = new Trigger(this::inPos);
  public final Trigger nearPos = new Trigger(this::nearPos);
  public final Trigger aboveReef = new Trigger(this::aboveReef);
  public final Trigger aboveStation = new Trigger(this::aboveStationWall);


  private Command goToPosCommand(DoubleSupplier pos) {
    return runOnce(
      () -> {
        setPos(pos.getAsDouble());
      });
  }

  private void setPos(double pos) {
    setPos = pos;
    controller.setReference(pos, ControlType.kPosition);
  }

  private boolean inPos() {
    return Math.abs(elevEncoder.getPosition() - setPos) <= ElevatorConstants.allowedErr;
  }

  private boolean nearPos() {
    return Math.abs(elevEncoder.getPosition() - setPos) <= ElevatorConstants.nearDist;
  }

  private boolean aboveReef() {
    return elevEncoder.getPosition() > ElevatorConstants.reefHeight;
  }

  private boolean aboveStationWall() {
    return elevEncoder.getPosition() > ElevatorConstants.stationWallHeight;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Elev Position", elevEncoder.getPosition());
    SmartDashboard.putNumber("Elev Velocity", elevEncoder.getVelocity());
    SmartDashboard.putNumber("Elev Set Point", setPos);

  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
