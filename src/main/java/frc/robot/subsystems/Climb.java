// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.Amps;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.util.LinearServo;
import frc.robot.util.Constants.ClimbConstants;


public class Climb extends SubsystemBase {

  private final TalonFX winch_motor;
  private final LinearServo hook;
  private final DutyCycleEncoder winch_encoder;

  /** Creates a new Climb Subsystem. */
  public Climb() {
    winch_motor = new TalonFX(ClimbConstants.climbID);

    final TalonFXConfiguration winch_motorConfigs = new TalonFXConfiguration()
      .withMotorOutput(
        new MotorOutputConfigs()
          .withInverted(InvertedValue.Clockwise_Positive)
          .withNeutralMode(NeutralModeValue.Brake)
      )
      .withCurrentLimits(
        new CurrentLimitsConfigs()
          .withStatorCurrentLimit(Amps.of(ClimbConstants.winchCurrentLimit))
          .withStatorCurrentLimitEnable(true)
      )
      // PID configs that are not used
      .withSlot0(
        new Slot0Configs()
          .withKP(ClimbConstants.climbP)
          .withKI(ClimbConstants.climbI)
          .withKD(ClimbConstants.climbD)
          .withKG(ClimbConstants.climbG)
      );

    winch_motor.getConfigurator().apply(winch_motorConfigs);

    hook = new LinearServo(ClimbConstants.servoChannel, ClimbConstants.servoLength, ClimbConstants.servoSpeed);

    winch_encoder = new DutyCycleEncoder(ClimbConstants.encChannel, ClimbConstants.encFullRange, ClimbConstants.encExpectedZero);
  }

  /**
   * Creates a command that extends the winch.
   *
   * @return a command that extends the winch
   */
  public Command WinchExtendCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return startEnd(
            () -> {
              setWinchSpeed(ClimbConstants.extendSpeed);
            },
            () -> {
              setWinchSpeed(0.0);
            }).withName("Winch Extending");
  }

  public Command WinchRetractCommand() {
    return startEnd(
            () -> {
              setWinchSpeed(ClimbConstants.retractSpeed);
            },
            () -> {
              setWinchSpeed(0.0);
            }).withName("Winch Retracting");
  }

  public Command WinchStopCommand() {
    return runOnce(
            () -> {
              setWinchSpeed(0.0);
            }).withName("Winch Stop");
  }

  public Command DockCommand() {
    return hookGoToPos(
          () -> ClimbConstants.servoOpen
        ).withName("Dock");
  }

  public Command UndockCommand() {
    return hookGoToPos(
          () -> ClimbConstants.servoClosed
        ).withName("Undock");
  }

  
  public final Trigger isDocked = new Trigger(this::isDocked);
  public final Trigger isClimbed = new Trigger(this::isClimbed);

  private void setWinchSpeed(double speed) {
    winch_motor.set(speed);
  }

  private Command hookGoToPos(DoubleSupplier pos) {
    return runOnce(
        () -> {
          hook.setPosition(pos.getAsDouble());
        });
  }


  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  private boolean isDocked() {
    return MathUtil.isNear(ClimbConstants.servoOpen, hook.getPosition(), ClimbConstants.dockTolerance);
  }

  private boolean isClimbed() {
    return winch_encoder.get() < ClimbConstants.winchClimbedLimit;
  }



  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    hook.updateCurPos();
    SmartDashboard.putNumber("Climb Winch Pos", winch_encoder.get());
    SmartDashboard.putNumber("Climb Servo Pos", hook.getPosition());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
