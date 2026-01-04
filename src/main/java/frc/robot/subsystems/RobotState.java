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

  private enum ScoreLevel {
    Ground,
    Trough,
    Level2,
    Level3,
    Level4,
    Station
  }

  private ScoreLevel curr_level;

  /** Creates a new ExampleSubsystem. */
  public RobotState() {
    algaeMode = false;
    curr_level = ScoreLevel.Ground;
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

  public Command SetLevelGroundCommand() {
    return setLevel(ScoreLevel.Ground);
  }

  public Command SetLevelTroughCommand() {
    return setLevel(ScoreLevel.Trough);
  }

  public Command SetLevel2Command() {
    return setLevel(ScoreLevel.Level2);
  }

  public Command SetLevel3Command() {
    return setLevel(ScoreLevel.Level3);
  }

  public Command SetLevel4Command() {
    return setLevel(ScoreLevel.Level4);
  }

  public Command SetLevelStationCommand() {
    return setLevel(ScoreLevel.Station);
  }

  public Trigger inAlgaeMode = new Trigger(this::inAlgaeMode);
  public Trigger inCoralMode = new Trigger(this::inAlgaeMode).negate();

  public Trigger setToGroundLevel = new Trigger(this::setToGroundLevel);
  public Trigger setToTroughLevel = new Trigger(this::setToTroughLevel);
  public Trigger setToLevel2 = new Trigger(this::setToLevel2);
  public Trigger setToLevel3 = new Trigger(this::setToLevel3);
  public Trigger setToLevel4 = new Trigger(this::setToLevel4);
  public Trigger setToStationLevel = new Trigger(this::setToStationLevel);


  public BooleanSupplier inAlgaeModeSupplier() {
    return () -> inAlgaeMode();
  }

  public BooleanSupplier inCoralModeSupplier() {
    return () -> !inAlgaeMode();
  }

  private boolean inAlgaeMode() {
    return algaeMode;
  }

  private boolean setToGroundLevel() {
    return atLevel(ScoreLevel.Ground);
  }
  private boolean setToTroughLevel() {
    return atLevel(ScoreLevel.Trough);
  }
  private boolean setToLevel2() {
    return atLevel(ScoreLevel.Level2);
  }
  private boolean setToLevel3() {
    return atLevel(ScoreLevel.Level3);
  }
  private boolean setToLevel4() {
    return atLevel(ScoreLevel.Level4);
  }
  private boolean setToStationLevel() {
    return atLevel(ScoreLevel.Station);
  }

  private boolean atLevel(ScoreLevel level) {
    return level == curr_level;
  }


  private Command setLevel(ScoreLevel level) {
    return runOnce(
            () -> {
              curr_level = level;
            });
  }


  @Override
  public void periodic() {
    SmartDashboard.putBoolean("In Algae Mode", algaeMode);
    SmartDashboard.putBoolean("In Coral Mode", !algaeMode);
    switch (curr_level) {
      case Ground: {
        SmartDashboard.putString("Score Level", "Ground");
        break;
      }
      case Trough: {
        SmartDashboard.putString("Score Level", "Trough");
        break;
      }
      case Level2: {
        SmartDashboard.putString("Score Level", "Level2");
        break;
      }
      case Level3: {
        SmartDashboard.putString("Score Level", "Level3");
        break;
      }
      case Level4: {
        SmartDashboard.putString("Score Level", "Level4");
        break;
      }
      case Station: {
        SmartDashboard.putString("Score Level", "Station");
        break;
      }
      default: {
        SmartDashboard.putString("Score Level", "Unknown");
        break;
      }
    }
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
