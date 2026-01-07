// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.commands.Autos;
import frc.robot.subsystems.AlgaeEndEffector;
import frc.robot.subsystems.Climb;
import frc.robot.subsystems.CoralWheels;
import frc.robot.subsystems.CoralWrist;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.RobotState;
import frc.robot.util.Constants;

import static frc.robot.util.Constants.OperatorConstants;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final RobotState state_subsys = new RobotState();
  private final Climb climb_subsys = new Climb();
  private final AlgaeEndEffector algae_end_eff_subsys = new AlgaeEndEffector();
  private final CoralWheels coral_wheels_subsys = new CoralWheels();
  private final Drive drive_subsys = new Drive();
  private final Elevator elev_subsys = new Elevator();
  private final CoralWrist wrist_subsys = new CoralWrist();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);
  private final CommandXboxController m_operatorController =
      new CommandXboxController(OperatorConstants.kOperatorControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Operator Controller Bindings 
    m_operatorController.back()
      .debounce(Constants.debounce_time)
        .onTrue(state_subsys.ToggleAlgaeCoralModeCommand());

    // This might stutter due to intake stopping the wheels when it ends before hold algae runs them again
    // There are ways to fix this but I am struggling to think of an elegant way to do it
    m_operatorController.leftBumper()
      .and(state_subsys.inAlgaeMode)
        .whileTrue(algae_end_eff_subsys.IntakeCommand()
          .until(algae_end_eff_subsys.hasAlgae)
          .andThen(algae_end_eff_subsys.HoldAlgaeCommand()));
    m_operatorController.rightBumper()
      .and(state_subsys.inAlgaeMode)
        .whileTrue(algae_end_eff_subsys.EjectCommand());

    m_operatorController.leftBumper()
      .and(state_subsys.inCoralMode)
        .whileTrue(coral_wheels_subsys.IntakeCommand());

    m_operatorController.rightBumper()
      .and(state_subsys.inCoralMode)
        .whileTrue(coral_wheels_subsys.EjectCommand());

    m_operatorController.start().onTrue(state_subsys.SetLevelGroundCommand());
    m_operatorController.a().onTrue(state_subsys.SetLevelTroughCommand());
    m_operatorController.x().onTrue(state_subsys.SetLevel2Command());
    m_operatorController.b().onTrue(state_subsys.SetLevel3Command());
    m_operatorController.y().onTrue(state_subsys.SetLevel4Command());
    m_operatorController.a().onTrue(state_subsys.SetLevelTroughCommand());


    // Driver Controller Bindings
    m_driverController.y().onTrue(climb_subsys.DockCommand());

    m_driverController.x().onTrue(climb_subsys.UndockCommand());

    m_driverController.rightBumper()
      .debounce(Constants.debounce_time)
        .whileTrue(climb_subsys.WinchExtendCommand());

    m_driverController.leftBumper()
      .debounce(Constants.debounce_time)
        .whileTrue(climb_subsys.WinchRetractCommand()
          .until(climb_subsys.isClimbed
            .and(climb_subsys.isDocked))
          .andThen(climb_subsys.WinchStopCommand()));

    m_driverController.b().onTrue(state_subsys.SetLevelStationCommand());


    // Automated Elevator Setting

    // More could be done here with including triggers for elevator 
    // being close to the proper position (nearPos) before moving the wrist
    state_subsys.setToGroundLevel
      .onTrue(elev_subsys.goToGroundCommand()
        .alongWith(wrist_subsys.goToStowAngleCommand()));

    state_subsys.setToTroughLevel
      .onTrue(elev_subsys.goToTroughCommand()
        .alongWith(wrist_subsys.goToTroughAngleCommand()));

    state_subsys.setToLevel2.and(state_subsys.inCoralMode)
      .onTrue(elev_subsys.goToCoralLevel2Command()
        .alongWith(wrist_subsys.goToLevel2AngleCommand()));
    
    state_subsys.setToLevel2.and(state_subsys.inAlgaeMode)
      .onTrue(elev_subsys.goToAlgaeLevel2Command()
        .alongWith(wrist_subsys.goToStowAngleCommand()));

    state_subsys.setToLevel3.and(state_subsys.inCoralMode)
      .onTrue(elev_subsys.goToCoralLevel3Command()
        .alongWith(wrist_subsys.goToLevel3AngleCommand()));

    state_subsys.setToLevel3.and(state_subsys.inAlgaeMode)
      .onTrue(elev_subsys.goToAlgaeLevel3Command()
        .alongWith(wrist_subsys.goToStowAngleCommand()));

    state_subsys.setToLevel4
      .onTrue(elev_subsys.goToCoralLevel4Command()
      .alongWith(wrist_subsys.goToLevel4AngleCommand()));
    
    state_subsys.setToStationLevel
      .onTrue(elev_subsys.goToStationCommand()
      .alongWith(wrist_subsys.goToStationAngleCommand()));



    // Example more complex command group to score on level 4
    // (Ideally this would include an auto alignment using drive)
    m_driverController.a().whileTrue(
      state_subsys.SetLevel4Command()
        .alongWith(
          Commands.waitUntil(
            elev_subsys.inPos
            .and(wrist_subsys.nearPos))
          .andThen(coral_wheels_subsys.EjectCommand())));


    drive_subsys.setDefaultCommand(
      drive_subsys.JoyStickDriveCommand(
        m_driverController::getLeftX,
        m_driverController::getLeftY,
        m_driverController::getRightX,
        m_driverController::getRightY));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Autos.exampleAuto(climb_subsys);
  }
}
