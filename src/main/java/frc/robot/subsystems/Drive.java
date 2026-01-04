// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.List;
import java.util.function.DoubleSupplier;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.SerialPort;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.Constants.DriveConstants;
import frc.robot.commands.JoystickDrive;
import frc.robot.util.MAXSwerveModule;

public class Drive extends SubsystemBase {

    public final MAXSwerveModule frontLeft = new MAXSwerveModule( // Chimera 11&12
        DriveConstants.frontLeftWheelID,
        DriveConstants.frontLeftTurnID,
        DriveConstants.frontLeftAngularOffset
    );
    public final MAXSwerveModule frontRight = new MAXSwerveModule( // Manticore 9&10
        DriveConstants.frontRightWheelID,
        DriveConstants.frontRightTurnID,
        DriveConstants.frontRightAngularOffset
    );
    public final MAXSwerveModule backLeft = new MAXSwerveModule( // Phoenix 13&14
        DriveConstants.backLeftWheelID,
        DriveConstants.backLeftTurnID,
        DriveConstants.backLeftAngularOffset
    );
    public final MAXSwerveModule backRight = new MAXSwerveModule( // Leviathan 5&6
        DriveConstants.backRightWheelID,
        DriveConstants.backRightTurnID,
        DriveConstants.backRightAngularOffset
    );
    DCMotor swerveMotor;
    Vision vision;
    double lastVisionLog;
    XboxController controller;
    List<Pose2d> leftReefPositions;
    List<Pose2d> rightReefPositions;
    SendableChooser<Pose2d> startingPoses;

    // KINEMATICS
    //private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
    private final AHRS ahrs_gyro = new AHRS(NavXComType.kUSB1);

    public Field2d field = new Field2d();
    // private Field2d odoField = new Field2d();
    
    // Odometry to keep track of the robot's movement history
    SwerveDriveOdometry odometry = new SwerveDriveOdometry(
        DriveConstants.driveKinematics,
        Rotation2d.fromDegrees(ahrs_gyro.getAngle()),
        new SwerveModulePosition[] {
                frontLeft.getPosition(),
                frontRight.getPosition(),
                backLeft.getPosition(),
                backRight.getPosition()
        }
    );


  /** Creates a new ExampleSubsystem. */
  public Drive() {
    swerveMotor = new DCMotor(DriveConstants.nominalVoltageVolts, 
                              DriveConstants.stallTorqueNewtonMeters, 
                              DriveConstants.stallCurrentAmps, 
                              DriveConstants.freeCurrentAmps, 
                              DriveConstants.freeSpeedRadPerSec, 
                              DriveConstants.numMotors);
    
  }

  public Command JoyStickDriveCommand(DoubleSupplier leftJoystickX, 
                                      DoubleSupplier leftJoystickY, 
                                      DoubleSupplier rightJoystickX, 
                                      DoubleSupplier rightJoystickY) {
    return new JoystickDrive(this, leftJoystickX, leftJoystickY, rightJoystickX, rightJoystickY);
  }


  /**
   * Sets the swerve ModuleStates.
   *
   * @param desiredStates The desired SwerveModule states.
   */
  public void setModuleStates(SwerveModuleState[] desiredStates)
  {
      SmartDashboard.putNumber("drive/wheel angle", desiredStates[0].angle.getDegrees());
      SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.maxSpeed);
      frontLeft.setDesiredState(desiredStates[0]);
      frontRight.setDesiredState(desiredStates[1]);
      backLeft.setDesiredState(desiredStates[2]);
      backRight.setDesiredState(desiredStates[3]);
  }

  /**
     * Returns the current gyro angle in radians.
     * 
     * @return The current gyro angle in radians.
     */
    public double getGyroAngle() {
      return -ahrs_gyro.getAngle() * Math.PI / 180;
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
