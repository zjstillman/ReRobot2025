// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.util;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

  public static final double debounce_time = .05;

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;
  }

  public static class DriveConstants {
    public static final int frontLeftWheelID = 1;
    public static final int frontLeftTurnID = 2;
    public static final double frontLeftAngularOffset = -Math.PI/2;

    public static final int frontRightWheelID = 7;
    public static final int frontRightTurnID = 8;
    public static final double frontRightAngularOffset = 0;

    public static final int backLeftWheelID = 3;
    public static final int backLeftTurnID = 4;
    public static final double backLeftAngularOffset = Math.PI;

    public static final int backRightWheelID = 5;
    public static final int backRightTurnID = 6;
    public static final double backRightAngularOffset = Math.PI / 2;

    /** Distance between centers of right and left wheels on robot.
     * <p>//TODO: Set kTrackWidth to actual track width */
     public static final double trackWidth = Units.inchesToMeters(26.5);
    /** Distance between front and back wheels on robot.
     * <p>//TODO: Set kWheelBase to actual wheel base */
     public static final double wheelBase = Units.inchesToMeters(26.5);

    // according to https://pathplanner.dev/robot-config.html#module-offsets PathPlanner lib, the inputs to RobotConfig should be
    // the same as those used to create the swerve drive kinematics. Order in the RobotConfig is: FL, FR, BL, BR
    //TODO: We are putting in ++, +-, -+ and --. Are these signs correct?

    public static final Translation2d[] moduleTranslations =
    new Translation2d[] {
      new Translation2d(trackWidth / 2.0, wheelBase / 2.0),
      new Translation2d(trackWidth / 2.0, -wheelBase / 2.0),
      new Translation2d(-trackWidth / 2.0, wheelBase / 2.0),
      new Translation2d(-trackWidth / 2.0, -wheelBase / 2.0)
    };

    // Here for backwards compatibility
    public static final Translation2d posFL = moduleTranslations[0];
    public static final Translation2d posFR = moduleTranslations[1];
    public static final Translation2d posBL = moduleTranslations[2];
    public static final Translation2d posBR = moduleTranslations[3];

    public static final SwerveDriveKinematics driveKinematics = new SwerveDriveKinematics(posFL, posFR, posBL, posBR);

    public static final double nominalVoltageVolts = 12;
    public static final double stallTorqueNewtonMeters = 2.6;
    public static final double stallCurrentAmps = 105;
    public static final double freeCurrentAmps = 1.8;
    public static final double freeSpeedRadPerSec = (2*Math.PI) * 5676;
    public static final int numMotors = 1;

    public static final double massKG = 58.0;       // 115 lbs plus a battery, should be adjusted higher with bumpers
    public static final double MOI = 10;
    public static final double wheelRadiusMeters = 0.036;
    public static final double maxDriveVelocityMPS = 4;
    public static final double wheelCOF = 1;
    public static final double driveGearing = 4.71;
    public static final int driveCurrentLimit = 30;
    /** Swerve Max Speed in m/s.
     * <p>(copied from https://github.com/REVrobotics/MAXSwerve-Java-Template/blob/main/src/main/java/frc/robot/Constants.java) */
     public static final double maxSpeed = 4;
     public static final double maxAcceleration = 5;
    /** radians per second */
    public static final double maxAngularSpeed = 3 * Math.PI;
    /** radians per second squared */
    public static final double maxAngularAcceleration = 5 * Math.PI;

    /** possibly determines whether gyro is reversed */
    public static final boolean gyroReversed = true;

    public static final double driveDeadBand = 0.025;

    /** radians per second */
    public static final double magnitudeSlewRate = 2.4;
    /** radians per second (1 = 100%) */
    public static final double kDirectionSlewRate = 1.8;
    /** percent per second (1 = 100%) */
    public static final double rotationSlewRate = 2.0;
    /** radius in meters (of what I have no idea) */
    public static final double radius = 0.4318;

    public static final double fastSpeedMultiplier = 1.4;
    public static final double slowSpeedMultiplier = 0.25;

    public static class PoseEstimator {
      public static final double stateTrans = 0.1;
      public static final double stateTheta = 0.1;
      public static final double visionTrans = 0.5;
      public static final double visionTheta = 0.5;
    }
  }

  public static class ClimbConstants {
    public static final int climbID = 15;

    public static final int winchCurrentLimit = 120;

    public static final double extendSpeed = 0.8;
    public static final double retractSpeed = -0.6;

    public static final double winchClimbedLimit = 182; 

    public static final int servoChannel = 0;
    public static final int servoLength = 20;
    public static final int servoSpeed = 2000;

    public static final int servoClosed = 14;
    public static final double servoOpen = 1.2;
    public static final double dockTolerance = .1;

    public static final int encChannel = 0;
    public static final double encFullRange = 360;
    public static final double encExpectedZero = 0;

    public static final double climbP = 0.5;
    public static final double climbI = 0;
    public static final double climbD = 0;
    public static final double climbG = 0;
  }

  public static class ElevatorConstants {
    public static final int elevID1 = 9;
    public static final int elevID2 = 10;
    public static final double upSpeed = 0.1;
    public static final double downSpeed = -0.1;
    public static final double elevP = 0.06;
    public static final double elevI = 0;
    public static final double elevD = 0;
    public static final double elevFF = 0.001;
    public static final double elevMin = -0.5;
    public static final double elevMax = 1;


    public static final double elevEncoderPositionConversion = 1;
    public static final double elevEncoderVelocityConversion = 1; // 6966, 0.00014355

    public static final double maxAccel = 0; //1
    public static final double maxVel = 0; //0.5
    public static final double allowedErr = 0.01;
    public static final double nearDist = .05;
    public static final double elevRevsPerRotation = 45;
    public static final double elevRevsPerMeter = elevRevsPerRotation * 2.58;
    public static final int elevCurrentLimit = 40;
    public static final IdleMode elevIdleMode = IdleMode.kBrake;

    public static final double groundPos = .01;
    public static final double troughPos = .10;
    public static final double coralLevel2Pos = .45;
    public static final double algaeLevel2Pos = .55;
    public static final double coralLevel3Pos = .87;
    public static final double algaeLevel3Pos = .95;
    public static final double coralLevel4Pos = 1.526;
    public static final double stationPos = .36;

    public static final double reefHeight = .05;
    public static final double stationWallHeight = .30;
  }

  public static class AlgaeEndEffectorConstants {
    public static final int leftAlgaeID = 11;
    public static final int rightAlgaeID = 12;
    public static final double algaeIntakeSpeed = 0.9;
    public static final double algaeHoldSpeed = 0.2; // Fake number I (Zak) made for the concept
    public static final double algaeEjectSpeed = -0.7;
    public static final int AlgaeSensorChannel = 0;
    public static final int algaeCurrentLimit = 40;
  }

  public static class CoralWristConstants {
    public static final int pivotCoralID = 16;


    public static final double pivotP = 3;
    public static final double pivotI = 0.0;
    public static final double pivotD = 0.0;
    public static final double pivotFF = 0.000;
    public static final double pivotOutputMin = -0.3;
    public static final double pivotOutputMax = 0.2;

    public static final IdleMode pivotIdleMode = IdleMode.kBrake;
    public static final int pivotCurrentLimit = 90;

    public static final double troughAngle = 90;
    public static final double level2Angle = 120;
    public static final double level3Angle = 120;
    public static final double level4Angle = 145;
    public static final double stationAngle = 50;
    public static final double stowAngle = 10;

    public static final double nearAngle = 5;
    public static final double extendedAngle = 15;
  }
  
  public static class CoralWheelsConstants {
    public static final int leftCoralID = 13;
    public static final int rightCoralID = 14;
    
    public static final double coralIntakeSpeed = 0.3;
    public static final double coralEjectSpeed = -0.3;
    public static final double coralHoldSpeed = 0.1;


    public static final int coralCurrent = 20;
  }

    /**
     * Just used in <code>SwerveModule.java</code>
     */
    public static class SwerveModule{
      public static final double wheelDiameter = 0.0762; //meters
      public static final double wheelCircumference = Math.PI * wheelDiameter; // meters
      public static final double wheelTeeth = 14;
      // 45 teeth bevel gear, 22 teeth 1st stage spur gear, 15 teeth on bevel pinion gear
      public static final double wheelGearRatio = (45.0 * 22) / (wheelTeeth * 15.0);
      public static final double wheelEncoderPositionConversion = wheelDiameter * Math.PI / wheelGearRatio; // meters
      public static final double wheelEncoderVelocityConversion = wheelEncoderPositionConversion / 60.0; // meters per second
      public static final double wheelMotorFreeSpeed = 5676.0 / 60; // rotations per second
      public static final double wheelFreeSpeed = (wheelMotorFreeSpeed * wheelCircumference) / wheelGearRatio; // rotations per second
      public static final double wheelP = 0.04;
      public static final double wheelI = 0;
      public static final double wheelD = 0;
      public static final double wheelFF = 0.22194;
      public static final double wheelOutputMin = -1;
      public static final double wheelOutputMax = 1;
      public static final IdleMode wheelIdleMode = IdleMode.kBrake;
      public static final int wheelCurrentLimit = 50; // amps

      public static final boolean turnInverted = true;
      public static final double turnEncoderPositionConversion = Math.PI * 2; // radians
      public static final double turnEncoderVelocityConversion = Math.PI * 2 / 60; // radians per seconds
      public static final double turnP = 1;
      public static final double turnI = 0;
      public static final double turnD = 0;
      public static final double turnFF = 0;
      public static final double turnOutputMin = -1;
      public static final double turnOutputMax = 1;
      public static final double turnEncoderPositionPIDMinInput = 0;
      public static final double turnEncoderPositionPIDMaxInput = turnEncoderPositionConversion;
      public static final IdleMode turnIdleMode = IdleMode.kBrake;
      public static final int turnCurrentLimit = 20; // amps


  }
}
