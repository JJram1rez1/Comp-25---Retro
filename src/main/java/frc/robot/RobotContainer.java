// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;


import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveRequest;

import java.util.Timer;


import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.TelemetryManager;
import frc.lib.swerve.SwerveConstants;
import frc.robot.mechanisms.Elevator;
import frc.robot.swerve.SwerveDrivebase;
import frc.robot.swerve.SwerveTelemetry;

public class RobotContainer {
  private double MaxSpeed = SwerveConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
  private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second
                                                                                    // max angular velocity

  /* Setting up bindings for necessary control of the swerve drive platform */
  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
          .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
          .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
  
  Elevator m_Elevator = new Elevator();
  SwerveDrivebase m_Drivebase = SwerveConstants.createDrivetrain();
  CommandPS5Controller m_Driver = new CommandPS5Controller(0);

  SwerveTelemetry logger = new SwerveTelemetry(MaxSpeed);

  public RobotContainer() {
    configureBindings();
    allianceBindings();
  }

  private void configureBindings() {
           // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.

        m_Drivebase.setDefaultCommand(
                    // Drivetrain will execute this command periodically
                    m_Drivebase.applyRequest(() -> drive.withVelocityX(-m_Driver.getLeftY() * MaxSpeed) // Drive
                                                                                                                    // forward
                                                                                                                    // with
                                                                                                                    // negative
                                                                                                                    // Y
                                                                                                                    // (forward)
                            .withVelocityY(-m_Driver.getLeftX() * MaxSpeed) // Drive left with negative X
                                                                                         // (left)
                            .withRotationalRate(-m_Driver.getRightX() * MaxAngularRate) // Drive counterclockwise with
                                                                                        // negative X (left)
                    ));

        m_Driver.cross().whileTrue(m_Drivebase.applyRequest(() -> brake));
        m_Driver.square().whileTrue(m_Drivebase.applyRequest(
                () -> point.withModuleDirection(new Rotation2d(-m_Driver.getLeftY(), -m_Driver.getLeftX()))));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        m_Driver.touchpad().and(m_Driver.cross()).whileTrue(m_Drivebase.sysIdDynamic(Direction.kForward));
        m_Driver.touchpad().and(m_Driver.circle()).whileTrue(m_Drivebase.sysIdDynamic(Direction.kReverse));
        m_Driver.touchpad().and(m_Driver.square()).whileTrue(m_Drivebase.sysIdQuasistatic(Direction.kForward));
        m_Driver.touchpad().and(m_Driver.triangle()).whileTrue(m_Drivebase.sysIdQuasistatic(Direction.kReverse));

        // reset the field-centric heading on left bumper press
        m_Driver.L1().onTrue(m_Drivebase.runOnce(() -> m_Drivebase.seedFieldCentric()));

        m_Drivebase.registerTelemetry(logger::telemeterize);
  }

  public void allianceBindings() {
    if (DriverStation.getAlliance().isPresent()) {
        double multiplier = DriverStation.getAlliance().get() == Alliance.Blue ? 1 : -1;
        m_Drivebase.setDefaultCommand(
                // Drivetrain will execute this command periodically
                m_Drivebase.applyRequest(() -> drive.withVelocityX(-m_Driver.getLeftY() * MaxSpeed * multiplier) // Drive
                                                                                                                // forward
                                                                                                                // with
                                                                                                                // negative
                                                                                                                // Y
                                                                                                                // (forward)
                        .withVelocityY(-m_Driver.getLeftX() * MaxSpeed * multiplier) // Drive left with negative X
                                                                                     // (left)
                        .withRotationalRate(-m_Driver.getRightX() * MaxAngularRate) // Drive counterclockwise with                                               // negative X (left)
                ));
    }
}

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
