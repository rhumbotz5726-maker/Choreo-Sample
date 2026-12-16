// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.DriveSubsystem;

import java.util.List;

import choreo.auto.AutoFactory;
import choreo.trajectory.Trajectory;

public final class Autos {
  /** Example static factory for an autonomous command. */
  public DriveSubsystem driveSub;

  public AutoFactory autoFactory;
 
  public Autos(DriveSubsystem driveSub) {
    this.driveSub = driveSub;
    autoFactory = new AutoFactory(
    //these are method pointers they basically tell the code "Hey the method you want is right here"
        driveSub::getPose,
        driveSub::resetOdometry,
        driveSub::followTrajectory,
        false, 
        driveSub
    );
  }

  public Command driveTest(String name){
    return Commands.sequence(
      autoFactory.resetOdometry(name),
      autoFactory.trajectoryCmd(name)
      );
    }


  
}
