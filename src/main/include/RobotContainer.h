// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc2/command/CommandPtr.h>
#include <frc2/command/button/CommandPS5Controller.h>

#include "subsystems/Drivetrain.h"
#include "subsystems/CoralCollector.h"

#include <choreo/Choreo.h>

#include <frc/Timer.h>

/**
 * This class is where the bulk of the robot should be declared.  Since
 * Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link Robot} periodic methods (other than the
 * scheduler calls).  Instead, the structure of the robot (including subsystems,
 * commands, and trigger mappings) should be declared here.
 */
class RobotContainer
{
public:
  RobotContainer();

  frc2::CommandPtr GetAutonomousCommand();

  bool IsRedAlliance();
  void RunChoreo(const std::optional<choreo::Trajectory<choreo::DifferentialSample>> &trajectory);
  bool CheckTrajectoryValid(const std::optional<choreo::Trajectory<choreo::DifferentialSample>> &trajectory);

  frc2::CommandPtr MakeChoreoCommand(std::optional<choreo::Trajectory<choreo::DifferentialSample>> traj);

  void InitChoreo(const std::optional<choreo::Trajectory<choreo::DifferentialSample>> &trajectory);

  frc2::CommandPtr StartStopSpitCoral();

private:
  // Replace with CommandPS4Controller or CommandJoystick if needed
  frc2::CommandPS5Controller m_driverController{0};
  frc2::Trigger R2Button;
  frc2::Trigger L2Button;

  frc2::Trigger CircleButton;
  frc2::Trigger SquareButton;

  enum DriveMode
  {
    kTankDrive,
    kArcadeDrive
  };

  DriveMode m_driveMode = kArcadeDrive; // Default drive mode

  CoralCollector m_coralcollector; // coralcollector subsystem

  // The robot's subsystems are defined here...
  Drivetrain m_drivetrain;
  

  std::optional<choreo::Trajectory<choreo::DifferentialSample>> starttraj;
  std::optional<choreo::Trajectory<choreo::DifferentialSample>> start_returntraj;

  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral1_traj;
  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral1_returntraj;

  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral2_traj;
  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral2_returntraj;

  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral3_traj;
  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral3_returntraj;

  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral4_traj;
  std::optional<choreo::Trajectory<choreo::DifferentialSample>> coral4_returntraj;




  frc::Timer timer;
};
