// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <frc2/command/button/Trigger.h>
#include <frc2/command/StartEndCommand.h>

#include <frc2/command/Commands.h>

#include <frc2/command/RunCommand.h>

#include <frc/trajectory/constraint/DifferentialDriveVoltageConstraint.h>

#include "Constants.h"

#include <cmath>

#include <iostream>

#include <frc/DriverStation.h>

RobotContainer::RobotContainer()
{
  starttraj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("start.traj");
  start_returntraj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("start-return.traj");

  coral1_traj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-1-go.traj");
  coral1_returntraj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-1-return.traj");

  coral2_traj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-2-go.traj");
  coral2_returntraj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-2-return.traj");

  coral3_traj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-3-go.traj");
  coral3_returntraj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-3-return.traj");

  coral4_traj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-4-go.traj");
  coral4_returntraj = choreo::Choreo::LoadTrajectory<choreo::DifferentialSample>("coral-4-return.traj");

  R2Button = m_driverController.R2();
  L2Button = m_driverController.L2();

  CircleButton = m_driverController.Circle();
  SquareButton = m_driverController.Square();

  frc2::CommandPtr setArcadeDrive = frc2::cmd::RunOnce(
    [this]
    { m_driveMode = kArcadeDrive; }
  );

  frc2::CommandPtr setTankDrive = frc2::cmd::RunOnce(
    [this]
    { m_driveMode = kTankDrive; }
  );

  CircleButton.OnTrue(std::move(setArcadeDrive));
  SquareButton.OnTrue(std::move(setTankDrive));



  // Initialize all of your commands and subsystems here
  m_drivetrain.SetDefaultCommand(frc2::RunCommand(
      [this]
      {
        if (m_driveMode == kArcadeDrive) {
          m_drivetrain.ArcadeDrive(m_driverController.GetLeftY(), m_driverController.GetRightX());
        } else if (m_driveMode == kTankDrive) {
          m_drivetrain.TankDrive(m_driverController.GetLeftY(), m_driverController.GetRightY());
        }
      },
      {&m_drivetrain}));

  frc2::CommandPtr spittingCoral = frc2::cmd::StartEnd( // Define the command pointer (unique_ptr) as a StartEnd command with a lambda pointing to the subsystem.
      [this]
      { m_coralcollector.SpitCoral(); },
      [this]
      { m_coralcollector.StopSpitCoral(); },
      {&m_coralcollector});

  frc2::CommandPtr swallowingCoral = frc2::cmd::StartEnd( // Define the command pointer (unique_ptr) as a StartEnd command with a lambda pointing to the subsystem.
      [this]
      { m_coralcollector.SwallowCoral(); },
      [this]
      { m_coralcollector.StopSpitCoral(); },
      {&m_coralcollector});

  L2Button.WhileTrue(std::move(swallowingCoral)); // While the L2 button is being pressed, spit Coral
  R2Button.WhileTrue(std::move(spittingCoral));
}

frc2::CommandPtr RobotContainer::StartStopSpitCoral() {
  return frc2::cmd::Sequence(
    frc2::cmd::RunOnce([this]
                         { m_drivetrain.TankDrive(0.0, 0.0); }, // Stop the drivetrain at the end of the trajectory
                         {&m_drivetrain, &m_coralcollector}),
    frc2::RunCommand([&] { m_coralcollector.SpitCoral(); }, {&m_coralcollector}).WithTimeout(1_s), // Start spitting coral
    frc2::cmd::RunOnce([&]
                         { m_coralcollector.StopSpitCoral(); }, {&m_coralcollector}), // Stop spitting coral after 0.7 seconds
    frc2::cmd::Wait(1_s) // Wait for 1 second before continuing
  );
}

frc2::CommandPtr RobotContainer::GetAutonomousCommand()
{

  if (starttraj.has_value())
  {
    // Get the initial pose of the trajectory
    if (auto initialPose = starttraj.value().GetInitialPose(IsRedAlliance()))
    {
      // Reset odometry to the start of the trajectory
      m_drivetrain.ResetOdometry(initialPose.value());
    }
  }

  return frc2::cmd::Sequence(
      frc2::cmd::RunOnce([]
                   { fmt::print("Starting autonomous\n"); }),
      MakeChoreoCommand(starttraj), // Start the trajectory from start.traj
      StartStopSpitCoral(),
      MakeChoreoCommand(start_returntraj), // Continue with the middle trajectory

      frc2::cmd::RunOnce([this]
                         { m_drivetrain.TankDrive(0.0, 0.0); }, // Stop the drivetrain at the end of the trajectory
                         {&m_drivetrain, &m_coralcollector}),
      frc2::cmd::Wait(OperatorConstants::coralFillWait), // Wait for 1 second before continuing

      MakeChoreoCommand(coral1_traj), // Start the trajectory for coral 1
      StartStopSpitCoral(),
      MakeChoreoCommand(coral1_returntraj), // Return trajectory for coral 1

      frc2::cmd::RunOnce([this]
                         { m_drivetrain.TankDrive(0.0, 0.0); }, // Stop the drivetrain at the end of the trajectory
                         {&m_drivetrain, &m_coralcollector}),
      frc2::cmd::Wait(OperatorConstants::coralFillWait), // Wait for 1 second before continuing

      MakeChoreoCommand(coral2_traj), // Start the trajectory for coral 2
      StartStopSpitCoral(),
      MakeChoreoCommand(coral2_returntraj), // Return trajectory for coral 2

      frc2::cmd::RunOnce([this]
                         { m_drivetrain.TankDrive(0.0, 0.0); }, // Stop the drivetrain at the end of the trajectory
                         {&m_drivetrain, &m_coralcollector}),
      frc2::cmd::Wait(OperatorConstants::coralFillWait), // Wait for 1 second before continuing

      MakeChoreoCommand(coral3_traj), // Start the trajectory for coral 3
      StartStopSpitCoral(),
      MakeChoreoCommand(coral3_returntraj), // Return trajectory for coral 3

      frc2::cmd::RunOnce([this]
                         { m_drivetrain.TankDrive(0.0, 0.0); }, // Stop the drivetrain at the end of the trajectory
                         {&m_drivetrain, &m_coralcollector}),
      frc2::cmd::Wait(OperatorConstants::coralFillWait), // Wait for 1 second before continuing

      MakeChoreoCommand(coral4_traj), // Start the trajectory for coral 4
      StartStopSpitCoral(),
      MakeChoreoCommand(coral4_returntraj), // Return trajectory for coral 4

      frc2::cmd::RunOnce([]
                         { fmt::print("Stopping drivetrain\n"); }),

      frc2::cmd::RunOnce([this]
                         { m_drivetrain.TankDrive(0.0, 0.0); }, // Stop the drivetrain at the end of the trajectory
                         {&m_drivetrain, &m_coralcollector})

  );
}

bool RobotContainer::IsRedAlliance()
{
  auto alliance = frc::DriverStation::GetAlliance().value_or(frc::DriverStation::kBlue);
  return alliance == frc::DriverStation::kRed;
}

void RobotContainer::RunChoreo(const std::optional<choreo::Trajectory<choreo::DifferentialSample>> &trajectory)
{
  if (trajectory.has_value())
  {
    // Sample the trajectory at the current time into the autonomous period
    if (auto sample = trajectory.value().SampleAt(timer.Get(), IsRedAlliance()))
    {
      m_drivetrain.FollowTrajectory(sample.value());
    }
  }
}

void RobotContainer::InitChoreo(const std::optional<choreo::Trajectory<choreo::DifferentialSample>> &trajectory)
{
  // Reset and start the timer when the autonomous period begins
  timer.Restart();
}

bool RobotContainer::CheckTrajectoryValid(const std::optional<choreo::Trajectory<choreo::DifferentialSample>> &trajectory)
{
  // Continue running until the trajectory is complete
  if (trajectory.has_value())
  {
    return !(timer.Get().value() < trajectory.value().GetTotalTime().value());
  }
  return true; // If no trajectory, stop immediately
}

frc2::CommandPtr RobotContainer::MakeChoreoCommand(
    std::optional<choreo::Trajectory<choreo::DifferentialSample>> traj)
{
  return frc2::FunctionalCommand(
             // Initialize
             [this, traj]
             { InitChoreo(traj); },

             // Execute (do nothing each tick)
             [this, traj]
             { RunChoreo(traj); },

             // End (do nothing on end/interruption)
             [this, traj](bool) {},

             // isFinished
             [this, traj]
             { return CheckTrajectoryValid(traj); },

             // Requirements
             {&m_drivetrain, &m_coralcollector})
      .ToPtr();
}
