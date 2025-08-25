// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <units/acceleration.h>
#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/area.h>
#include <units/capacitance.h>
#include <units/charge.h>
#include <units/concentration.h>
#include <units/conductance.h>
#include <units/current.h>
#include <units/curvature.h>
#include <units/data.h>
#include <units/data_transfer_rate.h>
#include <units/density.h>
#include <units/dimensionless.h>
#include <units/energy.h>
#include <units/force.h>
#include <units/frequency.h>
#include <units/illuminance.h>
#include <units/impedance.h>
#include <units/inductance.h>
#include <units/length.h>
#include <units/luminous_flux.h>
#include <units/luminous_intensity.h>
#include <units/magnetic_field_strength.h>
#include <units/magnetic_flux.h>
#include <units/mass.h>
#include <units/moment_of_inertia.h>
#include <units/power.h>
#include <units/pressure.h>
#include <units/radiation.h>
#include <units/solid_angle.h>
#include <units/substance.h>
#include <units/temperature.h>
#include <units/time.h>
#include <units/torque.h>
#include <units/velocity.h>
#include <units/voltage.h>
#include <units/volume.h>

#include <frc/EigenCore.h>
#include <frc/kinematics/DifferentialDriveKinematics.h>

/**
 * The Constants header provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants.  This should not be used for any other
 * purpose.
 *
 * It is generally a good idea to place constants into subsystem- or
 * command-specific namespaces within this header, which can then be used where
 * they are needed.
 */

namespace OperatorConstants
{

    inline constexpr int kDriverControllerPort = 0;

    inline constexpr auto coralFillWait = 1.5_s;

} // namespace OperatorConstants

namespace MathematicalConstants 
{
    inline constexpr double kPi = 3.14159265358979323846; // Pi constant
    inline constexpr double kE = 2.71828182845904523536; // Euler's number
}

namespace RobotConstants
{
    inline constexpr auto kWheelDiameter = 0.1524_m;                   // 6 inches in meters
    inline constexpr auto kWheelCircumference = kWheelDiameter * 3.14159265358979323846; // Circumference of the wheel
    inline constexpr auto kGearRatio = 8.46;                           // 8.46:1 gear ratio (confirm with mr harper) - not needed

    // Converting between wheel speeds and chassis speeds
    inline frc::DifferentialDriveKinematics kinematics{27_in};


    namespace CTREConstants { // For some damn reason CTRE loves to use their own units
        // CHANGE ALL VALUES LATER BY USING TUNER X OR SYSID TO FIND VALUES
        inline constexpr units::dimensionless::scalar_t kS = 0.85; // Static friction voltage
        inline constexpr units::dimensionless::scalar_t kV = 2.5; // Velocity voltage
        inline constexpr units::dimensionless::scalar_t kA = 0.43; // Acceleration voltage

        inline constexpr units::dimensionless::scalar_t kP = 0.175; // Proportional gain for velocity control
        inline constexpr units::dimensionless::scalar_t kI = 0; // no output for integrated error
        inline constexpr units::dimensionless::scalar_t kD = 0.1; // A velocity error of 1 rps results in 0.1 V output

        inline constexpr units::angular_velocity::turns_per_second_t kMotionMagicCruiseVelocity = 7.09_tps;
    }
}


namespace LTVUnicycleController
{
    inline constexpr wpi::array kQ = {0.0625, 0.125, 2.0};
    inline constexpr wpi::array kR = {1.0, 2.0};

    inline constexpr auto kdT = 0.02_s;
    inline constexpr auto kMaxVelocity = 3.55_mps;
}


namespace ElectricalConstants
{
    inline constexpr char const *kCANBus{"rio"};
}
