#pragma once

#include <frc2/command/CommandPtr.h>
#include <frc2/command/Subsystembase.h>

#include <frc2/command/sysid/SysIdRoutine.h>
#include <ctre/phoenix6/SignalLogger.hpp>

#include <ctre/phoenix6/TalonFXS.hpp>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>

#include <frc/geometry/Pose2d.h>
#include <frc/controller/LTVUnicycleController.h>

#include <choreo/Choreo.h>

#include <frc/EigenCore.h>
#include <frc/Encoder.h>
#include <frc/kinematics/DifferentialDriveWheelSpeeds.h>

#include <frc/controller/SimpleMotorFeedforward.h>

#include <frc/kinematics/DifferentialDriveOdometry.h>

#include <frc/smartdashboard/Field2d.h>

#include "Constants.h"

class Drivetrain : public frc2::SubsystemBase
{
public:
    Drivetrain();

    void Periodic() override;

    struct WheelDistances {
        units::meter_t distance_left;
        units::meter_t distance_right;
    };

    /**
     * Drives the robot with the specified left and right voltages.
     *
     * @param left_power the power to apply to the left side of the drive
     * @param right_power the power to apply to the right side of the drive
     */
    void Drive(units::angular_velocity::turns_per_second_t left_power, units::angular_velocity::turns_per_second_t right_power);

    void TankDrive(double left_power, double right_power);
    void ArcadeDrive(double forward, double rotation);

    double ShapeAndDeadband(double value, double deadband = 0.05, double exponent = 2);

    /**
     * Resets the odometry to the specified pose.
     *
     * @param pose The pose to which to set the odometry.
     */
    void ResetOdometry(frc::Pose2d init_pose);

    /**
     * Follows a trajectory specified by a choreo::DifferentialSample.
     * @param traj The trajectory to follow.
     */
    void FollowTrajectory(const choreo::DifferentialSample &traj);

    /**
     * Resets the drive encoders to currently read a position of 0.
     */
    void ResetEncoders();

    /**
     * Gets the average distance of the TWO encoders.
     *
     * @return the average of the TWO encoder readings
     */
    double GetAverageEncoderDistance();

    /**
     * Gets the left drive encoder.
     *
     * @return the left drive encoder
     */
    ctre::phoenix6::hardware::CANcoder &GetLeftEncoder();

    /**
     * Gets the right drive encoder.
     *
     * @return the right drive encoder
     */
    ctre::phoenix6::hardware::CANcoder &GetRightEncoder();

    /**
     * Gets the IMU
     * @return the IMU
     */

    ctre::phoenix6::hardware::Pigeon2 &GetIMU();

    /**
     * Returns the heading of the robot.
     *
     * @return the robot's heading in degrees, from -180 to 180
     */
    units::degree_t GetHeading() const;

    /**
     * Returns the turn rate of the robot.
     *
     * @return The turn rate of the robot, in degrees per second
     */
    double GetTurnRate();

    /**
     * Returns the currently-estimated pose of the robot.
     *
     * @return The pose.
     */
    frc::Pose2d GetPose();

    /**
     * Returns the current wheel speeds of the robot.
     *
     * @return The current wheel speeds.
     */
    frc::DifferentialDriveWheelSpeeds GetWheelSpeeds();

    WheelDistances GetWheelDistances();



private:

    // Left motors (TBD)
    ctre::phoenix6::hardware::TalonFXS LeftMotorMaster{1, ElectricalConstants::kCANBus};
    ctre::phoenix6::hardware::TalonFXS LeftMotorSlave{2, ElectricalConstants::kCANBus};

    // Right motors (TBD)
    ctre::phoenix6::hardware::TalonFXS RightMotorMaster{3, ElectricalConstants::kCANBus};
    ctre::phoenix6::hardware::TalonFXS RightMotorSlave{4, ElectricalConstants::kCANBus};

    // Motor Encoders from CTRE
    ctre::phoenix6::hardware::CANcoder LeftEncoder{6, ElectricalConstants::kCANBus};
    ctre::phoenix6::hardware::CANcoder RightEncoder{7, ElectricalConstants::kCANBus};

    // IMU incl gyroscope, accelerometer, etc
    ctre::phoenix6::hardware::Pigeon2 IMU{8, ElectricalConstants::kCANBus};

    ctre::phoenix6::controls::MotionMagicVelocityVoltage m_magicvelocity_duty{0_tps};

    // create a duty cycle request. directly controls voltage instead of using profiles
    ctre::phoenix6::controls::DutyCycleOut m_duty_cycle_request{0.0};

    ctre::phoenix6::configs::TalonFXSConfiguration motorConfig;
    ctre::phoenix6::configs::CANcoderConfiguration encoderConfig;

    // Kinematics for differential drive
    frc::LTVUnicycleController controller{
        LTVUnicycleController::kQ,
        LTVUnicycleController::kR,
        LTVUnicycleController::kdT,
        LTVUnicycleController::kMaxVelocity};

    units::time::second_t m_lastTime;

    frc::Field2d m_field;

    // Odometry class for tracking robot pose
    frc::DifferentialDriveOdometry m_odometry{IMU.GetRotation2d(), GetWheelDistances().distance_left, GetWheelDistances().distance_right};
};