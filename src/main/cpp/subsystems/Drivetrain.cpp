#include "subsystems/Drivetrain.h"
#include <frc/drive/DifferentialDrive.h>
#include <frc/kinematics/DifferentialDriveWheelSpeeds.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/sysid/SysIdRoutine.h>
#include <ctre/phoenix6/SignalLogger.hpp>

#include "Constants.h"

#include <frc/MathUtil.h>

Drivetrain::Drivetrain()
{
    RightMotorSlave.SetControl(ctre::phoenix6::controls::Follower{RightMotorMaster.GetDeviceID(), false});
    LeftMotorSlave.SetControl(ctre::phoenix6::controls::Follower{LeftMotorMaster.GetDeviceID(), false});

    motorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

    // Bursty current limit
    motorConfig.CurrentLimits.SupplyCurrentLimit = 60_A;
    // Limits applied after 1.5s
    motorConfig.CurrentLimits.SupplyCurrentLowerTime = 1.5_s;
    motorConfig.CurrentLimits.SupplyCurrentLowerLimit = 40_A;

    motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    motorConfig.Slot0.kS = RobotConstants::CTREConstants::kS;
    motorConfig.Slot0.kV = RobotConstants::CTREConstants::kV;
    motorConfig.Slot0.kA = RobotConstants::CTREConstants::kA;

    motorConfig.Slot0.kP = RobotConstants::CTREConstants::kP;
    motorConfig.Slot0.kI = RobotConstants::CTREConstants::kI;
    motorConfig.Slot0.kD = RobotConstants::CTREConstants::kD;

    motorConfig.MotionMagic.MotionMagicAcceleration = 14.8_tr_per_s_sq; // Target acceleration of 14.8 rps/s (0.25 seconds to max)
    motorConfig.MotionMagic.MotionMagicJerk = 1000_tr_per_s_cu; // Target jerk of 4000 rps/s/s (0.1 seconds)


    // Set the motor type to brushed (CIM motors)
    motorConfig.Commutation.MotorArrangement = ctre::phoenix6::signals::MotorArrangementValue::Brushed_DC;

    // Left side sensor fusion with left CANcoder
    motorConfig.ExternalFeedback.FeedbackRemoteSensorID = LeftEncoder.GetDeviceID();

    motorConfig.ExternalFeedback.ExternalFeedbackSensorSource = ctre::phoenix6::signals::ExternalFeedbackSensorSourceValue::RemoteCANcoder;
    motorConfig.ExternalFeedback.SensorToMechanismRatio = 1.0; // 1:1 ratio for encoder to wheel
    motorConfig.ExternalFeedback.RotorToSensorRatio = RobotConstants::kGearRatio;

    LeftMotorMaster.GetConfigurator().Apply(motorConfig);
    LeftMotorSlave.GetConfigurator().Apply(motorConfig);

    motorConfig.MotorOutput.Inverted = true; // Invert right motor output
    motorConfig.ExternalFeedback.FeedbackRemoteSensorID = RightEncoder.GetDeviceID(); // Use right encoder for feedback

    RightMotorMaster.GetConfigurator().Apply(motorConfig);
    RightMotorSlave.GetConfigurator().Apply(motorConfig);

    encoderConfig.MagnetSensor.SensorDirection = ctre::phoenix6::signals::SensorDirectionValue::Clockwise_Positive;
    LeftEncoder.GetConfigurator().Apply(encoderConfig);

    encoderConfig.MagnetSensor.SensorDirection = ctre::phoenix6::signals::SensorDirectionValue::CounterClockwise_Positive;
    RightEncoder.GetConfigurator().Apply(encoderConfig);

    frc::SmartDashboard::PutData("Field", &m_field);
}



void Drivetrain::Periodic()
{

    auto [distanceLeft, distanceRight] = GetWheelDistances();

    // Implementation of subsystem periodic method goes here.
    m_odometry.Update(IMU.GetRotation2d(),
                      distanceLeft,
                      distanceRight);
    m_field.SetRobotPose(m_odometry.GetPose());
}

void Drivetrain::ResetEncoders()
{
    LeftEncoder.SetPosition(0_tr);
    RightEncoder.SetPosition(0_tr);
}

Drivetrain::WheelDistances Drivetrain::GetWheelDistances()
{
    auto leftEncoderPosition = LeftEncoder.GetPosition().GetValueAsDouble();
    auto rightEncoderPosition = RightEncoder.GetPosition().GetValueAsDouble();

    double leftWheelRotations = leftEncoderPosition;
    double rightWheelRotations = rightEncoderPosition;

    units::meter_t distanceLeft = leftWheelRotations * RobotConstants::kWheelCircumference;
    units::meter_t distanceRight = rightWheelRotations * RobotConstants::kWheelCircumference;

    return {distanceLeft, distanceRight};
}

double Drivetrain::GetAverageEncoderDistance()
{
    auto [distanceLeft, distanceRight] = GetWheelDistances();

    return (distanceLeft + distanceRight).value() / 2.0;
}

ctre::phoenix6::hardware::CANcoder &Drivetrain::GetLeftEncoder()
{
    return LeftEncoder;
}
ctre::phoenix6::hardware::CANcoder &Drivetrain::GetRightEncoder()
{
    return RightEncoder;
}

ctre::phoenix6::hardware::Pigeon2 &Drivetrain::GetIMU()
{
    return IMU;
}

frc::Pose2d Drivetrain::GetPose()
{
    return m_odometry.GetPose();
}

double Drivetrain::GetTurnRate()
{
    return IMU.GetAngularVelocityZWorld().GetValueAsDouble();
}

void Drivetrain::Drive(units::angular_velocity::turns_per_second_t left_power, units::angular_velocity::turns_per_second_t right_power)
{
    LeftMotorMaster.SetControl(m_magicvelocity_duty.WithVelocity(left_power));
    RightMotorMaster.SetControl(m_magicvelocity_duty.WithVelocity(right_power));
}

double Drivetrain::ShapeAndDeadband(double value, double deadband, double exponent) {
    value = frc::ApplyDeadband(value, deadband);
    return std::copysign(pow(value, exponent), value);
}

void Drivetrain::TankDrive(double left_power, double right_power)
{
    left_power = -(ShapeAndDeadband(left_power));
    right_power = -(ShapeAndDeadband(right_power));

    LeftMotorMaster.SetControl(m_duty_cycle_request.WithOutput(left_power));
    RightMotorMaster.SetControl(m_duty_cycle_request.WithOutput(right_power));
}

void Drivetrain::ArcadeDrive(double forward, double rotation) {
    
    
    forward = std::clamp(forward, -1.0, 1.0);
    rotation = std::clamp(rotation, -1.0, 1.0);

    forward = -(ShapeAndDeadband(forward));
    rotation = (ShapeAndDeadband(rotation));

    double leftspeed = forward + rotation;
    double rightspeed = forward - rotation;

    double greaterInput = (std::max)(std::abs(forward), std::abs(rotation));
    double lesserInput = (std::min)(std::abs(forward), std::abs(rotation));

    if (greaterInput == 0.0) {
        LeftMotorMaster.SetControl(m_duty_cycle_request.WithOutput(0));
        RightMotorMaster.SetControl(m_duty_cycle_request.WithOutput(0));
        return;
    }

    double saturatedInput = (greaterInput + lesserInput) / greaterInput;
    leftspeed /= saturatedInput;
    rightspeed /= saturatedInput;

    LeftMotorMaster.SetControl(m_duty_cycle_request.WithOutput(leftspeed));
    RightMotorMaster.SetControl(m_duty_cycle_request.WithOutput(rightspeed));
}

frc::DifferentialDriveWheelSpeeds Drivetrain::GetWheelSpeeds()
{

    units::angular_velocity::turns_per_second_t leftVelocity = LeftEncoder.GetVelocity().GetValue();
    units::angular_velocity::turns_per_second_t rightVelocity = RightEncoder.GetVelocity().GetValue();

    auto leftWheelRPS = leftVelocity.value();
    auto rightWheelRPS = rightVelocity.value();

    // Convert rotational velocity to linear velocity (meters per second)
    units::meters_per_second_t leftSpeed = leftWheelRPS * RobotConstants::kWheelCircumference * 1_Hz;
    units::meters_per_second_t rightSpeed = rightWheelRPS * RobotConstants::kWheelCircumference * 1_Hz;

    return {leftSpeed, rightSpeed};
}

units::degree_t Drivetrain::GetHeading() const
{
    return IMU.GetRotation2d().Degrees();
}

void Drivetrain::FollowTrajectory(const choreo::DifferentialSample &traj)
{

    // Get the current pose of the robot
    frc::Pose2d pose = GetPose();

    // Get the velocity feedforward specified by the sample
    frc::ChassisSpeeds ff = traj.GetChassisSpeeds();

    // Generate the next speeds for the robot
    frc::ChassisSpeeds speeds = controller.Calculate(
        pose,
        traj.GetPose(),
        ff.vx,
        ff.omega);

    frc::DifferentialDriveWheelSpeeds wheelSpeeds = RobotConstants::kinematics.ToWheelSpeeds(speeds);

    // Calculate time delta
    auto currentTime = frc::Timer::GetFPGATimestamp();
    auto dt = currentTime - m_lastTime;

    // Convert linear wheel speeds to angular motor speeds
    // Formula: angular_velocity = linear_velocity / wheel_radius * gear_ratio
    units::meter_t wheelRadius = RobotConstants::kWheelDiameter / 2.0;

    // Convert linear velocity to angular velocity (rad/s)
    units::radians_per_second_t leftWheelAngularVel{(wheelSpeeds.left / wheelRadius).value()};
    units::radians_per_second_t rightWheelAngularVel{(wheelSpeeds.right / wheelRadius).value()};

    // Convert to turns per second
    units::angular_velocity::turns_per_second_t leftAngularVel{
        leftWheelAngularVel.value() / ((2.0 * MathematicalConstants::kPi) * RobotConstants::kGearRatio)};
    units::angular_velocity::turns_per_second_t rightAngularVel{
        rightWheelAngularVel.value() / ((2.0 * MathematicalConstants::kPi) * RobotConstants::kGearRatio)};

    // Get current encoder positions and add incremental movement
    units::turn_t currentLeftPos = LeftEncoder.GetPosition().GetValue();
    units::turn_t currentRightPos = RightEncoder.GetPosition().GetValue(); /*

    // Calculate position increment for this time step
    units::turn_t leftPositionTarget = currentLeftPos + (leftAngularVel * dt);
    units::turn_t rightPositionTarget = currentRightPos + (rightAngularVel * dt);*/
    
    //Drive(leftPositionTarget, rightPositionTarget);
    Drive(leftAngularVel, rightAngularVel);

    // UPDATE: You need to update lastTime for the next call!
    m_lastTime = currentTime;
}

void Drivetrain::ResetOdometry(frc::Pose2d init_pose)
{

    auto [distanceLeft, distanceRight] = GetWheelDistances();

    m_lastTime = frc::Timer::GetFPGATimestamp();

    m_odometry.ResetPosition(IMU.GetRotation2d(),
                             units::meter_t{distanceLeft},
                             units::meter_t{distanceRight}, init_pose);
}