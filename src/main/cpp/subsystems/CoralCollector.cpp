#include "subsystems/CoralCollector.h"

CoralCollector::CoralCollector() {
    motorConfig.Commutation.MotorArrangement = ctre::phoenix6::signals::MotorArrangementValue::Brushed_DC;
    motorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
    motorConfig.Commutation.BrushedMotorWiring = ctre::phoenix6::signals::BrushedMotorWiringValue::Leads_A_and_C;
    motorConfig.MotorOutput.Inverted = true;

    motor.GetConfigurator().Apply(motorConfig);
}

void CoralCollector::SpitCoral() {
    CoralCollector::motor.Set(0.5);
}

void CoralCollector::StopSpitCoral() {
    CoralCollector::motor.Set(0);
}

void CoralCollector::SwallowCoral() {
    CoralCollector::motor.Set(-0.5);
}