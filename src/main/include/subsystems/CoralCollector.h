#pragma once

#include <frc2/command/CommandPtr.h>
#include <frc2/command/SubsystemBase.h>

#include <ctre/phoenix6/TalonFXS.hpp>

class CoralCollector : public frc2::SubsystemBase {
    public:
        CoralCollector();
        void SpitCoral();
        void StopSpitCoral();
        void SwallowCoral();
    private:
        static constexpr char const *kCANBus{"rio"};

        ctre::phoenix6::hardware::TalonFXS motor{5, kCANBus};
        ctre::phoenix6::configs::TalonFXSConfiguration motorConfig;
};