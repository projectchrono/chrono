// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// Unit test for a shaft-based transmission driving a shaft-based driveline.
//
// The HMMWV shaft engine, with the HMMWV automatic or the Audi manual shaft transmission, spins the wheels of an HMMWV
// with a fixed chassis and no tires, through its shaft driveline. The driveline must accelerate in the same way with
// all integrators, and the speeds of the transmission shafts must stay consistent with the gear ratio after the gear
// shifts.
//
// =============================================================================

#include <iostream>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/EngineShafts.h"
#include "chrono_vehicle/powertrain/ManualTransmissionShafts.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

// Final state of a run: driveshaft speed, gear, and speed of the gearbox input shaft times the gear ratio
struct RunResult {
    double driveshaft_speed;
    int gear;
    double gearbox_output_speed;
};

// Spin the wheels at throttle 0.5, with the SparseLU solver and the given integrator, set up as in the Chrono::Vehicle
// demos: for 1.2 s with the automatic transmission (it shifts up at 1 s), and for 0.3 s with the manual transmission,
// shifted up at 0.1 s and 0.2 s. Both runs end before the engine reaches its maximum speed.
RunResult SpinWheels(ChTimestepper::Type integrator_type, bool manual) {
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle.json"), ChContactMethod::NSC, false, false);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
    vehicle.GetChassis()->SetFixed(true);

    auto engine = chrono_types::make_shared<EngineShafts>(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    std::shared_ptr<ChTransmission> transmission;
    std::vector<double> ratios;  // gear ratios (reverse, then forward)
    if (manual) {
        transmission = chrono_types::make_shared<ManualTransmissionShafts>(GetVehicleDataFile("audi/json/audi_ManualTransmissionShafts.json"));
        ratios = {-0.272, 0.294, 0.364, 0.565, 1.075, 1.429, 1.516};
    } else {
        transmission = chrono_types::make_shared<AutomaticTransmissionShafts>(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
        ratios = {-0.1, 0.2, 0.4, 0.8};
    }
    vehicle.InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission));

    auto sys = vehicle.GetSystem();
    sys->SetSolverType(ChSolver::Type::SPARSE_LU);
    sys->SetTimestepperType(integrator_type);
    if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys->GetTimestepper())) {
        hht->SetAlpha(-0.2);
        hht->SetMaxIters(50);
        hht->SetAbsTolerances(1e-4, 1e2);
        hht->SetStepControl(false);
        hht->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
    } else if (integrator_type == ChTimestepper::Type::EULER_IMPLICIT) {
        auto euler = std::static_pointer_cast<ChTimestepperEulerImplicit>(sys->GetTimestepper());
        euler->SetMaxIters(50);
        euler->SetAbsTolerances(1e-4, 1e2);
    }

    DriverInputs inputs;
    inputs.m_throttle = 0.5;
    const double step = 1e-3;
    int num_steps = manual ? 300 : 1200;
    for (int i = 0; i < num_steps; i++) {
        if (manual && (i == 100 || i == 200))
            transmission->ShiftUp();
        vehicle.Synchronize(sys->GetChTime(), inputs);
        vehicle.Advance(step);
    }

    // Speed of the shaft at the gearbox input: the torque converter output, or the motorshaft (clutch engaged)
    double input_speed = manual ? transmission->GetOutputMotorshaftSpeed() : transmission->asAutomatic()->GetTorqueConverterOutputSpeed();
    RunResult result;
    result.driveshaft_speed = vehicle.GetDriveline()->GetOutputDriveshaftSpeed();
    result.gear = transmission->GetCurrentGear();
    result.gearbox_output_speed = ratios[result.gear] * input_speed;

    std::cout << "  driveshaft speed " << result.driveshaft_speed << "  gear " << result.gear << "  ratio * input speed " << result.gearbox_output_speed << std::endl;
    return result;
}

void CheckTransmission(ChTimestepper::Type integrator_type, bool manual) {
    RunResult ref = SpinWheels(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, manual);
    RunResult res = SpinWheels(integrator_type, manual);

    // The transmission shifted up
    ASSERT_GE(res.gear, 2);

    // The driveline accelerates as with the linearized Euler integrator
    EXPECT_NEAR(res.driveshaft_speed, ref.driveshaft_speed, 0.02 * ref.driveshaft_speed);

    // The speeds of the transmission shafts are consistent with the gear ratio and the driveshaft speed
    EXPECT_NEAR(res.gearbox_output_speed, res.driveshaft_speed, 1e-3 * res.driveshaft_speed);
}

class TransmissionShaftsTest : public ::testing::TestWithParam<ChTimestepper::Type> {};

TEST_P(TransmissionShaftsTest, automatic) {
    CheckTransmission(GetParam(), false);
}

TEST_P(TransmissionShaftsTest, manual) {
    CheckTransmission(GetParam(), true);
}

INSTANTIATE_TEST_SUITE_P(ChronoVehicle,
                         TransmissionShaftsTest,
                         ::testing::Values(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, ChTimestepper::Type::EULER_IMPLICIT, ChTimestepper::Type::HHT),
                         [](const ::testing::TestParamInfo<ChTimestepper::Type>& info) { return ChTimestepper::GetTypeAsString(info.param); });
