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
// Unit test for the simple wheeled-vehicle drivelines (ChSimpleDriveline and ChSimpleDrivelineXWD).
//
// A simple driveline passes the transmission torque to the axle shafts through ideal gears and differentials, so the
// driveshaft speed it reports to the transmission must be consistent with the torques it applies: at the reported
// speed, the driveshaft torque delivers the power of the axle torques (the differentials do not bias the torque while
// the wheels of an axle turn at the same speed). The driveshaft speed is then positive when a positive torque spins the
// wheels, as with the shaft-based drivelines. A torque within the zero band of ChSimpleDriveline is applied as zero.
//
// =============================================================================

#include <cmath>
#include <string>

#include "gtest/gtest.h"

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

// Power of the torques that the driveline applies to the shafts of the driven axles
double AxlePower(const WheeledVehicle& vehicle) {
    double power = 0;
    for (auto i : vehicle.GetDriveline()->GetDrivenAxleIndexes()) {
        for (auto side : {VehicleSide::LEFT, VehicleSide::RIGHT}) {
            auto shaft = vehicle.GetAxle(i)->m_suspension->GetAxle(side);
            power += shaft->GetAppliedLoad() * shaft->GetPosDt();
        }
    }
    return power;
}

// Vehicle with a fixed chassis and no tires, whose wheels are spun by applying the given driveshaft torque directly to
// the driveline for 0.2 s
class SpinningWheels {
  public:
    SpinningWheels(const std::string& vehicle_file, double torque) : vehicle(GetVehicleDataFile(vehicle_file), ChContactMethod::NSC, false, false) {
        vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
        vehicle.GetChassis()->SetFixed(true);
        vehicle.GetSystem()->SetSolverType(ChSolver::Type::SPARSE_LU);
        vehicle.GetSystem()->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        for (int i = 0; i < 200; i++)
            Step(torque);
    }

    // Pass the driveshaft torque to the driveline at the current state, without advancing it
    void Synchronize(double torque) { vehicle.GetDriveline()->Synchronize(vehicle.GetSystem()->GetChTime(), DriverInputs(), torque); }

    void Step(double torque) {
        Synchronize(torque);
        vehicle.Advance(1e-3);
    }

    double DriveshaftSpeed() const { return vehicle.GetDriveline()->GetOutputDriveshaftSpeed(); }

    WheeledVehicle vehicle;
};

void CheckPowerBalance(const std::string& vehicle_file) {
    const double torque = 100;
    SpinningWheels test(vehicle_file, torque);
    test.Synchronize(torque);

    // The driveshaft turns in the direction of the torque applied to it
    double speed = test.DriveshaftSpeed();
    EXPECT_GT(speed, 0);

    // At the reported speed, the driveshaft torque delivers the power of the axle torques
    double power = AxlePower(test.vehicle);
    EXPECT_GT(power, 0);
    EXPECT_NEAR(torque * speed, power, 1e-9 * power);
}

TEST(ChronoVehicle, simple_driveline_power) {
    CheckPowerBalance("hmmwv/vehicle/HMMWV_Vehicle_simple.json");
}

TEST(ChronoVehicle, simple_driveline_xwd_power) {
    CheckPowerBalance("MAN/vehicle/MAN_7t_Vehicle_6WD.json");
}

// A torque within the zero band (default 20) is applied as zero, and the reported speed does not depend on the torque
TEST(ChronoVehicle, simple_driveline_zero_band) {
    SpinningWheels test("hmmwv/vehicle/HMMWV_Vehicle_simple.json", 100);
    test.Step(100);

    test.Synchronize(10);
    double speed_band = test.DriveshaftSpeed();
    for (auto i : test.vehicle.GetDriveline()->GetDrivenAxleIndexes()) {
        for (auto side : {VehicleSide::LEFT, VehicleSide::RIGHT})
            EXPECT_EQ(test.vehicle.GetAxle(i)->m_suspension->GetAxle(side)->GetAppliedLoad(), 0.0);
    }

    test.Synchronize(100);
    EXPECT_DOUBLE_EQ(speed_band, test.DriveshaftSpeed());
}
