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
// Contributors: Dan Negrut
// =============================================================================
//
// A free bus drives an offset, flexible boom through a quarter turn (pi/2 rad), then coasts.
// Observe the bus reaction, tip vibration, and reduced-model angular momentum.
// No ground, gravity, visualization, or external data files are required.
// All quantities are in SI units, angles in radians.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "chrono/ChVersion.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/fea/ChFfrfBody.h"
#ifdef CHRONO_PARDISO_MKL
    #include "chrono_pardisomkl/ChSolverPardisoMKL.h"
#endif

using namespace chrono;
using namespace chrono::fea;

namespace boom_demo {
using Vec = ChVectorDynamic<>;
using V3 = Eigen::Vector3d;
constexpr double pi = CH_PI;

// A slender 8 m boom (Wu and Haug slewing-beam properties): 24 Euler elements, lumped mass.
struct Beam {
    std::shared_ptr<ChMesh> mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    Beam() {
        mesh->SetAutomaticGravity(false);
        auto section = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
        section->SetAxialRigidity(5.03e6);
        section->SetBendingRigidityY(566);
        section->SetBendingRigidityZ(566);
        section->SetTorsionRigidityX(435.38461538461536);
        section->SetMassPerUnitLength(0.201);
        section->SetInertiasPerUnitLength(2.27e-5, 2.27e-5, 0);
        section->SetArtificialJyyJzzFactor(0);
        section->SetRayleighDamping(0);
        for (int i = 0; i <= 24; ++i) {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(i / 3.0, 0, 0), QuatFromAngleX(0.35)));
            node->SetMass(0);
            node->GetInertia().setZero();
            nodes.push_back(node);
            mesh->AddNode(node);
            if (i) {
                auto element = chrono_types::make_shared<ChElementBeamEuler>();
                element->SetNodes(nodes[i - 1], node);
                element->SetSection(section);
                mesh->AddElement(element);
            }
        }
    }
};

ChFfrfReductionResult Reduce() {
    ChSystemNSC source;
    source.SetNumThreads(1);
    Beam beam;
    source.Add(beam.mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    return ChFfrfReduction::BuildWithRotations(*beam.mesh, {beam.nodes.front(), beam.nodes.back()}, 16, false);
}

class Slew : public ChFunction {
  public:
    double duration;
    explicit Slew(double t) : duration(t) {}
    Slew* Clone() const override { return new Slew(*this); }
    double GetVal(double t) const override {
        double u = std::clamp(t / duration, 0.0, 1.0);
        return pi / 2 * (u - std::sin(2 * pi * u) / (2 * pi));
    }
    double GetDer(double t) const override { return t <= 0 || t >= duration ? 0 : pi / (2 * duration) * (1 - std::cos(2 * pi * t / duration)); }
    double GetDer2(double t) const override { return t <= 0 || t >= duration ? 0 : pi * pi / (duration * duration) * std::sin(2 * pi * t / duration); }
};

void Configure(ChSystemNSC& sys) {
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(VNULL);
#ifdef CHRONO_PARDISO_MKL
    auto solver = chrono_types::make_shared<ChSolverPardisoMKL>();
#else
    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
#endif
    solver->LockSparsityPattern(true);
    solver->SetMatrixSymmetryType(ChDirectSolverLS::MatrixSymmetryType::GENERAL);
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::HHT);
    auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetAlpha(0);
    hht->SetStepControl(false);
    hht->SetMaxIters(40);
    hht->SetRelTolerance(1e-10);
    hht->SetAbsTolerances(1e-9, 1e-9);
    hht->AcceptTerminatedStep(false);
    hht->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
}

std::shared_ptr<ChBody> AddBus(ChSystemNSC& sys) {
    auto bus = chrono_types::make_shared<ChBody>();
    bus->SetMass(4);
    bus->SetInertiaXX(ChVector3d(4, 12, 12));
    bus->SetPos(ChVector3d(-0.5, 0, 0));
    sys.AddBody(bus);
    return bus;
}

std::shared_ptr<ChLinkMotorRotationAngle> AddMotor(ChSystemNSC& sys, std::shared_ptr<ChNodeFEAxyzrot> root, std::shared_ptr<ChBody> bus, double duration) {
    auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    motor->Initialize(root, bus, ChFrame<>());  // Common absolute Z axis, perpendicular to the boom.
    motor->SetAngleFunction(chrono_types::make_shared<Slew>(duration));
    sys.AddLink(motor);
    return motor;
}

}  // namespace boom_demo

#ifndef FFRF_BOOM_NO_MAIN
int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;
    try {
        using namespace boom_demo;
        auto data = Reduce();
        // First coupled elastic frequency (rad/s), computed from the assembled linear model of this system.
        constexpr double first_coupled_frequency = 5.5166409956354805;
        double period = 2 * pi / first_coupled_frequency, duration = 6 * period;
        ChFfrfReduction::SetModalDamping(data.model, 0.01);  // Deformation only; free rigid motion is undamped.
        ChSystemNSC sys;
        Configure(sys);
        auto bus = AddBus(sys);
        // The body creates and owns its zero-mass boundary nodes; the reduced body holds the FE mass.
        auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
        sys.Add(body);
        const auto& nodes = body->GetBoundaryNodesXYZrot();
        // Mean axes separate elastic deformation from the free rigid motion of the boom. Place the boom before the
        // motor reads the pose of its root node.
        body->Initialize(ChFrame<>(data.reference_center, QUNIT));
        AddMotor(sys, nodes.front(), bus, duration);
        // Initialize only places the boom; assemble the initial accelerations and reactions of the whole system.
        sys.ComputeCollisions();
        if (sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION) != AssemblyAnalysis::ExitFlag::SUCCESS)
            throw std::runtime_error("Initial acceleration assembly failed");
        std::cout << std::setprecision(9) << "Free bus: mass 4 kg, inertia (4,12,12) kg m^2; hinge offset 0.5 m\n"
                  << "First coupled elastic frequency: " << first_coupled_frequency << " rad/s (" << first_coupled_frequency / (2 * pi)
                  << " Hz)\nQuarter-turn (pi/2 rad) slew: " << duration << " s; peak relative rate / omega1 = " << 1.0 / 12 << "; coast: " << 10 * period << " s\n"
                  << "The 1% ratio applies to free-boom modes; assembled vibration decays more slowly.\n"
                  << "time_s bus_angle_rad tip_root_y_m model_Hcom_world_x_Nms model_Hcom_world_y_Nms model_Hcom_world_z_Nms\n";
        for (int step = 0; step <= 3840; ++step) {
            if (step % 480 == 0) {
                const auto& e = body->Evaluate();
                // Mean axes keep the boom frame at its mass center; report model momentum about the system mass center.
                Vec momentum = e.Mz * e.z;
                V3 origin = body->GetFrame().GetPos().eigen(), bus_pos = bus->GetPos().eigen();
                double boom_mass = data.model.M0(0, 0), bus_mass = bus->GetMass();
                V3 center = (boom_mass * origin + bus_mass * bus_pos) / (boom_mass + bus_mass);
                V3 h = e.R * momentum.segment<3>(3) + (origin - center).cross(V3(e.R * momentum.head<3>())) + bus->GetRotMat() * bus->GetInertia() * bus->GetAngVelLocal().eigen() +
                       (bus_pos - center).cross(V3(bus_mass * bus->GetPosDt().eigen()));
                auto tip = nodes.front()->GetRot().RotateBack(nodes.back()->GetPos() - nodes.front()->GetPos());
                std::cout << sys.GetChTime() << ' ' << bus->GetRot().GetRotVec().z() << ' ' << tip.y() << ' ' << h.transpose() << '\n';
            }
            if (step < 3840 && !sys.DoStepDynamics(period / 240))
                throw std::runtime_error("Free bus-boom integration failed");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
#endif
