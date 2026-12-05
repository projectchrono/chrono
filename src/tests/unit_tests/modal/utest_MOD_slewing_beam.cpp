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
// Cross-validation of the two reduced-order flexible models against the full finite element model on a slewing beam.
// An 8 m beam (40 corotational Euler elements) is clamped to a hub that a motor spins up to 1 rad/s in 15 s and then
// turns at constant speed until 50 s. The same beam is modeled four ways: full FE (the reference), eight ChFfrfBody
// objects, and eight ChCmsAssembly parts with the Craig-Bampton and with the Herting reduction; the parts are joined at
// their cuts by ChLinkMateFix and keep 12 modes each. Each reduced model must follow the full FE model on the tip
// displacement relative to the hub (axial and in-plane), the in-plane tip rotation and the motor torque, over the whole
// run and over the steady phase (t >= 15 s). All quantities are in SI units, angles in radians.
//
// HHT runs with alpha = 0: with alpha < 0, HHT adds to a rotating reduced body a spurious angular acceleration of about
// 0.2 |alpha| omega^3 h, which the motor absorbs as a torque (see the FEA manual); full FE carries no such error.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono_modal/ChCmsAssembly.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

namespace {

constexpr double kLength = 8.0;     // beam length
constexpr double kSpinup = 15.0;    // duration of the spin-up
constexpr double kSpeed = 1.0;      // final angular speed of the hub
constexpr double kDuration = 50.0;  // simulated time
constexpr double kStep = 0.002;     // integration step
constexpr double kSample = 0.01;    // sampling interval of the channels
constexpr double kBeta = 0.005;     // stiffness-proportional Rayleigh damping
constexpr int kElements = 40;
constexpr int kParts = 8;
constexpr int kModes = 12;

// Tolerances. U is the error of the 40-element full FE model against the same model with 80 elements, both at the
// 2 ms step, per channel and window, relative to the peak of the 40-element run in that window; the tolerance is
// max(1 %, 5 U). Measured on Dec 5, 2026 on Chrono 23cbd7e131 with the FFRF classes (Windows, MSVC, Release, Pardiso
// MKL), fixed before the reduced models were run against them.
constexpr double kToleranceFloor = 0.01;
struct Uncertainty {
    double whole, steady;
};
constexpr Uncertainty kUncertaintyUx{7.251180592159931e-4, 2.5836586094899773e-4};
constexpr Uncertainty kUncertaintyUy{4.027858334886659e-4, 2.665327952238216e-2};
constexpr Uncertainty kUncertaintyThetaZ{5.161068017004127e-4, 2.672013586750666e-2};
constexpr Uncertainty kUncertaintyTorque{3.2609145806707e-4, 1.4737902241726783e-1};
constexpr double kOutOfPlaneLimit = 1e-9;  // the out-of-plane tip displacement is zero by symmetry

enum class Model { FULL_FE, FFRF, CRAIG_BAMPTON, HERTING };

// Hub angle: smooth spin-up to kSpeed over kSpinup (zero angular acceleration at both ends), then constant speed.
class SlewAngle : public ChFunction {
  public:
    SlewAngle* Clone() const override { return new SlewAngle(*this); }
    double GetVal(double t) const override {
        const double tau = t / kSpinup;
        if (tau < 1)
            return kSpeed * kSpinup * (tau * tau / 2 + (std::cos(CH_2PI * tau) - 1) / (CH_2PI * CH_2PI));
        return kSpeed * kSpinup * (tau - 0.5);
    }
    double GetDer(double t) const override {
        const double tau = t / kSpinup;
        if (tau < 1)
            return kSpeed * (tau - std::sin(CH_2PI * tau) / CH_2PI);
        return kSpeed;
    }
    double GetDer2(double t) const override {
        if (t < kSpinup)
            return kSpeed / kSpinup * (1 - std::cos(CH_2PI * t / kSpinup));
        return 0;
    }
};

std::shared_ptr<ChBeamSectionEulerAdvancedGeneric> MakeSection() {
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>();
    section->SetAxialRigidity(5.03e6);
    section->SetTorsionRigidityX(6.047e5);
    section->SetBendingRigidityY(33.08);
    section->SetBendingRigidityZ(566.6);
    section->SetMassPerUnitLength(0.2019);
    section->SetInertiaJxxPerUnitLength(2.28e-5);
    section->SetSectionRotation(0);
    section->SetCenterOfMass(0, 0);
    section->SetCentroidY(0);
    section->SetCentroidZ(0);
    section->SetShearCenterY(0);
    section->SetShearCenterZ(0);
    section->SetArtificialJyyJzzFactor(1.0 / 500.0);
    section->SetRayleighDampingAlpha(0);
    section->SetRayleighDampingBeta(kBeta);
    return section;
}

std::shared_ptr<ChMesh> MakeMesh() {
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    return mesh;
}

std::shared_ptr<ChNodeFEAxyzrot> MakeNode(double x) {
    auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(x, 0, 0), QUNIT));
    node->SetMass(0);
    node->GetInertia().setZero();
    return node;
}

void Fix(ChSystem& sys, std::shared_ptr<ChBodyFrame> a, std::shared_ptr<ChBodyFrame> b, double x) {
    auto link = chrono_types::make_shared<ChLinkMateFix>();
    link->Initialize(a, b, ChFrame<>(ChVector3d(x, 0, 0), QUNIT));
    sys.AddLink(link);
}

struct Channels {
    std::vector<double> time, ux, uy, uz, theta_z, torque;
    unsigned int terminated_steps = 0;  // steps that ended at the Newton iteration limit
};

Channels Simulate(Model model) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::HHT);
    auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetAlpha(0);
    hht->SetStepControl(false);
    const auto section = MakeSection();

    auto ground = chrono_types::make_shared<ChBodyEasyBox>(1, 1, 1, 10);
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto hub = chrono_types::make_shared<ChBodyEasyBox>(1, 2, 2, 10);
    sys.AddBody(hub);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    motor->Initialize(hub, ground, ChFrame<>(VNULL, QUNIT));
    motor->SetAngleFunction(chrono_types::make_shared<SlewAngle>());
    sys.AddLink(motor);

    std::shared_ptr<ChNodeFEAxyzrot> root, tip;
    std::vector<std::shared_ptr<ChCmsAssembly>> cms_parts;
    const int per_part = kElements / kParts;
    if (model == Model::FULL_FE) {
        auto mesh = MakeMesh();
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, kElements, ChVector3d(0, 0, 0), ChVector3d(kLength, 0, 0), VECT_Y);
        sys.Add(mesh);
        root = builder.GetLastBeamNodes().front();
        tip = builder.GetLastBeamNodes().back();
    } else {
        for (int i = 0; i < kParts; ++i) {
            const double left = kLength * i / kParts;
            const double right = kLength * (i + 1) / kParts;
            std::shared_ptr<ChNodeFEAxyzrot> first, last;
            if (model == Model::FFRF) {
                // Reduce this part on its own, with both end nodes as boundary nodes with rotations.
                ChSystemNSC source;
                source.SetGravitationalAcceleration(VNULL);
                auto mesh = MakeMesh();
                ChBuilderBeamEuler builder;
                builder.BuildBeam(mesh, section, per_part, ChVector3d(left, 0, 0), ChVector3d(right, 0, 0), VECT_Y);
                source.Add(mesh);
                source.Setup();
                source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
                const auto& nodes = builder.GetLastBeamNodes();
                auto reduction = ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(), nodes.back()}, kModes, false);
                ChFfrfReduction::SetRayleighDamping(reduction.model, 0, kBeta);
                auto body = chrono_types::make_shared<ChFfrfBody>(reduction.model);
                sys.Add(body);
                body->Initialize(ChFrame<>(reduction.reference_center, QUNIT));
                first = body->GetBoundaryNodesXYZrot().front();
                last = body->GetBoundaryNodesXYZrot().back();
            } else {
                auto part = chrono_types::make_shared<ChCmsAssembly>();
                part->SetInternalNodesUpdate(true);
                part->SetUseStaticCorrection(false);
                part->SetModalAutomaticGravity(false);
                part->SetReductionType(model == Model::HERTING ? ChCmsAssembly::ReductionType::HERTING
                                                               : ChCmsAssembly::ReductionType::CRAIG_BAMPTON);
                sys.Add(part);
                auto interior = MakeMesh();
                auto boundary = MakeMesh();
                part->AddInternalMesh(interior);
                part->AddMesh(boundary);
                first = MakeNode(left);
                last = MakeNode(right);
                boundary->AddNode(first);
                boundary->AddNode(last);
                ChBuilderBeamEuler builder;
                builder.BuildBeam(interior, section, per_part, first, last, VECT_Y);
                cms_parts.push_back(part);
            }
            if (i == 0)
                root = first;
            else
                Fix(sys, tip, first, left);
            tip = last;
        }
    }
    Fix(sys, root, hub, 0);

    if (!cms_parts.empty()) {
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL);
        // Lower base frequency for the free parts of the Herting reduction: their first elastic frequency is 45.6 Hz.
        auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
        ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(kModes, 0.5, true, false, eigen_solver);
        for (auto& part : cms_parts)
            part->DoModalReduction(modal_solver, ChCmsDampingRayleigh(0, kBeta));
    }

    // Consistent initial accelerations and reactions, the same path for every model.
    sys.ComputeCollisions();
    EXPECT_EQ(sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION), AssemblyAnalysis::ExitFlag::SUCCESS);

    Channels c;
    const int stride = static_cast<int>(std::lround(kSample / kStep));
    const int steps = static_cast<int>(std::lround(kDuration / kStep));
    for (int i = 0; i <= steps; ++i) {
        if (i > 0 && !sys.DoStepDynamics(kStep)) {
            ADD_FAILURE() << "step failed at t = " << sys.GetChTime();
            break;
        }
        if (i % stride)
            continue;
        for (auto& part : cms_parts)
            part->UpdateInternalState(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        const auto relative = root->TransformParentToLocal(tip->Frame());
        c.time.push_back(kStep * i);
        c.ux.push_back(relative.GetPos().x() - kLength);
        c.uy.push_back(relative.GetPos().y());
        c.uz.push_back(relative.GetPos().z());
        c.theta_z.push_back(relative.GetRot().GetRotVec().z());
        c.torque.push_back(motor->GetMotorTorque());
    }
    c.terminated_steps = hht->GetNumTerminated();
    return c;
}

// The full FE reference, computed once for all tests.
const Channels& Reference() {
    static const Channels reference = Simulate(Model::FULL_FE);
    return reference;
}

// Largest |model - reference| over the samples at or after `start`, relative to the largest |reference| there.
double Error(const std::vector<double>& model, const std::vector<double>& reference, const std::vector<double>& time,
             double start) {
    double difference = 0, peak = 0;
    for (size_t k = 0; k < time.size(); ++k) {
        if (time[k] < start - 1e-9)
            continue;
        difference = std::max(difference, std::abs(model[k] - reference[k]));
        peak = std::max(peak, std::abs(reference[k]));
    }
    return difference / peak;
}

void CheckAgainstFullFE(Model model, const std::string& name) {
    const Channels& fe = Reference();
    const Channels c = Simulate(model);
    ASSERT_EQ(c.time.size(), fe.time.size()) << name << ": incomplete run";

    struct Check {
        const char* channel;
        const std::vector<double>& model;
        const std::vector<double>& reference;
        Uncertainty uncertainty;
        bool gate_steady;
    };
    // The steady-phase motor torque is about 0.2 % of its spin-up peak and moves by 15 % of its own peak with the mesh
    // alone (80 against 40 elements); it is reported, not checked. At alpha = 0 the motor torque carries a component
    // that depends on roundoff. Its whole-run error moved between 1.0e-4 and 2.7e-3 with the linear solver and the
    // compiler in the builds checked (MSVC on Windows, GCC on Linux), against the 1 % tolerance.
    const Check checks[] = {{"tip_ux", c.ux, fe.ux, kUncertaintyUx, true},
                            {"tip_uy", c.uy, fe.uy, kUncertaintyUy, true},
                            {"tip_theta_z", c.theta_z, fe.theta_z, kUncertaintyThetaZ, true},
                            {"motor_torque", c.torque, fe.torque, kUncertaintyTorque, false}};
    std::cout << std::setprecision(4);
    for (const auto& check : checks) {
        const double whole = Error(check.model, check.reference, fe.time, 0);
        const double steady = Error(check.model, check.reference, fe.time, kSpinup);
        const double tol_whole = std::max(kToleranceFloor, 5 * check.uncertainty.whole);
        const double tol_steady = std::max(kToleranceFloor, 5 * check.uncertainty.steady);
        std::cout << name << " " << check.channel << ": error whole " << whole << " (tolerance " << tol_whole
                  << "), steady " << steady << " (tolerance " << tol_steady
                  << (check.gate_steady ? ")" : ", reported only)") << std::endl;
        EXPECT_LE(whole, tol_whole) << name << " " << check.channel << ", whole run";
        if (check.gate_steady)
            EXPECT_LE(steady, tol_steady) << name << " " << check.channel << ", steady phase";
    }
    double out_of_plane = 0;
    for (double v : c.uz)
        out_of_plane = std::max(out_of_plane, std::abs(v));
    std::cout << name << " largest out-of-plane tip displacement " << out_of_plane << "; steps at the Newton limit "
              << c.terminated_steps << " (full FE " << fe.terminated_steps << ")" << std::endl;
    EXPECT_LT(out_of_plane, kOutOfPlaneLimit) << name;
}

}  // namespace

TEST(SlewingBeam, FfrfAgainstFullFE) {
    CheckAgainstFullFE(Model::FFRF, "FFRF");
}

TEST(SlewingBeam, CraigBamptonAgainstFullFE) {
    CheckAgainstFullFE(Model::CRAIG_BAMPTON, "Craig-Bampton");
}

TEST(SlewingBeam, HertingAgainstFullFE) {
    CheckAgainstFullFE(Model::HERTING, "Herting");
}
