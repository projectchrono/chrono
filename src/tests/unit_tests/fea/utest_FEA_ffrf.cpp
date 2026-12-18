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
// Authors: Dan Negrut
// =============================================================================
//
// Unit tests of the floating frame of reference classes (ChFfrfReduction, ChFfrfBody and their I/O).
// All quantities are in SI units, angles in radians.
//
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <vector>
#include <Eigen/Eigenvalues>
#ifdef _OPENMP
    #include <omp.h>
#endif
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementHexaANCF_3813.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChAssembly.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/fea/ChLoadsNodeXYZRot.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfHistoryWriter.h"
#include "chrono/fea/ChFfrfNastranLoader.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;
using Mat = ChMatrixDynamic<>;
using Vec = ChVectorDynamic<>;

namespace {
// Temporary files go to a folder of their own per test process, so concurrent runs of this test cannot collide.
class TemporaryFolder {
  public:
    TemporaryFolder() {
        std::random_device seed;
        path = std::filesystem::temp_directory_path() / ("chrono_utest_ffrf_" + std::to_string(seed()) + "_" + std::to_string(seed()));
        std::filesystem::create_directories(path);
    }
    ~TemporaryFolder() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    std::filesystem::path path;
};

const std::filesystem::path& Temporary() {
    static const TemporaryFolder folder;
    return folder.path;
}

void Configure(ChSystemNSC& sys) {
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::HHT);
    auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetAlpha(0);  // No algorithmic damping in the conservation check.
    hht->SetStepControl(false);
    hht->SetMaxIters(20);
    hht->SetRelTolerance(1e-10);
    hht->AcceptTerminatedStep(false);
}

// ChFfrfBody::Initialize only places the body. Once every item is in place, refresh the contacts and assemble the
// initial accelerations and reactions of the whole system.
// The acceleration-level assembly keeps positions and velocities, so the placed state must already satisfy the
// constraints: its relative residuals, which do not depend on the units of the model, stay at roundoff.
void AssembleInitialState(ChSystem& sys) {
    sys.ComputeCollisions();
    ASSERT_EQ(sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION), AssemblyAnalysis::ExitFlag::SUCCESS);
    EXPECT_LE(sys.GetAssemblyPositionResidual(), 1e-10);
    EXPECT_LE(sys.GetAssemblyVelocityResidual(), 1e-10);
}

class AnisotropicHexa : public ChElementHexaCorot_8 {
  public:
    void ComputeKRMmatricesGlobal(ChMatrixRef h, double k, double r, double m) override {
        ChElementHexaCorot_8::ComputeKRMmatricesGlobal(h, k, r, m);
        if (k == 0 && r == 0 && m == 1) {
            // SPD mass with an occupied node pair diag(c,0,0), including two implicit sparse zeros.
            h.setIdentity();
            h(0, 3) = h(3, 0) = 0.1;
        }
    }
};

ChFfrfReductionResult Block(int spans, bool anisotropic = false) {
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(70e9);
    material->SetPoissonRatio(0.3);
    material->SetDensity(2700);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    const double y[] = {-0.1, -0.1, 0.1, 0.1}, z[] = {0.075, -0.075, -0.075, 0.075};
    for (int i = 0; i <= spans; ++i)
        for (int j = 0; j < 4; ++j) {
            auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(2.0 * i / spans, y[j], z[j]));
            node->SetMass(0);
            nodes.push_back(node);
            mesh->AddNode(node);
        }
    for (int i = 0; i < spans; ++i) {
        std::shared_ptr<ChElementHexaCorot_8> e = anisotropic ? chrono_types::make_shared<AnisotropicHexa>() : chrono_types::make_shared<ChElementHexaCorot_8>();
        int a = 4 * i;
        e->SetNodes(nodes[a], nodes[a + 1], nodes[a + 2], nodes[a + 3], nodes[a + 4], nodes[a + 5], nodes[a + 6], nodes[a + 7]);
        e->SetMaterial(material);
        mesh->AddElement(e);
    }
    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> boundary(nodes.begin(), nodes.begin() + 4);
    boundary.insert(boundary.end(), nodes.end() - 4, nodes.end());
    return ChFfrfReduction::Build(*mesh, boundary, 2, false);
}

std::shared_ptr<ChFfrfBody> AddBody(ChSystemNSC& sys, const ChFfrfReductionResult& data) {
    auto body = chrono_types::make_shared<ChFfrfBody>(data.model);  // creates and owns its boundary nodes
    sys.Add(body);
    return body;
}

struct BeamSource {
    ChSystemNSC sys;
    std::shared_ptr<ChMesh> mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    std::shared_ptr<ChElementBeamEuler> element = chrono_types::make_shared<ChElementBeamEuler>();
    explicit BeamSource(bool setup_mesh = true) {
        sys.SetNumThreads(1);
        auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
        section->SetYoungModulus(70e9);
        section->SetShearModulusFromPoisson(0.3);
        section->SetDensity(2700);
        section->SetAsRectangularSection(0.03, 0.05);
        auto rotation = QuatFromAngleZ(0.4) * QuatFromAngleX(0.3);
        for (int i = 0; i < 2; ++i) {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(rotation.Rotate(ChVector3d(i, 0, 0)), rotation));
            mesh->AddNode(node);
            nodes.push_back(node);
        }
        element->SetNodes(nodes[0], nodes[1]);
        element->SetSection(section);
        mesh->AddElement(element);
        if (!setup_mesh)
            sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        sys.Add(mesh);
        if (setup_mesh) {
            sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
            sys.Setup();
        }
    }
    ChFfrfReductionResult Reduce(unsigned int modes = 0) { return ChFfrfReduction::BuildWithRotations(*mesh, {nodes[0]}, modes, false); }
};

// Short validation scenarios; each runs as its own test case below.
void CheckReductionRejections() {
    BeamSource source;
    auto expect_message = [&](const std::string& text) {
        try {
            source.Reduce();
            FAIL() << "Expected rejection containing " << text;
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(text), std::string::npos) << error.what();
        }
    };
    source.nodes[1]->SetForce(VECT_X);
    expect_message("node 1");
    source.nodes[1]->SetForce(VNULL);
    source.nodes[1]->SetTorque(VECT_Z);
    expect_message("node 1");
    source.nodes[1]->SetTorque(VNULL);
    auto accumulator = source.nodes[1]->AddAccumulator();
    source.nodes[1]->AccumulateForce(accumulator, VECT_X, VNULL, true);
    expect_message("an applied force");
    source.nodes[1]->EmptyAccumulator(accumulator);
    source.nodes[1]->AccumulateTorque(accumulator, VECT_Z, true);
    expect_message("an applied torque on internal rotations");
    source.nodes[1]->EmptyAccumulator(accumulator);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    loads->Add(chrono_types::make_shared<ChLoadNodeXYZRotForceAbs>(source.nodes[1], VNULL));
    source.sys.Add(loads);
    expect_message("attached load 0");  // Ownership is unsupported even when the instantaneous force is zero.
    source.sys.Remove(loads);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    source.sys.Add(ground);
    auto link = chrono_types::make_shared<ChLinkMateGeneric>(true, false, false, false, false, false);
    link->Initialize(source.nodes[1], ground, ChFrame<>(source.nodes[1]->GetPos(), QUNIT));
    source.sys.Add(link);
    source.sys.Setup();
    expect_message("constraint 0");
    source.sys.Remove(link);
    source.sys.Setup();
    auto cloud = chrono_types::make_shared<ChContactSurfaceNodeCloud>(chrono_types::make_shared<ChContactMaterialNSC>());
    cloud->AddNode(source.nodes[1]);
    source.mesh->AddContactSurface(cloud);
    expect_message("contact surface 0");
    source.mesh->ClearContactSurfaces();
    source.element->SetNodeBreferenceRot(QuatFromAngleZ(0.05));
    source.sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    expect_message("element 0");
    source.element->SetNodeBreferenceRot(QUNIT);
    source.sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    auto unlisted = chrono_types::make_shared<ChNodeFEAxyzrot>(source.nodes[1]->Frame());
    source.element->SetNodes(source.nodes[0], unlisted);
    expect_message("local node 1");
}

void CheckBoundaryAndCache(const ChFfrfReductionResult& data) {
    ChSystemNSC sys;
    Configure(sys);
    auto body = AddBody(sys, data);
    EXPECT_TRUE(sys.GetMeshes().empty());  // the boundary nodes live in the body's private mesh
    ASSERT_EQ(body->GetBoundaryNodesXYZ().size(), size_t(data.model.boundary_reference.rows()));
    EXPECT_TRUE(body->GetBoundaryNodesXYZrot().empty());
    EXPECT_EQ(body->GetNumCoordinatesModal(), unsigned(data.num_dynamic_modes + data.num_gravity_shapes));
    for (int i = 0; i < int(body->GetBoundaryNodesXYZ().size()); ++i)  // reference positions for a frame at the origin
        EXPECT_EQ((body->GetBoundaryNodesXYZ()[i]->GetPos() - ChVector3d(data.model.boundary_reference.row(i).transpose())).Length(), 0);
    auto node = body->GetBoundaryNodesXYZ()[0];
    node->SetMass(1);
    EXPECT_THROW(body->Initialize(ChFrame<>()), std::invalid_argument);
    EXPECT_THROW(sys.Setup(), std::invalid_argument);
    node->SetMass(0);
    node->SetFixed(true);
    EXPECT_THROW(body->Initialize(ChFrame<>()), std::invalid_argument);
    EXPECT_THROW(sys.Setup(), std::invalid_argument);
    node->SetFixed(false);
    ChVectorDynamic<> lumped(1);
    double lumped_error = 0;
    EXPECT_THROW(body->IntLoadLumpedMass_Md(0, lumped, lumped_error, 1), std::logic_error);  // explicit integrators
    body->Initialize(ChFrame<>(data.reference_center, QUNIT), ChVector3d(0.2, 0.1, 0));
    body->ResetEvaluationStatistics();
    const auto initial = body->Evaluate(true);
    const auto initial_evaluations = body->GetEvaluationStatistics().evaluations;
    EXPECT_TRUE(initial.force.allFinite());
    auto position = node->GetPos();
    node->SetPos(position + ChVector3d(0.0001, 0, 0));
    const auto trial = body->Evaluate(true);
    node->SetPos(position);
    const auto restored = body->Evaluate(true);
    EXPECT_GT((trial.force - initial.force).norm(), 0);
    EXPECT_EQ((restored.force - initial.force).norm(), 0);
    EXPECT_EQ(body->GetEvaluationStatistics().evaluations, initial_evaluations + 2);
    sys.SetGravitationalAcceleration(ChVector3d(1, -2, -9));
    const auto gravity = body->Evaluate();
    EXPECT_EQ(body->GetEvaluationStatistics().evaluations, initial_evaluations + 3);
    Vec expected = Vec::Zero(6 + initial.q.size());
    const Eigen::Vector3d g = initial.R.transpose() * sys.GetGravitationalAcceleration().eigen();
    expected.head<3>() = data.model.M0.topLeftCorner<3, 3>() * g;
    expected.tail(initial.q.size()) = data.model.M0.block(0, 6, 3, initial.q.size()).transpose() * g;
    const auto first = (data.model.M0.block(0, 6, 3, initial.q.size()) * initial.q).eval();
    expected.segment<3>(3) = Eigen::Vector3d(first).cross(g);
    EXPECT_LT((gravity.force - initial.force - initial.B.transpose() * expected).norm(), 1e-10);
    sys.SetGravitationalAcceleration(VNULL);
    EXPECT_EQ((body->Evaluate().force - initial.force).norm(), 0);
    Vec eta = Vec::Zero(body->GetNumCoordinatesModal()), speed = Vec::Ones(6 + eta.size());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(body->SetState(ChFrame<>(ChVector3d(nan, 0, 0), QUNIT), eta, speed, speed), std::invalid_argument);
    EXPECT_THROW(body->SetState(ChFrame<>(VNULL, ChQuaternion<>(nan, 0, 0, 0)), eta, speed, speed), std::invalid_argument);
    body->SetState(body->GetFrame(), eta, speed, speed);
    node->SetPosDt(ChVector3d(1, 2, 3));
    body->ForceToRest();  // also rests the boundary nodes
    ChState x(sys.GetNumCoordsPosLevel(), &sys);
    ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys), a(v.size(), &sys);
    double time;
    sys.StateGather(x, v, time);
    sys.StateGatherAcceleration(a);
    EXPECT_EQ(v.norm(), 0);
    EXPECT_EQ(a.norm(), 0);
    std::stringstream output;
    ChArchiveOutJSON out(output);
    EXPECT_THROW(body->ArchiveOut(out), std::logic_error);
    std::stringstream input("{}");
    ChArchiveInJSON in(input);
    EXPECT_THROW(body->ArchiveIn(in), std::logic_error);
}

void CheckRotationalBoundaryAndDamping() {
    BeamSource source;
    auto rigid = source.Reduce();
    ASSERT_EQ(rigid.model.Kbar.rows(), 6);
    ChFfrfReduction::SetModalDamping(rigid.model, 0.02);
    ASSERT_TRUE(rigid.model.Rbar.allFinite());
    EXPECT_EQ(rigid.model.Rbar.norm(), 0);
    auto data = source.Reduce(1);
    ChFfrfReduction::SetRayleighDamping(data.model, 0.2, 0.001);
    EXPECT_LT((data.model.Rbar - 0.2 * data.model.Mbar - 0.001 * data.model.Kbar).norm(), 1e-10);
    {
        // A reduced stiffness that is symmetric only to roundoff must still give a body-compatible Rbar.
        auto skewed = data.model;
        skewed.Kbar(0, skewed.Kbar.cols() - 1) += 1e-8 * skewed.Kbar.norm();
        auto unsymmetrized = skewed;
        unsymmetrized.Rbar = 0.2 * skewed.Mbar + 0.001 * skewed.Kbar;
        EXPECT_THROW(ChFfrfBody{unsymmetrized}, std::invalid_argument);
        ChFfrfReduction::SetRayleighDamping(skewed, 0.2, 0.001);
        EXPECT_EQ((skewed.Rbar - skewed.Rbar.transpose()).norm(), 0);
        EXPECT_NO_THROW(ChFfrfBody{skewed});
    }
    ChFfrfReduction::SetModalDamping(data.model, 0.02);
    EXPECT_TRUE(data.model.Rbar.allFinite());
    Mat null = data.model.Gamma.transpose().fullPivLu().kernel();
    EXPECT_GT((null.transpose() * data.model.Rbar * null)(0, 0), 0);
    ChSystemNSC sys;
    Configure(sys);
    auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
    sys.Add(body);
    const auto& nodes = body->GetBoundaryNodesXYZrot();
    ASSERT_EQ(nodes.size(), 1u);
    EXPECT_TRUE(body->GetBoundaryNodesXYZ().empty());
    ChFrame<> frame(ChVector3d(0.4, -0.2, 0.3), QuatFromAngleY(0.6) * QuatFromAngleZ(-0.5));
    body->Initialize(frame, ChVector3d(0.1, 0.2, 0.3), ChVector3d(0.3, -0.2, 0.1), Vec::Constant(1, 0.001), Vec::Constant(1, 0.02));
    const auto e = body->Evaluate(true);
    ASSERT_TRUE(e.q.allFinite());
    ASSERT_TRUE(e.qd.allFinite());
    ASSERT_TRUE(e.mass.allFinite());
    ASSERT_TRUE(e.stiffness.allFinite());
    EXPECT_LT(e.constraint.norm(), 1e-12);
    EXPECT_GT(e.q.head(6).norm(), 1e-6);
    EXPECT_NEAR(e.q.tail(1)[0], 0.001, 1e-15);
    EXPECT_NEAR(e.qd.tail(1)[0], 0.02, 1e-15);
    auto recovered = data.Recover(frame, e.q);
    EXPECT_LT((recovered.nodes[0].GetPos() - nodes[0]->GetPos()).Length(), 1e-14);
    EXPECT_LT((recovered.nodes[0].GetRot().GetConjugate() * nodes[0]->GetRot()).GetRotVec().Length(), 1e-14);
    nodes[0]->GetInertia()(0, 0) = 1;
    EXPECT_THROW(sys.Setup(), std::invalid_argument);
    EXPECT_THROW(body->Initialize(frame), std::invalid_argument);
    nodes[0]->GetInertia().setZero();
    body->Initialize(frame);
}

// SMC system with Bullet collision, the mass-independent Hooke law and a fixed floor whose top face is z = 0.
std::shared_ptr<ChContactMaterialSMC> ContactScene(ChSystemSMC& sys) {
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(VNULL);
    // The initial assembly uses the system's solver, which must handle the body's coupled mass block.
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetTangentialDisplacementModel(ChSystemSMC::None);
    sys.SetContactForceTorqueAlgorithm(std::make_unique<ChContactForcePhysicalSMC>(ChContactForcePhysicalSMC::Law::Hooke));
    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    material->SetKn(10000);
    material->SetGn(0);
    auto floor = chrono_types::make_shared<ChBodyEasyBox>(10, 10, 0.2, 1000, false, true, material);
    floor->SetFixed(true);
    floor->SetPos(ChVector3d(1, 0, -0.1));
    sys.Add(floor);
    return material;
}

void CheckContactInitialization() {
    auto data = Block(2);
    ChSystemSMC sys;
    auto material = ContactScene(sys);
    auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
    EXPECT_THROW(body->AddContactNodeCloud(material, 0.01, {100}), std::invalid_argument);
    EXPECT_THROW(body->AddContactNodeCloud(material, 0.01, {0, 0}), std::invalid_argument);
    body->AddContactNodeCloud(material, 0.01, {0});
    sys.Add(body);
    body->Initialize(ChFrame<>(data.reference_center + ChVector3d(0, 0, -0.07), QUNIT));
    AssembleInitialState(sys);
    ASSERT_GT(sys.GetNumContacts(), 0u);
    ChSparseMatrix m, j;
    sys.GetMassMatrix(m);
    sys.GetConstraintJacobianMatrix(j);
    ChStateDelta a(m.rows(), &sys);
    sys.StateGatherAcceleration(a);
    Vec force = Vec::Zero(m.rows()), reactions = Vec::Zero(j.rows());
    sys.LoadResidual_F(force, 1);
    sys.StateGatherReactions(reactions);
    ASSERT_TRUE(force.allFinite());
    ASSERT_TRUE(a.allFinite());
    EXPECT_GT(force.norm(), 1);
    EXPECT_LT((m * a - force - j.transpose() * reactions).norm(), 1e-9 * force.norm());
    body->Initialize(ChFrame<>(data.reference_center + VECT_Z, QUNIT));
    AssembleInitialState(sys);
    EXPECT_EQ(sys.GetNumContacts(), 0u);
    force.setZero();
    sys.LoadResidual_F(force, 1);
    // Subtract the reduced elastic residual, which can contain reference-position roundoff after translation.
    // With the contact gone, no extra nodal contact force may remain in the system residual.
    EXPECT_LT((force - body->Evaluate().force).norm(), 1e-12);
}

// Matrices exported by another FE code enter the same reduction as a Chrono mesh.
void CheckMatrixInput(const ChFfrfReductionResult& data, int spans) {
    const double y[] = {-0.1, -0.1, 0.1, 0.1}, z[] = {0.075, -0.075, -0.075, 0.075};
    Mat positions(4 * (spans + 1), 3);
    for (int i = 0; i <= spans; ++i)
        for (int j = 0; j < 4; ++j)
            positions.row(4 * i + j) << 2.0 * i / spans, y[j], z[j];
    auto matrix = ChFfrfReduction::BuildFromMatrices(positions, data.M, data.K, data.boundary_indices, 2, false);
    ASSERT_EQ(matrix.num_dynamic_modes, data.num_dynamic_modes);
    auto difference = [](const Mat& a, const Mat& b) { return (a - b).norm() / b.norm(); };
    double error = std::max({difference(matrix.Psi, data.Psi), difference(matrix.model.Mbar, data.model.Mbar), difference(matrix.model.Kbar, data.model.Kbar),
                             difference(matrix.model.Gamma, data.model.Gamma), difference(matrix.model.M0, data.model.M0), difference(matrix.model.C, data.model.C),
                             difference(matrix.model.H, data.model.H), difference(matrix.reference_positions, data.reference_positions),
                             difference(matrix.fixed_interface_eigenvalues, data.fixed_interface_eigenvalues)});
    std::cout << "matrix input against mesh reduction, largest relative difference: " << error << '\n';
    EXPECT_LT(error, 1e-12);
    EXPECT_LT((matrix.reference_center - data.reference_center).Length(), 1e-15);
    auto expect_message = [](const std::function<void()>& build, const std::string& text) {
        try {
            build();
            FAIL() << "Expected rejection containing " << text;
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(text), std::string::npos) << error.what();
        }
    };
    // A spring to ground (an applied SPC) and a node table out of step with the matrix rows both leave rigid motions
    // that the stiffness does not annihilate.
    ChSparseMatrix grounded = data.K;
    grounded.coeffRef(0, 0) += 1e6;
    expect_message([&]() { ChFfrfReduction::BuildFromMatrices(positions, data.M, grounded, data.boundary_indices, 2, false); }, "rigid motions");
    Mat swapped = positions;
    swapped.row(0).swap(swapped.row(5));
    expect_message([&]() { ChFfrfReduction::BuildFromMatrices(swapped, data.M, data.K, data.boundary_indices, 2, false); }, "rigid motions");
    expect_message([&]() { ChFfrfReduction::BuildFromMatrices(positions.topRows(4 * spans), data.M, data.K, data.boundary_indices, 2, false); }, "node table");
    expect_message([&]() { ChFfrfReduction::BuildFromMatrices(positions, data.M, data.K, {0, 1, 2, 2}, 2, false); }, "duplicated");
}

// Tetrahedron stress recovery, checked by two exact properties: a uniform strain field gives sigma = D eps in every
// element, whatever its shape; a small rigid rotation gives no stress. Also a VTK smoke test.
void CheckSolidRecovery() {
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(70e9);
    material->SetPoissonRatio(0.3);
    material->SetDensity(2700);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (int c = 0; c < 8; ++c) {
        auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0.2 * (c & 1), 0.1 * (c >> 1 & 1), 0.15 * (c >> 2 & 1)));
        node->SetMass(0);
        nodes.push_back(node);
        mesh->AddNode(node);
    }
    const int paths[6][3] = {{1, 2, 4}, {1, 4, 2}, {2, 1, 4}, {2, 4, 1}, {4, 1, 2}, {4, 2, 1}};  // six tetrahedra on the 0-7 diagonal
    for (const auto& p : paths) {
        auto element = chrono_types::make_shared<ChElementTetraCorot_4>();
        element->SetNodes(nodes[0], nodes[p[0]], nodes[p[0] | p[1]], nodes[7]);
        element->SetMaterial(material);
        mesh->AddElement(element);
    }
    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    auto data = ChFfrfReduction::Build(*mesh, {nodes[0], nodes[1], nodes[2], nodes[4]}, 2, false);
    ASSERT_EQ(data.solid_recovery.size(), 6u);
    Eigen::Matrix3d strain;  // tensor strain; engineering shear is twice the off-diagonal
    strain << 1e-3, 1.5e-4, 1e-4, 1.5e-4, -2e-4, -5e-5, 1e-4, -5e-5, 5e-4;
    const double nu = 0.3, lambda = 70e9 * nu / ((1 + nu) * (1 - 2 * nu)), mu = 70e9 / (2 * (1 + nu));
    Eigen::Matrix3d sigma = lambda * strain.trace() * Eigen::Matrix3d::Identity() + 2 * mu * strain;
    ChVectorN<double, 6> expected;
    expected << sigma(0, 0), sigma(1, 1), sigma(2, 2), sigma(0, 1), sigma(1, 2), sigma(2, 0);
    const Eigen::Vector3d w(2e-4, -1e-4, 3e-4);
    double uniform = 0, rigid = 0;
    for (const auto& solid : data.solid_recovery) {
        ChVectorN<double, 12> stretch, spin;
        for (int i = 0; i < 4; ++i) {
            Eigen::Vector3d x = data.reference_positions.row(solid.nodes[i]).transpose();
            stretch.segment<3>(3 * i) = strain * x;
            spin.segment<3>(3 * i) = w.cross(x);
        }
        uniform = std::max(uniform, (solid.stress * stretch - expected).norm() / expected.norm());
        rigid = std::max(rigid, (solid.stress * spin).norm() / (70e9 * w.norm()));
    }
    EXPECT_LT(uniform, 1e-12);
    EXPECT_LT(rigid, 1e-12);
    const auto file = (Temporary() / "recovery.vtk").string();
    data.WriteVTK(file, ChFrame<>(data.reference_center, QUNIT), Vec::Zero(data.Psi.cols()));
    std::stringstream text;
    text << std::ifstream(file).rdbuf();
    EXPECT_NE(text.str().find("CELL_TYPES 6"), std::string::npos);
    std::filesystem::remove(file);
}

// A three-grid Nastran export written here: GRID cards out of order (small and free field, Nastran reals without E),
// a G-set numbering that differs from both the card and the ID order, and partial OUTPUT4 column strings.
void CheckNastranLoader() {
    const auto folder = Temporary() / "nastran";
    std::filesystem::create_directories(folder);
    const std::string bdf = (folder / "block.bdf").string(), op4 = (folder / "block.op4").string(), f06 = (folder / "block.f06").string();
    const std::vector<int> ids = {10, 20, 30};
    const int first_row[] = {12, 0, 6};  // zero-based G-set row of component 1 of grids 10, 20, 30
    auto write_deck = [&](const std::string& extra, const std::string& cp) {
        std::ofstream out(bdf);
        out << "SOL 103\nCEND\nBEGIN BULK\n$ comment\n"
            << "GRID    30              1.-1    0.      0.\n"
            << "GRID,10," << cp << ",0.,2.5+1,-3.D0\n"
            << "GRID    20              1.0     0.      .5\n"
            << extra << "ENDDATA\n";
    };
    write_deck("", "");
    {
        std::ofstream out(f06);
        out << "header\n DEGREE OF FREEDOM TABLE SORTED ON GRID POINT (TDOF)\n\n EXTERNAL  INTERNAL\n GRD-COMP  GRD-COMP\n NUMBER    NUMBER  G\n\n";
        for (int i = 0; i < 3; ++i) {
            out << "    " << ids[i] << "-1      " << i + 1 << "-1     " << first_row[i] + 1 << "\n";
            for (int c = 2; c <= 6; ++c)
                out << "        -" << c << "        -" << c << "     " << first_row[i] + c << "\n";
            out << "\n";
        }
        out << " DEGREE OF FREEDOM TABLE SORTED ON INTERNAL SEQUENCE\n";
    }
    // Translational test matrices in node order (grid IDs ascending), scattered into the 18-row G-set.
    Mat k_nodes(9, 9), m_nodes = Mat::Zero(9, 9);
    for (int a = 0; a < 9; ++a) {
        m_nodes(a, a) = 1 + a;
        for (int b = 0; b < 9; ++b)
            k_nodes(a, b) = (a + 1) * (b + 1) + (a == b ? 100 : 0);
    }
    auto scatter = [&](const Mat& nodes) {
        Mat g = Mat::Zero(18, 18);
        for (int a = 0; a < 9; ++a)
            for (int b = 0; b < 9; ++b)
                g(first_row[a / 3] + a % 3, first_row[b / 3] + b % 3) = nodes(a, b);
        return g;
    };
    auto write_op4 = [&](const Mat& kgg, const Mat& mgg) {
        std::ofstream out(op4, std::ios::binary);
        auto record = [&](const std::vector<int32_t>& ints, const std::string& name, const std::vector<double>& values) {
            int32_t size = int32_t(4 * ints.size() + name.size() + 8 * values.size());
            out.write(reinterpret_cast<const char*>(&size), 4);
            out.write(reinterpret_cast<const char*>(ints.data()), 4 * ints.size());
            out.write(name.data(), name.size());
            out.write(reinterpret_cast<const char*>(values.data()), 8 * values.size());
            out.write(reinterpret_cast<const char*>(&size), 4);
        };
        for (const auto& [name, matrix] : {std::make_pair(std::string("KGG     "), kgg), std::make_pair(std::string("MGG     "), mgg)}) {
            record({18, 18, 1, 2}, name, {});
            for (int j = 0; j < 18; ++j) {
                int top = 0, bottom = 17;  // write each column from its first to its last nonzero
                while (top < 17 && matrix(top, j) == 0)
                    ++top;
                while (bottom > top && matrix(bottom, j) == 0)
                    --bottom;
                std::vector<double> values;  // ChMatrixDynamic is row-major: copy the column entry by entry
                for (int i = top; i <= bottom; ++i)
                    values.push_back(matrix(i, j));
                record({j + 1, top + 1, 2 * int32_t(values.size())}, "", values);
            }
            record({19, 1, 2}, "", {0.0});
        }
    };
    write_op4(scatter(k_nodes), scatter(m_nodes));
    auto model = ChFfrfNastranLoader::Load(bdf, op4, f06);
    ASSERT_EQ(model.grid_ids, ids);
    Mat positions(3, 3);
    positions << 0, 25, -3, 1, 0, 0.5, 0.1, 0, 0;
    EXPECT_EQ((model.positions - positions).norm(), 0);
    EXPECT_EQ((Mat(model.K) - k_nodes).norm(), 0);
    EXPECT_EQ((Mat(model.M) - m_nodes).norm(), 0);
    EXPECT_EQ(model.GetNodeIndex(20), 1u);
    auto expect_message = [&](const std::string& text) {
        try {
            ChFfrfNastranLoader::Load(bdf, op4, f06);
            FAIL() << "Expected rejection containing " << text;
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(text), std::string::npos) << error.what();
        }
    };
    write_deck("RBE2    1       10      123     20\n", "");
    expect_message("RBE2");
    write_deck("", "1");
    expect_message("coordinate system");
    write_deck("", "");
    Mat rotational = scatter(k_nodes);
    rotational(first_row[1] + 3, first_row[1] + 3) = 1;  // stiffness on a rotation of grid 20
    write_op4(rotational, scatter(m_nodes));
    expect_message("rotational component 4 of grid 20");
    // A corrupted value on a rotational component must be rejected, not filtered out with the rotational entries.
    rotational(first_row[1] + 3, first_row[1] + 3) = std::numeric_limits<double>::quiet_NaN();
    write_op4(rotational, scatter(m_nodes));
    expect_message("nonfinite");
    std::filesystem::remove_all(folder);
}

struct SpinResult {
    double energy = 0, linear = 0, angular = 0;
    std::vector<Vec> displacement;
};

SpinResult Spin(const ChFfrfReductionResult& data, int steps, double boost) {
    ChSystemNSC sys;
    Configure(sys);
    auto body = AddBody(sys, data);
    Mat null = data.model.Gamma.transpose().fullPivLu().kernel();
    Eigen::GeneralizedSelfAdjointEigenSolver<Mat> eig(null.transpose() * data.model.Kbar * null, null.transpose() * data.model.Mbar * null);
    double omega = std::sqrt(eig.eigenvalues()[0]);
    // HHT scales C by 1/h^2. Keep the position tolerance fixed above the roundoff floor under refinement.
    std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper())->SetAbsTolerances(1e-4, 1e-5 * std::pow(steps / 160.0, 2));
    Vec q = null * eig.eigenvectors().col(0);
    q *= 0.001 / (data.Psi * q).cwiseAbs().maxCoeff();
    body->Initialize(ChFrame<>(), ChVector3d(0.2 + boost, -0.1, 0.05), ChVector3d(0, 0, 0.05 * omega), q);
    AssembleInitialState(sys);
    auto conserved = [&]() {
        const auto& e = body->Evaluate();
        if (!e.q.allFinite() || !e.qd.allFinite() || !e.z.allFinite() || !e.Mz.allFinite() || !e.R.allFinite() || !body->GetFrame().GetPos().eigen().allFinite() ||
            !body->GetFrame().GetRot().eigen().allFinite())
            throw std::runtime_error("Free-spin state is nonfinite; inspect the integration state before computing drift");
        Vec mom = e.Mz * e.z, result(7);
        Eigen::Vector3d p = e.R * mom.head<3>();
        result << 0.5 * (e.z.dot(mom) + e.q.dot(data.model.Kbar * e.q)), p, e.R * mom.segment<3>(3) + body->GetFrame().GetPos().eigen().cross(p);
        if (!result.allFinite())
            throw std::runtime_error("Free-spin conserved quantities are nonfinite; inspect mass and state before accumulating drift");
        return result;
    };
    Vec initial = conserved();
    SpinResult result;
    for (int i = 0; i <= steps; ++i) {
        Vec delta = conserved() - initial;
        if (!delta.allFinite())
            throw std::runtime_error("Free-spin drift is nonfinite; inspect the measured state");
        result.energy = std::max(result.energy, std::abs(delta[0] / initial[0]));
        result.linear = std::max(result.linear, delta.segment<3>(1).norm() / initial.segment<3>(1).norm());
        result.angular = std::max(result.angular, delta.tail<3>().norm() / initial.tail<3>().norm());
        Vec displacement = data.Psi * body->Evaluate().q;
        if (!displacement.allFinite())
            throw std::runtime_error("Free-spin recovered displacement is nonfinite; inspect the elastic coordinates");
        result.displacement.push_back(std::move(displacement));
        if (i < steps && !sys.DoStepDynamics(CH_2PI / (omega * steps)))
            throw std::runtime_error("Free-spin HHT step failed");
    }
    return result;
}

using Triangles = std::vector<std::array<unsigned int, 3>>;

// Boxes of 0.25 x 0.1 x 0.15 in a row along x, each split into six tetrahedra of positive volume around its diagonal.
// Quadratic tetrahedra have a node at the middle of each edge, shared with the neighboring elements; the corner nodes
// come first and are numbered as in the linear mesh. The boundary nodes are the corners of the two end faces.
ChFfrfReductionResult TetrahedronBar(int boxes, bool quadratic) {
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(70e9);
    material->SetPoissonRatio(0.3);
    material->SetDensity(2700);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> corners;
    for (int i = 0; i <= boxes; ++i)
        for (int c = 0; c < 4; ++c) {
            auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0.25 * i, 0.1 * (c & 1), 0.15 * (c >> 1)));
            node->SetMass(0);
            corners.push_back(node);
            mesh->AddNode(node);
        }
    std::map<std::pair<ChNodeFEAxyz*, ChNodeFEAxyz*>, std::shared_ptr<ChNodeFEAxyz>> middles;
    auto middle = [&](const std::shared_ptr<ChNodeFEAxyz>& a, const std::shared_ptr<ChNodeFEAxyz>& b) {
        auto& node = middles[std::minmax(a.get(), b.get())];
        if (!node) {
            node = chrono_types::make_shared<ChNodeFEAxyz>(0.5 * (a->GetPos() + b->GetPos()));
            node->SetMass(0);
            mesh->AddNode(node);
        }
        return node;
    };
    const int paths[6][2] = {{1, 2}, {1, 4}, {2, 1}, {2, 4}, {4, 1}, {4, 2}};
    for (int i = 0; i < boxes; ++i)
        for (const auto& p : paths) {
            // Corner c of box i: bit 0 is x, bits 1 and 2 are y and z.
            auto corner = [&](int c) { return corners[4 * (i + (c & 1)) + (c >> 1)]; };
            std::array<std::shared_ptr<ChNodeFEAxyz>, 4> n = {corner(0), corner(p[0]), corner(p[0] | p[1]), corner(7)};
            if (Vdot(Vcross(n[1]->GetPos() - n[0]->GetPos(), n[2]->GetPos() - n[0]->GetPos()), n[3]->GetPos() - n[0]->GetPos()) < 0)
                std::swap(n[1], n[2]);
            if (quadratic) {
                auto element = chrono_types::make_shared<ChElementTetraCorot_10>();
                element->SetNodes(n[0], n[1], n[2], n[3], middle(n[0], n[1]), middle(n[1], n[2]), middle(n[2], n[0]), middle(n[0], n[3]), middle(n[1], n[3]), middle(n[2], n[3]));
                element->SetMaterial(material);
                mesh->AddElement(element);
            } else {
                auto element = chrono_types::make_shared<ChElementTetraCorot_4>();
                element->SetNodes(n[0], n[1], n[2], n[3]);
                element->SetMaterial(material);
                mesh->AddElement(element);
            }
        }
    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> boundary(corners.begin(), corners.begin() + 4);
    boundary.insert(boundary.end(), corners.end() - 4, corners.end());
    return ChFfrfReduction::Build(*mesh, boundary, 2, false);
}

// The two hexahedra of Block(2) as 20-node elements, with a node at the middle of each edge.
ChFfrfReductionResult QuadraticHexahedronPair() {
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(70e9);
    material->SetPoissonRatio(0.3);
    material->SetDensity(2700);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> corners;
    const double y[] = {-0.1, -0.1, 0.1, 0.1}, z[] = {0.075, -0.075, -0.075, 0.075};
    for (int i = 0; i <= 2; ++i)
        for (int j = 0; j < 4; ++j) {
            auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(i, y[j], z[j]));
            node->SetMass(0);
            corners.push_back(node);
            mesh->AddNode(node);
        }
    std::map<std::pair<ChNodeFEAxyz*, ChNodeFEAxyz*>, std::shared_ptr<ChNodeFEAxyz>> middles;
    auto middle = [&](const std::shared_ptr<ChNodeFEAxyz>& a, const std::shared_ptr<ChNodeFEAxyz>& b) {
        auto& node = middles[std::minmax(a.get(), b.get())];
        if (!node) {
            node = chrono_types::make_shared<ChNodeFEAxyz>(0.5 * (a->GetPos() + b->GetPos()));
            node->SetMass(0);
            mesh->AddNode(node);
        }
        return node;
    };
    // Mid-edge nodes in the order of ChElementHexaCorot_20: the edges of the faces 0-3 and 4-7, then 0-4 to 3-7.
    const int edges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int i = 0; i < 2; ++i) {
        auto c = [&](int k) { return corners[4 * i + k]; };
        auto m = [&](int e) { return middle(c(edges[e][0]), c(edges[e][1])); };
        auto element = chrono_types::make_shared<ChElementHexaCorot_20>();
        element->SetNodes(c(0), c(1), c(2), c(3), c(4), c(5), c(6), c(7), m(0), m(1), m(2), m(3), m(4), m(5), m(6), m(7), m(8), m(9), m(10), m(11));
        element->SetMaterial(material);
        mesh->AddElement(element);
    }
    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> boundary(corners.begin(), corners.begin() + 4);
    boundary.insert(boundary.end(), corners.end() - 4, corners.end());
    return ChFfrfReduction::Build(*mesh, boundary, 2, false);
}

// The oriented triangles in a canonical form (smallest node first, orientation kept), sorted.
Triangles Canonical(Triangles triangles) {
    for (auto& t : triangles)
        std::rotate(t.begin(), std::min_element(t.begin(), t.end()), t.end());
    std::sort(triangles.begin(), triangles.end());
    return triangles;
}

// A closed surface turned outward: every edge is used once in each direction, and the volume that the triangles enclose
// (divergence theorem) is the volume of the mesh.
void ExpectClosedOutwardSurface(const ChFfrfReductionResult& data, size_t num_triangles, double volume) {
    ASSERT_EQ(data.surface.size(), num_triangles);
    std::map<std::pair<unsigned int, unsigned int>, int> edges;
    double enclosed = 0;
    for (const auto& t : data.surface) {
        for (int k = 0; k < 3; ++k)
            ++edges[{t[k], t[(k + 1) % 3]}];
        const Eigen::Vector3d a = data.reference_positions.row(t[0]).transpose(), b = data.reference_positions.row(t[1]).transpose(),
                              c = data.reference_positions.row(t[2]).transpose();
        enclosed += a.dot(b.cross(c)) / 6;
    }
    for (const auto& edge : edges) {
        EXPECT_EQ(edge.second, 1);
        EXPECT_EQ(edges.count({edge.first.second, edge.first.first}), 1u);
    }
    EXPECT_NEAR(enclosed, volume, 1e-12 * volume);
}

// Two section shapes with the same lines, point by point; two missing shapes are the same.
bool SameSectionShape(const std::shared_ptr<ChBeamSectionShape>& a, const std::shared_ptr<ChBeamSectionShape>& b) {
    if (!a || !b)
        return !a && !b;
    if (a->GetNumLines() != b->GetNumLines())
        return false;
    for (unsigned int i = 0; i < a->GetNumLines(); ++i) {
        std::vector<ChVector3d> pa(a->GetNumPoints(i)), pb(b->GetNumPoints(i));
        a->GetPoints(i, pa);
        b->GetPoints(i, pb);
        if (pa != pb)
            return false;
    }
    return true;
}
}  // namespace

// Component file round trip: every stored double comes back exactly, and a run from the file repeats the in-memory run.
void CheckComponentFile(ChFfrfReductionResult data) {
    const auto file = (Temporary() / "component.ffrf.json").string();
    auto round_trip = [&](const ChFfrfReductionResult& a) {
        a.WriteFile(file);
        auto b = ChFfrfReductionResult::ReadFile(file);
        auto same = [](const Mat& x, const Mat& y) { return x.rows() == y.rows() && x.cols() == y.cols() && (x - y).cwiseAbs().sum() == 0; };
        EXPECT_TRUE(same(a.Psi, b.Psi) && same(a.reference_positions, b.reference_positions) && same(a.fixed_interface_eigenvalues, b.fixed_interface_eigenvalues));
        EXPECT_TRUE(same(a.model.Mbar, b.model.Mbar) && same(a.model.Kbar, b.model.Kbar) && same(a.model.Rbar, b.model.Rbar) && same(a.model.Gamma, b.model.Gamma));
        EXPECT_TRUE(same(a.model.M0, b.model.M0) && same(a.model.C, b.model.C) && same(a.model.H, b.model.H) && same(a.model.boundary_reference, b.model.boundary_reference));
        EXPECT_TRUE(a.reference_center == b.reference_center && a.node_dof_offsets == b.node_dof_offsets && a.boundary_indices == b.boundary_indices);
        EXPECT_TRUE(a.num_requested_modes == b.num_requested_modes && a.num_dynamic_modes == b.num_dynamic_modes && a.num_gravity_shapes == b.num_gravity_shapes);
        EXPECT_EQ(a.reference_rotations, b.reference_rotations);
        EXPECT_EQ(a.model.boundary_rotations, b.model.boundary_rotations);
        EXPECT_EQ(b.M.nonZeros() + b.K.nonZeros(), 0);
        EXPECT_EQ(a.surface, b.surface);
        EXPECT_EQ(a.beam_recovery.size(), b.beam_recovery.size());
        for (size_t i = 0; i < std::min(a.beam_recovery.size(), b.beam_recovery.size()); ++i)
            EXPECT_TRUE(SameSectionShape(a.beam_recovery[i].section_shape, b.beam_recovery[i].section_shape));
        return b;
    };
    ASSERT_EQ(data.surface.size(), 20u);
    ChFfrfReduction::SetRayleighDamping(data.model, 0.5, 1e-5);
    auto read = round_trip(data);
    auto a = Spin(data, 40, 0), b = Spin(read, 40, 0);
    EXPECT_TRUE(a.energy == b.energy && a.linear == b.linear && a.angular == b.angular);
    for (size_t i = 0; i < a.displacement.size(); ++i)
        EXPECT_EQ((a.displacement[i] - b.displacement[i]).cwiseAbs().sum(), 0);
    // Euler beam with rotational boundaries: recovery data, quaternions, and the section shape survive too.
    BeamSource source;
    auto beam = source.Reduce(1);
    ASSERT_TRUE(beam.beam_recovery[0].section_shape);
    ASSERT_EQ(beam.beam_recovery[0].section_shape->GetNumLines(), 4u);
    ChFfrfReduction::SetModalDamping(beam.model, 0.02);
    auto beam_read = round_trip(beam);
    ASSERT_EQ(beam_read.beam_recovery.size(), 1u);
    EXPECT_EQ(beam_read.beam_recovery[0].stiffness, beam.beam_recovery[0].stiffness);
    EXPECT_EQ(beam_read.beam_recovery[0].reference_rotation, beam.beam_recovery[0].reference_rotation);
    Vec q = Vec::LinSpaced(beam.Psi.cols(), 1e-3, 2e-3);
    ChFrame<> frame(ChVector3d(1, 2, 3), QuatFromAngleY(0.3));
    EXPECT_EQ(beam_read.Recover(frame, q).beams[0].Section(0.2).torque, beam.Recover(frame, q).beams[0].Section(0.2).torque);
    // A file of another version or with inconsistent counts is rejected.
    auto edited = [&](const ChFfrfReductionResult& source, const std::string& from, const std::string& to, const std::string& message) {
        source.WriteFile(file);
        std::stringstream text;
        text << std::ifstream(file).rdbuf();
        std::string s = text.str();
        ASSERT_NE(s.find(from), std::string::npos) << from;
        s.replace(s.find(from), from.size(), to);
        std::ofstream(file) << s;
        try {
            ChFfrfReductionResult::ReadFile(file);
            FAIL() << "Expected rejection containing " << message;
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(message), std::string::npos) << error.what();
        }
    };
    edited(data, "\"version\": 1", "\"version\": 2", "version 1");
    edited(data, "\"num_gravity_shapes\": 0", "\"num_gravity_shapes\": 1", "column count");
    // Indices and sizes beyond the signed range must not wrap past the bounds checks.
    edited(beam, "\"node_a\": 0", "\"node_a\": 4294967295", "end nodes");
    edited(beam, "\"rows\": 12", "\"rows\": 4294967295", "too large");
    edited(data, "\"surface\": [", "\"surface\": [0, ", "multiple of three");
    edited(data, "\"surface\": [", "\"surface\": [4294967295, 0, 0, ", "'surface' holds an index outside");
    edited(beam, "\"section_shape\": [[", "\"section_shape\": [[0, ", "'section_shape'");
    // The surface and the section shapes are optional entries. Without them, the surface is that of the tetrahedra,
    // and the beams have no section shape.
    auto without = [&](const ChFfrfReductionResult& source, const std::string& key) {
        source.WriteFile(file);
        std::ifstream in(file);
        std::string kept;
        for (std::string line; std::getline(in, line);)
            if (line.find("\"" + key + "\"") == std::string::npos)
                kept += line + '\n';
        in.close();
        std::ofstream(file) << kept;
        return ChFfrfReductionResult::ReadFile(file);
    };
    auto bar = TetrahedronBar(2, false);
    EXPECT_EQ(Canonical(without(bar, "surface").surface), Canonical(bar.surface));
    EXPECT_TRUE(without(data, "surface").surface.empty());
    EXPECT_FALSE(without(beam, "section_shape").beam_recovery[0].section_shape);
    std::filesystem::remove(file);
}

// Invariance on every element type and boundary-node kind: a free body spinning with an initial elastic velocity
// deforms the same in its own frame when (a) a uniform velocity is added, (b) the whole initial state is moved and
// turned (a change of observer: absolute velocity rotated, body-basis spin and elastic state unchanged), (c) uniform
// gravity acts (free fall). Hexahedra, tetrahedra, and Euler beams with translation-only or rotational boundary nodes.
void CheckInvariance() {
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(70e9);
    material->SetPoissonRatio(0.3);
    material->SetDensity(2700);
    // Tetrahedra: four cubes in a row, six tetrahedra each, boundary at both end faces.
    auto tet_bar = [&]() {
        ChSystemNSC source;
        auto mesh = chrono_types::make_shared<ChMesh>();
        std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
        for (int i = 0; i <= 4; ++i)
            for (int c = 0; c < 4; ++c) {
                auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0.25 * i, 0.1 * (c & 1), 0.15 * (c >> 1)));
                node->SetMass(0);
                nodes.push_back(node);
                mesh->AddNode(node);
            }
        const int paths[6][3] = {{1, 2, 4}, {1, 4, 2}, {2, 1, 4}, {2, 4, 1}, {4, 1, 2}, {4, 2, 1}};
        for (int i = 0; i < 4; ++i)
            for (const auto& p : paths) {
                // Corner c of cube i: bit 0 is x, bits 1 and 2 are y and z.
                auto corner = [&](int c) { return nodes[4 * (i + (c & 1)) + (c >> 1)]; };
                auto element = chrono_types::make_shared<ChElementTetraCorot_4>();
                element->SetNodes(corner(0), corner(p[0]), corner(p[0] | p[1]), corner(7));
                element->SetMaterial(material);
                mesh->AddElement(element);
            }
        source.Add(mesh);
        source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        source.Setup();
        std::vector<std::shared_ptr<ChNodeFEAxyz>> boundary(nodes.begin(), nodes.begin() + 4);
        boundary.insert(boundary.end(), nodes.end() - 4, nodes.end());
        return ChFfrfReduction::Build(*mesh, boundary, 2, false);
    };
    // Euler beams: an L of four elements in a turned plane. Translation-only boundaries need three noncollinear nodes
    // (both ends and the corner); rotational boundaries need only the two ends.
    auto beam_chain = [&](bool rotations) {
        ChSystemNSC source;
        auto mesh = chrono_types::make_shared<ChMesh>();
        auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
        section->SetYoungModulus(70e9);
        section->SetShearModulusFromPoisson(0.3);
        section->SetDensity(2700);
        section->SetAsRectangularSection(0.03, 0.05);
        auto rotation = QuatFromAngleZ(0.4) * QuatFromAngleX(0.3);
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
        const ChVector3d corners[5] = {{0, 0, 0}, {0.25, 0, 0}, {0.5, 0, 0}, {0.5, 0.25, 0}, {0.5, 0.5, 0}};
        // Node y axes along the plane normal: the element setup builds its axes from the element direction and the
        // nodes' y axes, which must not be parallel to any element.
        const auto node_rotation = rotation * QuatFromAngleX(CH_PI_2);
        const ChVector3d normal = rotation.Rotate(VECT_Z);
        for (const auto& p : corners) {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(rotation.Rotate(p), node_rotation));
            mesh->AddNode(node);
            nodes.push_back(node);
        }
        for (int i = 0; i < 4; ++i) {
            auto element = chrono_types::make_shared<ChElementBeamEuler>();
            element->SetNodes(nodes[i], nodes[i + 1]);
            // Element axes from the element direction; the shared corner node keeps one orientation for both legs.
            ChMatrix33<> axes;
            axes.SetFromAxisX(nodes[i + 1]->GetPos() - nodes[i]->GetPos(), normal);
            element->SetNodeAreferenceRot(axes.GetQuaternion().GetConjugate() * nodes[i]->GetRot());
            element->SetNodeBreferenceRot(axes.GetQuaternion().GetConjugate() * nodes[i + 1]->GetRot());
            element->SetSection(section);
            mesh->AddElement(element);
        }
        source.Add(mesh);
        source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        source.Setup();
        return rotations ? ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(), nodes.back()}, 2, false)
                         : ChFfrfReduction::Build(*mesh, std::vector<std::shared_ptr<ChNodeFEAxyzrot>>{nodes.front(), nodes[2], nodes.back()}, 2, false);
    };
    enum class Variant { base, boost, observer, free_fall };
    const ChFrame<> observer(ChVector3d(3, -2, 5), QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()));
    // Elastic displacements Psi q, in the body's frame, over one period of the first elastic mode in 160 steps.
    auto run = [&](const ChFfrfReductionResult& data, Variant variant) {
        ChSystemNSC sys;
        Configure(sys);
        if (variant == Variant::free_fall)
            sys.SetGravitationalAcceleration(ChVector3d(1, -3, -9));
        auto body = chrono_types::make_shared<ChFfrfBody>(data.model);  // xyzrot boundaries if the model has orientations
        sys.Add(body);
        Mat null = data.model.Gamma.transpose().fullPivLu().kernel();
        Eigen::GeneralizedSelfAdjointEigenSolver<Mat> eig(null.transpose() * data.model.Kbar * null, null.transpose() * data.model.Mbar * null);
        const double omega = std::sqrt(eig.eigenvalues()[0]);
        std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper())->SetAbsTolerances(1e-4, 1e-5);
        Vec q = null * eig.eigenvectors().col(0);
        q *= 0.001 / (data.Psi * q).cwiseAbs().maxCoeff();
        ChVector3d velocity(0.2, -0.1, 0.05), spin(0.3 * omega / 100, -0.2 * omega / 100, 0.05 * omega);
        ChFrame<> frame;
        if (variant == Variant::boost)
            velocity += ChVector3d(100, -40, 30);
        if (variant == Variant::observer) {
            frame = observer;
            velocity = observer.TransformDirectionLocalToParent(velocity);
        }
        body->Initialize(frame, velocity, spin, q);
        AssembleInitialState(sys);
        std::pair<std::vector<Vec>, ChVector3d> history;  // elastic displacements; final frame position
        for (int i = 0; i <= 160; ++i) {
            history.first.push_back(data.Psi * body->Evaluate().q);
            if (i < 160 && !sys.DoStepDynamics(CH_2PI / (omega * 160)))
                throw std::runtime_error("Invariance run: HHT step failed");
        }
        history.second = body->GetFrame().GetPos();
        return std::make_pair(history, CH_2PI / omega);
    };
    const std::vector<std::pair<std::string, ChFfrfReductionResult>> models = {
        {"hexahedra", Block(2)}, {"tetrahedra", tet_bar()}, {"beams, translation boundaries", beam_chain(false)}, {"beams, rotational boundaries", beam_chain(true)}};
    for (const auto& [name, data] : models) {
        const auto [base, duration] = run(data, Variant::base);
        for (auto [variant, label] : {std::make_pair(Variant::boost, "boost"), std::make_pair(Variant::observer, "observer"), std::make_pair(Variant::free_fall, "free fall")}) {
            const auto other = run(data, variant).first;
            double difference = 0;
            for (size_t i = 0; i < base.first.size(); ++i) {
                ASSERT_TRUE(other.first[i].allFinite()) << name << ", " << label;
                difference = std::max(difference, (other.first[i] - base.first[i]).cwiseAbs().maxCoeff());
            }
            std::cout << "invariance, " << name << ", " << label << ": largest elastic difference " << difference << '\n';
            EXPECT_LT(difference, 1e-9) << name << ", " << label;  // one millionth of the 1 mm vibration
            if (variant == Variant::free_fall) {
                // The check is not vacuous: the frame does fall by g t^2 / 2 relative to the run without gravity.
                const ChVector3d fall = other.second - base.second, expected = 0.5 * duration * duration * ChVector3d(1, -3, -9);
                EXPECT_LT((fall - expected).Length(), 1e-6 * expected.Length()) << name << ": fall " << fall << ", expected " << expected;
            }
        }
    }
}

TEST(ChFfrf, SpinConservationAndBoost) {
    auto data = Block(2);
    auto coarse = Spin(data, 640, 0), fine = Spin(data, 1280, 0), boosted = Spin(data, 1280, 100);
    double difference = 0;
    for (int i = 0; i <= 1280; ++i) {
        ASSERT_TRUE(fine.displacement[i].allFinite());
        ASSERT_TRUE(boosted.displacement[i].allFinite());
        difference = std::max(difference, (fine.displacement[i] - boosted.displacement[i]).cwiseAbs().maxCoeff());
    }
    std::cout << "relative drift E/P/H, coarse: " << coarse.energy << '/' << coarse.linear << '/' << coarse.angular << ", fine: " << fine.energy << '/' << fine.linear << '/'
              << fine.angular << "; boost difference [m]: " << difference << '\n';
    // HHT alpha=0 is second order; allow the nonlinear solve floor in the refinement check.
    EXPECT_LT(fine.energy, 0.4 * coarse.energy + 1e-10);
    EXPECT_LT(fine.angular, 0.4 * coarse.angular + 1e-10);
    EXPECT_LT(fine.linear, 0.4 * coarse.linear + 1e-10);
    EXPECT_LT(fine.energy, 1e-7);
    EXPECT_LT(fine.linear, 2e-5);
    EXPECT_LT(fine.angular, 1e-7);
    EXPECT_LT(difference, 1e-9);  // One millionth of the imposed 1 mm vibration.
}

TEST(ChFfrf, ComponentFileRoundTrip) {
    CheckComponentFile(Block(2));
}

// The outer surface of solid elements, for display: closed, turned outward, on the corner nodes.
TEST(ChFfrf, OuterSurfaceOfSolids) {
    // Two boxes of six tetrahedra each: 4 x 2 side faces and 2 end faces, of two triangles each.
    const double bar_volume = 2 * 0.25 * 0.1 * 0.15;
    auto linear = TetrahedronBar(2, false), quadratic = TetrahedronBar(2, true);
    ExpectClosedOutwardSurface(linear, 20, bar_volume);
    ExpectClosedOutwardSurface(quadratic, 20, bar_volume);
    EXPECT_EQ(Canonical(quadratic.surface), Canonical(linear.surface));
    // Two hexahedra: 10 quadrilateral faces, split in two triangles each.
    const double block_volume = 2 * 0.2 * 0.15;
    ExpectClosedOutwardSurface(Block(2), 20, block_volume);
    ExpectClosedOutwardSurface(QuadraticHexahedronPair(), 20, block_volume);
    // A model given as matrices has the surface of the tetrahedra it is given, and none without them.
    Mat positions = linear.reference_positions.rowwise() + linear.reference_center.eigen().transpose();
    std::vector<ChFfrfTetrahedron> tetrahedra;
    for (const auto& solid : linear.solid_recovery)
        tetrahedra.push_back({solid.nodes, 70e9, 0.3});
    auto matrix = ChFfrfReduction::BuildFromMatrices(positions, linear.M, linear.K, linear.boundary_indices, 2, false, tetrahedra);
    EXPECT_EQ(Canonical(matrix.surface), Canonical(linear.surface));
    EXPECT_TRUE(ChFfrfReduction::BuildFromMatrices(positions, linear.M, linear.K, linear.boundary_indices, 2, false).surface.empty());
}

TEST(ChFfrf, InvarianceOnElementTypesAndBoundaryKinds) {
    CheckInvariance();
}

namespace {

template <class Check>
void ExpectUnitScaleRejection(Check check, const char* condition) {
    try {
        check();
        ADD_FAILURE() << "Expected rejection for " << condition;
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find(condition), std::string::npos) << error.what();
    }
}

template <class Node>
ChFfrfReductionResult UnitScaleModel(double length_factor) {
    constexpr bool beam = std::is_same_v<Node, ChNodeFEAxyzrot>;
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<Node>> nodes;
    const std::vector<ChVector3d> positions =
        beam ? std::vector<ChVector3d>{{0, 0, 0}, {0.5, 0, 0}, {1, 0, 0}} : std::vector<ChVector3d>{{0, 0, 0}, {0.8, 0, 0}, {0, 0.6, 0}, {0.1, 0.2, 0.4}, {0.7, 0.5, 0.35}};
    // A lightweight, compliant material limits roundoff in the HHT force residual.
    const double modulus = 70e3 / length_factor;
    const double density = (2.7 / length_factor) / (length_factor * length_factor);
    if constexpr (beam) {
        for (const auto& position : positions)
            nodes.push_back(chrono_types::make_shared<Node>(ChFrame<>(length_factor * position)));
        auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
        section->SetYoungModulus(modulus);
        section->SetShearModulusFromPoisson(0.3);
        section->SetDensity(density);
        section->SetAsRectangularSection(0.18 * length_factor, 0.24 * length_factor);
        // This coefficient multiplies mass per length to give rotary inertia per length.
        section->SetArtificialJyyJzzFactor(section->GetArtificialJyyJzzFactor() * length_factor * length_factor);
        for (int i = 0; i < 2; ++i) {
            auto element = chrono_types::make_shared<ChElementBeamEuler>();
            element->SetNodes(nodes[i], nodes[i + 1]);
            element->SetSection(section);
            mesh->AddElement(element);
        }
    } else {
        for (const auto& position : positions) {
            nodes.push_back(chrono_types::make_shared<Node>(length_factor * position));
            nodes.back()->SetMass(0);
        }
        auto material = chrono_types::make_shared<ChContinuumElastic>();
        material->SetYoungModulus(modulus);
        material->SetPoissonRatio(0.3);
        material->SetDensity(density);
        // With one element, the two modes retained for its free node have the same frequency: their basis, and with it the
        // reduced matrices compared in CheckUnitScale, would be arbitrary.
        for (int i = 0; i < 2; ++i) {
            auto element = chrono_types::make_shared<ChElementTetraCorot_4>();
            element->SetNodes(nodes[i], nodes[i + 1], nodes[i + 2], nodes[i + 3]);
            element->SetMaterial(material);
            mesh->AddElement(element);
        }
    }
    for (const auto& node : nodes)
        mesh->AddNode(node);
    sys.Add(mesh);
    sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    sys.Setup();
    auto reduce = [&]() {
        if constexpr (std::is_same_v<Node, ChNodeFEAxyzrot>)
            return ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(), nodes.back()}, 2, false);
        else
            return ChFfrfReduction::Build(*mesh, {nodes[0], nodes[1], nodes[2]}, 2, false);
    };
    const double length = length_factor * (beam ? 1 : ChVector3d(0.8, 0.6, 0.4).Length());
    nodes.front()->SetPos(0.5e-12 * length * VECT_X);
    EXPECT_NO_THROW(reduce());
    nodes.front()->SetPos(1e-9 * length * VECT_X);
    ExpectUnitScaleRejection(reduce, "position differs from reference");
    nodes.front()->SetPos(VNULL);
    auto result = reduce();
    if constexpr (!beam) {
        const std::vector<unsigned int> boundary = {0, 1, 2};
        auto reduce_matrices = [&](const ChSparseMatrix& stiffness) {
            return ChFfrfReduction::BuildFromMatrices(result.reference_positions, result.M, stiffness, boundary, 2, false);
        };
        ChSparseMatrix stiffness = result.K;
        const double norm = stiffness.norm();
        stiffness.coeffRef(0, 0) += 0.5e-10 * norm;
        EXPECT_NO_THROW(reduce_matrices(stiffness));
        stiffness.coeffRef(0, 0) += 1e-8 * norm;
        ExpectUnitScaleRejection([&]() { reduce_matrices(stiffness); }, "stiffness does not annihilate");
    }
    ChFfrfReduction::SetRayleighDamping(result.model, 0.5, 1e-6);
    return result;
}

template <class Node>
std::vector<Vec> UnitScaleTrajectory(const ChFfrfReductionResult& data, double length_factor) {
    ChSystemNSC sys;
    Configure(sys);
    auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetAbsTolerances(1e-10 * length_factor);
    auto model = data.model;
    const int nq = model.Mbar.rows();
    const int nm = data.num_dynamic_modes;
    const int nb = nq - nm;
    const double mass = model.M0(0, 0);
    const double length = std::sqrt(model.M0.block<3, 3>(3, 3).trace() / mass);
    Vec inverse_scale = Vec::Ones(nq);
    if constexpr (std::is_same_v<Node, ChNodeFEAxyzrot>)
        for (int i = 3; i < nb; i += 6)
            inverse_scale.segment<3>(i).setConstant(1 / length);
    inverse_scale.tail(nm).setConstant(std::sqrt(mass));
    const double damping_norm = (inverse_scale.asDiagonal() * model.Rbar * inverse_scale.asDiagonal()).norm();
    const double damping_entry = damping_norm / (std::sqrt(2.0) * inverse_scale[0] * inverse_scale[1]);
    model.Rbar(0, 1) += 0.5e-12 * damping_entry;
    EXPECT_NO_THROW(ChFfrfBody{model});
    model.Rbar(0, 1) += 1e-10 * damping_entry;
    ExpectUnitScaleRejection([&]() { ChFfrfBody asymmetric(model); }, "Rbar is nonsymmetric");
    auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
    sys.Add(body);
    const auto nodes = [&]() {
        if constexpr (std::is_same_v<Node, ChNodeFEAxyzrot>)
            return body->GetBoundaryNodesXYZrot();
        else
            return body->GetBoundaryNodesXYZ();
    }();
    const ChFrame<> frame(data.reference_center + length_factor * ChVector3d(0.2, -0.3, 0.4), QuatFromAngleZ(0.2));
    const ChVector3d linear = length_factor * ChVector3d(0.1, -0.05, 0.025), angular(0.2, -0.1, 0.15);
    const Vec eta = Vec::Constant(nm, std::sqrt(mass) * length_factor * 1e-6);
    const Vec eta_dt = Vec::Constant(nm, std::sqrt(mass) * length_factor * 1e-3);
    body->Initialize(frame, linear, angular, eta, eta_dt);
    const Vec q = body->Evaluate().q;
    Mat axes = model.Gamma.transpose() * inverse_scale.asDiagonal();
    const Vec direction = axes.row(0).normalized().transpose();
    const Vec defect = (inverse_scale.asDiagonal() * direction) * q.cwiseQuotient(inverse_scale).norm();
    EXPECT_NO_THROW(body->Initialize(frame, linear, angular, q + 0.5e-11 * defect, eta_dt));
    ExpectUnitScaleRejection([&]() { body->Initialize(frame, linear, angular, q + 1e-8 * defect, eta_dt); }, "violates the mean axes");
    body->Initialize(frame, linear, angular, eta, eta_dt);
    nodes.back()->SetForce(length_factor * ChVector3d(0.001, -0.002, 0.0005));

    body->Initialize(frame, linear, angular, eta, eta_dt);
    AssembleInitialState(sys);

    std::vector<Vec> trajectory;
    for (int step = 0; step <= 50; ++step) {
        const auto state = data.Recover(body->GetFrame(), body->Evaluate().q);
        Vec position(3 * state.nodes.size());
        for (size_t i = 0; i < state.nodes.size(); ++i)
            position.segment<3>(3 * i) = state.nodes[i].GetPos().eigen() / length_factor;
        trajectory.push_back(position);
        if (step < 50 && !sys.DoStepDynamics(1e-4))
            throw std::runtime_error("FFRF unit-scale trajectory step failed");
    }
    return trajectory;
}

template <class Node>
void CheckUnitScale() {
    const auto si = UnitScaleModel<Node>(1);
    const auto mm = UnitScaleModel<Node>(1000);
    ASSERT_EQ(si.num_dynamic_modes, mm.num_dynamic_modes);
    double frequency_error = 0;
    for (unsigned int i = 0; i < si.num_dynamic_modes; ++i) {
        const double frequency = std::sqrt(si.fixed_interface_eigenvalues[i]);
        EXPECT_NEAR(std::sqrt(mm.fixed_interface_eigenvalues[i]), frequency, 1e-10 * frequency);
        frequency_error = std::max(frequency_error, std::abs(std::sqrt(mm.fixed_interface_eigenvalues[i]) / frequency - 1));
    }
    double operator_error = 0;
    auto check_operator = [&](const Mat& a, const Mat& b, int boundary_count) {
        ASSERT_EQ(a.rows(), b.rows());
        const int stride = std::is_same_v<Node, ChNodeFEAxyzrot> ? 6 : 3;
        Vec inverse_scale = Vec::Ones(b.rows());
        if (stride == 6)
            for (int i = 0; i < boundary_count; ++i)
                inverse_scale.segment<3>(stride * i + 3).setConstant(1e-3);
        const Mat converted = inverse_scale.asDiagonal() * b * inverse_scale.asDiagonal();
        EXPECT_LE((a - converted).norm(), 1e-10 * a.norm());
        operator_error = std::max(operator_error, (a - converted).norm() / a.norm());
    };
    check_operator(Mat(si.M), Mat(mm.M), si.reference_positions.rows());
    check_operator(Mat(si.K), Mat(mm.K), si.reference_positions.rows());
    check_operator(si.model.Mbar, mm.model.Mbar, si.boundary_indices.size());
    check_operator(si.model.Kbar, mm.model.Kbar, si.boundary_indices.size());
    check_operator(si.model.Rbar, mm.model.Rbar, si.boundary_indices.size());
    std::cout << "Unit scales, " << (std::is_same_v<Node, ChNodeFEAxyzrot> ? "beam" : "tetrahedra") << ", maximum relative difference in frequency " << frequency_error
              << " and operators " << operator_error << '\n';
    // Explicit type: with auto the vectors would have a template-dependent type, and segment<3> would need the template
    // keyword (GCC rejects the call without it).
    const std::vector<Vec> si_positions = UnitScaleTrajectory<Node>(si, 1);
    const std::vector<Vec> mm_positions = UnitScaleTrajectory<Node>(mm, 1000);
    ASSERT_EQ(si_positions.size(), 51);
    ASSERT_EQ(mm_positions.size(), 51);
    double position_error = 0;
    for (size_t i = 0; i < si_positions.size(); ++i)
        for (int j = 0; j < si_positions[i].size(); j += 3) {
            const Eigen::Vector3d position = si_positions[i].segment<3>(j);
            const double error = (mm_positions[i].segment<3>(j) - position).norm();
            EXPECT_LE(error, 1e-9 * position.norm()) << "step " << i << ", node " << j / 3;
            position_error = std::max(position_error, error / position.norm());
        }
    std::cout << "Unit scales, maximum relative position difference over 50 steps " << position_error << '\n';
}

}  // namespace

TEST(ChFfrf, ConsistentUnitScales) {
    {
        SCOPED_TRACE("Euler beam, xyzrot boundaries");
        EXPECT_NO_THROW(CheckUnitScale<ChNodeFEAxyzrot>());
    }
    {
        SCOPED_TRACE("Two tetrahedra, xyz boundaries");
        EXPECT_NO_THROW(CheckUnitScale<ChNodeFEAxyz>());
    }
}

TEST(ChFfrf, GravityShapesLadderSag) {
    ChSystemNSC full, reduced;
    Configure(full);
    Configure(reduced);
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
    section->SetYoungModulus(70e9);
    section->SetShearModulusFromPoisson(0.3);
    section->SetDensity(2700);
    section->SetAsRectangularSection(0.03, 0.05);
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    for (double y : {-0.3, 0.3})
        for (int i = 0; i < 3; ++i) {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(i, y, 0), QuatFromAngleX(CH_PI_2)));
            nodes.push_back(node);
            mesh->AddNode(node);
        }
    for (auto edge : {std::pair<int, int>{0, 1}, {1, 2}, {3, 4}, {4, 5}, {0, 3}, {1, 4}, {2, 5}}) {
        auto e = chrono_types::make_shared<ChElementBeamEuler>();
        e->SetNodes(nodes[edge.first], nodes[edge.second]);
        ChMatrix33<> r;
        r.SetFromAxisX(nodes[edge.second]->GetPos() - nodes[edge.first]->GetPos(), VECT_Z);
        e->SetNodeAreferenceRot(r.GetQuaternion().GetConjugate() * nodes[edge.first]->GetRot());
        e->SetNodeBreferenceRot(r.GetQuaternion().GetConjugate() * nodes[edge.second]->GetRot());
        e->SetSection(section);
        mesh->AddElement(e);
    }
    full.Add(mesh);
    full.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    full.Setup();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> mounts{nodes[0], nodes[2], nodes[3], nodes[5]};
    auto data = ChFfrfReduction::Build(*mesh, mounts, 2);
    auto body = AddBody(reduced, data);
    body->Initialize(ChFrame<>(data.reference_center, QUNIT));  // place the nodes before links read their positions
    for (auto sys : {&full, &reduced}) {
        sys->SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys->AddBody(ground);
        for (int i = 0; i < 4; ++i) {
            if (sys == &full) {
                auto link = chrono_types::make_shared<ChLinkMateGeneric>(i == 0, i < 2, true, false, false, false);
                link->Initialize(mounts[i], ground, ChFrame<>(mounts[i]->GetPos(), QUNIT));
                sys->Add(link);
            } else {
                auto node = body->GetBoundaryNodesXYZ()[i];
                auto link = chrono_types::make_shared<ChLinkNodeFrameGeneric>(i == 0, i < 2, true);
                link->Initialize(node, ground, ChCoordsys<>(node->GetPos(), QUNIT));
                sys->Add(link);
            }
        }
    }
    ASSERT_TRUE(full.DoStaticLinear());
    ASSERT_TRUE(reduced.DoStaticLinear());
    auto recovered = data.Recover(body->GetFrame(), body->Evaluate().q);
    double sag = nodes[1]->GetPos().z(), error = recovered.nodes[1].GetPos().z() - sag;
    std::cout << "linear sag [m]: " << sag << "; recovery error [m]: " << error << '\n';
    EXPECT_GT(data.num_gravity_shapes, 0u);
    EXPECT_GT(std::abs(sag), 1e-5);
    EXPECT_NEAR(error, 0, 1e-10);  // Symmetry removes frame rotation and second-order pose recovery terms.
}

TEST(ChFfrf, SparseReductionAgainstDenseOperators) {
    // Must pass with default multithreading too. MSVC's workers and omp_get_* must use the same runtime.
#ifdef _OPENMP
    int workers = 0, teams = 0, ids = 0;
    #pragma omp parallel reduction(+ : workers, teams, ids)
    {
        ++workers;
        teams += omp_get_num_threads();
        ids += omp_get_thread_num();
    }
    std::cout << "OpenMP workers/team sum/ID sum: " << workers << '/' << teams << '/' << ids << '\n';
    ASSERT_EQ(teams, workers * workers);
    ASSERT_EQ(ids, workers * (workers - 1) / 2);
#endif
    auto data = Block(8);  // 84 internal coordinates exercises sparse Lanczos, beyond the 64-row dense fallback.
    Mat m(data.M), k(data.K), kii = k.block(12, 12, 84, 84), mii = m.block(12, 12, 84, 84);
    Eigen::GeneralizedSelfAdjointEigenSolver<Mat> eig(kii, mii);
    ASSERT_EQ(eig.info(), Eigen::Success);
    Vec values = eig.eigenvalues().head(data.num_dynamic_modes);
    double error = (values - data.fixed_interface_eigenvalues).norm() / values.norm();
    std::cout << "sparse/dense eigenvalue relative error: " << error << '\n';
    EXPECT_LT(error, 1e-10);  // Roundoff amplified by the stiffness condition number, not an FE modeling tolerance.
    EXPECT_LT((data.model.Mbar - data.Psi.transpose() * m * data.Psi).norm() / data.model.Mbar.norm(), 1e-13);
    EXPECT_LT((data.model.Kbar - data.Psi.transpose() * k * data.Psi).norm() / data.model.Kbar.norm(), 1e-12);
    EXPECT_LT((k * data.Psi.leftCols(24)).middleRows(12, 84).norm() / k.norm(), 1e-13);
}

TEST(ChFfrf, RepeatedFixedInterfaceModes) {
    // Eight identical beams with a square section from a hub node to separate end nodes, all of them boundary nodes: with
    // the interface fixed, each beam vibrates on its own, so each torsional or axial frequency belongs to eight modes and
    // each bending frequency to sixteen. For every number of modes, the reduction must retain the lowest ones, none missing.
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
    section->SetYoungModulus(70e9);
    section->SetShearModulusFromPoisson(0.3);
    section->SetDensity(2700);
    section->SetAsRectangularSection(0.03, 0.03);
    const int num_beams = 8, num_elements = 5;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> boundary;
    for (int i = 0; i <= num_beams; ++i) {
        const double angle = CH_2PI * i / num_beams, radius = i < num_beams ? 1 : 0;
        boundary.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(radius * std::cos(angle), radius * std::sin(angle), 0))));
        mesh->AddNode(boundary.back());
    }
    for (int i = 0; i < num_beams; ++i) {
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, num_elements, boundary.back(), boundary[i], ChVector3d(0, 0, 1));
    }
    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();

    const int num_internal = 6 * num_beams * (num_elements - 1);
    Vec values;
    for (int num_modes = 1; num_modes <= 30; ++num_modes) {
        SCOPED_TRACE(std::to_string(num_modes) + " modes requested");
        const auto data = ChFfrfReduction::BuildWithRotations(*mesh, boundary, num_modes, false);
        if (values.size() == 0) {
            // the boundary nodes are the first nodes of the mesh
            Mat kii = Mat(data.K).bottomRightCorner(num_internal, num_internal), mii = Mat(data.M).bottomRightCorner(num_internal, num_internal);
            values = Eigen::GeneralizedSelfAdjointEigenSolver<Mat>(kii, mii, Eigen::EigenvaluesOnly).eigenvalues();
        }
        const int num_retained = data.num_dynamic_modes;
        ASSERT_GE(num_retained, num_modes);
        ASSERT_LT(num_retained, num_internal);
        int num_wrong = 0;
        for (int i = 0; i < num_retained; ++i)
            if (!(std::abs(data.fixed_interface_eigenvalues[i] - values[i]) <= 1e-8 * values[i]))
                ++num_wrong;
        EXPECT_EQ(num_wrong, 0);
        EXPECT_GT(values[num_retained], (1 + 1e-6) * values[num_retained - 1]);  // all modes of the cutoff frequency
    }
}

TEST(ChFfrf, ElementsWithStiffnessFromForces) {
    // The stiffness matrix of an enhanced assumed strain brick comes from the calculation of its internal forces. A bar of
    // such bricks must be reduced with the right stiffness although these forces were not calculated before: its fixed-interface
    // eigenvalues are those of a modal analysis of the bar with the boundary nodes fixed.
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto material = chrono_types::make_shared<ChContinuumElastic>(70e9, 0.3, 2700);
    const int num_elements = 6;
    const double size = 0.1;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    const double y[] = {0, size, size, 0}, z[] = {0, 0, size, size};
    for (int i = 0; i <= num_elements; ++i)
        for (int j = 0; j < 4; ++j) {
            nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(i * size, y[j], z[j])));
            nodes.back()->SetMass(0);
            mesh->AddNode(nodes.back());
        }
    for (int i = 0; i < num_elements; ++i) {
        auto e = chrono_types::make_shared<ChElementHexaANCF_3813>();
        const int a = 4 * i, b = a + 4;
        e->SetNodes(nodes[a], nodes[b], nodes[b + 1], nodes[a + 1], nodes[a + 3], nodes[b + 3], nodes[b + 2], nodes[a + 2]);
        e->SetInertFlexVec(size * ChVectorN<double, 3>::Ones());
        e->SetMaterial(material);
        e->SetElemNum(i);
        e->SetMooneyRivlin(false);
        e->SetStockAlpha(0, 0, 0, 0, 0, 0, 0, 0, 0);
        mesh->AddElement(e);
    }
    source.Add(mesh);
    source.Setup();
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);

    std::vector<std::shared_ptr<ChNodeFEAxyz>> boundary(nodes.begin(), nodes.begin() + 4);
    boundary.insert(boundary.end(), nodes.end() - 4, nodes.end());
    ChFfrfReductionResult data;
    ASSERT_NO_THROW(data = ChFfrfReduction::Build(*mesh, boundary, 6, false));

    for (auto& node : boundary)
        node->SetFixed(true);
    source.Setup();
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    const int num_modes = data.num_dynamic_modes;
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> modal_solver(num_modes);
    ChMatrixDynamic<double> eigvects;
    ChVectorDynamic<double> eigvals;
    ChVectorDynamic<double> freq;
    ASSERT_EQ(modal_solver.Solve(source.GetAssembly(), eigvects, eigvals, freq), num_modes);
    for (int i = 0; i < num_modes; ++i)
        EXPECT_NEAR(data.fixed_interface_eigenvalues[i], std::pow(CH_2PI * freq(i), 2), 1e-6 * data.fixed_interface_eigenvalues[i]) << "mode " << i;
}

TEST(ChFfrf, MatrixInputAgainstMeshReduction) {
    CheckMatrixInput(Block(8), 8);
}

TEST(ChFfrf, NastranLoader) {
    CheckNastranLoader();
}

TEST(ChFfrf, TetrahedronStressRecovery) {
    CheckSolidRecovery();
}

TEST(ChFfrf, ReductionRejections) {
    CheckReductionRejections();
    EXPECT_THROW(Block(2, true), std::invalid_argument);
}

TEST(ChFfrf, BoundaryValidationAndEvaluationCache) {
    CheckBoundaryAndCache(Block(2));
}

TEST(ChFfrf, RotationalBoundaryAndDamping) {
    CheckRotationalBoundaryAndDamping();
}

TEST(ChFfrf, ContactInitialization) {
    CheckContactInitialization();
}

TEST(ChFfrf, PhysicalContactPairCoefficientsAndMassIndependence) {
    ChSystemSMC sys;
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    sys.SetSlipVelocityThreshold(0);
    ChContactMaterialCompositionStrategy composition;
    auto floor = chrono_types::make_shared<ChContactMaterialSMC>();
    floor->SetKn(200000);
    auto invalid_pad = chrono_types::make_shared<ChContactMaterialSMC>();
    ChContactMaterialCompositeSMC invalid(&composition, floor, invalid_pad);
    for (float mu : {-1.f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
        invalid.mu_eff = mu;
        ChContactForcePhysicalSMC algorithm(ChContactForcePhysicalSMC::Law::Hooke);
        EXPECT_THROW(algorithm.CalculateForceTorque(sys, VECT_Z, VNULL, VNULL, VNULL, VECT_X, invalid, 0.004, 0.05, 0, 0, nullptr, nullptr), std::invalid_argument);
    }
    for (double kn : {200000.0, 600000.0}) {
        auto pad = chrono_types::make_shared<ChContactMaterialSMC>();
        pad->SetKn(float(kn));
        pad->SetGn(float(kn / 1000));
        pad->SetKt(float(kn / 2));
        pad->SetGt(float(kn / 10000));
        ChContactMaterialCompositeSMC pair(&composition, floor, pad);
        EXPECT_DOUBLE_EQ(pair.kn, 0.5 * (200000 + kn));
        for (auto law : {ChContactForcePhysicalSMC::Law::Hooke, ChContactForcePhysicalSMC::Law::Hertz})
            for (double mass : {0.0, 1.0, 1000.0})
                for (double mass2 : {0.0, 1.0, 1000.0})
                    for (double speed : {0.003, 100.0}) {
                        ChContactForcePhysicalSMC algorithm(law);
                        auto f = algorithm.CalculateForceTorque(sys, VECT_Z, VNULL, VNULL, VNULL, ChVector3d(speed, 0, -0.02), pair, 0.004, 0.05, mass, mass2, nullptr, nullptr);
                        double scale = law == ChContactForcePhysicalSMC::Law::Hooke ? 1 : std::sqrt(0.004);
                        double normal = scale * (0.5 * (200000 + kn) * 0.004 + 0.5 * (40 + kn / 1000) * 0.02);
                        double friction = std::min(scale * (0.5 * (200000 + kn / 2) * sys.GetStep() + 0.5 * (20 + kn / 10000)) * speed, double(pair.mu_eff) * normal);
                        EXPECT_NEAR(f.force.z(), normal, 1e-12);
                        EXPECT_NEAR(f.force.x(), -friction, 1e-12);
                        EXPECT_DOUBLE_EQ(f.torque.Length(), 0);
                    }
    }
}

// Initialize solves the initial accelerations of the whole bilateral system. Speed motors impose their command through
// Ct and angle motors through C, so a motor accelerating at the initial time must start with that acceleration.
TEST(ChFfrf, InitializeWithAcceleratingMotors) {
    const auto data = Block(2);
    for (int kind = 0; kind < 3; ++kind) {
        ChSystemNSC sys;
        Configure(sys);
        auto body = AddBody(sys, data);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        auto block = chrono_types::make_shared<ChBody>();
        block->SetMass(2.0);
        block->SetInertiaXX(ChVector3d(1.0, 1.0, 1.0));
        block->SetPos(ChVector3d(0.0, 5.0, 0.0));
        sys.Add(block);
        const ChFrame<> axis(block->GetPos(), QUNIT);  // motors act along or about z
        if (kind == 0) {
            auto motor = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
            motor->Initialize(block, ground, axis);
            motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionRamp>(0.0, 3.0));  // v = 3 t
            sys.Add(motor);
        } else if (kind == 1) {
            auto motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
            motor->Initialize(block, ground, axis);
            motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionRamp>(0.0, 3.0));  // omega = 3 t
            sys.Add(motor);
        } else {
            auto angle = chrono_types::make_shared<ChFunctionPoly>();
            angle->SetCoefficients({0.0, 0.0, 1.5});  // angle = 1.5 t^2
            auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
            motor->Initialize(block, ground, axis);
            motor->SetAngleFunction(angle);
            sys.Add(motor);
        }
        body->Initialize(ChFrame<>(data.reference_center, QUNIT));
        AssembleInitialState(sys);
        const double acceleration = kind == 0 ? block->GetPosDt2().z() : block->GetAngAccLocal().z();
        EXPECT_NEAR(acceleration, 3.0, 1e-6) << "motor kind " << kind;
    }
}

TEST(ChFfrf, SourceMeshAddedAfterSystemInitialization) {
    BeamSource source(false);
    ASSERT_TRUE(source.sys.IsInitialized());
    ASSERT_FALSE(source.mesh->IsInitialized());
    EXPECT_THROW(source.Reduce(), std::invalid_argument);

    source.sys.Setup();
    source.sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    ASSERT_NO_THROW(source.Reduce());
    const auto reference = source.nodes[1]->GetX0();
    source.nodes[1]->SetPos(reference.GetPos() + ChVector3d(0.001, 0, 0));
    source.sys.Setup();
    EXPECT_TRUE((source.nodes[1]->GetX0().GetPos() - reference.GetPos()).IsNull());
    EXPECT_THROW(source.Reduce(), std::invalid_argument);
}

// History CSV: plain column names (no units: the writer does not know the model's unit system) and one finite row.
TEST(ChFfrf, HistoryWriterColumns) {
    const auto folder = Temporary() / "history";
    std::filesystem::create_directories(folder);
    auto header_of = [&](const ChFfrfReductionResult& data, bool rotations, const std::string& name) {
        ChSystemNSC sys;
        Configure(sys);
        auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
        EXPECT_EQ(body->GetBoundaryNodesXYZrot().empty(), !rotations);
        sys.Add(body);
        body->Initialize(ChFrame<>(data.reference_center, QUNIT), ChVector3d(0.1, 0.0, 0.0));
        const auto file = (folder / name).string();
        ChFfrfHistoryWriter writer(body, file);
        writer.Write(0.0);
        writer.Close();
        std::ifstream in(file);
        std::string header, row;
        std::getline(in, header);
        std::getline(in, row);
        std::stringstream fields(row);
        std::string field;
        int count = 0;
        while (std::getline(fields, field, ',')) {
            EXPECT_TRUE(std::isfinite(std::stod(field))) << name << " column " << count;
            ++count;
        }
        EXPECT_EQ(count, 14 + 2 * int(data.model.Kbar.rows()) + 2) << name;
        return header;
    };
    const auto block = Block(2);  // 8 xyz boundary nodes (24 coordinates), then 2 modes
    const auto header = header_of(block, false, "block.csv");
    EXPECT_EQ(header.rfind("t,x,y,z,e0,e1,e2,e3,vx,vy,vz,wx,wy,wz,q0,", 0), 0u) << header;
    const std::string last = std::to_string(block.model.Kbar.rows() - 1);
    EXPECT_NE(header.find(",q" + last + ",qd0,"), std::string::npos) << header;
    EXPECT_NE(header.find(",qd" + last + ",kinetic_energy,elastic_energy"), std::string::npos) << header;
    EXPECT_EQ(header.find('['), std::string::npos) << header;
    BeamSource source;  // one xyzrot boundary node (6 coordinates), then 1 mode
    const auto beam_header = header_of(source.Reduce(1), true, "beam.csv");
    EXPECT_NE(beam_header.find(",q6,qd0,"), std::string::npos) << beam_header;
    EXPECT_EQ(beam_header.find('['), std::string::npos) << beam_header;
    std::filesystem::remove_all(folder);
}

namespace {
// Section with the stiffnesses of a channel rail: weak-axis bending stiffness about 1/16 of the strong one and a small
// torsional stiffness, so that elastic twist turns strong-axis moment into weak-axis moment. With a time unit of
// time_unit seconds (lengths in meters, masses in kilograms), the rigidities, which carry 1/time^2, scale by time_unit^2.
std::shared_ptr<ChBeamSectionRayleighAdvancedGeneric> RailSection(double time_unit = 1) {
    const double scale = time_unit * time_unit;
    auto section = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
    section->SetAxialRigidity(563640000 * scale);
    section->SetTorsionRigidityX(3566.338461538462 * scale);
    section->SetBendingRigidityY(336738.5694783905 * scale);
    section->SetBendingRigidityZ(5282289.32 * scale);
    section->SetMassPerUnitLength(21.0694);
    section->SetInertiasPerUnitLength(0.01258760843050174, 0.1974570055333333, 0);
    section->SetArtificialJyyJzzFactor(0);
    return section;
}

// Straight Euler beam in its own source system; node x axes along the beam.
struct StraightBeam {
    ChSystemNSC sys;
    std::shared_ptr<ChMesh> mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    StraightBeam(const ChVector3d& start, const ChQuaternion<>& rotation, double length, int elements, double time_unit = 1) {
        sys.SetNumThreads(1);
        auto section = RailSection(time_unit);
        for (int i = 0; i <= elements; ++i) {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(start + rotation.Rotate(ChVector3d(length * i / elements, 0, 0)), rotation));
            node->GetInertia().setZero();
            mesh->AddNode(node);
            nodes.push_back(node);
        }
        for (int i = 0; i < elements; ++i) {
            auto e = chrono_types::make_shared<ChElementBeamEuler>();
            e->SetNodes(nodes[i], nodes[i + 1]);
            e->SetSection(section);
            mesh->AddElement(e);
        }
        sys.Add(mesh);
        sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        sys.Setup();
    }
};

ChQuaternion<> Exp(const ChVector3d& theta) {
    ChQuaternion<> q;
    q.SetFromRotVec(theta);
    return q;
}

// Raw elastic end loads K_e u_e of one beam, in reference element axes (the gradient with respect to the elastic
// rotation vectors of its two nodes).
ChVectorN<double, 12> RawEndLoads(const ChFfrfReductionResult& data, const ChFfrfBeamRecovery& beam, const Vec& u) {
    ChVectorN<double, 12> local;
    unsigned int nodes[2] = {beam.node_a, beam.node_b};
    for (int i = 0; i < 2; ++i) {
        int row = data.node_dof_offsets[nodes[i]];
        local.segment<3>(6 * i) = beam.reference_rotation.RotateBack(ChVector3d(u.segment<3>(row))).eigen();
        local.segment<3>(6 * i + 3) = beam.reference_rotation.RotateBack(ChVector3d(u.segment<3>(row + 3))).eigen();
    }
    return beam.stiffness * local;
}

// Reported end loads must be expressed in each end's current section axes C = Exp(theta) R_b and do the virtual work
// of the elastic gradient g with respect to the rotation vector theta that ChFfrfBody couples: for a small rotation
// phi_k of C about its own axis k, moment_k = (R_b g) . dtheta/dphi_k. The force changes basis only. Elastic
// rotations of about 0.08 rad at boundary and interior nodes, an oblique beam and a rotated frame.
void CheckBeamEndLoadAxes() {
    StraightBeam source(ChVector3d(0.2, -0.1, 0.3), QuatFromAngleZ(0.4) * QuatFromAngleX(0.3), 1.0, 2);
    auto data = ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false);
    std::mt19937 random(7);
    std::normal_distribution<double> normal;
    Vec q(data.Psi.cols());
    for (int i = 0; i < q.size(); ++i)
        q[i] = normal(random);
    Vec u = data.Psi * q;
    double largest = 0;
    for (size_t i = 0; i + 1 < data.node_dof_offsets.size(); ++i)
        largest = std::max(largest, u.segment<3>(data.node_dof_offsets[i] + 3).norm());
    q *= 0.08 / largest;
    u = data.Psi * q;
    ChFrame<> frame(ChVector3d(0.3, -0.1, 0.2), QuatFromAngleY(0.5) * QuatFromAngleX(-0.2));
    auto state = data.Recover(frame, q);
    ASSERT_EQ(state.beams.size(), data.beam_recovery.size());
    for (size_t j = 0; j < data.beam_recovery.size(); ++j) {
        const auto& beam = data.beam_recovery[j];
        auto raw = RawEndLoads(data, beam, u);
        for (int end = 0; end < 2; ++end) {
            unsigned int node = end ? beam.node_b : beam.node_a;
            ChVector3d theta(u.segment<3>(data.node_dof_offsets[node] + 3));
            ChVector3d force = beam.reference_rotation.Rotate(ChVector3d(raw.segment<3>(6 * end)));
            ChVector3d gradient = beam.reference_rotation.Rotate(ChVector3d(raw.segment<3>(6 * end + 3)));
            const ChWrenchd& reported = end ? state.beams[j].end_b : state.beams[j].end_a;
            ChQuaternion<> axes = Exp(theta) * beam.reference_rotation;
            EXPECT_LT((reported.force - axes.RotateBack(force)).Length(), 1e-12 * force.Length()) << "beam " << j << " end " << end;
            for (int k = 0; k < 3; ++k) {
                const double h = 1e-5;
                auto chart = [&](double s) { return (axes * Exp(s * ChVector3d(k == 0, k == 1, k == 2)) * beam.reference_rotation.GetConjugate()).GetRotVec(); };
                double work = gradient.Dot((chart(h) - chart(-h)) / (2 * h));
                EXPECT_NEAR(reported.torque[k], work, 1e-8 * gradient.Length()) << "beam " << j << " end " << end << " axis " << k;
            }
        }
        // Section ends reproduce the end loads in the positive-section convention.
        auto a = state.beams[j].Section(-1), b = state.beams[j].Section(1);
        EXPECT_LT((a.force + state.beams[j].end_a.force).Length(), 1e-12 * state.beams[j].end_a.force.Length());
        EXPECT_LT((a.torque + state.beams[j].end_a.torque).Length(), 1e-12 * state.beams[j].end_a.torque.Length());
        EXPECT_LT((b.force - state.beams[j].end_b.force).Length(), 1e-12 * state.beams[j].end_b.force.Length());
        EXPECT_LT((b.torque - state.beams[j].end_b.torque).Length(), 1e-12 * state.beams[j].end_b.torque.Length());
    }
}

// A 2 m cantilever in two FFRF bodies of 1 m (two elements each), joined at the cut by a ChLinkMateFix, under a static
// tip force and a tip torque whose axial part twists the cut section by about 40 mrad relative to each body's frame.
// The structure is statically determinate: the section load on any face is the resultant of the loads beyond it,
// taken about the face's deformed position, in the face's current section axes. Without the inverse left Jacobian in
// the recovery (the uncorrected K_e u_e in reference element axes, computed here too), the moments at the boundary
// faces (clamp, cut, tip) are off by half the elastic rotation times the moment, about 1e-2 of the moment here, and the
// two cut faces disagree by as much. The corrected recovery must remove at least 95 % of that error at the boundary
// faces and 98 % of the cut jump. What remains is second order in the load and is not removed by any recovery: each
// body's mean-axis multiplier balances the linear model's moment defect. Transverse forces carry a larger second-order
// error of the linear model and interior faces its usual one; all are printed.
void CheckCutSectionLoads(const ChVector3d& cut_load) {
    ChSystemNSC sys;
    Configure(sys);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    struct Piece {
        ChFfrfReductionResult data;
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
        std::shared_ptr<ChFfrfBody> body;
    };
    std::vector<Piece> pieces(2);
    for (int p = 0; p < 2; ++p) {
        StraightBeam source(ChVector3d(p, 0, 0), QUNIT, 1.0, 2);
        auto& piece = pieces[p];
        piece.data = ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false);
        piece.body = chrono_types::make_shared<ChFfrfBody>(piece.data.model);
        piece.nodes = piece.body->GetBoundaryNodesXYZrot();
        sys.Add(piece.body);
        piece.body->Initialize(ChFrame<>(piece.data.reference_center, QUNIT));
    }
    auto clamp = chrono_types::make_shared<ChLinkMateFix>();
    clamp->Initialize(pieces[0].nodes[0], ground, ChFrame<>(VNULL, QUNIT));
    sys.AddLink(clamp);
    auto cut = chrono_types::make_shared<ChLinkMateFix>();
    cut->Initialize(pieces[0].nodes[1], pieces[1].nodes[0], ChFrame<>(ChVector3d(1, 0, 0), QUNIT));
    sys.AddLink(cut);
    auto tip = pieces[1].nodes[1];
    // Torque in tip node axes. With (300, 0, 10000) N m this two-body model leaves its equilibrium path between 50 and
    // 60 % of the load; the bending part used here stays well below that. Newton from the unloaded state needs the
    // ten load steps (about 0.17 rad of tip twist at the end).
    const ChVector3d tip_force(0, 500, 0), tip_torque(300, 0, 3000);
    ChStaticNonLinearAnalysis analysis;
    analysis.SetMaxIterations(50);
    analysis.SetCorrectionTolerance(1e-12, 1e-14);
    for (int step = 1; step <= 10; ++step) {
        tip->SetForce(tip_force * (step / 10.0));
        tip->SetTorque(tip_torque * (step / 10.0));
        pieces[0].nodes[1]->SetForce(cut_load * (step / 10.0));
        ASSERT_TRUE(sys.DoStaticAnalysis(analysis));
    }
    // DoStaticAnalysis also returns true after its iteration limit: check that one more solve leaves the state alone.
    const ChVector3d settled = tip->GetPos();
    ASSERT_TRUE(sys.DoStaticAnalysis(analysis));
    ASSERT_LT((tip->GetPos() - settled).Length(), 1e-12);
    const ChVector3d r_tip = tip->GetPos(), r_cut = pieces[0].nodes[1]->GetPos(), torque = tip->GetRot().Rotate(tip_torque);
    const double force_scale = tip_force.Length() + cut_load.Length(), moment_scale = torque.Length() + 2 * tip_force.Length();
    double boundary_moment = 0, raw_boundary_moment = 0, boundary_axial = 0, transverse = 0, interior = 0, twist = 0;
    ChWrenchd cut_faces[2];
    ChVector3d raw_cut_moments[2];
    for (int p = 0; p < 2; ++p) {
        auto& piece = pieces[p];
        Vec q = piece.body->Evaluate().q, u = piece.data.Psi * q;
        auto state = piece.data.Recover(piece.body->GetFrame(), q);
        for (size_t j = 0; j < piece.data.beam_recovery.size(); ++j) {
            const auto& beam = piece.data.beam_recovery[j];
            auto raw = RawEndLoads(piece.data, beam, u);
            for (int end = 0; end < 2; ++end) {
                unsigned int node = end ? beam.node_b : beam.node_a;
                ChVector3d theta(u.segment<3>(piece.data.node_dof_offsets[node] + 3));
                ChQuaternion<> axes = piece.body->GetFrame().GetRot() * Exp(theta) * beam.reference_rotation;
                EXPECT_LT((state.beams[j].SectionRotation(end ? 1.0 : -1.0).GetConjugate() * axes).GetRotVec().Length(), 1e-12);
                ChVector3d r = state.nodes[node].GetPos(), n = tip_force, m = torque + Vcross(r_tip - r, tip_force);
                if (p == 0) {
                    n += cut_load;
                    m += Vcross(r_cut - r, cut_load);
                }
                auto section = state.beams[j].Section(end ? 1.0 : -1.0);
                ChVector3d force_error = section.force - axes.RotateBack(n);
                double moment_error = (section.torque - axes.RotateBack(m)).Length() / moment_scale;
                // Uncorrected positive-face moment, in the reference element axes it was reported in.
                ChVector3d raw_moment = ChVector3d(raw.segment<3>(6 * end + 3)) * (end ? 1.0 : -1.0);
                ChQuaternion<> reference_axes = piece.body->GetFrame().GetRot() * beam.reference_rotation;
                double raw_error = (raw_moment - reference_axes.RotateBack(m)).Length() / moment_scale;
                if (node != 1) {
                    boundary_moment = std::max(boundary_moment, moment_error);
                    raw_boundary_moment = std::max(raw_boundary_moment, raw_error);
                    boundary_axial = std::max(boundary_axial, std::abs(force_error.x()) / force_scale);
                } else
                    interior = std::max(interior, moment_error);
                transverse = std::max(transverse, std::hypot(force_error.y(), force_error.z()) / force_scale);
                if ((p == 0 && j == 1 && end == 1) || (p == 1 && j == 0 && end == 0)) {
                    cut_faces[p] = section;
                    raw_cut_moments[p] = reference_axes.Rotate(raw_moment);  // absolute axes, to compare the two bodies
                    twist = std::max(twist, theta.Length());
                }
            }
        }
    }
    ChQuaternion<> cut_axes = pieces[0].nodes[1]->GetRot();  // the cut's section axes: identity reference rotations
    double axial_jump = (cut_faces[0].force - cut_faces[1].force).x() - cut_axes.RotateBack(cut_load).x();
    double moment_jump = (cut_faces[0].torque - cut_faces[1].torque).Length(), raw_moment_jump = (raw_cut_moments[0] - raw_cut_moments[1]).Length();
    EXPECT_LT(boundary_moment, 0.05 * raw_boundary_moment);
    EXPECT_LT(moment_jump, 0.02 * raw_moment_jump);
    std::cout << "cut load (" << cut_load << ") N: elastic rotation at the cut up to " << twist << " rad; relative moment error at boundary faces " << boundary_moment
              << " (uncorrected " << raw_boundary_moment << "), at interior faces " << interior << "; axial force " << boundary_axial << ", transverse force " << transverse
              << "; cut moment jump " << moment_jump << " N m (uncorrected " << raw_moment_jump << "), axial jump less the cut load " << axial_jump << " N\n";
}
}  // namespace

TEST(ChFfrf, BeamEndLoadsInCurrentSectionAxes) {
    CheckBeamEndLoadAxes();
}

TEST(ChFfrf, CutSectionLoadsMatchStatics) {
    CheckCutSectionLoads(VNULL);
    CheckCutSectionLoads(ChVector3d(200, 0, 300));
}

namespace {
// A 2 m cantilever in two FFRF bodies of 1 m (two elements each), clamped at the root, the cut joined by a ChLinkMateFix,
// loaded from rest by a step force at the tip. With nested = true each body sits in its own ChAssembly and the links in
// the parent system.
struct TwoBodyCantilever {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> ground = chrono_types::make_shared<ChBody>();
    std::vector<ChFfrfReductionResult> data;
    std::vector<std::shared_ptr<ChFfrfBody>> bodies;
    std::shared_ptr<ChLinkMateFix> clamp = chrono_types::make_shared<ChLinkMateFix>();
    std::shared_ptr<ChLinkMateFix> cut = chrono_types::make_shared<ChLinkMateFix>();
    explicit TwoBodyCantilever(bool nested) {
        Configure(sys);
        // Absolute tolerance above the roundoff floor of the force residual: about 1e9 N/m of element stiffness times
        // the roundoff of positions of order 1 m gives about 5e-7 N, so the default 1e-10 cannot be reached.
        std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper())->SetAbsTolerances(1e-5);
        ground->SetFixed(true);
        sys.AddBody(ground);
        for (int p = 0; p < 2; ++p) {
            StraightBeam source(ChVector3d(p, 0, 0), QUNIT, 1.0, 2);
            data.push_back(ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false));
            auto body = chrono_types::make_shared<ChFfrfBody>(data.back().model);
            if (nested) {
                auto assembly = chrono_types::make_shared<ChAssembly>();
                assembly->Add(body);
                sys.Add(assembly);
            } else {
                sys.Add(body);
            }
            body->Initialize(ChFrame<>(data.back().reference_center, QUNIT));
            bodies.push_back(body);
        }
        clamp->Initialize(bodies[0]->GetBoundaryNodesXYZrot()[0], ground, ChFrame<>(VNULL, QUNIT));
        sys.AddLink(clamp);
        cut->Initialize(bodies[0]->GetBoundaryNodesXYZrot()[1], bodies[1]->GetBoundaryNodesXYZrot()[0], ChFrame<>(ChVector3d(1, 0, 0), QUNIT));
        sys.AddLink(cut);
        Tip()->SetForce(ChVector3d(0, 200, -300));
    }
    std::shared_ptr<ChNodeFEAxyzrot> Tip() const { return bodies[1]->GetBoundaryNodesXYZrot()[1]; }
    void Run(int steps) {
        AssembleInitialState(sys);
        for (int i = 0; i < steps; ++i)
            ASSERT_TRUE(sys.DoStepDynamics(1e-3));
    }
};
}  // namespace

// Bodies in sibling assemblies, joined by links in the common parent, give the flat-assembly motion.
TEST(ChFfrf, SiblingAssembliesMatchFlatAssembly) {
    TwoBodyCantilever flat(false), nested(true);
    ASSERT_EQ(flat.sys.GetNumCoordsVelLevel(), nested.sys.GetNumCoordsVelLevel());
    const ChVector3d start = flat.Tip()->GetPos();
    flat.Run(100);
    nested.Run(100);
    const double displacement = (flat.Tip()->GetPos() - start).Length();
    ASSERT_GT(displacement, 1e-4);
    // Each assembly takes the body's place in the parent's item list, so the global order of unknowns is the same and the
    // runs agree to roundoff; the test checks the body's offsets, initialization and state exchange through an assembly.
    std::cout << "tip displacement " << displacement << ", flat against nested tip difference " << (flat.Tip()->GetPos() - nested.Tip()->GetPos()).Length() << std::endl;
    EXPECT_LT((flat.Tip()->GetPos() - nested.Tip()->GetPos()).Length(), 1e-8 * displacement);
    for (int p = 0; p < 2; ++p) {
        EXPECT_LT((flat.bodies[p]->GetFrame().GetPos() - nested.bodies[p]->GetFrame().GetPos()).Length(), 1e-8 * displacement) << "body " << p;
        EXPECT_LT((flat.bodies[p]->Evaluate().q - nested.bodies[p]->Evaluate().q).norm(), 1e-8 * flat.bodies[p]->Evaluate().q.norm()) << "body " << p;
    }
}

// A body removed with its link detached first, then re-added, placed again and relinked, moves as if never removed.
TEST(ChFfrf, RemoveAndReAddMatchesUninterruptedRun) {
    TwoBodyCantilever reference(false), interrupted(false);
    auto& sys = interrupted.sys;
    auto body = interrupted.bodies[1];
    sys.Setup();
    const unsigned int coordinates = sys.GetNumCoordsVelLevel(), constraints = sys.GetNumConstraints();
    sys.RemoveLink(interrupted.cut);
    sys.Remove(body);
    sys.Setup();
    EXPECT_EQ(body->GetSystem(), nullptr);
    EXPECT_EQ(sys.GetNumCoordsVelLevel(), coordinates - body->GetNumCoordsVelLevel());
    EXPECT_EQ(sys.GetNumConstraints(), constraints - 12);  // the body's six mean axes and the six cut equations
    sys.Add(body);
    body->Initialize(ChFrame<>(interrupted.data[1].reference_center, QUNIT));
    sys.AddLink(interrupted.cut);
    sys.Setup();
    EXPECT_EQ(sys.GetNumCoordsVelLevel(), coordinates);
    EXPECT_EQ(sys.GetNumConstraints(), constraints);
    const ChVector3d start = reference.Tip()->GetPos();
    reference.Run(100);
    interrupted.Run(100);
    const double displacement = (reference.Tip()->GetPos() - start).Length();
    ASSERT_GT(displacement, 1e-4);
    std::cout << "tip displacement " << displacement << ", re-added against uninterrupted tip difference " << (reference.Tip()->GetPos() - interrupted.Tip()->GetPos()).Length()
              << std::endl;
    EXPECT_LT((reference.Tip()->GetPos() - interrupted.Tip()->GetPos()).Length(), 1e-12 * displacement);
}

// A node cloud added to a body already in an initialized system, and the body's surface after removal and re-addition,
// are bound with ChCollisionSystem::BindItem; removal clears the body's contacts.
TEST(ChFfrf, ContactSurfaceLateBindingAndReAddition) {
    auto data = Block(2);
    ChSystemSMC sys;
    auto material = ContactScene(sys);
    auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
    sys.Add(body);
    const ChFrame<> pressed(data.reference_center + ChVector3d(0, 0, -0.07), QUNIT);
    body->Initialize(pressed);
    AssembleInitialState(sys);
    ASSERT_EQ(sys.GetNumContacts(), 0u);
    // Late binding: the system and its collision system are initialized.
    body->AddContactNodeCloud(material, 0.01, {0, 4});
    sys.GetCollisionSystem()->BindItem(body);
    AssembleInitialState(sys);
    const unsigned int contacts = sys.GetNumContacts();
    ASSERT_GT(contacts, 0u);
    Vec force = Vec::Zero(sys.GetNumCoordsVelLevel());
    sys.LoadResidual_F(force, 1);
    const Vec contact_force = force - body->Evaluate().force;
    ASSERT_GT(contact_force.norm(), 1);
    // Removal unbinds the surface and clears its contacts.
    sys.Remove(body);
    sys.ComputeCollisions();
    EXPECT_EQ(sys.GetNumContacts(), 0u);
    // Re-addition: bind again, place at the same pose, and recover the same contacts and nodal contact forces.
    sys.Add(body);
    sys.GetCollisionSystem()->BindItem(body);
    body->Initialize(pressed);
    AssembleInitialState(sys);
    EXPECT_EQ(sys.GetNumContacts(), contacts);
    force.setZero(sys.GetNumCoordsVelLevel());
    sys.LoadResidual_F(force, 1);
    std::cout << contacts << " contacts, contact force norm " << contact_force.norm() << ", change after re-addition " << (force - body->Evaluate().force - contact_force).norm()
              << std::endl;
    EXPECT_LT((force - body->Evaluate().force - contact_force).norm(), 1e-12 * contact_force.norm());
}

namespace {
Vec GatherAccelerations(ChSystem& sys) {
    ChStateDelta a(sys.GetNumCoordsVelLevel(), &sys);
    sys.StateGatherAcceleration(a);
    return a;
}

Vec GatherReactions(ChSystem& sys) {
    Vec l = Vec::Zero(sys.GetNumConstraints());
    sys.StateGatherReactions(l);
    return l;
}

// Two beam pieces of 1 m (two elements each) welded at the cut, without a clamp, in a rigid motion: the reference
// configuration (along x) is moved by `placement`, whose origin moves at `velocity` while the chain turns at `omega`
// (absolute axes) about it. The bodies are placed in the given order, then the cut is defined. A force acts at the tip.
struct FreeChain {
    ChSystemNSC sys;
    std::vector<ChFfrfReductionResult> data;
    std::vector<std::shared_ptr<ChFfrfBody>> bodies;
    std::shared_ptr<ChLinkMateFix> cut = chrono_types::make_shared<ChLinkMateFix>();
    FreeChain(const ChFrame<>& placement, const ChVector3d& velocity, const ChVector3d& omega, const std::vector<int>& order) {
        Configure(sys);
        for (int p = 0; p < 2; ++p) {
            StraightBeam source(ChVector3d(p, 0, 0), QUNIT, 1.0, 2);
            data.push_back(ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false));
            bodies.push_back(chrono_types::make_shared<ChFfrfBody>(data.back().model));
            sys.Add(bodies.back());
        }
        const ChVector3d omega_body = placement.GetRot().RotateBack(omega);  // Initialize takes body-axis angular velocity
        for (int p : order) {
            const ChVector3d center = placement.TransformPointLocalToParent(data[p].reference_center);
            bodies[p]->Initialize(ChFrame<>(center, placement.GetRot()), velocity + Vcross(omega, center - placement.GetPos()), omega_body);
        }
        const ChFrame<> joint(placement.TransformPointLocalToParent(VECT_X), placement.GetRot());
        cut->Initialize(bodies[0]->GetBoundaryNodesXYZrot()[1], bodies[1]->GetBoundaryNodesXYZrot()[0], joint);
        sys.AddLink(cut);
        bodies[1]->GetBoundaryNodesXYZrot()[1]->SetForce(ChVector3d(0, 200, -300));
    }
};

// A free beam body placed at `start`, translating at v0 without rotation, under gravity g: it falls rigidly at g.
struct FallingBeam {
    ChSystemNSC sys;
    std::shared_ptr<ChFfrfBody> body;
    FallingBeam(const ChFfrfReductionResult& data, const ChFrame<>& start, const ChVector3d& v0, const ChVector3d& g) {
        Configure(sys);
        // Same force-residual roundoff floor as the two-body cantilever (rail section, positions of order 1 m).
        std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper())->SetAbsTolerances(1e-5);
        sys.SetGravitationalAcceleration(g);
        body = chrono_types::make_shared<ChFfrfBody>(data.model);
        sys.Add(body);
        body->Initialize(start, v0);
    }
    std::shared_ptr<ChNodeFEAxyzrot> Node() const { return body->GetBoundaryNodesXYZrot()[0]; }
};

// Angle command theta(s) = (omega0 / Omega) sin(Omega s) + (alpha0 / Omega^2) (1 - cos(Omega s)), s = t - t0, so that
// theta(t0) = 0, theta'(t0) = omega0 and theta''(t0) = alpha0; derivatives analytic, the shift formed inside.
class HubCommand : public ChFunction {
  public:
    HubCommand(double omega0, double alpha0, double frequency, double t0) : m_omega0(omega0), m_alpha0(alpha0), m_frequency(frequency), m_t0(t0) {}
    ChFunction* Clone() const override { return new HubCommand(*this); }
    double GetVal(double t) const override {
        const double s = t - m_t0;
        return m_omega0 / m_frequency * std::sin(m_frequency * s) + m_alpha0 / (m_frequency * m_frequency) * (1 - std::cos(m_frequency * s));
    }
    double GetDer(double t) const override {
        const double s = t - m_t0;
        return m_omega0 * std::cos(m_frequency * s) + m_alpha0 / m_frequency * std::sin(m_frequency * s);
    }
    double GetDer2(double t) const override {
        const double s = t - m_t0;
        return -m_omega0 * m_frequency * std::sin(m_frequency * s) + m_alpha0 * std::cos(m_frequency * s);
    }

  private:
    double m_omega0, m_alpha0, m_frequency, m_t0;
};

// One beam body (1 m, two elements) whose root boundary node is driven about z by an angle motor against ground, in a
// time unit of time_unit seconds (lengths in meters, masses in kilograms), at the time origin t0 (in time units). At
// t0 the body turns rigidly at omega0 about the motor axis and the command accelerates it at alpha0.
struct HubDrivenBeam {
    static constexpr double omega0 = 2, alpha0 = 5, frequency = 50;  // rad/s, rad/s^2, rad/s
    ChSystemNSC sys;
    std::shared_ptr<ChFfrfBody> body;
    AssemblyAnalysis::ExitFlag flag;
    HubDrivenBeam(double time_unit, double t0) {
        Configure(sys);
        StraightBeam source(VNULL, QUNIT, 1.0, 2, time_unit);
        const auto data = ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        body = chrono_types::make_shared<ChFfrfBody>(data.model);
        sys.Add(body);
        sys.SetChTime(t0);
        const ChVector3d spin(0, 0, omega0 * time_unit);
        body->Initialize(ChFrame<>(data.reference_center, QUNIT), Vcross(spin, data.reference_center), spin);
        auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        motor->Initialize(Hub(), ground, ChFrame<>(VNULL, QUNIT));
        motor->SetAngleFunction(chrono_types::make_shared<HubCommand>(omega0 * time_unit, alpha0 * time_unit * time_unit, frequency * time_unit, t0));
        sys.AddLink(motor);
        sys.ComputeCollisions();
        flag = sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
    }
    std::shared_ptr<ChNodeFEAxyzrot> Hub() const { return body->GetBoundaryNodesXYZrot()[0]; }
    std::shared_ptr<ChNodeFEAxyzrot> Tip() const { return body->GetBoundaryNodesXYZrot()[1]; }
};
}  // namespace

// ChFfrfBody::Initialize only places the body, so the order of placement does not matter: the assembly after all
// placements sees the same state.
TEST(ChFfrf, AssemblyIndependentOfPlacementOrder) {
    const ChFrame<> placement(ChVector3d(0.2, -0.1, 0.4), QuatFromAngleZ(0.3));
    const ChVector3d velocity(0.1, 0.2, -0.05), omega(0.2, -0.1, 0.5);
    FreeChain forward(placement, velocity, omega, {0, 1}), reverse(placement, velocity, omega, {1, 0});
    AssembleInitialState(forward.sys);
    AssembleInitialState(reverse.sys);
    const Vec a = GatherAccelerations(forward.sys), l = GatherReactions(forward.sys);
    const double da = (GatherAccelerations(reverse.sys) - a).norm(), dl = (GatherReactions(reverse.sys) - l).norm();
    std::cout << "placement order: acceleration norm " << a.norm() << ", difference " << da << "; reaction norm " << l.norm() << ", difference " << dl << std::endl;
    ASSERT_GT(a.norm(), 1);
    EXPECT_LE(da, 1e-12 * a.norm());
    EXPECT_LE(dl, 1e-12 * l.norm());
}

// The bounding box of a body encloses its boundary nodes at their current positions and their contact spheres.
TEST(ChFfrf, BoundingBoxOfBoundaryNodes) {
    const auto data = Block(2);
    ChSystemNSC sys;
    Configure(sys);
    // Absolute tolerance above the roundoff floor of the force residual, which is a few 1e-6 N for this stiff block.
    std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper())->SetAbsTolerances(1e-4);
    auto body = AddBody(sys, data);
    const double radius = 0.02;
    auto expect_box = [&](const std::vector<unsigned int>& contact) {
        const auto& nodes = body->GetBoundaryNodesXYZ();
        ChVector3d low = nodes[0]->GetPos(), high = low;
        for (unsigned int i = 0; i < nodes.size(); ++i) {
            const bool sphere = std::find(contact.begin(), contact.end(), i) != contact.end();
            low = Vmin(low, nodes[i]->GetPos() - ChVector3d(sphere ? radius : 0.0));
            high = Vmax(high, nodes[i]->GetPos() + ChVector3d(sphere ? radius : 0.0));
        }
        const ChAABB box = body->GetTotalAABB();
        EXPECT_FALSE(box.IsInverted());
        EXPECT_EQ((box.min - low).Length(), 0);
        EXPECT_EQ((box.max - high).Length(), 0);
    };
    expect_box({});
    const ChFrame<> start(ChVector3d(0.3, -0.2, 0.5), QuatFromAngleZ(0.4) * QuatFromAngleX(0.3));
    body->Initialize(start, ChVector3d(0.5, 0.2, -0.1), ChVector3d(0.3, -0.2, 0.4));
    expect_box({});
    EXPECT_LT((body->GetCenter() - start.GetPos()).Length(), 1e-12);  // the block is symmetric about its mass center
    AssembleInitialState(sys);
    const ChAABB before = body->GetTotalAABB();
    for (int i = 0; i < 20; ++i)
        ASSERT_TRUE(sys.DoStepDynamics(1e-3));
    EXPECT_GT((body->GetTotalAABB().min - before.min).Length(), 1e-3);
    expect_box({});
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    body->AddContactNodeCloud(material, radius, {0, 6});
    expect_box({0, 6});
    body->AddContactNodeCloud(material, radius / 2, {0});  // the larger sphere of a node counts
    expect_box({0, 6});
}

// The size of the model in the position residual includes the bodies' bounding boxes: a cut between two free bodies
// opened by delta along the beam reads delta / (2 D), with D the diagonal of the box of all boundary nodes (the beam lies
// along the global x axis, so the row of the cut changes by one unit with the x coordinate of each of its two nodes).
// Without the bodies' boxes, only the two link frames, delta apart, would give the size, and the residual would read 1/2
// for any delta.
TEST(ChFfrf, PositionResidualUsesBodyExtent) {
    const ChFrame<> placement(ChVector3d(0.2, -0.1, 0.4), QUNIT);
    for (double delta : {1e-3, 1e-6}) {
        FreeChain chain(placement, VNULL, VNULL, {0, 1});
        const ChVector3d center = placement.TransformPointLocalToParent(chain.data[1].reference_center + ChVector3d(delta, 0, 0));
        chain.bodies[1]->Initialize(ChFrame<>(center, placement.GetRot()));
        ASSERT_EQ(chain.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION), AssemblyAnalysis::ExitFlag::SUCCESS);
        ChAABB box = chain.bodies[0]->GetTotalAABB();
        box += chain.bodies[1]->GetTotalAABB();
        const double opening = (chain.bodies[1]->GetBoundaryNodesXYZrot()[0]->GetPos() - chain.bodies[0]->GetBoundaryNodesXYZrot()[1]->GetPos()).Length();
        const double expected = delta / (2 * box.Size().Length()), residual = chain.sys.GetAssemblyPositionResidual();
        std::cout << "cut opening " << opening << " m, model size " << box.Size().Length() << " m, position residual " << residual << ", expected " << expected << std::endl;
        EXPECT_NEAR(opening, delta, 1e-12);
        EXPECT_NEAR(residual, expected, 1e-8 * expected + 1e-14);
    }
}

// Without the assembly, HHT's first step starts from the zero acceleration that Initialize leaves. Its Newmark update
// x1 = x0 + h v0 + h^2 ((1/2 - beta) a0 + beta a1), v1 = v0 + h ((1 - gamma) a0 + gamma a1) then misses the initial
// acceleration a0 = g of a free body in uniform gravity: the velocity falls short by (1 - gamma) g h from the first
// step on. A placement after a run leaves no stale accelerations or reactions.
TEST(ChFfrf, OmittedAssemblyStartsFromZeroAcceleration) {
    StraightBeam source(VNULL, QUNIT, 1.0, 2);
    const auto data = ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false);
    const ChFrame<> start(data.reference_center + ChVector3d(0.1, -0.2, 0.3), QuatFromAngleZ(0.3) * QuatFromAngleX(0.2));
    const ChVector3d v0(0.3, -0.2, 0.1), g(0, 0, -9.81);
    const double h = 1e-3, gamma = 0.5, beta = 0.25;  // HHT with alpha = 0
    const int steps = 10;
    FallingBeam assembled(data, start, v0, g), omitted(data, start, v0, g);
    AssembleInitialState(assembled.sys);
    // The assembly differences every constraint row, the body's mean-axis rows included, so at nonzero velocity the
    // assembled acceleration carries roundoff from that difference (about 1e-9 of g here); bound it by the 1e-6 budget
    // for initial accelerations.
    EXPECT_LT((assembled.Node()->GetPosDt2() - g).Length(), 1e-6 * g.Length());
    EXPECT_EQ(GatherAccelerations(omitted.sys).lpNorm<Eigen::Infinity>(), 0.0);
    for (int i = 0; i < steps; ++i) {
        ASSERT_TRUE(assembled.sys.DoStepDynamics(h));
        ASSERT_TRUE(omitted.sys.DoStepDynamics(h));
    }
    const double t = steps * h;
    const ChVector3d fall = 0.5 * t * t * g;
    const ChVector3d position_error = assembled.body->GetFrame().GetPos() - (start.GetPos() + t * v0 + fall);
    const ChVector3d velocity_deficit = assembled.Node()->GetPosDt() - omitted.Node()->GetPosDt();
    const ChVector3d position_deficit = assembled.body->GetFrame().GetPos() - omitted.body->GetFrame().GetPos();
    const ChVector3d velocity_predicted = (1 - gamma) * h * g;
    const ChVector3d position_predicted = h * h * ((0.5 - beta) + (steps - 1) * (1 - gamma)) * g;
    std::cout << "omitted assembly: assembled run off the exact fall by " << position_error.Length() << " m; velocity deficit " << velocity_deficit << " m/s (predicted "
              << velocity_predicted << "), position deficit " << position_deficit << " m (predicted " << position_predicted << ")" << std::endl;
    EXPECT_LT(position_error.Length(), 1e-10 * fall.Length());
    EXPECT_LT((velocity_deficit - velocity_predicted).Length(), 1e-9 * velocity_predicted.Length());
    EXPECT_LT((position_deficit - position_predicted).Length(), 1e-9 * position_predicted.Length());
    assembled.body->Initialize(start, v0);
    EXPECT_EQ(GatherAccelerations(assembled.sys).lpNorm<Eigen::Infinity>(), 0.0);
    EXPECT_EQ(GatherReactions(assembled.sys).lpNorm<Eigen::Infinity>(), 0.0);
}

// Two identical clamps give redundant constraint rows. The accelerations stay unique, and so does the sum of the two
// clamp reactions; only its split is not. The assembly must give the single-clamp accelerations or report a failure.
TEST(ChFfrf, RedundantClampAccelerationsOrExplicitFailure) {
    for (int solver = 0; solver < 2; ++solver) {
        const char* name = solver == 0 ? "SparseQR" : "SparseLU";
        TwoBodyCantilever single(false), twin(false);
        auto second = chrono_types::make_shared<ChLinkMateFix>();
        second->Initialize(twin.bodies[0]->GetBoundaryNodesXYZrot()[0], twin.ground, ChFrame<>(VNULL, QUNIT));
        twin.sys.AddLink(second);
        for (auto* model : {&single, &twin}) {
            if (solver == 1)
                model->sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
            model->sys.ComputeCollisions();
        }
        ASSERT_EQ(single.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION), AssemblyAnalysis::ExitFlag::SUCCESS) << name;
        const auto flag = twin.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        const Vec a = GatherAccelerations(single.sys);
        const double difference = (GatherAccelerations(twin.sys) - a).norm() / a.norm();
        const ChWrenchd reference = single.clamp->GetReaction2(), first = twin.clamp->GetReaction2(), other = second->GetReaction2();
        const double load = single.Tip()->GetForce().Length();  // tip load; its moment arm is the 2 m length
        const double force = (first.force + other.force - reference.force).Length() / load;
        const double torque = (first.torque + other.torque - reference.torque).Length() / (2 * load);
        std::cout << name << ", duplicate clamp: exit flag " << int(flag) << ", relative acceleration difference " << difference << ", summed clamp reaction force " << force
                  << " and torque " << torque << " (relative to the tip load); single clamp force " << reference.force.Length() << " N" << std::endl;
        if (flag == AssemblyAnalysis::ExitFlag::SUCCESS) {
            EXPECT_LT(difference, 1e-8) << name;
            EXPECT_LT(force, 1e-8) << name;
            EXPECT_LT(torque, 1e-8) << name;
        } else {
            EXPECT_TRUE(flag == AssemblyAnalysis::ExitFlag::NOT_CONVERGED || flag == AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE) << name << ": flag " << int(flag);
        }
    }
}

// Main's assembly does not handle NSC contacts, nor unilateral constraints without the velocity level; with FFRF bodies
// it must report both and leave the state untouched.
TEST(ChFfrf, AssemblyReportsUnsupportedContactsAndUnilateral) {
    auto expect_untouched = [](ChSystem& sys, int action, AssemblyAnalysis::ExitFlag expected) {
        ChState x(sys.GetNumCoordsPosLevel(), &sys), x_after(sys.GetNumCoordsPosLevel(), &sys);
        ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys), v_after(sys.GetNumCoordsVelLevel(), &sys);
        double t = 0, t_after = 0;
        sys.StateGather(x, v, t);
        const Vec a = GatherAccelerations(sys);
        EXPECT_EQ(sys.DoAssembly(action), expected) << "action " << action;
        sys.StateGather(x_after, v_after, t_after);
        EXPECT_EQ((Vec(x_after) - Vec(x)).lpNorm<Eigen::Infinity>(), 0.0) << "action " << action;
        EXPECT_EQ((Vec(v_after) - Vec(v)).lpNorm<Eigen::Infinity>(), 0.0) << "action " << action;
        EXPECT_EQ((GatherAccelerations(sys) - a).lpNorm<Eigen::Infinity>(), 0.0) << "action " << action;
    };
    const int acceleration = AssemblyAnalysis::Level::ACCELERATION;
    {
        SCOPED_TRACE("NSC contacts");
        auto data = Block(2);
        ChSystemNSC sys;
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        auto floor = chrono_types::make_shared<ChBodyEasyBox>(10, 10, 0.2, 1000, false, true, material);
        floor->SetFixed(true);
        floor->SetPos(ChVector3d(1, 0, -0.1));
        sys.Add(floor);
        auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
        body->AddContactNodeCloud(material, 0.01, {0, 4});
        sys.Add(body);
        body->Initialize(ChFrame<>(data.reference_center + ChVector3d(0, 0, -0.07), QUNIT), ChVector3d(0.1, 0, 0));
        sys.ComputeCollisions();
        ASSERT_GT(sys.GetNumContacts(), 0u);
        expect_untouched(sys, acceleration, AssemblyAnalysis::ExitFlag::UNSUPPORTED_CONTACTS);
        expect_untouched(sys, AssemblyAnalysis::Level::VELOCITY | acceleration, AssemblyAnalysis::ExitFlag::UNSUPPORTED_CONTACTS);
    }
    {
        SCOPED_TRACE("unilateral distance");
        StraightBeam source(VNULL, QUNIT, 1.0, 2);
        const auto data = ChFfrfReduction::BuildWithRotations(*source.mesh, {source.nodes[0], source.nodes[2]}, 2, false);
        ChSystemNSC sys;
        Configure(sys);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
        sys.Add(body);
        body->Initialize(ChFrame<>(data.reference_center, QUNIT), ChVector3d(0.1, 0, 0));
        auto limit = chrono_types::make_shared<ChLinkDistance>();
        // Anchors 0.5 m apart, maximum distance 1 m: the constraint is open.
        limit->Initialize(body->GetBoundaryNodesXYZrot()[1], ground, false, ChVector3d(1, 0, 0), ChVector3d(1, 0.5, 0), false, 1.0, ChLinkDistance::Mode::UNILATERAL_MAXDISTANCE);
        sys.AddLink(limit);
        sys.Setup();
        expect_untouched(sys, acceleration, AssemblyAnalysis::ExitFlag::UNSUPPORTED_UNILATERAL);
        expect_untouched(sys, AssemblyAnalysis::Level::POSITION | acceleration, AssemblyAnalysis::ExitFlag::UNSUPPORTED_UNILATERAL);
    }
}

// DoAssembly obtains the acceleration-level bias by finite differences over 1e-6 time units. The roundoff of the motor
// row, relative to the hub's angular acceleration, grows as the time unit shrinks (about 1e-9 with seconds, 1e-7 with
// milliseconds, 1e-4 with microseconds). The time origin does not matter, also where the rounding of the times is not
// negligible compared with 1e-6 (their spacing is 1.2e-10 at 1e6 time units).
TEST(ChFfrf, AssemblyBiasIntervalTimeUnitAndOrigin) {
    HubDrivenBeam reference(1, 0);
    ASSERT_EQ(reference.flag, AssemblyAnalysis::ExitFlag::SUCCESS);
    const ChVector3d tip = reference.Tip()->GetPosDt2();
    for (const auto& [time_unit, origin] : std::vector<std::pair<double, double>>{{1, 0}, {1e-3, 0}, {1, 1e4}, {1e-3, 1e4}, {1, 1e6}}) {
        HubDrivenBeam beam(time_unit, origin);
        ASSERT_EQ(beam.flag, AssemblyAnalysis::ExitFlag::SUCCESS) << "time unit " << time_unit << ", origin " << origin;
        const double alpha = HubDrivenBeam::alpha0 * time_unit * time_unit;
        const ChVector3d hub = beam.Hub()->GetAngAccParent();
        const double hub_error = (hub.z() - alpha) / alpha, hub_off_axis = std::hypot(hub.x(), hub.y()) / alpha;
        const double tip_error = (beam.Tip()->GetPosDt2() / (time_unit * time_unit) - tip).Length() / tip.Length();
        std::cout << "time unit " << time_unit << " s, origin " << origin << " time units: hub angular acceleration relative error " << hub_error << " (off axis " << hub_off_axis
                  << "), tip acceleration relative difference from seconds at origin 0 " << tip_error << std::endl;
        EXPECT_LT(std::abs(hub_error), 1e-6) << "time unit " << time_unit << ", origin " << origin;
        EXPECT_LT(hub_off_axis, 1e-6) << "time unit " << time_unit << ", origin " << origin;
        EXPECT_LT(tip_error, 1e-6) << "time unit " << time_unit << ", origin " << origin;
    }
}

namespace {
// Norm of the difference between the positions, velocities, accelerations and reactions of two systems.
double StateDifference(ChSystem& a, ChSystem& b) {
    auto gather = [](ChSystem& sys) {
        ChState x(sys.GetNumCoordsPosLevel(), &sys);
        ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys);
        double time;
        sys.StateGather(x, v, time);
        const Vec acceleration = GatherAccelerations(sys), reactions = GatherReactions(sys);
        Vec all(x.size() + v.size() + acceleration.size() + reactions.size());
        all << x, v, acceleration, reactions;
        return all;
    };
    return (gather(a) - gather(b)).norm();
}

// Advance `run`, save a checkpoint and load it into `restart`, a system built in the same way and in another state; then
// advance both. The two runs must agree exactly.
void CheckRestart(ChSystem& run, ChSystem& restart, ChCheckpoint::Type type, const std::string& name) {
    const std::string file = (Temporary() / name).string();
    auto items = [](ChSystem& sys) {
        ChAssembly::Components components;
        components.items = sys.GetOtherPhysicsItems();
        return components;
    };
    auto advance = [](ChSystem& sys) {
        for (int i = 0; i < 40; ++i)
            ASSERT_TRUE(sys.DoStepDynamics(1e-3));
    };
    EXPECT_GT(StateDifference(run, restart), 0);
    advance(run);
    ASSERT_TRUE(run.SupportsCheckpoint());
    ChCheckpointASCII output(type), input(type);
    if (type == ChCheckpoint::Type::SYSTEM)
        output.Save(&run);
    else
        output.Save(run.GetChTime(), items(run));
    output.WriteFile(file);
    input.ReadFile(file);
    if (type == ChCheckpoint::Type::SYSTEM) {
        input.Load(&restart);
    } else {
        auto components = items(restart);
        double time;
        input.Load(time, components);
        restart.SetChTime(time);
    }
    EXPECT_EQ(StateDifference(run, restart), 0);
    advance(run);
    const double drift = StateDifference(run, restart);  // the change of the state since the checkpoint
    advance(restart);
    std::cout << name << ": change of state since the checkpoint " << drift << ", difference after the restart " << StateDifference(run, restart) << std::endl;
    EXPECT_GT(drift, 1e-4);
    EXPECT_EQ(StateDifference(run, restart), 0);
}
}  // namespace

// A run restarted from a checkpoint continues exactly as the original run.
TEST(ChFfrf, CheckpointRestart) {
    const ChFrame<> placement(ChVector3d(0.2, -0.1, 0.4), QuatFromAngleZ(0.4) * QuatFromAngleX(0.3));
    {
        SCOPED_TRACE("two linked, spinning bodies with xyzrot boundaries, HHT");
        FreeChain run(placement, ChVector3d(0.5, 0.2, -0.1), ChVector3d(0.3, -0.2, 2.0), {0, 1}), restart(placement, VNULL, VNULL, {0, 1});
        for (auto* sys : {&run.sys, &restart.sys})
            std::static_pointer_cast<ChTimestepperHHT>(sys->GetTimestepper())->SetAbsTolerances(1e-5);  // as for TwoBodyCantilever
        AssembleInitialState(run.sys);
        CheckRestart(run.sys, restart.sys, ChCheckpoint::Type::SYSTEM, "chain.txt");
    }
    const auto data = Block(2);
    // COMPONENT checkpoints do not hold the history of the integrator, so use one that has none.
    for (auto type : {ChCheckpoint::Type::SYSTEM, ChCheckpoint::Type::COMPONENT}) {
        SCOPED_TRACE("body with xyz boundaries, linearized implicit Euler");
        ChSystemNSC run, restart;
        for (auto* sys : {&run, &restart}) {
            Configure(*sys);
            sys->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        }
        AddBody(run, data)->Initialize(placement, ChVector3d(0.5, 0.2, -0.1), ChVector3d(0.3, -0.2, 0.4));
        AddBody(restart, data)->Initialize(ChFrame<>());
        CheckRestart(run, restart, type, type == ChCheckpoint::Type::SYSTEM ? "block_system.txt" : "block_component.txt");
    }
    {
        SCOPED_TRACE("body dropped on SMC contacts, HHT");
        ChSystemSMC run, restart;
        for (auto* sys : {&run, &restart}) {
            auto material = ContactScene(*sys);
            sys->SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
            sys->SetTimestepperType(ChTimestepper::Type::HHT);
            auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys->GetTimestepper());
            hht->SetStepControl(false);
            hht->SetMaxIters(50);
            hht->SetAbsTolerances(1e-4);
            auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
            body->AddContactNodeCloud(material, 0.01);
            sys->Add(body);
            const double height = sys == &run ? 0.084 : 1.0;  // the lower contact spheres of `run` start 1 mm in the floor
            body->Initialize(ChFrame<>(data.reference_center + ChVector3d(0, 0, height), QUNIT));
        }
        CheckRestart(run, restart, ChCheckpoint::Type::SYSTEM, "contact.txt");
        EXPECT_GT(run.GetNumContacts(), 0u);
    }
}
