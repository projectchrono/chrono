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
// Check the section forces and torques of the beam elements inside a reduced
// modal assembly against those of the full finite element model. A beam of Euler
// or tapered Timoshenko elements is clamped to a base and loaded at its free end,
// at rest and while the base rotates. The deformation of the reduced beam is
// linear in its floating frame: elements that measure it along their own axes,
// which turn with the bending beam, find an axial strain that is not there.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/timestepper/ChStaticAnalysis.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono_modal/ChCmsAssembly.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

enum class BeamType { EULER, TIMOSHENKO, TIMOSHENKO_FPM };

const std::vector<std::pair<std::string, BeamType>> beam_types = {{"Euler", BeamType::EULER},
                                                                  {"tapered Timoshenko", BeamType::TIMOSHENKO},
                                                                  {"tapered Timoshenko FPM", BeamType::TIMOSHENKO_FPM}};
const std::vector<std::pair<std::string, ChCmsAssembly::ReductionType>> reduction_types = {{"Craig-Bampton", ChCmsAssembly::ReductionType::CRAIG_BAMPTON},
                                                                                           {"Herting", ChCmsAssembly::ReductionType::HERTING}};

// A beam of unit length and unit bending stiffness, with a square section whose side is 1/20 of the length. Its mass is so
// small that the loads in a rotating beam are those of the beam at rest.
const double beam_length = 1;
const int num_beam_elements = 20;
const double EI = 1;
const double EA = 12 * 20 * 20;
const double GA = 1500;
const double GJ = 0.65;
const double mass_per_length = 1e-6;
const double inertia_per_length = mass_per_length * EI / EA;

// Angular velocity of the base when it rotates
const double omega = 10;

// Initial position of the model
const ChFrame<> default_placement(ChVector3d(3, -2, 1), QuatFromAngleZ(0.7) * QuatFromAngleY(-0.4) * QuatFromAngleX(1.1));

// A beam clamped to a base, with its two end nodes as boundary nodes of a modal assembly. A motor turns the base about an
// oblique axis.
struct Cantilever {
    ChSystemSMC sys;
    std::shared_ptr<ChBody> base;
    std::shared_ptr<ChCmsAssembly> assembly;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;  // from the base to the free end
    std::vector<std::shared_ptr<ChElementBeam>> elements;
    ChVector3d axis;  // axis of rotation of the base

    explicit Cantilever(BeamType type, const ChFrame<>& placement = default_placement) {
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        base = chrono_types::make_shared<ChBody>();
        base->SetPos(placement.GetPos());
        base->SetRot(placement.GetRot());
        sys.AddBody(base);
        const ChFrame<> motor_frame(placement.GetPos(), placement.GetRot() * QuatFromAngleX(0.3) * QuatFromAngleY(0.2));
        axis = motor_frame.GetRotMat().GetAxisZ();
        auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        motor->Initialize(base, ground, motor_frame);
        motor->SetAngleFunction(chrono_types::make_shared<ChFunctionRamp>(0, omega));
        sys.AddLink(motor);

        assembly = chrono_types::make_shared<ChCmsAssembly>();
        sys.Add(assembly);
        auto mesh_boundary = chrono_types::make_shared<ChMesh>();
        auto mesh_internal = chrono_types::make_shared<ChMesh>();
        assembly->AddMesh(mesh_boundary);
        assembly->AddInternalMesh(mesh_internal);
        auto root = chrono_types::make_shared<ChNodeFEAxyzrot>(placement);
        auto tip = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(placement.TransformPointLocalToParent(ChVector3d(beam_length, 0, 0)), placement.GetRot()));
        for (const auto& node : {root, tip}) {
            node->SetMass(0);
            node->GetInertia().setZero();
            mesh_boundary->AddNode(node);
        }

        auto build = [&](auto&& builder, auto section) {
            builder.BuildBeam(mesh_internal, section, num_beam_elements, root, tip, placement.GetRotMat().GetAxisY());
            nodes = builder.GetLastBeamNodes();
            elements.assign(builder.GetLastBeamElements().begin(), builder.GetLastBeamElements().end());
        };
        switch (type) {
            case BeamType::EULER: {
                auto section = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>();
                section->SetAxialRigidity(EA);
                section->SetTorsionRigidityX(GJ);
                section->SetBendingRigidityY(EI);
                section->SetBendingRigidityZ(EI);
                section->SetMassPerUnitLength(mass_per_length);
                section->SetInertiaJxxPerUnitLength(2 * inertia_per_length);
                section->SetRayleighDamping(0, 0);
                build(ChBuilderBeamEuler(), section);
                break;
            }
            case BeamType::TIMOSHENKO: {
                auto section = chrono_types::make_shared<ChBeamSectionTimoshenkoAdvancedGeneric>();
                section->SetAxialRigidity(EA);
                section->SetTorsionRigidityX(GJ);
                section->SetBendingRigidityY(EI);
                section->SetBendingRigidityZ(EI);
                section->SetShearRigidityY(GA);
                section->SetShearRigidityZ(GA);
                section->SetMassPerUnitLength(mass_per_length);
                section->SetInertiasPerUnitLength(inertia_per_length, inertia_per_length, 0, 0, 0);
                section->SetRayleighDamping({0, 0, 0, 0, 0});
                auto tapered_section = chrono_types::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGeneric>();
                tapered_section->SetSectionA(section);
                tapered_section->SetSectionB(section);
                build(ChBuilderBeamTaperedTimoshenko(), tapered_section);
                break;
            }
            case BeamType::TIMOSHENKO_FPM: {
                ChMatrix66d stiffness;
                stiffness.setZero();
                stiffness.diagonal() << EA, GA, GA, GJ, EI, EI;
                stiffness(3, 4) = stiffness(4, 3) = 0.1 * EI;  // bending and torsion are coupled
                auto section = chrono_types::make_shared<ChBeamSectionTimoshenkoAdvancedGenericFPM>();
                section->SetStiffnessMatrixFPM(stiffness);
                section->SetMassMatrixFPM(mass_per_length, inertia_per_length, inertia_per_length, 0, 0, 0);
                section->SetRayleighDamping({0, 0, 0, 0, 0});
                auto tapered_section = chrono_types::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM>();
                tapered_section->SetSectionA(section);
                tapered_section->SetSectionB(section);
                build(ChBuilderBeamTaperedTimoshenkoFPM(), tapered_section);
                break;
            }
        }
        auto clamp = chrono_types::make_shared<ChLinkMateFix>();
        clamp->Initialize(root, base);
        sys.AddLink(clamp);
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL);
    }

    void Reduce(ChCmsAssembly::ReductionType type) {
        assembly->SetReductionType(type);
        assembly->SetInternalNodesUpdate(true);
        // The first elastic frequency of the free beam is about 3600
        auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
        ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_analysis(12, 36, true, false, eigen_solver);
        assembly->DoModalReduction(modal_analysis);
    }

    // Load at the free end, with the force along the axes of the base and the torque along those of the end node.
    void SetLoad(const ChVector3d& force, const ChVector3d& torque) {
        nodes.back()->SetForce(base->TransformDirectionLocalToParent(force));
        nodes.back()->SetTorque(torque);
    }

    void SolveStatics() {
        ChStaticNonLinearAnalysis analysis;
        analysis.SetMaxIterations(50);
        analysis.SetCorrectionTolerance(1e-12, 1e-12);
        sys.DoStaticAnalysis(analysis);
    }

    // Let the beam turn with the base by 1 rad, from the equilibrium at rest. The force turns with the base.
    void Rotate(const ChVector3d& force) {
        const double step_size = 1e-3;
        sys.SetTimestepperType(ChTimestepper::Type::HHT);
        auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
        hht->SetStepControl(false);
        hht->SetMaxIters(20);
        const ChQuaternion<> initial_rotation = base->GetRot();
        base->SetAngVelParent(omega * axis);
        for (const auto& node : nodes) {
            node->SetPosDt((omega * axis).Cross(node->GetPos() - base->GetPos()));
            node->SetAngVelParent(omega * axis);
        }
        for (int i = 1; i <= 100; i++) {
            nodes.back()->SetForce((QuatFromAngleAxis(omega * i * step_size, axis) * initial_rotation).Rotate(force));
            sys.DoStepDynamics(step_size);
        }
    }
};

struct Difference {
    double axial_force;
    double shear_force;
    double torque;
};

// Largest differences between the section loads of two beams, at both ends and at the middle of all elements.
Difference Compare(const Cantilever& beam, const Cantilever& reference) {
    Difference difference = {0, 0, 0};
    for (size_t i = 0; i < beam.elements.size(); i++) {
        for (double eta : {-1., 0., 1.}) {
            ChVector3d force, torque, reference_force, reference_torque;
            beam.elements[i]->EvaluateSectionForceTorque(eta, force, torque);
            reference.elements[i]->EvaluateSectionForceTorque(eta, reference_force, reference_torque);
            const ChVector3d df = force - reference_force;
            difference.axial_force = std::max(difference.axial_force, std::abs(df.x()));
            difference.shear_force = std::max(difference.shear_force, std::hypot(df.y(), df.z()));
            difference.torque = std::max(difference.torque, (torque - reference_torque).Length());
        }
    }
    return difference;
}

void CheckSectionLoads(const std::string& name, const Cantilever& beam, const Cantilever& reference, double force, double tolerance) {
    const auto difference = Compare(beam, reference);
    std::cout << name << ": largest differences from the full model, relative to the load: axial force " << difference.axial_force / force << ", shear force "
              << difference.shear_force / force << ", torque " << difference.torque / (force * beam_length) << std::endl;
    EXPECT_LT(difference.axial_force, tolerance * force) << name;
    EXPECT_LT(difference.shear_force, tolerance * force) << name;
    EXPECT_LT(difference.torque, tolerance * force * beam_length) << name;
}

// A transverse load that gives the free end a slope of 0.01. The section loads of the linear beam, along the current axes
// of the elements, are those of the nonlinear one up to terms of third order in the slope. The nodal forces of the last
// element balance the load.
TEST(ChCmsAssembly, section_forces_transverse_load) {
    const double load = 0.02;
    for (const auto& beam_type : beam_types) {
        Cantilever full(beam_type.second);
        full.SetLoad(ChVector3d(0, 0, load), VNULL);
        full.SolveStatics();
        for (const auto& reduction_type : reduction_types) {
            Cantilever reduced(beam_type.second);
            reduced.Reduce(reduction_type.second);
            reduced.SetLoad(ChVector3d(0, 0, load), VNULL);
            reduced.SolveStatics();
            CheckSectionLoads(beam_type.first + ", " + reduction_type.first, reduced, full, load, 1e-4);

            ChVectorDynamic<> nodal_forces(12);
            reduced.elements.back()->ComputeInternalForces(nodal_forces);
            const ChVector3d tip_force(nodal_forces.segment(6, 3));
            EXPECT_LT((tip_force + reduced.nodes.back()->GetForce()).Length(), 1e-4 * load) << beam_type.first << ", " << reduction_type.first;
        }
    }
}

// Forces and torques along all axes. The reduced beam leaves out the effect of its deflection on the moment arms of the
// loads, so its torques have an error proportional to the deflection.
TEST(ChCmsAssembly, section_forces_general_load) {
    const ChVector3d force(0.012, 0.01, -0.012);
    const ChVector3d torque(0.005, 0.004, -0.003);
    for (const auto& beam_type : beam_types) {
        Cantilever full(beam_type.second);
        full.SetLoad(force, torque);
        full.SolveStatics();
        for (const auto& reduction_type : reduction_types) {
            Cantilever reduced(beam_type.second);
            reduced.Reduce(reduction_type.second);
            reduced.SetLoad(force, torque);
            reduced.SolveStatics();
            CheckSectionLoads(beam_type.first + ", " + reduction_type.first, reduced, full, force.Length(), 2e-3);
        }
    }
}

// A beam that turns with its base has the section loads of the beam at rest.
TEST(ChCmsAssembly, section_forces_rotating_beam) {
    const ChVector3d force(0, 0, 0.02);
    for (const auto& beam_type : beam_types) {
        Cantilever at_rest(beam_type.second);
        at_rest.SetLoad(force, VNULL);
        at_rest.SolveStatics();
        for (const auto& reduction_type : reduction_types) {
            Cantilever reduced(beam_type.second);
            reduced.Reduce(reduction_type.second);
            reduced.SetLoad(force, VNULL);
            reduced.SolveStatics();
            reduced.Rotate(force);
            CheckSectionLoads(beam_type.first + ", " + reduction_type.first, reduced, at_rest, force.Length(), 5e-3);
        }
    }
}

// A beam reduced after its full model has moved, and a reduced model loaded into a beam in another position.
TEST(ChCmsAssembly, section_forces_other_configurations) {
    const ChVector3d force(0, 0, 0.02);
    for (const auto& beam_type : beam_types) {
        Cantilever full(beam_type.second);
        full.SetLoad(force, VNULL);
        full.SolveStatics();

        Cantilever moved(beam_type.second);
        moved.Rotate(VNULL);
        moved.SolveStatics();
        moved.Reduce(ChCmsAssembly::ReductionType::CRAIG_BAMPTON);
        moved.SetLoad(force, VNULL);
        moved.SolveStatics();
        CheckSectionLoads(beam_type.first + ", reduced after a motion", moved, full, force.Length(), 1e-4);

        Cantilever saved(beam_type.second);
        saved.Reduce(ChCmsAssembly::ReductionType::CRAIG_BAMPTON);
        std::stringstream stream;
        {
            ChArchiveOutJSON archive_out(stream);
            saved.assembly->SaveReducedModel(archive_out);
        }
        Cantilever loaded(beam_type.second, ChFrame<>(ChVector3d(1, 2, 3), QuatFromAngleX(0.5)) * default_placement);
        ChArchiveInJSON archive_in(stream);
        loaded.assembly->LoadReducedModel(archive_in);
        loaded.sys.Setup();
        loaded.sys.Update(UpdateFlags::UPDATE_ALL);
        loaded.SetLoad(force, VNULL);
        loaded.SolveStatics();
        CheckSectionLoads(beam_type.first + ", loaded in another position", loaded, full, force.Length(), 1e-4);
    }
}

// Elements removed from a reduced assembly follow their nodes again: a rigid rotation does not load them.
TEST(ChCmsAssembly, section_forces_after_clear) {
    for (const auto& beam_type : beam_types) {
        Cantilever beam(beam_type.second);
        beam.Reduce(ChCmsAssembly::ReductionType::CRAIG_BAMPTON);
        beam.assembly->UpdateInternalState(UpdateFlags::UPDATE_ALL);
        beam.assembly->Clear();
        const ChFrame<> rotation(VNULL, QuatFromAngleZ(CH_PI_2) * QuatFromAngleX(CH_PI_4));
        for (const auto& node : beam.nodes)
            node->SetCoordsys((rotation * node->Frame()).GetCoordsys());
        for (const auto& element : beam.elements) {
            element->Update();
            ChVector3d force, torque;
            element->EvaluateSectionForceTorque(0, force, torque);
            EXPECT_LT(force.Length(), 1e-9 * EA) << beam_type.first;
            EXPECT_LT(torque.Length(), 1e-9 * EA * beam_length) << beam_type.first;
        }
    }
}
