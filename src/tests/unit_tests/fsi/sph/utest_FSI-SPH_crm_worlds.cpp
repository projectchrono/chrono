// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================

// Compare overlapping CRM worlds with independent solves. Use --benchmark for tire timings.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono_fsi/sph/ChFsiCrmBatch.h"
#ifdef CHRONO_FEA
    #include "chrono/fea/ChBuilderBeam.h"
    #include "chrono/fea/ChElementShellANCF_3423.h"
    #include "chrono/solver/ChIterativeSolverLS.h"
using namespace chrono::fea;
#endif

using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;

namespace {

constexpr double spacing = 0.02;
constexpr double dt = 2e-5;

enum Kind { Rigid, Cable, Shell };

struct Case {
    Kind kind;
    double x;
    ChAABB box;
};

std::shared_ptr<ChFsiCrmBatch::Terrain> Bed(bool periodic) {
    auto bed = chrono_types::make_shared<ChFsiCrmBatch::Terrain>();
    bed->properties = chrono_types::make_shared<DepthPressurePropertiesCallback>(0.0, ChVector3d(0, 0, 0.03));
    for (int i = -14; i <= 14; ++i)
        for (int j = 0; j < (periodic ? 32 : 21); ++j)
            for (int k = 0; k < 9; ++k)
                (k < 6 ? bed->soil : bed->walls).push_back(spacing * ChVector3d(i, j - (periodic ? 15.5 : 10.0), -k - 0.5));
    return bed;
}

void Configure(ChFsiFluidSystemSPH& sph, bool periodic) {
    sph.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sph.SetCrmSPH(ChFsiFluidSystemSPH::SoilProperties());
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = spacing;
    params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    params.artificial_viscosity = 0.5;
    sph.SetSPHParameters(params);
    if (periodic)
        sph.SetComputationalDomain(ChAABB(ChVector3d(-0.4, -0.32, -0.24), ChVector3d(0.4, 0.32, 0.4)), BC_Y_PERIODIC);
    else
        sph.SetComputationalDomain(ChAABB(ChVector3d(-0.4, -0.3, -0.24), ChVector3d(0.4, 0.3, 0.4)));
}

auto MakeProbe(ChSystem& system, double x) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetFixed(true);
    body->SetPos(ChVector3d(x, 0.30, 0.02));
    system.AddBody(body);
    auto geometry = chrono_types::make_shared<utils::ChBodyGeometry>();
    geometry->coll_boxes.emplace_back(VNULL, QUNIT, ChVector3d(2 * spacing, spacing, spacing));
    return std::make_pair(body, geometry);
}

struct State {
    size_t extended = 0;
    std::vector<ChVector3d> pos, vel, diag, off;
    std::vector<ChVector3d> node_pos, node_vel, force, torque;
};

State ReadSoil(ChFsiFluidSystemSPH& sph) {
    State state;
    state.extended = sph.GetNumExtendedMarkers();
    state.pos = sph.GetParticlePositions(MarkerGroup::FLUID);
    state.vel = sph.GetParticleVelocities(MarkerGroup::FLUID);
    state.diag = sph.GetParticleStressDiagonal(MarkerGroup::FLUID);
    state.off = sph.GetParticleStressOffDiagonal(MarkerGroup::FLUID);
    if (state.vel.size() != state.pos.size() || state.diag.size() != state.pos.size() || state.off.size() != state.pos.size())
        throw std::runtime_error("Inconsistent soil fields");
    return state;
}

#ifdef CHRONO_FEA
const ChVector3d impact(0, 0, -0.25);

void Tire(ChMesh& mesh, double x) {
    constexpr int sectors = 16;
    constexpr int width = 4;
    auto material = chrono_types::make_shared<ChMaterialShellANCF>(2000, 1e7, 0.3);
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
    for (int i = 0; i < sectors; ++i) {
        double phi = CH_2PI * i / sectors;
        ChVector3d radial(std::cos(phi), 0, std::sin(phi));
        for (int j = 0; j <= width; ++j) {
            double theta = CH_PI * j / width - CH_PI_2;
            auto normal = std::cos(theta) * radial + ChVector3d(0, std::sin(theta), 0);
            auto pos = ChVector3d(x, 0, 0.161) + 0.10 * radial + 0.04 * normal;
            auto node = chrono_types::make_shared<ChNodeFEAxyzD>(pos, normal);
            if (j == 0 || j == width)
                node->SetFixed(true);
            else
                node->SetPosDt(impact);
            mesh.AddNode(node);
            nodes.push_back(node);
        }
    }
    for (int i = 0; i < sectors; ++i) {
        for (int j = 0; j < width; ++j) {
            int a = ((i + 1) % sectors) * (width + 1) + j;
            int b = i * (width + 1) + j;
            auto shell = chrono_types::make_shared<ChElementShellANCF_3423>();
            shell->SetNodes(nodes[a], nodes[b], nodes[b + 1], nodes[a + 1]);
            double dx = 0.5 * ((nodes[a]->GetPos() - nodes[b]->GetPos()).Length() + (nodes[a + 1]->GetPos() - nodes[b + 1]->GetPos()).Length());
            shell->SetDimensions(dx, (nodes[b + 1]->GetPos() - nodes[b]->GetPos()).Length());
            shell->AddLayer(0.006, 0, material);
            mesh.AddElement(shell);
        }
    }
}

std::shared_ptr<ChMesh> MakeMesh(ChSystem& system, const Case& c) {
    auto solver = chrono_types::make_shared<ChSolverMINRES>();
    solver->SetMaxIterations(2000);
    solver->SetTolerance(1e-12);
    solver->EnableDiagonalPreconditioner(true);
    system.SetSolver(solver);
    auto mesh = chrono_types::make_shared<ChMesh>();
    if (c.kind == Cable) {
        auto section = chrono_types::make_shared<ChBeamSectionCableANCF>();
        section->SetDiameter(0.04);
        section->SetDensity(2000);
        section->SetYoungModulus(1e7);
        ChBuilderCableANCF builder;
        builder.BuildBeam(mesh, section, 4, ChVector3d(c.x, 0, 0.172), ChVector3d(c.x, 0, 0.012));
        for (auto& node : builder.GetLastBeamNodes())
            node->SetPosDt(impact);
    } else {
        Tire(*mesh, c.x);
    }
    system.Add(mesh);
    return mesh;
}

template <class Surface>
void ReadNodes(State& state, const Surface& surface) {
    for (const auto& [i, node] : surface.ind2ptr_map) {
        state.node_pos.push_back(node->GetPos());
        state.node_vel.push_back(node->GetPosDt());
        state.force.push_back(node->GetAccumulatedForce(surface.fsi_accumulators.at(i)));
    }
}

#endif

State Standalone(const ChFsiCrmBatch::Terrain& bed, const Case& c, int steps, bool periodic) {
    ChSystemSMC system;
    system.SetNumThreads(1);
    ChFsiFluidSystemSPH sph;
    ChFsiSystemSPH fsi(&system, &sph);
    fsi.SetVerbose(false);
    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);
    fsi.SetCouplingScheme(ChFsiSystem::CouplingScheme::SEQUENTIAL);
    Configure(sph, periodic);
    fsi.SetGravitationalAcceleration(sph.GetGravitationalAcceleration());
    for (const auto& p : bed.soil)
        sph.AddSPHParticle(p, bed.properties);
    sph.AddBCEBoundary(bed.walls, ChFramed());
    if (c.kind == Rigid) {
        auto [body, geometry] = MakeProbe(system, c.x);
        fsi.AddRigidBody(body, geometry, false);
        if (!c.box.IsInverted())
            fsi.SetActiveDomainBody(0, c.box);
    }
#ifdef CHRONO_FEA
    auto cable = c.kind == Cable ? fsi.AddFeaMesh1D(MakeMesh(system, c), false) : nullptr;
    auto shell = c.kind == Shell ? fsi.AddFeaMesh2D(MakeMesh(system, c), false) : nullptr;
    if (cable)
        fsi.SetActiveDomainMesh1D(0, c.box);
    if (shell)
        fsi.SetActiveDomainMesh2D(0, c.box);
#endif
    fsi.Initialize();
    for (int i = 0; i < steps; ++i)
        fsi.DoStepDynamics(dt);
    auto state = ReadSoil(sph);
    if (c.kind == Rigid) {
        state.force.push_back(fsi.GetFsiBodyForce(0));
        state.torque.push_back(fsi.GetFsiBodyTorque(0));
    }
#ifdef CHRONO_FEA
    if (cable)
        ReadNodes(state, *cable);
    if (shell)
        ReadNodes(state, *shell);
#endif
    if (state.pos.size() != bed.soil.size())
        throw std::runtime_error("Incorrect reference size");
    if (std::none_of(state.force.begin(), state.force.end(), [](const ChVector3d& f) { return f.Length() > 1e-6; }))
        throw std::runtime_error("Missing CRM reaction");
    return state;
}

double Compare(const std::vector<ChVector3d>& actual, size_t start, const std::vector<ChVector3d>& expected, double atol, const char* field) {
    double max_error = 0;
    for (size_t i = 0; i < expected.size(); ++i) {
        double error = (actual.at(start + i) - expected[i]).Length();
        if (!std::isfinite(error) || error > atol + 1e-4 * expected[i].Length())
            throw std::runtime_error(std::string(field) + " mismatch at " + std::to_string(i) + ", error " + std::to_string(error));
        max_error = std::max(max_error, error);
    }
    return max_error;
}

void CheckBatch(const std::vector<Case>& cases, const std::vector<State>& refs, std::shared_ptr<ChFsiCrmBatch::Terrain> bed, unsigned int count, int warmup, int steps) {
    const bool benchmark = warmup > 0;
    ChFsiCrmBatch batch(count, ChContactMethod::SMC);
    auto& sph = batch.GetFluidSystemSPH();
    Configure(sph, !benchmark);
    batch.SetTerrain(bed);
    size_t extended = 0;
    for (unsigned int i = count; i > 0; --i) {
        auto& world = batch.GetWorld(i - 1);
        auto k = (i - 1) % cases.size();
        const auto& c = cases[k];
        if (c.kind == Rigid) {
            auto [body, geometry] = MakeProbe(world.GetSystem(), c.x);
            world.AddRigidBody(body, geometry);
            world.SetActiveDomainBody(0, c.box);
        }
#ifdef CHRONO_FEA
        if (c.kind == Cable)
            world.AddFeaMesh1D(MakeMesh(world.GetSystem(), c), c.box);
        if (c.kind == Shell)
            world.AddFeaMesh2D(MakeMesh(world.GetSystem(), c), c.box);
#endif
        extended += refs[k].extended;
    }
    batch.Initialize(dt);
    for (int i = 0; i < warmup; ++i)
        batch.DoStepDynamics();
    batch.SynchronizeDevice();
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i)
        batch.DoStepDynamics();
    batch.SynchronizeDevice();
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / steps;
    auto soil = ReadSoil(sph);
    if (soil.extended != extended || soil.pos.size() != count * bed->soil.size())
        throw std::runtime_error("Incorrect batched marker count");
    double pos = 0, vel = 0, force = 0, stress = 0;
    for (unsigned int w = 0; w < count; ++w) {
        auto& world = batch.GetWorld(w);
        auto k = w % cases.size();
        const auto& ref = refs[k];
        State nodes;
        if (cases[k].kind == Rigid) {
            nodes.force.push_back(world.GetForce(0));
            Compare({world.GetTorque(0)}, 0, ref.torque, 1e-6, "torque");
        }
#ifdef CHRONO_FEA
        if (cases[k].kind == Cable)
            ReadNodes(nodes, world.GetFeaMesh1D(0));
        if (cases[k].kind == Shell)
            ReadNodes(nodes, world.GetFeaMesh2D(0));
#endif
        if (nodes.force.size() != ref.force.size() || world.GetSoilRange() != std::make_pair(w * bed->soil.size(), (w + 1) * bed->soil.size()))
            throw std::runtime_error("Incorrect world range");
        auto offset = world.GetSoilRange().first;
        pos = std::max({pos, Compare(soil.pos, offset, ref.pos, 1e-7, "soil position"), Compare(nodes.node_pos, 0, ref.node_pos, 1e-7, "node position")});
        vel = std::max({vel, Compare(soil.vel, offset, ref.vel, 1e-6, "soil velocity"), Compare(nodes.node_vel, 0, ref.node_vel, 1e-6, "node velocity")});
        force = std::max(force, Compare(nodes.force, 0, ref.force, 1e-5, "force"));
        stress = std::max({stress, Compare(soil.diag, offset, ref.diag, 1e-4, "normal stress"), Compare(soil.off, offset, ref.off, 1e-4, "shear stress")});
    }
    if (benchmark)
        std::cout << count << "," << ms << "," << 1000 * count / ms << "," << sph.GetEstimatedDeviceBytes() << "," << sph.GetNumFleaMeshMarkers() << "," << pos << "," << vel << ","
                  << force << "," << stress << std::endl;
}

void Run(bool benchmark) {
    const ChAABB box(ChVector3d(-0.08, -0.08, -0.11), ChVector3d(0.08, 0.08, 0.11));
    std::vector<Case> cases = {{Rigid, -0.07, box}, {Rigid, 0.07, ChAABB()}};
#ifdef CHRONO_FEA
    cases.push_back({Cable, -0.07, box});
    cases.push_back({Shell, 0.07, box});
    if (benchmark)
        cases = {{Shell, -0.07, box}, {Shell, 0.07, box}};
#else
    if (benchmark)
        throw std::runtime_error("Tire benchmark requires FEA");
#endif
    const int warmup = benchmark ? 20 : 0;
    const int steps = benchmark ? 100 : 5;
    auto bed = Bed(!benchmark);
    std::vector<State> refs;
    for (const auto& c : cases)
        refs.push_back(Standalone(*bed, c, warmup + steps, !benchmark));

    if (!benchmark) {
        CheckBatch(cases, refs, bed, cases.size(), warmup, steps);
        return;
    }
    std::cout << "worlds,ms_per_step,world_steps_per_s,buffer_bytes,mesh_markers,pos_m,vel_m_s,force_N,stress_Pa" << std::endl;
    for (unsigned int count : {1u, 2u, 8u, 32u})
        for (int trial = 0; trial < 3; ++trial)
            CheckBatch(cases, refs, bed, count, warmup, steps);
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        Run(argc == 2 && std::string(argv[1]) == "--benchmark");
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
