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
//
// Unit tests for SCM deformable terrain:
// - a run with a single thread (regression for ChOMP::GetThreadNum returning 1
//   in builds without OpenMP, which indexed past the per-thread hit maps)
// - with the GPU backend, CPU and GPU contact forces must agree with bulldozing
//   enabled (regression for hit nodes with no pressure losing their hit level)
// - initialization from a flat triangle mesh: every grid node gets the mesh's
//   height (regressions for grid nodes on shared triangle edges left at the base
//   level by round-off, and for the mesh's lowest z added twice)
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChSystemSMC.h"

#include "chrono_vehicle/ChConfigVehicle.h"
#include "chrono_vehicle/terrain/SCMTerrain.h"

using namespace chrono;
using namespace chrono::vehicle;

// Results recorded during a run
struct ScmRunResults {
    std::vector<ChVector3d> forces;  // contact force on the body, every 50 steps
    double level_sum;                // sum of levels over all modified nodes at the end
    size_t num_nodes;                // number of modified nodes at the end
    int num_gpu_force_steps;         // steps with contact forces computed on the GPU
};

// Drop a 40 kg mesh box with horizontal and angular velocity onto SCM terrain, with bulldozing enabled.
static ScmRunResults RunScm(int num_threads, bool gpu_forces, int num_steps) {
    ChSystemSMC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    system.SetNumThreads(num_threads);

    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{-0.2, -0.2, -0.1}, {0.2, -0.2, -0.1}, {0.2, 0.2, -0.1}, {-0.2, 0.2, -0.1},
                                 {-0.2, -0.2, 0.1},  {0.2, -0.2, 0.1},  {0.2, 0.2, 0.1},  {-0.2, 0.2, 0.1}};
    mesh->GetIndicesVertices() = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};

    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(40);
    body->SetInertiaXX(ChVector3d(0.6, 0.6, 1.0));
    body->SetPos(ChVector3d(0, 0, 0.11));
    body->SetPosDt(ChVector3d(0.6, 0.1, 0));
    body->SetAngVelParent(ChVector3d(0, 0, 0.5));
    body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, 0));
    body->EnableCollision(true);
    system.AddBody(body);

    SCMTerrain terrain(&system, false);
    terrain.SetSoilParameters(0.2e6, 0, 1.1, 0, 30, 0.01, 4e7, 3e4);
    terrain.EnableBulldozing(true);
    terrain.SetBulldozingParameters(55, 1, 5, 10);
    terrain.AddActiveDomain(body, VNULL, ChVector3d(0.7, 0.7, 0.5));

    // Ray casting always on the CPU; contact forces on the GPU only if requested (GPU mode has no minimum hit count)
    terrain.SetRayCastBackend(SCMTerrain::Backend::CPU);
    terrain.SetContactForceBackend(gpu_forces ? SCMTerrain::Backend::GPU : SCMTerrain::Backend::CPU);

    terrain.Initialize(3, 3, 0.02);

    ScmRunResults res;
    for (int i = 1; i <= num_steps; i++) {
        system.DoStepDynamics(1e-3);
        if (i % 50 == 0) {
            ChVector3d frc, trq;
            terrain.GetContactForceBody(body, frc, trq);
            res.forces.push_back(frc);
        }
    }

    auto nodes = terrain.GetModifiedNodes(true);
    res.num_nodes = nodes.size();
    res.level_sum = 0;
    for (const auto& n : nodes)
        res.level_sum += n.second;
    res.num_gpu_force_steps = terrain.GetNumContactForceGpuSteps();

    return res;
}

// A single-threaded run must not crash and must produce a support force.
TEST(SCMTerrain, single_thread) {
    auto res = RunScm(1, false, 200);
    ASSERT_FALSE(res.forces.empty());
    EXPECT_GT(res.forces.back().z(), 0.0);
    EXPECT_GT(res.num_nodes, 0u);
}

// CPU and GPU contact forces must agree with bulldozing enabled. Bulldozing caps the raise of
// displaced material at the hit level of each node, so a hit node with no pressure must still record
// its hit level; otherwise the terrain shapes, and then the forces, diverge.
TEST(SCMTerrain, gpu_forces_match_cpu) {
    if (!SCMTerrain::IsGpuAvailable())
        GTEST_SKIP() << "No usable GPU";

    const int num_steps = 1000;
    auto cpu = RunScm(1, false, num_steps);
    auto gpu = RunScm(1, true, num_steps);
    ASSERT_GT(gpu.num_gpu_force_steps, 0);

    ASSERT_EQ(cpu.forces.size(), gpu.forces.size());
    for (size_t k = 0; k < cpu.forces.size(); k++) {
        double tol = 1e-6 * std::max(1.0, cpu.forces[k].Length());
        EXPECT_NEAR(cpu.forces[k].x(), gpu.forces[k].x(), tol) << "step " << 50 * (k + 1);
        EXPECT_NEAR(cpu.forces[k].y(), gpu.forces[k].y(), tol) << "step " << 50 * (k + 1);
        EXPECT_NEAR(cpu.forces[k].z(), gpu.forces[k].z(), tol) << "step " << 50 * (k + 1);
    }

    EXPECT_EQ(cpu.num_nodes, gpu.num_nodes);
    EXPECT_NEAR(cpu.level_sum, gpu.level_sum, 1e-6 * std::max(1.0, std::abs(cpu.level_sum)));
}

// Lowest and highest initial height over all grid nodes of an SCM patch initialized from a flat mesh at height z, made
// of two triangles per square of the given spacing over [x0, x1] x [y0, y1], with grid spacing delta. The grid follows
// SCMLoader::Initialize: it spans the mesh's x and y ranges less delta on each side, centered on the mesh, with the
// spacing adjusted to divide the x range evenly. GetInitHeight returns the height of the grid node nearest to a point
// (clamped to the grid); probing at half the grid spacing, one probe beyond each edge, reaches every node even if the
// spacing computed here differs from SCM's by round-off.
static std::pair<double, double> FlatMeshHeightRange(double z, double x0, double x1, double y0, double y1, double spacing, double delta) {
    ChSystemSMC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);  // SCMTerrain requires a collision system
    ChTriangleMeshConnected mesh;
    int nx = static_cast<int>(std::lround((x1 - x0) / spacing));
    int ny = static_cast<int>(std::lround((y1 - y0) / spacing));
    auto vertex = [&](int i, int j) { return ChVector3d(x0 + i * spacing, y0 + j * spacing, z); };
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < ny; j++) {
            mesh.AddTriangle(vertex(i, j), vertex(i + 1, j), vertex(i + 1, j + 1));
            mesh.AddTriangle(vertex(i, j), vertex(i + 1, j + 1), vertex(i, j + 1));
        }
    }

    ChVector3d center((x0 + x1) / 2, (y0 + y1) / 2, 0);
    SCMTerrain terrain(&system, false);
    terrain.SetReferenceFrame(ChCoordsys<>(center, QUNIT));  // SCM centers the mesh in x and y in its reference frame
    terrain.Initialize(mesh, delta);

    double size_x = (x1 - x0) - 2 * delta, size_y = (y1 - y0) - 2 * delta;
    int half_x = static_cast<int>(std::ceil(size_x / 2 / delta));
    int half_y = static_cast<int>(std::ceil(size_y / 2 / delta));
    double grid = size_x / (2.0 * half_x);
    double lo = 1e30, hi = -1e30;
    for (int i = -2 * half_x - 1; i <= 2 * half_x + 1; i++) {
        for (int j = -2 * half_y - 1; j <= 2 * half_y + 1; j++) {
            double height = terrain.GetInitHeight(center + ChVector3d(i * grid / 2, j * grid / 2, z + 1));
            lo = std::min(lo, height);
            hi = std::max(hi, height);
        }
    }
    return {lo, hi};
}

// A 40 m x 6 m mesh with 0.1 m squares and a 0.04 m grid: two of its 148,851 grid nodes lie on shared triangle edges and
// failed the inside test of both triangles by round-off, keeping the base level (1000 m below the mesh), with MSVC on
// Windows and with GCC on Linux.
TEST(SCMTerrain, mesh_edge_nodes) {
    auto range = FlatMeshHeightRange(0, -8, 32, -3, 3, 0.1, 0.04);
    EXPECT_NEAR(range.first, 0.0, 1e-9);
    EXPECT_NEAR(range.second, 0.0, 1e-9);
}

// A flat mesh at z = 2 m must give the terrain height 2 m (the mesh's lowest z was once added twice, giving 4 m).
TEST(SCMTerrain, mesh_height_offset) {
    auto range = FlatMeshHeightRange(2, 0, 4, 0, 2, 0.5, 0.1);
    EXPECT_NEAR(range.first, 2.0, 1e-9);
    EXPECT_NEAR(range.second, 2.0, 1e-9);
}
