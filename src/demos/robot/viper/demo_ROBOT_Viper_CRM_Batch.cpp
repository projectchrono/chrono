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
//
// Headless VIPER rovers on independent, laterally periodic CRM beds.
// Use benchmark_crm_batch.py for timing and per-world trajectory comparisons.
//
// =============================================================================

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <climits>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "chrono/utils/ChBodyGeometry.h"
#include "chrono_fsi/sph/ChFsiCrmBatch.h"
#include "chrono_models/robot/viper/Viper.h"

using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;
using namespace chrono::viper;

namespace {

constexpr double spacing = 0.04;
constexpr int nx = 100;
constexpr int ny = 64;
constexpr int nz = 6;
constexpr double radius = 0.208;
constexpr double width = 0.256;
constexpr double step = 5e-4;
const ChVector3d gravity(0, 0, -9.81);

struct RoverWorld {
    RoverWorld(ChFsiCrmBatch::World& world, unsigned int id, const std::shared_ptr<utils::ChBodyGeometry>& geometry)
        : rover(&world.GetSystem(), ViperWheelType::CylWheel), speed(1.0 + 0.05 * (id % 32)) {
        rover.SetDriver(chrono_types::make_shared<ViperSpeedDriver>(0.2, speed));
        rover.SetChassisVisualization(false);
        rover.SetWheelVisualization(false);
        rover.SetSuspensionVisualization(false);
        for (auto& wheel : rover.GetWheels())
            wheel->EnableCollision(false);
        rover.Initialize(ChFramed(ChVector3d(0, 0, radius + spacing / 2), QUNIT));
        auto wheels = rover.GetWheels();
        for (size_t i = 0; i < wheels.size(); ++i)
            wheel_ids[i] = world.AddRigidBody(wheels[i]->GetBody(), geometry);
        world.SetBeforeStep([this] { rover.Update(); });
    }

    Viper rover;
    double speed;
    double load = 0;
    double peak_load = 0;
    std::array<size_t, 4> wheel_ids;
};

ChVector3d GridPoint(int ix, int iy, int iz) {
    // Half-open periodic Y interval with exactly one spacing across the seam.
    return spacing * ChVector3d(ix + 0.5 - nx / 2, iy + 0.5 - ny / 2, -iz - 0.5);
}

void AddBed(ChFsiCrmBatch& batch) {
    auto& sph = batch.GetFluidSystemSPH();
    const double hx = (nx / 2 + sph.GetNumBCELayers() + 1) * spacing;
    const double hy = ny * spacing / 2;
    const double bottom = -(nz + sph.GetNumBCELayers() + 1) * spacing;
    sph.SetComputationalDomain(ChAABB(ChVector3d(-hx, -hy, bottom), ChVector3d(hx, hy, 0.9)), BC_Y_PERIODIC);

    auto bed = chrono_types::make_shared<ChFsiCrmBatch::Terrain>();
    bed->properties = chrono_types::make_shared<DepthPressurePropertiesCallback>(0.0);
    bed->soil.reserve(nx * ny * nz);
    for (int ix = 0; ix < nx; ++ix)
        for (int iy = 0; iy < ny; ++iy)
            for (int iz = 0; iz < nz; ++iz)
                bed->soil.push_back(GridPoint(ix, iy, iz));

    const int layers = sph.GetNumBCELayers();
    for (int ix = -layers; ix < nx + layers; ++ix)
        for (int iy = 0; iy < ny; ++iy)
            for (int iz = (ix < 0 || ix >= nx) ? 0 : nz; iz < nz + layers; ++iz)
                bed->walls.push_back(GridPoint(ix, iy, iz));
    batch.SetTerrain(bed);
}

struct Sample {
    ChVector3d chassis;
    std::array<double, 4> sinkage;
    std::array<ChVector3d, 4> force;
    std::array<ChVector3d, 4> torque;
};

void Run(unsigned int count, unsigned int steps, unsigned int warmup, bool active_domains, unsigned int active_width_mm, unsigned int first_profile, const std::string& trace) {
    if (count > INT_MAX / (nx * ny * nz) || warmup > UINT_MAX - steps)
        throw std::overflow_error("Simulation exceeds the supported index range");
    // Keep file I/O outside the timed loop. Normal benchmarks never allocate sample storage.
    std::ofstream output;
    std::vector<Sample> history;
    if (!trace.empty()) {
        output.exceptions(std::ios::badbit | std::ios::failbit);
        output.open(trace);
        history.reserve(size_t(steps + warmup) * count);
    }
    using Clock = std::chrono::steady_clock;
    const auto setup = Clock::now();
    std::vector<std::unique_ptr<RoverWorld>> rovers;
    ChFsiCrmBatch batch(count);
    auto& sph = batch.GetFluidSystemSPH();
    sph.SetGravitationalAcceleration(gravity);
    ChFsiFluidSystemSPH::SoilProperties soil;
    soil.density = 1700;
    soil.Young_modulus = 1e6;
    soil.Poisson_ratio = 0.3;
    soil.mu_I0 = 0.04;
    soil.mu_fric_s = 0.7;
    soil.mu_fric_2 = 0.7;
    soil.average_diam = 0.005;
    soil.cohesion_coeff = 5e3;
    sph.SetCrmSPH(soil);

    ChFsiFluidSystemSPH::SPHParameters params;
    params.integration_scheme = IntegrationScheme::RK2;
    params.initial_spacing = spacing;
    params.d0_multiplier = 1.2;
    params.artificial_viscosity = 0.5;
    params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    params.boundary_method = BoundaryMethod::ADAMI;
    params.use_variable_time_step = false;
    params.num_proximity_search_steps = 1;
    sph.SetSPHParameters(params);
    AddBed(batch);

    // The geometry overload transforms wheel reference coordinates into the body's principal frame.
    auto wheel_geometry = chrono_types::make_shared<utils::ChBodyGeometry>();
    wheel_geometry->coll_cylinders.emplace_back(VNULL, Q_ROTATE_Z_TO_Y, radius, width);
    for (unsigned int i = 0; i < count; ++i)
        rovers.push_back(std::make_unique<RoverWorld>(batch.GetWorld(i), first_profile + i, wheel_geometry));
    if (active_domains)
        sph.SetActiveDomain(ChVector3d(5 * radius, active_width_mm / 1000.0, 5 * radius));
    batch.Initialize(step, 2);
    batch.SynchronizeDevice();
    const auto initialized = Clock::now();
    std::cout << "Worlds " << count << ", soil " << sph.GetNumFluidMarkers() << ", wall BCE " << sph.GetNumBoundaryMarkers() << ", wheel BCE " << sph.GetNumRigidBodyMarkers()
              << std::endl;

    size_t peak_bytes = sph.GetEstimatedDeviceBytes();
    long double markers = 0;
    auto advance = [&]() {
        batch.DoStepDynamics();
        peak_bytes = std::max(peak_bytes, sph.GetEstimatedDeviceBytes());
        for (unsigned int i = 0; i < count; ++i) {
            auto& rover = *rovers[i];
            rover.load = 0;
            for (auto id : rover.wheel_ids)
                rover.load += batch.GetWorld(i).GetForce(id).z();
            if (!std::isfinite(rover.load))
                throw std::runtime_error("Non-finite soil force");
            if (std::abs(rover.rover.GetChassisPos().x()) > nx * spacing / 2 - 0.90)
                throw std::runtime_error("Rover reached the end of the fixed bed");
            rover.peak_load = std::max(rover.peak_load, rover.load);
            if (!trace.empty()) {
                auto& sample = history.emplace_back();
                sample.chassis = rover.rover.GetChassisPos();
                auto wheels = rover.rover.GetWheels();
                for (size_t j = 0; j < wheels.size(); ++j) {
                    // Positive down from the original bed surface, negative while clear of it.
                    sample.sinkage[j] = radius - wheels[j]->GetPos().z();
                    sample.force[j] = batch.GetWorld(i).GetForce(rover.wheel_ids[j]);
                    sample.torque[j] = batch.GetWorld(i).GetTorque(rover.wheel_ids[j]);
                }
            }
        }
    };
    for (unsigned int i = 0; i < warmup; ++i)
        advance();
    batch.SynchronizeDevice();
    const auto start = Clock::now();
    for (unsigned int i = 0; i < steps; ++i) {
        advance();
        markers += sph.GetNumExtendedMarkers();
    }
    batch.SynchronizeDevice();
    const auto elapsed = std::chrono::duration<double>(Clock::now() - start).count();
    if (!trace.empty()) {
        output << std::setprecision(std::numeric_limits<double>::max_digits10);
        output << "step,world,target_rad_s,x_m,y_m,z_m";
        for (int i = 0; i < 4; ++i)
            for (auto field : {"sinkage_m", "fx_N", "fy_N", "fz_N", "tx_Nm", "ty_Nm", "tz_Nm"})
                output << "," << field << "_" << i;
        output << "\n";
        auto vector = [&](const ChVector3d& v) { output << "," << v.x() << "," << v.y() << "," << v.z(); };
        for (size_t i = 0; i < history.size(); ++i) {
            const auto& sample = history[i];
            output << i / count + 1 << "," << i % count << "," << rovers[i % count]->speed;
            vector(sample.chassis);
            for (size_t j = 0; j < sample.sinkage.size(); ++j) {
                output << "," << sample.sinkage[j];
                vector(sample.force[j]);
                vector(sample.torque[j]);
            }
            output << "\n";
        }
        output.close();
    }
    const auto setup_seconds = std::chrono::duration<double>(initialized - setup).count();
    const auto total = sph.GetNumFluidMarkers() + sph.GetNumBoundaryMarkers() + sph.GetNumRigidBodyMarkers();
    std::cout << std::setprecision(10)
              << "batch,worlds,active_domains,warmup,steps,setup_s,timed_s,ms_per_step,world_steps_per_s,mean_search_markers,total_markers,peak_buffer_bytes\n"
              << "batch," << count << "," << active_domains << "," << warmup << "," << steps << "," << setup_seconds << "," << elapsed << "," << 1000 * elapsed / steps << ","
              << double(count) * steps / elapsed << "," << markers / steps << "," << total << "," << peak_bytes << "\n";
    std::cout << std::setprecision(10) << "world,target_rad_s,x_m,z_m,soil_Fz_N,peak_soil_Fz_N\n";
    for (unsigned int i = 0; i < count; ++i) {
        auto& world = *rovers[i];
        auto pos = world.rover.GetChassisPos();
        if (!std::isfinite(pos.Length2()))
            throw std::runtime_error("Non-finite rover state");
        if ((steps + warmup) * step >= 0.1 && world.peak_load <= 0)
            throw std::runtime_error("No upward wheel reaction in world " + std::to_string(i));
        std::cout << i << "," << world.speed << "," << pos.x() << "," << pos.z() << "," << world.load << "," << world.peak_load << "\n";
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    unsigned int count = 32;
    unsigned int steps = 1000;
    unsigned int warmup = 0;
    unsigned int first_profile = 0;
    unsigned int active_width_mm = 640;
    std::string trace;
    bool active_domains = true;
    for (int i = 1; i < argc; ++i) {
        std::string_view option(argv[i]);
        if (option == "--full-domain") {
            active_domains = false;
            continue;
        }
        std::string_view value(++i < argc ? argv[i] : "");
        if (option == "--trace" && !value.empty()) {
            trace = value;
            continue;
        }
        unsigned int parsed = 0;
        auto end = value.data() + value.size();
        auto result = std::from_chars(value.data(), end, parsed);
        if (result.ec != std::errc() || result.ptr != end) {
            std::cerr << "Expected an unsigned integer for " << option << "\n";
            return 1;
        }
        if (option == "--worlds" && parsed)
            count = parsed;
        else if (option == "--steps" && parsed)
            steps = parsed;
        else if (option == "--warmup")
            warmup = parsed;
        else if (option == "--first-profile" && parsed < 32)
            first_profile = parsed;
        else if (option == "--active-width-mm" && parsed)
            active_width_mm = parsed;
        else {
            std::cerr << "Usage: " << argv[0] << " [--worlds N] [--steps N] [--warmup N] [--full-domain] [--active-width-mm N] [--first-profile 0..31] [--trace FILE]\n";
            return 1;
        }
    }
    try {
        Run(count, steps, warmup, active_domains, active_width_mm, first_profile, trace);
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
    return 0;
}
