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

#include <algorithm>
#include <climits>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono/utils/ChOpenMP.h"
#include "chrono_fsi/sph/ChFsiCrmBatch.h"
#include "chrono_fsi/sph/physics/SphWorldLayout.h"

namespace chrono {
namespace fsi {
namespace sph {

ChFsiCrmBatch::World::World(ChContactMethod method) {
    if (method == ChContactMethod::SMC)
        m_system = std::make_unique<ChSystemSMC>();
    else
        m_system = std::make_unique<ChSystemNSC>();
    m_system->SetNumThreads(1);
}

void ChFsiCrmBatch::World::SetTerrain(std::shared_ptr<const Terrain> terrain) {
    if (m_locked)
        throw std::logic_error("Cannot change terrain after CRM batch initialization");
    m_terrain = std::move(terrain);
}

size_t ChFsiCrmBatch::World::AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<ChBodyGeometry> geometry) {
    if (m_locked)
        throw std::logic_error("Cannot register a body after CRM batch initialization");
    if (!body || body->GetSystem() != m_system.get())
        throw std::invalid_argument("FSI body must belong to this world");
    if (!geometry || !geometry->HasCollision() || !geometry->coll_cones.empty() || !geometry->coll_hulls.empty())
        throw std::invalid_argument("CRM body geometry must consist of spheres, boxes, cylinders or triangle meshes");
    for (const auto& entry : m_bodies)
        if (entry.body == body)
            throw std::invalid_argument("FSI body already registered");
    m_bodies.push_back({std::move(body), std::move(geometry), nullptr, ChAABB()});
    return m_bodies.size() - 1;
}

void ChFsiCrmBatch::World::SetActiveDomainBody(size_t body, const ChAABB& box) {
    if (m_locked)
        throw std::logic_error("Cannot change active domains after CRM batch initialization");
    m_bodies.at(body).box = box;
}

#ifdef CHRONO_FEA
template <class Surface>
size_t ChFsiCrmBatch::World::AddMesh(std::vector<Mesh<Surface>>& entries, std::shared_ptr<fea::ChMesh> mesh, const ChAABB& box) {
    if (m_locked)
        throw std::logic_error("Cannot register a mesh after CRM batch initialization");
    if (!mesh || mesh->GetSystem() != m_system.get())
        throw std::invalid_argument("FSI mesh must belong to this world");
    for (const auto& entry : entries)
        if (entry.mesh == mesh)
            throw std::invalid_argument("FSI mesh surface already registered");
    entries.push_back({std::move(mesh), box, nullptr});
    return entries.size() - 1;
}

size_t ChFsiCrmBatch::World::AddFeaMesh1D(std::shared_ptr<fea::ChMesh> mesh, const ChAABB& box) {
    return AddMesh(m_meshes1D, std::move(mesh), box);
}

size_t ChFsiCrmBatch::World::AddFeaMesh2D(std::shared_ptr<fea::ChMesh> mesh, const ChAABB& box) {
    return AddMesh(m_meshes2D, std::move(mesh), box);
}

const FsiMesh1D& ChFsiCrmBatch::World::GetFeaMesh1D(size_t index) const {
    const auto& handle = m_meshes1D.at(index).handle;
    if (!handle)
        throw std::logic_error("Initialize the CRM batch before accessing mesh nodes");
    return *handle;
}

const FsiMesh2D& ChFsiCrmBatch::World::GetFeaMesh2D(size_t index) const {
    const auto& handle = m_meshes2D.at(index).handle;
    if (!handle)
        throw std::logic_error("Initialize the CRM batch before accessing mesh nodes");
    return *handle;
}
#endif

const ChVector3d& ChFsiCrmBatch::World::GetForce(size_t body) const {
    const auto& handle = m_bodies.at(body).handle;
    if (!handle)
        throw std::logic_error("Initialize the CRM batch before reading forces");
    return handle->fsi_force;
}

const ChVector3d& ChFsiCrmBatch::World::GetTorque(size_t body) const {
    const auto& handle = m_bodies.at(body).handle;
    if (!handle)
        throw std::logic_error("Initialize the CRM batch before reading torques");
    return handle->fsi_torque;
}

class ChFsiCrmBatch::Stepper : public ChFsiSystem::MBDCallback {
  public:
    explicit Stepper(ChFsiCrmBatch& batch) : m_batch(batch) {}
    void Advance(double dt, double) override { m_batch.AdvanceSystems(dt); }

  private:
    ChFsiCrmBatch& m_batch;
};

ChFsiCrmBatch::ChFsiCrmBatch(unsigned int count, ChContactMethod method) {
    if (!count || count > INT_MAX)
        throw std::invalid_argument("Invalid CRM world count");
    m_worlds.reserve(count);
    for (unsigned int i = 0; i < count; ++i)
        m_worlds.emplace_back(new World(method));
    m_sph.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
}

void ChFsiCrmBatch::SetTerrain(std::shared_ptr<const Terrain> terrain) {
    if (m_fsi)
        throw std::logic_error("Cannot change terrain after CRM batch initialization");
    m_terrain = std::move(terrain);
}

void ChFsiCrmBatch::Initialize(double step, unsigned int sph_substeps) {
    if (m_fsi)
        throw std::logic_error("CRM batch initialization already attempted");
    if (!std::isfinite(step) || !sph_substeps || step / sph_substeps < 1e-6)
        throw std::invalid_argument("Each SPH substep must be at least one microsecond");
    if (m_sph.GetNumProximitySearchSteps() <= 0)
        throw std::invalid_argument("Proximity search interval must be positive");
    if (m_sph.GetPhysicsProblem() != PhysicsProblem::CRM || m_sph.GetUseVariableTimeStep() || m_sph.GetParams().integration_scheme == IntegrationScheme::IMPLICIT_SPH)
        throw std::invalid_argument("A CRM batch requires explicit fixed-step CRM");
#ifdef CHRONO_FEA
    std::unordered_map<const fea::ChNodeFEAbase*, const World*> owners;
    auto check_mesh = [&](const World& world, const fea::ChMesh& mesh) {
        if (mesh.GetSystem() != world.m_system.get())
            throw std::invalid_argument("An FSI mesh left its original world");
        for (const auto& node : mesh.GetNodes()) {
            auto [it, added] = owners.emplace(node.get(), &world);
            if (!added && it->second != &world)
                throw std::invalid_argument("CRM worlds cannot share FEA nodes");
        }
    };
#endif
    for (const auto& world : m_worlds) {
        if (!world->m_terrain && !m_terrain)
            throw std::invalid_argument("Each CRM world needs a terrain");
        for (const auto& entry : world->m_bodies)
            if (entry.body->GetSystem() != world->m_system.get())
                throw std::invalid_argument("An FSI body left its original world");
#ifdef CHRONO_FEA
        for (const auto& entry : world->m_meshes1D)
            check_mesh(*world, *entry.mesh);
        for (const auto& entry : world->m_meshes2D)
            check_mesh(*world, *entry.mesh);
#endif
    }

    // Register meshes in world order so their node and marker ranges are contiguous within each group.
    m_fsi = std::make_unique<ChFsiSystemSPH>(&m_worlds.front()->GetSystem(), &m_sph);
    m_fsi->SetVerbose(false);
    SphWorldPlan plan;
    std::vector<const Terrain*> templates;
    std::unordered_map<const Terrain*, unsigned int> first_world;
    for (const auto& world : m_worlds) {
        const auto* bed = world->m_terrain ? world->m_terrain.get() : m_terrain.get();
        auto [it, added] = first_world.emplace(bed, static_cast<unsigned int>(plan.ends.size()));
        if (added)
            templates.push_back(bed);
        plan.AddWorld(bed->soil.size(), bed->walls.size(), world->m_bodies.size(), it->second);
        world->m_soil_range = {plan.ends.back().soil - bed->soil.size(), plan.ends.back().soil};
#ifdef CHRONO_FEA
        for (auto& entry : world->m_meshes1D) {
            entry.handle = m_fsi->AddFeaMesh1D(entry.mesh, false);
            if (!entry.handle)
                throw std::invalid_argument("CRM mesh has no coupled segments");
            auto id = entry.handle->index;
            m_fsi->SetActiveDomainMesh1D(id, entry.box);
            plan.AddMesh(true, entry.handle->GetNumNodes(), m_sph.m_meshes1D.at(id).bce.size());
        }
        for (auto& entry : world->m_meshes2D) {
            entry.handle = m_fsi->AddFeaMesh2D(entry.mesh, false);
            if (!entry.handle)
                throw std::invalid_argument("CRM mesh has no coupled triangles");
            auto id = entry.handle->index;
            m_fsi->SetActiveDomainMesh2D(id, entry.box);
            plan.AddMesh(false, entry.handle->GetNumNodes(), m_sph.m_meshes2D.at(id).bce.size());
        }
#endif
    }

    m_sph.SetCRMWorlds(plan);
    for (auto bed : templates) {
        for (const auto& pos : bed->soil) {
            if (bed->properties)
                m_sph.AddSPHParticle(pos, bed->properties);
            else
                m_sph.AddSPHParticle(pos);
        }
    }
    for (auto bed : templates)
        m_sph.AddBCEBoundary(bed->walls, ChFramed());

    // The callback advances all the systems, including world zero.
    m_fsi->SetStepSizeCFD(step / sph_substeps);
    m_fsi->SetStepsizeMBD(step);
    m_fsi->SetCouplingScheme(ChFsiSystem::CouplingScheme::SEQUENTIAL);
    m_fsi->RegisterMBDCallback(chrono_types::make_shared<Stepper>(*this));
    for (auto& world : m_worlds) {
        world->m_locked = true;
        world->m_terrain.reset();
        world->GetSystem().SetGravitationalAcceleration(m_sph.GetGravitationalAcceleration());
        for (auto& entry : world->m_bodies) {
            entry.handle = m_fsi->AddRigidBody(entry.body, entry.geometry, false);
            if (!entry.box.IsInverted())
                m_fsi->SetActiveDomainBody(entry.handle->index, entry.box);
        }
    }
    m_terrain.reset();
    m_fsi->Initialize();
    m_step = step;
}

void ChFsiCrmBatch::AdvanceSystems(double dt) {
    const int count = static_cast<int>(m_worlds.size());
#ifdef _OPENMP
    // Each ChSystem sets Eigen's process-wide thread count during its first step.
    const int workers = std::min(count, ChOMP::GetMaxThreads());
    #pragma omp parallel for schedule(static) num_threads(workers) if (!m_first_step && workers > 1)
#endif
    for (int i = 0; i < count; ++i) {
        auto& world = *m_worlds[i];
        try {
            if (world.m_update)
                world.m_update();
            if (!world.GetSystem().DoStepDynamics(dt))
                throw std::runtime_error("CRM multibody step failed");
        } catch (...) {
            world.m_failure = std::current_exception();
        }
    }
    for (auto& world : m_worlds)
        if (world->m_failure)
            std::rethrow_exception(world->m_failure);
    m_first_step = false;
}

void ChFsiCrmBatch::DoStepDynamics() {
    if (!m_step)
        throw std::logic_error("Initialize the CRM batch before stepping");
    m_fsi->DoStepDynamics(m_step);
}

void ChFsiCrmBatch::SynchronizeDevice() {
    if (!m_step)
        throw std::logic_error("Initialize the CRM batch before synchronizing");
    m_fsi->SynchronizeDevice();
}

}  // namespace sph
}  // namespace fsi
}  // namespace chrono
