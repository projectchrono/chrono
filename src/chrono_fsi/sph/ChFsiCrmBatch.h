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

#pragma once

#include <exception>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

#include "chrono_fsi/sph/ChFsiSystemSPH.h"

namespace chrono {
namespace fsi {
namespace sph {

/// Advance independent CRM worlds together on one GPU. Use one active batch per device.
/// Configure shared SPH settings and per-world solids, call Initialize() once, then DoStepDynamics() per step.
class CH_FSI_API ChFsiCrmBatch {
  public:
    /// Worlds sharing a terrain template upload it once and evolve independent particle states.
    struct Terrain {
        std::vector<ChVector3d> soil;   ///< Nonempty list of soil positions in world coordinates.
        std::vector<ChVector3d> walls;  ///< Optional fixed boundary BCE positions in the same frame.
        std::shared_ptr<ChFsiFluidSystemSPH::ParticlePropertiesCallback> properties;  ///< Optional soil initializer.
    };

    /// A multibody system with its own terrain state, controller and local FSI body indices.
    class CH_FSI_API World {
      public:
        /// Add this world's bodies, meshes and constraints here before registering FSI solids.
        ChSystem& GetSystem() const { return *m_system; }

        /// Override the default terrain for this world before initialization.
        void SetTerrain(std::shared_ptr<const Terrain> terrain);

        /// Register an existing body from GetSystem(). Use its local index for active boxes and loads.
        size_t AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<ChBodyGeometry> geometry);

        /// Set this body's active box in its local frame, overriding the shared default.
        void SetActiveDomainBody(size_t body, const ChAABB& box);

#ifdef CHRONO_FEA
        /// Couple the segments of an existing mesh in this world. The optional box follows each coupled node.
        size_t AddFeaMesh1D(std::shared_ptr<fea::ChMesh> mesh, const ChAABB& box = ChAABB());

        /// Couple the surface of a shell or solid mesh. The optional box follows each coupled node.
        size_t AddFeaMesh2D(std::shared_ptr<fea::ChMesh> mesh, const ChAABB& box = ChAABB());

        /// After initialization, use the local index returned by AddFeaMesh1D. For surface node i, read the load
        /// in world coordinates (N) with surface.ind2ptr_map.at(i)->GetAccumulatedForce(surface.fsi_accumulators[i]).
        const FsiMesh1D& GetFeaMesh1D(size_t index) const;

        /// Access the same node and load data for the surface registered with AddFeaMesh2D.
        const FsiMesh2D& GetFeaMesh2D(size_t index) const;
#endif

        /// Return this world's [begin, end) indices in the batch's fluid marker arrays after initialization.
        std::pair<size_t, size_t> GetSoilRange() const { return m_soil_range; }

        /// Run before each multibody step. Callbacks in different worlds may run concurrently.
        void SetBeforeStep(std::function<void()> update) { m_update = std::move(update); }

        /// Get the latest FSI force in world coordinates.
        const ChVector3d& GetForce(size_t body) const;

        /// Get the latest FSI torque about the body's center of mass in world coordinates.
        const ChVector3d& GetTorque(size_t body) const;

      private:
        friend class ChFsiCrmBatch;
        explicit World(ChContactMethod method);
        struct Body {
            std::shared_ptr<ChBody> body;
            std::shared_ptr<ChBodyGeometry> geometry;
            std::shared_ptr<FsiBody> handle;
            ChAABB box;
        };

        std::unique_ptr<ChSystem> m_system;
        std::shared_ptr<const Terrain> m_terrain;
        std::pair<size_t, size_t> m_soil_range;
        std::vector<Body> m_bodies;
#ifdef CHRONO_FEA
        template <class Surface>
        struct Mesh {
            std::shared_ptr<fea::ChMesh> mesh;
            ChAABB box;
            std::shared_ptr<Surface> handle;
        };
        template <class Surface>
        size_t AddMesh(std::vector<Mesh<Surface>>& entries, std::shared_ptr<fea::ChMesh> mesh, const ChAABB& box);
        std::vector<Mesh<FsiMesh1D>> m_meshes1D;
        std::vector<Mesh<FsiMesh2D>> m_meshes2D;
#endif
        std::function<void()> m_update;
        std::exception_ptr m_failure;
        bool m_locked = false;
    };

    /// Create one or more worlds with the same contact method.
    explicit ChFsiCrmBatch(unsigned int count, ChContactMethod method = ChContactMethod::NSC);
    ChFsiCrmBatch(const ChFsiCrmBatch&) = delete;
    ChFsiCrmBatch& operator=(const ChFsiCrmBatch&) = delete;

    size_t GetNumWorlds() const { return m_worlds.size(); }

    /// Access a world by zero-based index.
    World& GetWorld(size_t index) { return *m_worlds.at(index); }

    /// Use this template for worlds without an explicit terrain.
    void SetTerrain(std::shared_ptr<const Terrain> terrain);

    /// Configure shared material, gravity, grid and SPH parameters. Supply markers through SetTerrain().
    /// After initialization, each marker group is ordered by world.
    ChFsiFluidSystemSPH& GetFluidSystemSPH() { return m_sph; }

    /// Finalize terrain, bodies, meshes and active boxes. Each world needs a default or explicit terrain.
    /// Split each multibody step (seconds) into fixed, explicit SPH steps of at least one microsecond.
    void Initialize(double step, unsigned int sph_substeps = 1);

    /// Advance all worlds by one multibody step and exchange loads and body states.
    void DoStepDynamics();

    /// Wait for pending GPU work to finish.
    void SynchronizeDevice();

  private:
    class Stepper;
    void AdvanceSystems(double dt);

    std::vector<std::unique_ptr<World>> m_worlds;
    std::shared_ptr<const Terrain> m_terrain;
    ChFsiFluidSystemSPH m_sph;
    std::unique_ptr<ChFsiSystemSPH> m_fsi;
    double m_step = 0;
    bool m_first_step = true;
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono
