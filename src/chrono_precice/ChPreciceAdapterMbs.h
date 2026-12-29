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

#ifndef CH_PRECICE_ADAPTER_MBS_H
#define CH_PRECICE_ADAPTER_MBS_H

#include "chrono_precice/ChPreciceAdapter.h"

#include "chrono/functions/ChFunction.h"
#include "chrono/core/ChRealtimeStep.h"
#include "chrono/input_output/ChOutput.h"

#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLoadHydrodynamics.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChJoint.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkMotorLinear.h"
#include "chrono/physics/ChLinkMotorRotation.h"

#ifdef CHRONO_FEA
    #include "chrono/fea/ChMesh.h"
    #include "chrono/fea/ChNodeFEAxyz.h"
    #include "chrono/fea/ChNodeFEAxyzrot.h"
#endif

#include "chrono/utils/ChBodyGeometry.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#if defined(CHRONO_PARSERS) && defined(CHRONO_HAS_YAML)
    #include "chrono_parsers/yaml/ChParserMbsYAML.h"
#endif

namespace chrono {
namespace ch_precice {

/// @addtogroup precice_module
/// @{

/// preCICE adapter for Chrono MBS simulation.
class ChApiPrecice ChPreciceAdapterMbs : public ChPreciceAdapter {
  public:
    /// Construct a Chrono MBS preCICE participant for the specified Chrono system.
    /// No preCICE interfaces (coupling bodies and FEA meshes) are defined.
    /// If enabled and if added mass blocks are defined, a hydrodynamics load object will be created during initialization.
    ChPreciceAdapterMbs(const std::string& precice_config_filename, std::shared_ptr<ChSystem> sys, double time_step, bool verbose = false);

#if defined(CHRONO_PARSERS) && defined(CHRONO_HAS_YAML)
    /// Construct a Chrono MBS preCICE participant configured from the specified YAML file.
    /// The provided YAML file must be of type `MBS` and include a member `precice_adapter_configuration`.
    /// The preCICE interfaces (coupling bodies and FEA meshes and their associated coupling meshes and mesh data)
    /// are read from the YAML specification file.
    ChPreciceAdapterMbs(const std::string& precice_config_filename, const std::string& input_filename, bool verbose = false);
#endif

    ~ChPreciceAdapterMbs() {}

    /// Enable/disable soft real-time for MBS simulation (default: false).
    void EnforceRealtime(bool realtime) { m_enforce_realtime = realtime; }

    /// Add the specified body as a preCICE interface object.
    /// Notes:
    /// - if the MBS preCICE participant is created from a YAML specification file, calls to this function are made automatically.
    void AddCouplingBody(std::shared_ptr<ChBodyAuxRef> body, const std::vector<ChVector3d>& points);

#ifdef CHRONO_FEA
    /// Add the specified FEA mesh as a preCICE interface object.
    /// All mesh nodes with position degrees of freedom (ChNodeFEAxyz and derived types, and ChNodeFEAxyzrot) are
    /// exchanged through coupling meshes of type FEA_MESH_NODES; other mesh nodes are ignored. Forces and torques received
    /// from preCICE are applied through a dedicated accumulator on each node. Torques, rotations, angular velocities, and
    /// angular accelerations can be exchanged only if all nodes of all coupling FEA meshes have rotational degrees of
    /// freedom (ChNodeFEAxyzrot, e.g., the nodes of Euler, Timoshenko, and IGA beams). If a preCICE mapping requires mesh
    /// connectivity (e.g., nearest-projection), each 2-node element (beam or cable) with both nodes in the coupling
    /// interface is registered as an edge of the coupling mesh; other elements provide no connectivity.
    /// Notes:
    /// - if the MBS preCICE participant is created from a YAML specification file, calls to this function are made automatically.
    void AddCouplingFEAMesh(std::shared_ptr<fea::ChMesh> fea_mesh);
#endif

    /// Set baseline added mass blocks from specified HDF5 hydrodynamics file (infinite-frequency added mass).
    /// Notes:
    /// - if the MBS preCICE participant is created from a YAML specification file, this information is read from that file if present.
    /// - added mass coefficients from a hydrodynamics file are expressed in inertial axes (see SetAddedMassFrame).
    /// - with dynamic added mass, the self (diagonal) blocks applied at each time window are the sum of these baseline
    ///   blocks and the increments received from all participants that send added mass; the body-to-body coupling
    ///   blocks keep their baseline values. If no baseline is provided, a zero baseline is used.
    void SetAddedMassBlocks(const std::string& h5_filename);

    /// Set baseline added mass blocks (simultaneously for all interface objects).
    /// Each block must have size 6 x 6n, where n is the number of coupling bodies.
    /// Notes:
    /// - if the MBS preCICE participant is created from a YAML specification file, this information is read from that file if present.
    /// - with dynamic added mass, the self (diagonal) blocks applied at each time window are the sum of these baseline
    ///   blocks and the increments received from all participants that send added mass; the body-to-body coupling
    ///   blocks keep their baseline values. If no baseline is provided, a zero baseline is used.
    void SetAddedMassBlocks(const std::vector<ChMatrixDynamic<>>& blocks);

    /// Set the axes in which the added mass coefficients are expressed (default: inertial axes).
    /// Only coefficients set explicitly (see SetAddedMassBlocks) can be expressed in body axes; coefficients read from
    /// an HDF5 hydrodynamics file are always expressed in inertial axes. Added mass increments received from other
    /// participants are expressed in the same axes as the baseline added mass. See ChLoadHydrodynamics.
    /// Notes:
    /// - if the MBS preCICE participant is created from a YAML specification file, this information is read from that file if present.
    void SetAddedMassFrame(ChLoadHydrodynamics::AddedMassFrame frame);

    /// Set the points about which the added mass coefficients are given (default: body reference frame origins).
    /// One point must be provided for each coupling body, in the order the bodies were added, expressed in the body
    /// reference frame. A hydrodynamics file does not record the point about which its coefficients were computed, so
    /// these points must be provided if they are not the origins of the body reference frames. The coefficients and
    /// the added mass increments received from other participants are shifted to the body reference frame origins at
    /// initialization (see ChLoadHydrodynamics::ComputeShiftTransformation).
    /// Notes:
    /// - if the MBS preCICE participant is created from a YAML specification file, this information is read from that file if present.
    void SetAddedMassReferencePoints(const std::vector<ChVector3d>& points);

    /// Get underlying Chrono multibody system.
    ChSystem& GetSystem() { return *m_sys; }

    /// Class to be used as a callback interface for user-defined actions to be performed before advancing MBS dynamics.
    /// The `OnStepDynamics` is called at each step, before the call to `DoStepDynamics`.
    class BeforeStepDynamicsCallback {
      public:
        virtual ~BeforeStepDynamicsCallback() {}
        virtual void OnStepDynamics(double time, double step) = 0;
    };

    /// Class to be used as a callback interface for user-defined actions to be performed after advancing MBS dynamics.
    /// The `OnStepDynamics` is called at each step, after the call to `DoStepDynamics`.
    class AfterStepDynamicsCallback {
      public:
        virtual ~AfterStepDynamicsCallback() {}
        virtual void OnStepDynamics(double time, double step) = 0;
    };

    /// Register a callback for operations to be performed before advancing dynamics at each step.
    void RegisterBeforeStepDynamicsCallback(std::shared_ptr<BeforeStepDynamicsCallback> callback) { m_beforestep_callback = callback; }

    /// Register a callback for operations to be performed after advancing dynamics at each step.
    void RegisterAfterStepDynamicsCallback(std::shared_ptr<AfterStepDynamicsCallback> callback) { m_afterstep_callback = callback; }

  private:
    // Implementation of base class virtual methods
    virtual size_t GetNumFsiBodies() const override;
    virtual void InitializeParticipant() override;
    virtual void OnReadData() override;
    virtual void OnWriteData() override;
    virtual void OnReadDataAM(const std::vector<ChMatrix66d>& blocks) override;
    virtual void OnReadCheckpoint(double time) override;
    virtual void OnWriteCheckpoint(double time) override;
    virtual double GetSolverTimeStep(double max_time_step) const override;
    virtual void AdvanceParticipant(double time, double time_step) override;
    virtual void OnWriteOutput(int frame, double time) override;
    virtual ChVector3d GetSolverGravity() const override;
    virtual void SetSolverGravity(const ChVector3d& gravity) override;

  private:
    /// Checkpoint data.
    struct Checkpoint {
        double time;     ///< checkpointing time
        ChState x;       ///< generalized positions
        ChStateDelta v;  ///< generalized velocities
    };

    /// Coupling rigid body data.
    struct CouplingBody {
        int index;                           ///< index of coupling body
        std::shared_ptr<ChBodyAuxRef> body;  ///< coupling body
        std::vector<ChVector3d> points;      ///< points on body expressed in local frame
        ChFramed init_body_frame;            ///< initial body reference frame (absolute)
        unsigned int accumulator_index;      ///< index of associated force accumulator
    };

#ifdef CHRONO_FEA
    /// Coupling FEA mesh node data.
    /// Exactly one of the two node pointers is set.
    struct CouplingFEANode {
        std::shared_ptr<fea::ChNodeFEAxyz> node_xyz;        ///< coupling node (ChNodeFEAxyz or derived)
        std::shared_ptr<fea::ChNodeFEAxyzrot> node_xyzrot;  ///< coupling node (ChNodeFEAxyzrot)
        ChVector3d init_pos;                                ///< initial node position (absolute)
        unsigned int accumulator_index;                     ///< index of associated force and torque accumulator

        ChVector3d GetPos() const { return node_xyz ? node_xyz->GetPos() : node_xyzrot->GetPos(); }
        ChVector3d GetPosDt() const { return node_xyz ? node_xyz->GetPosDt() : node_xyzrot->GetPosDt(); }
        ChVector3d GetPosDt2() const { return node_xyz ? node_xyz->GetPosDt2() : node_xyzrot->GetPosDt2(); }
    };

    /// Coupling FEA mesh data.
    struct CouplingFEAMesh {
        int index;                           ///< index of coupling FEA mesh
        std::shared_ptr<fea::ChMesh> mesh;   ///< coupling FEA mesh
        std::vector<CouplingFEANode> nodes;  ///< coupling nodes (mesh nodes with position degrees of freedom)
    };
#endif

#if defined(CHRONO_PARSERS) && defined(CHRONO_HAS_YAML)
    void LoadBodiesYAML(const YAML::Node& bodies, const parsers::ChParserMbsYAML& parser);
    void LoadMeshesYAML(const YAML::Node& meshes, const parsers::ChParserMbsYAML& parser);
    void LoadAddedMassYAML(const YAML::Node& added_mass, const parsers::ChParserMbsYAML& parser);
#endif

    /// Throw an exception if the given rotational data (e.g., torques) cannot be exchanged on a coupling mesh of the given type.
    void CheckRotationalData(CouplingMeshType mesh_type, CouplingDataType data_type, const std::string& direction) const;

    void ReadBodyRefData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info);
    void WriteBodyRefData(const std::string& mesh_name, CouplingMeshInfo& mesh_info);

    void ReadBodyMeshData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info);
    void WriteBodyMeshData(const std::string& mesh_name, CouplingMeshInfo& mesh_info);

#ifdef CHRONO_FEA
    bool FeaNodesHaveRotations() const;
    void RegisterFeaMeshEdges(const std::string& mesh_name);
    void ReadFeaNodeData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info);
    void WriteFeaNodeData(const std::string& mesh_name, CouplingMeshInfo& mesh_info);
#endif

    std::shared_ptr<ChSystem> m_sys;  ///< underlying Chrono system
    double m_time_step;               ///< integration step size
    bool m_enforce_realtime;          ///< flag indicating soft real-time
    ChRealtimeStepTimer m_rt_timer;   ///< timer for enforcing soft real-time

    // Checkpointing
    Checkpoint m_checkpoint;  ///< Chrono system checkpoint data

    // Chrono physics items in coupling interface
    std::vector<std::shared_ptr<CouplingBody>> m_coupling_bodies;  ///< coupling rigid bodies
#ifdef CHRONO_FEA
    std::vector<std::shared_ptr<CouplingFEAMesh>> m_coupling_fea;  ///< coupling FEA meshes
#endif

    bool m_has_added_mass;                                   ///< participant provides added mass
    bool m_added_mass_from_file;                             ///< baseline added mass read from a hydrodynamics file
    ChLoadHydrodynamics::AddedMassFrame m_added_mass_frame;  ///< axes in which the added mass is expressed
    std::vector<ChVector3d> m_added_mass_ref_points;         ///< points of the coefficients (body reference frames)
    std::vector<ChMatrix66d> m_added_mass_shifts;            ///< shifts to the body reference frame origins
    std::vector<ChMatrixDynamic<>> m_added_mass_blocks;      ///< baseline added mass blocks (not modified by updates)
    std::shared_ptr<ChLoadHydrodynamics> m_hydro_load;       ///< hydrodynamic added mass loads

    // Dynamics callbacks
    std::shared_ptr<BeforeStepDynamicsCallback> m_beforestep_callback;  ///< operations performed before advancing dynamics
    std::shared_ptr<AfterStepDynamicsCallback> m_afterstep_callback;    ///< operations performed after advancing dynamics

    // Output data
    ChAssembly::Components m_output_data;  ///< output data for a Chrono MBS participant
};

/// @} precice_module

}  // end namespace ch_precice
}  // namespace chrono

#endif
