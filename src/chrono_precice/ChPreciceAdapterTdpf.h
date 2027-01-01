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

#ifndef CH_PRECICE_ADAPTER_TDPF_H
#define CH_PRECICE_ADAPTER_TDPF_H

#include "chrono_precice/ChPreciceAdapter.h"

#include "chrono/physics/ChBodyAuxRef.h"

#include "chrono_fsi/tdpf/ChFsiSystemTDPF.h"
#include "chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h"

#ifdef CHRONO_VSG
    #include "chrono_fsi/tdpf/visualization/ChTdpfVisualizationVSG.h"
#endif

#if defined(CHRONO_PARSERS) && defined(CHRONO_HAS_YAML)
    #include "chrono_parsers/yaml/ChParserTdpfYAML.h"
#endif

namespace chrono {
namespace ch_precice {

/// @addtogroup precice_module
/// @{

/// preCICE adapter for Chrono FSI-TDPF simulation.
class ChApiPrecice ChPreciceAdapterTdpf : public ChPreciceAdapter {
  public:
    /// Construct a Chrono TDPF preCICE participant for the specified Chrono::FSI-TDPF system.
    /// No preCICE interfaces (coupling bodies and FEA meshes) are defined.
    ChPreciceAdapterTdpf(const std::string& precice_config_filename, std::shared_ptr<fsi::tdpf::ChFsiFluidSystemTDPF> sysTDPF, double time_step, bool verbose = false);

#if defined(CHRONO_PARSERS) && defined(CHRONO_HAS_YAML)
    /// Construct a Chrono TDPF preCICE participant configured from the specified YAML file.
    /// The provided YAML file must be of type `TDPF` and include a member `precice_adapter_configuration`.
    /// The preCICE interfaces (coupling bodies and FEA meshes, the corresponding geometry, and their
    /// associated coupling meshes and mesh data) are read from the YAML specification file.
    ChPreciceAdapterTdpf(const std::string& precice_config_filename, const std::string& input_filename, bool verbose = false);
#endif

    ~ChPreciceAdapterTdpf() {}

    /// Add the body with given name and initial pose as a preCICE interface object.
    /// Notes:
    /// - if the TDPF preCICE participant is created from a YAML specification file, calls to this function are made automatically.
    void AddCouplingBody(const std::string& name, const ChFramed& frame);

    /// Get the underlying Chrono TDPF fluid system.
    std::shared_ptr<fsi::tdpf::ChFsiFluidSystemTDPF> GetFluidSystemTDPF() const { return m_sysTDPF; }

  public:
    // Implementation of base class virtual methods
    virtual size_t GetNumFsiBodies() const override;

    /// Provide the added mass increments sent to the solid participant when using dynamic added mass.
    /// The TDPF added mass is the infinite-frequency added mass from its HDF5 hydro file, which is constant in time
    /// and is expected to be held by the solid participant as its baseline added mass. The increments sent are
    /// therefore zero; only the number of bodies is checked for consistency.
    virtual void OnWriteDataAM(std::vector<ChMatrix66d>& blocks) override;
    virtual void InitializeParticipant() override;
    virtual void OnReadData() override;
    virtual void OnWriteData() override;
    virtual void OnReadCheckpoint(double time) override;
    virtual void OnWriteCheckpoint(double time) override;
    virtual double GetSolverTimeStep(double max_time_step) const override;
    virtual void AdvanceParticipant(double time, double time_step) override;
    virtual void OnWriteOutput(int frame, double time) override;

  private:
    struct CouplingBody {
        int index;                           ///< index of coupling body
        std::vector<ChVector3d> points;      ///< BCE markers on body expressed in local frame
        ChFramed init_body_frame;            ///< initial body reference frame (absolute)
        std::shared_ptr<ChBodyAuxRef> body;  ///< dummy body tracking the state of this coupling body
    };

#ifdef CHRONO_FEA
    struct CouplingFEAMesh {
        int index;
    };
#endif

    // Data exchange at the body-level
    void ReadBodyRefData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info);
    void WriteBodyRefData(const std::string& mesh_name, CouplingMeshInfo& mesh_info);

    // Data exchange at the BCE-level
    void ReadBodyMeshData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info);
    void WriteBodyMeshData(const std::string& mesh_name, CouplingMeshInfo& mesh_info);

    std::shared_ptr<fsi::tdpf::ChFsiSystemTDPF> m_sysFSI;        ///< underlying FSI-TDPF system
    std::shared_ptr<fsi::tdpf::ChFsiFluidSystemTDPF> m_sysTDPF;  ///< underlying Chrono TDPF system

    // Chrono physics items in coupling interface
    std::vector<std::shared_ptr<CouplingBody>> m_coupling_bodies;  ///< coupling rigid bodies
#ifdef CHRONO_FEA
    std::vector<std::shared_ptr<CouplingFEAMesh>> m_coupling_fea;  ///< coupling FEA meshes
#endif

#ifdef CHRONO_VSG
    fsi::tdpf::ChTdpfVisualizationVSG::Settings m_visTDPF_settings;  ///< TDPF visualization settings
#endif
};

/// @} precice_module

}  // end namespace ch_precice
}  // namespace chrono

#endif
