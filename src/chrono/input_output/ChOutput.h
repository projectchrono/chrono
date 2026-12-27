// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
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
// Base class for a Chrono output database.
//
// =============================================================================

#ifndef CH_OUTPUT_H
#define CH_OUTPUT_H

#include <string>
#include <vector>

#include "chrono/physics/ChAssembly.h"

#ifdef CHRONO_HAS_YAML
    #include "chrono/input_output/ChUtilsYAML.h"
#endif

namespace chrono {

/// @addtogroup chrono_io
/// @{

/// Base class for a Chrono output database.
class ChApi ChOutput {
  public:
    /// Output database type.
    /// Currently supported options are ASCII, CSV, and HDF5.
    enum class Format {
        ASCII,  ///< ASCII text
        CSV,    ///< comma-separated values (one row per output frame, one column per quantity)
        HDF5,   ///< HDF-5
        NONE    ///< no output
    };

    /// Output mode options (not applicable to the CSV format).
    /// - FRAMES: output is organized in groups for each separate frame;
    ///           suitable for postprocessing (e.g., rendering).
    /// - SERIES: output is organized by model components, each of them containing time-series for their various output quantities;
    ///           suitable for plotting results.
    enum class Mode {
        FRAMES,  ///< organize output on a frame-by-frame basis
        SERIES   ///< organize output on component-by-component basis
    };

    /// Output parameters.
    struct ChApi Settings {
        Settings();
        Settings(const Settings& other);
#ifdef CHRONO_HAS_YAML
        Settings(const YAML::Node& a);
        static Settings Read(const YAML::Node& a);
#endif
        Settings& operator=(const Settings& other);
        void PrintInfo() const;

        ChOutput::Format format;
        ChOutput::Mode mode;
        double fps;
    };

    /// Named scalar output quantity.
    /// Channels are used for output quantities not associated with a single model component (e.g., derived
    /// measurements).
    struct ChApi Channel {
        std::string name;   ///< channel name
        std::string units;  ///< channel units (informational)
        double value;       ///< current value
    };

    virtual ~ChOutput() {}

    void Write(int frame, double time, const ChAssembly::Components& components);
    void Write(int frame, double time, const std::vector<const ChAssembly::Components*>& components);

    /// Write output for the given model components and channels.
    /// The set of channels (names and order) must be the same at every call.
    void Write(int frame, double time, const std::vector<const ChAssembly::Components*>& components, const std::vector<Channel>& channels);

    static std::string GetFormatAsString(Format type);

    static std::string GetModeAsString(Mode mode);

#ifdef CHRONO_FEA
    /// State of an FEA mesh node, as written to output.
    /// All quantities are expressed in the absolute frame. Orientation and angular velocity are available only for
    /// nodes with rotational coordinates (ChNodeFEAxyzrot); a slope (position gradient) is available only for nodes
    /// with slope coordinates (ChNodeFEAxyzD and derived classes).
    struct MeshNodeState {
        bool supported;      ///< false if output is not supported for this node type
        ChVector3d pos;      ///< node position
        ChVector3d lin_vel;  ///< node linear velocity
        bool has_rot;        ///< true if the node has orientation and angular velocity
        ChQuaterniond rot;   ///< node orientation
        ChVector3d ang_vel;  ///< node angular velocity
        bool has_slope;      ///< true if the node has a slope
        ChVector3d slope;    ///< node slope (first position gradient)
    };

    /// Extract the state of the given FEA mesh node.
    static MeshNodeState GetMeshNodeState(const std::shared_ptr<fea::ChNodeFEAbase>& node);

    /// Return the name used in output for the given mesh (the mesh name or, if not set, a name based on its identifier).
    static std::string GetMeshOutputName(const fea::ChMesh& mesh);
#endif

  protected:
    ChOutput(Mode mode);

    Mode m_mode;  ///< output mode

  protected:
    // Functions for Mode::FRAMES

    virtual void WriteTimeStamp(int frame, double time) = 0;
    virtual void WriteBodies(const std::vector<std::shared_ptr<ChBody>>& bodies) = 0;
    virtual void WriteMarkers(const std::vector<std::shared_ptr<ChMarker>>& markers) = 0;
    virtual void WriteShafts(const std::vector<std::shared_ptr<ChShaft>>& shafts) = 0;
    virtual void WriteJoints(const std::vector<std::shared_ptr<ChLink>>& joints) = 0;
    virtual void WriteCouples(const std::vector<std::shared_ptr<ChShaftsCouple>>& couples) = 0;
    virtual void WriteLinSprings(const std::vector<std::shared_ptr<ChLinkTSDA>>& springs) = 0;
    virtual void WriteRotSprings(const std::vector<std::shared_ptr<ChLinkRSDA>>& springs) = 0;
    virtual void WriteBodyBodyLoads(const std::vector<std::shared_ptr<ChLoadBodyBody>>& loads) = 0;
    virtual void WriteLinMotors(const std::vector<std::shared_ptr<ChLinkMotorLinear>>& motors) = 0;
    virtual void WriteRotMotors(const std::vector<std::shared_ptr<ChLinkMotorRotation>>& motors) = 0;
#ifdef CHRONO_FEA
    virtual void WriteMeshNodes(const std::vector<ChAssembly::Components::MeshNodes>& mesh_nodes) = 0;
#endif
    virtual void WriteChannels(const std::vector<Channel>& channels) {}

    /// Function called after all data for an output frame was written (default: no-op).
    virtual void WriteFrameEnd() {}

  protected:
    // Data and functions for Mode::SERIES

    struct BodyBuffers {
        std::string name;             ///< body name
        std::vector<double> pos;      ///< REF position
        std::vector<double> rot;      ///< REF orientation (Tait-Bryan extrinsic X-Y-Z angles)
        std::vector<double> lin_vel;  ///< REF linear velocity
        std::vector<double> ang_vel;  ///< REF angular velocity
    };

    struct ShaftBuffers {
        std::string name;         ///< shaft name
        std::vector<double> pos;  ///< position or angle
        std::vector<double> vel;  ///< linear or angular velocity
    };

    struct JointBuffers {
        std::string name;             ///< joint name
        std::vector<double> force1;   ///< reaction force on body 1
        std::vector<double> torque1;  ///< reaction torque on body 1
        std::vector<double> force2;   ///< reaction force on body 2
        std::vector<double> torque2;  ///< reaction torque on body 2
    };

    struct TSDABuffers {
        std::string name;            ///< TSDA name
        std::vector<double> point1;  ///< position of point 1
        std::vector<double> point2;  ///< position of point 2
        std::vector<double> len;     ///< length
        std::vector<double> vel;     ///< linear velocity
        std::vector<double> force;   ///< force
    };

    struct RSDABuffers {
        std::string name;            ///< RSDA name
        std::vector<double> ang;     ///< angle
        std::vector<double> vel;     ///< angular velocity
        std::vector<double> torque;  ///< torque
    };

    struct MeshNodeBuffers {
        std::string mesh;             ///< mesh name
        unsigned int id;              ///< node identifier
        bool has_rot;                 ///< node has orientation and angular velocity
        bool has_slope;               ///< node has a slope
        std::vector<double> pos;      ///< position
        std::vector<double> lin_vel;  ///< linear velocity
        std::vector<double> rot;      ///< orientation (Tait-Bryan extrinsic X-Y-Z angles)
        std::vector<double> ang_vel;  ///< angular velocity
        std::vector<double> slope;    ///< slope
    };

    bool m_buf_allocated;                   ///< buffers allocated?
    std::vector<double> m_time;             ///< time series
    std::vector<BodyBuffers> m_body_buf;    ///< body buffers
    std::vector<ShaftBuffers> m_shaft_buf;  ///< shaft buffers
    std::vector<JointBuffers> m_joint_buf;  ///< joint buffers
    std::vector<TSDABuffers> m_tsda_buf;    ///< TSDA buffers
    std::vector<RSDABuffers> m_rsda_buf;    ///< RSDA buffers
    std::vector<MeshNodeBuffers> m_node_buf;  ///< FEA mesh node buffers

    struct ChannelBuffers {
        std::string name;            ///< channel name
        std::string units;           ///< channel units
        std::vector<double> values;  ///< values
    };

    std::vector<ChannelBuffers> m_channel_buf;  ///< channel buffers
};

/// @} chrono_io

}  // end namespace chrono

#endif
