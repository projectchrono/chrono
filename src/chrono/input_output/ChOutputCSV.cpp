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
// Implementation of CSV (comma-separated values) Chrono output database.
//
// =============================================================================

#include <iomanip>

#include "chrono/input_output/ChOutputCSV.h"
#include "chrono/utils/ChUtils.h"

namespace chrono {

// The base class calls the functions that write individual frames only in FRAMES mode.

ChOutputCSV::ChOutputCSV(const std::string& out_dir, const std::string& out_file_stem)
    : ChOutput(Mode::FRAMES), m_file_stream(out_dir + "/" + out_file_stem + ".csv"), m_stream(m_file_stream), m_has_header(false) {
    m_stream << std::setprecision(10);
}

ChOutputCSV::ChOutputCSV(std::ostream& stream) : ChOutput(Mode::FRAMES), m_stream(stream), m_has_header(false) {
    m_stream << std::setprecision(10);
}

// -----------------------------------------------------------------------------

// Name of a model component, based on its type and identifier if the component is not named.
template <typename T>
static std::string GetName(const T& item, const std::string& type) {
    const auto& name = item->GetName();
    return name.empty() ? type + "_" + std::to_string(item->GetIdentifier()) : name;
}

// Quote a column name that contains special characters.
static std::string Quote(const std::string& name) {
    if (name.find_first_of(",\"\n") == std::string::npos)
        return name;
    std::string quoted = "\"";
    for (char c : name) {
        if (c == '"')
            quoted += '"';
        quoted += c;
    }
    return quoted + "\"";
}

void ChOutputCSV::Add(const std::string& name, double value) {
    if (!m_has_header)
        m_names.push_back(name);
    m_row.push_back(value);
}

void ChOutputCSV::Add(const std::string& name, const ChVector3d& value) {
    Add(name + "_x", value.x());
    Add(name + "_y", value.y());
    Add(name + "_z", value.z());
}

// -----------------------------------------------------------------------------

void ChOutputCSV::WriteTimeStamp(int frame, double time) {
    m_row.clear();
    Add("time", time);
}

void ChOutputCSV::WriteFrameEnd() {
    if (!m_has_header) {
        for (size_t i = 0; i < m_names.size(); i++)
            m_stream << (i > 0 ? "," : "") << Quote(m_names[i]);
        m_stream << "\n";
        m_has_header = true;
    }

    ChAssertAlways(m_row.size() == m_names.size());
    for (size_t i = 0; i < m_row.size(); i++)
        m_stream << (i > 0 ? "," : "") << m_row[i];
    m_stream << std::endl;
}

void ChOutputCSV::WriteBodies(const std::vector<std::shared_ptr<ChBody>>& bodies) {
    for (const auto& body : bodies) {
        const auto name = GetName(body, "body");
        const auto& ref_frame = body->GetFrameRefToAbs();
        Add(name + ".pos", ref_frame.GetPos());
        Add(name + ".rot", ref_frame.GetRot().GetCardanAnglesXYZ());
        Add(name + ".lin_vel", ref_frame.GetPosDt());
        Add(name + ".ang_vel", ref_frame.GetAngVelParent());
    }
}

void ChOutputCSV::WriteMarkers(const std::vector<std::shared_ptr<ChMarker>>& markers) {
    for (const auto& marker : markers) {
        const auto name = GetName(marker, "marker");
        Add(name + ".pos", marker->GetAbsCoordsys().pos);
        Add(name + ".lin_vel", marker->GetAbsCoordsysDt().pos);
    }
}

void ChOutputCSV::WriteShafts(const std::vector<std::shared_ptr<ChShaft>>& shafts) {
    for (const auto& shaft : shafts) {
        const auto name = GetName(shaft, "shaft");
        Add(name + ".pos", shaft->GetPos());
        Add(name + ".vel", shaft->GetPosDt());
    }
}

void ChOutputCSV::WriteJoints(const std::vector<std::shared_ptr<ChLink>>& joints) {
    for (const auto& joint : joints) {
        const auto name = GetName(joint, "joint");
        const auto reaction1 = joint->GetReaction1();
        const auto reaction2 = joint->GetReaction2();
        Add(name + ".force1", reaction1.force);
        Add(name + ".torque1", reaction1.torque);
        Add(name + ".force2", reaction2.force);
        Add(name + ".torque2", reaction2.torque);
    }
}

void ChOutputCSV::WriteCouples(const std::vector<std::shared_ptr<ChShaftsCouple>>& couples) {
    for (const auto& couple : couples) {
        const auto name = GetName(couple, "couple");
        Add(name + ".pos", couple->GetRelativePos());
        Add(name + ".vel", couple->GetRelativePosDt());
        Add(name + ".reaction1", couple->GetReaction1());
        Add(name + ".reaction2", couple->GetReaction2());
    }
}

void ChOutputCSV::WriteLinSprings(const std::vector<std::shared_ptr<ChLinkTSDA>>& springs) {
    for (const auto& spring : springs) {
        const auto name = GetName(spring, "TSDA");
        Add(name + ".point1", spring->GetPoint1Abs());
        Add(name + ".point2", spring->GetPoint2Abs());
        Add(name + ".len", spring->GetLength());
        Add(name + ".vel", spring->GetVelocity());
        Add(name + ".force", spring->GetForce());
    }
}

void ChOutputCSV::WriteRotSprings(const std::vector<std::shared_ptr<ChLinkRSDA>>& springs) {
    for (const auto& spring : springs) {
        const auto name = GetName(spring, "RSDA");
        Add(name + ".ang", spring->GetAngle());
        Add(name + ".vel", spring->GetVelocity());
        Add(name + ".torque", spring->GetTorque());
    }
}

void ChOutputCSV::WriteBodyBodyLoads(const std::vector<std::shared_ptr<ChLoadBodyBody>>& loads) {
    for (const auto& load : loads) {
        const auto name = GetName(load, "load");
        Add(name + ".force", load->GetForce());
        Add(name + ".torque", load->GetTorque());
    }
}

void ChOutputCSV::WriteLinMotors(const std::vector<std::shared_ptr<ChLinkMotorLinear>>& motors) {
    for (const auto& motor : motors) {
        const auto name = GetName(motor, "lin_motor");
        Add(name + ".pos", motor->GetMotorPos());
        Add(name + ".vel", motor->GetMotorPosDt());
        Add(name + ".force", motor->GetMotorForce());
    }
}

void ChOutputCSV::WriteRotMotors(const std::vector<std::shared_ptr<ChLinkMotorRotation>>& motors) {
    for (const auto& motor : motors) {
        const auto name = GetName(motor, "rot_motor");
        Add(name + ".ang", motor->GetMotorAngle());
        Add(name + ".vel", motor->GetMotorAngleDt());
        Add(name + ".torque", motor->GetMotorTorque());
    }
}

#ifdef CHRONO_FEA
void ChOutputCSV::WriteMeshNodes(const std::vector<ChAssembly::Components::MeshNodes>& mesh_nodes) {
    for (const auto& mn : mesh_nodes) {
        const auto mesh_name = GetMeshOutputName(*mn.mesh);
        for (size_t i = 0; i < mn.nodes.size(); i++) {
            const auto state = GetMeshNodeState(mn.nodes[i]);
            if (!state.supported)
                continue;
            const auto name = mesh_name + ".node_" + std::to_string(mn.node_ids[i]);
            Add(name + ".pos", state.pos);
            Add(name + ".lin_vel", state.lin_vel);
            if (state.has_rot) {
                Add(name + ".rot", state.rot.GetCardanAnglesXYZ());
                Add(name + ".ang_vel", state.ang_vel);
            }
            if (state.has_slope)
                Add(name + ".slope", state.slope);
        }
    }
}
#endif

void ChOutputCSV::WriteChannels(const std::vector<Channel>& channels) {
    for (const auto& channel : channels) {
        bool has_units = !channel.units.empty() && channel.units != "-";
        Add(has_units ? channel.name + " [" + channel.units + "]" : channel.name, channel.value);
    }
}

}  // namespace chrono
