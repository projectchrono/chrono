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

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "chrono/assets/ChVisualShapeTriangleMesh.h"

#include "chrono_vsg/plugins/ChFfrfVisualizationVSG.h"

namespace chrono {
namespace vsg3d {

// -----------------------------------------------------------------------------

// GUI panel of the FFRF visualization plugin
class ChFfrfGuiComponentVSG : public ChGuiComponentVSG {
  public:
    ChFfrfGuiComponentVSG(ChFfrfVisualizationVSG* plugin) : m_plugin(plugin) {}

    virtual void render(vsg::CommandBuffer& cb) override {
        // Start out at the right side of the window, below the logo (only the initial position is set)
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - GUI_PADDING, viewport->WorkPos.y + 100.0f), ImGuiCond_FirstUseEver, ImVec2(1.0f, 0.0f));
        // Fixed width, so that the panel does not grow past the right edge as its contents change
        ImGui::SetNextWindowSize(ImVec2(320.0f, 0.0f));
        ImGui::Begin("Flexible bodies");

        ImGui::PushItemWidth(170.0f);

        static const char* quantities[] = {"None",        "Displacement",          "Von Mises stress",     "Beam axial force", "Beam shear force y", "Beam shear force z",
                                           "Beam torque", "Beam bending moment y", "Beam bending moment z"};
        int type = static_cast<int>(m_plugin->m_data_type);
        if (ImGui::Combo("Quantity", &type, quantities, IM_ARRAYSIZE(quantities)))
            m_plugin->SetDataType(static_cast<ChFfrfVisualizationVSG::DataType>(type));

        double scale = m_plugin->m_scale;
        if (ImGui::InputDouble("Deformation scale", &scale, 0.0, 0.0, "%.3g") && std::isfinite(scale))
            m_plugin->SetDeformationScale(scale);
        if (m_plugin->m_scale != 1)
            ImGui::TextUnformatted("Scaled bodies do not meet their joints.");

        bool automatic = m_plugin->m_automatic_range;
        if (ImGui::Checkbox("Automatic range", &automatic))
            m_plugin->m_automatic_range = automatic;  // a fixed range starts from the current one
        if (!m_plugin->m_automatic_range) {
            double low = m_plugin->m_range[0];
            double high = m_plugin->m_range[1];
            bool changed = ImGui::InputDouble("Min", &low, 0.0, 0.0, "%.4g");
            changed |= ImGui::InputDouble("Max", &high, 0.0, 0.0, "%.4g");
            if (changed && std::isfinite(low) && std::isfinite(high) && low < high)
                m_plugin->SetColormapRange(low, high);
        }

        ImGui::PopItemWidth();

        if (m_plugin->m_data_type != ChFfrfVisualizationVSG::DataType::NONE) {
            auto texture = m_vsys->GetColormapTexture(m_plugin->m_colormap_type);
            if (texture)
                Colorbar(texture, m_plugin->m_range, false, 240.0f, cb.deviceID);
        }

        ImGui::End();
    }

  private:
    ChFfrfVisualizationVSG* m_plugin;
};

// -----------------------------------------------------------------------------

ChFfrfVisualizationVSG::ChFfrfVisualizationVSG()
    : m_sys(new ChSystemNSC("FFRF_visualization")),
      m_data_type(DataType::NODE_DISP_NORM),
      m_scale(1),
      m_colormap_type(ChColormap::Type::JET),
      m_colormap(ChColormap::Type::JET),
      m_automatic_range(true),
      m_range(0, 1),
      m_color(0.6f, 0.6f, 0.65f),
      m_beam_resolution(8) {}

ChFfrfVisualizationVSG::~ChFfrfVisualizationVSG() {
    // Detach the internal system, unless the visual system no longer exists (it then detached its systems)
    if (m_vsys && m_sys->GetVisualSystem()) {
        auto& systems = m_vsys->GetSystems();
        auto index = std::find(systems.begin(), systems.end(), m_sys.get());
        if (index != systems.end())
            systems.erase(index);
    }
}

void ChFfrfVisualizationVSG::SetDeformationScale(double scale) {
    if (!std::isfinite(scale))
        throw std::invalid_argument("ChFfrfVisualizationVSG: the deformation scale is not finite");
    m_scale = scale;
}

void ChFfrfVisualizationVSG::SetColormap(ChColormap::Type type) {
    m_colormap_type = type;
    m_colormap.Load(type);
}

void ChFfrfVisualizationVSG::SetColormapRange(double min, double max) {
    if (!std::isfinite(min) || !std::isfinite(max) || !(min < max))
        throw std::invalid_argument("ChFfrfVisualizationVSG: the colormap range is not finite or empty");
    m_range = ChVector2d(min, max);
    m_automatic_range = false;
}

void ChFfrfVisualizationVSG::SetBeamResolution(int num_sections) {
    if (num_sections < 2)
        throw std::invalid_argument("ChFfrfVisualizationVSG: a beam element needs at least two sections");
    m_beam_resolution = num_sections;
}

void ChFfrfVisualizationVSG::AddBody(std::shared_ptr<fea::ChFfrfBody> body, const fea::ChFfrfReductionResult& data) {
    if (!body)
        throw std::invalid_argument("ChFfrfVisualizationVSG::AddBody: no body");

    // The data must be those of the reduced model of the body, and their indices must be in range
    const auto& model = body->GetReducedModel();
    const int n = int(data.reference_positions.rows());
    const int nq = int(model.Mbar.rows());
    auto stride = [&](unsigned int node) { return int(data.node_dof_offsets[node + 1] - data.node_dof_offsets[node]); };
    bool valid = data.reference_positions.cols() == 3 && data.node_dof_offsets.size() == size_t(n) + 1 && data.Psi.rows() == int(data.node_dof_offsets.back()) &&
                 data.Psi.cols() == nq && data.model.boundary_reference.rows() == model.boundary_reference.rows() &&
                 data.model.boundary_rotations.size() == model.boundary_rotations.size();
    for (const auto& triangle : data.surface)
        for (unsigned int node : triangle)
            valid = valid && node < unsigned(n);
    for (const auto& solid : data.solid_recovery)
        for (unsigned int node : solid.nodes)
            valid = valid && node < unsigned(n) && stride(node) == 3;
    for (const auto& beam : data.beam_recovery)
        valid = valid && beam.node_a < unsigned(n) && beam.node_b < unsigned(n) && stride(beam.node_a) == 6 && stride(beam.node_b) == 6;
    if (!valid)
        throw std::invalid_argument("ChFfrfVisualizationVSG::AddBody: the reduction data do not match the reduced model of the body");

    Body b;
    b.body = body;
    b.num_sections = m_beam_resolution;

    // Computed nodes: the surface nodes, the other nodes of the tetrahedra with a surface node, the beam nodes
    std::vector<int> computed(n, -1);
    std::vector<unsigned int> nodes;  // node-table index of each computed node
    auto add = [&](unsigned int node) {
        if (computed[node] < 0) {
            computed[node] = int(nodes.size());
            nodes.push_back(node);
        }
        return unsigned(computed[node]);
    };
    for (const auto& triangle : data.surface)
        for (unsigned int node : triangle)
            add(node);
    b.num_surface_nodes = unsigned(nodes.size());
    for (const auto& solid : data.solid_recovery) {
        if (std::none_of(solid.nodes.begin(), solid.nodes.end(), [&](unsigned int node) { return computed[node] >= 0 && unsigned(computed[node]) < b.num_surface_nodes; }))
            continue;
        Tetrahedron tetrahedron;
        for (int k = 0; k < 4; ++k)
            tetrahedron.nodes[k] = add(solid.nodes[k]);
        tetrahedron.stress = solid.stress;
        b.tetrahedra.push_back(tetrahedron);
    }

    // Triangles: the surface, then the tubes of the beams, which join consecutive sections along each line of the shape
    std::vector<ChVector3i> triangles;
    for (const auto& triangle : data.surface)
        triangles.emplace_back(computed[triangle[0]], computed[triangle[1]], computed[triangle[2]]);
    const double size = (data.reference_positions.colwise().maxCoeff() - data.reference_positions.colwise().minCoeff()).norm();
    const std::shared_ptr<fea::ChBeamSectionShape> default_shape = chrono_types::make_shared<fea::ChBeamSectionShapeCircular>(size / 200, 12);
    unsigned int num_vertices = b.num_surface_nodes;
    for (const auto& element : data.beam_recovery) {
        Beam beam;
        beam.data = element;
        beam.node_a = add(element.node_a);
        beam.node_b = add(element.node_b);
        beam.first_vertex = num_vertices;
        const auto& shape = element.section_shape ? element.section_shape : default_shape;
        std::vector<std::pair<unsigned int, unsigned int>> lines;  // first point and number of points
        for (unsigned int i = 0; i < shape->GetNumLines(); ++i) {
            std::vector<ChVector3d> points(shape->GetNumPoints(i));
            shape->GetPoints(i, points);
            lines.emplace_back(unsigned(beam.points.size()), unsigned(points.size()));
            beam.points.insert(beam.points.end(), points.begin(), points.end());
        }
        const unsigned int np = unsigned(beam.points.size());
        for (int k = 0; k + 1 < b.num_sections; ++k)
            for (const auto& line : lines)
                for (unsigned int j = 0; j + 1 < line.second; ++j) {
                    const int v00 = int(beam.first_vertex + k * np + line.first + j), v01 = v00 + 1, v10 = v00 + int(np), v11 = v10 + 1;
                    triangles.emplace_back(v00, v01, v11);
                    triangles.emplace_back(v00, v11, v10);
                }
        num_vertices += b.num_sections * np;
        b.beams.push_back(std::move(beam));
    }

    // Rows of Psi and reference positions of the computed nodes
    b.rows.resize(nodes.size());
    unsigned int num_rows = 0;
    for (size_t i = 0; i < nodes.size(); ++i) {
        b.rows[i] = num_rows;
        num_rows += stride(nodes[i]);
    }
    b.psi.resize(num_rows, nq);
    b.X.resize(3, nodes.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
        b.psi.middleRows(b.rows[i], stride(nodes[i])) = data.Psi.middleRows(data.node_dof_offsets[nodes[i]], stride(nodes[i]));
        b.X.col(i) = data.reference_positions.row(nodes[i]).transpose();
    }

    // The triangle mesh, a mutable shape of an FEA mesh in the internal system. Its vertices are absolute positions,
    // since the visual system keeps the transform that an FEA mesh has when it is bound.
    b.values.assign(num_vertices, std::numeric_limits<double>::quiet_NaN());
    b.trimesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    b.trimesh->GetCoordsVertices().resize(num_vertices);
    b.trimesh->GetCoordsColors().assign(num_vertices, m_color);
    b.trimesh->GetIndicesVertices() = std::move(triangles);
    auto shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    shape->SetMesh(b.trimesh);
    shape->SetMutable(true);
    shape->SetDoubleFaced(true);  // the open ends of the beam tubes show their inside
    b.proxy = chrono_types::make_shared<fea::ChMesh>();
    b.proxy->AddVisualShape(shape);
    m_sys->Add(b.proxy);

    // The current state, for the binding
    UpdateShape(b);
    UpdateColors(b);
    m_bodies.push_back(std::move(b));

    if (m_vsys && m_vsys->IsInitialized())
        m_vsys->BindItem(m_bodies.back().proxy);
}

// -----------------------------------------------------------------------------

void ChFfrfVisualizationVSG::OnAttach() {
    m_vsys->AttachSystem(m_sys.get());
}

void ChFfrfVisualizationVSG::OnInitialize() {
    m_vsys->AddGuiComponent(chrono_types::make_shared<ChFfrfGuiComponentVSG>(this));
}

void ChFfrfVisualizationVSG::OnBindAssets() {
    // Attached to a visual system already initialized: bind the bodies added so far (otherwise, the initialization does)
    if (m_vsys->IsInitialized())
        for (const auto& body : m_bodies)
            m_vsys->BindItem(body.proxy);
}

void ChFfrfVisualizationVSG::OnRender() {
    if (m_bodies.empty())
        return;

    // For the base GUI, which shows the time of the first attached system
    if (auto sys = m_bodies.front().body->GetSystem()) {
        m_sys->SetChTime(sys->GetChTime());
        m_sys->SetRTF(sys->GetRTF());
    }

    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    for (auto& body : m_bodies) {
        UpdateShape(body);
        for (double value : body.values) {
            if (!std::isnan(value)) {
                low = std::min(low, value);
                high = std::max(high, value);
            }
        }
    }
    if (m_automatic_range) {
        m_range = ChVector2d(std::min(0.0, low), std::max(0.0, high));
        if (!(m_range[1] > m_range[0]))
            m_range = ChVector2d(0, 1);
    }
    for (auto& body : m_bodies)
        UpdateColors(body);
}

void ChFfrfVisualizationVSG::UpdateShape(Body& b) {
    const ChVectorDynamic<>& q = b.body->Evaluate().q;
    const ChFrame<> frame = b.body->GetFrame();
    const ChVectorDynamic<> u = b.psi * q;
    auto& vertices = b.trimesh->GetCoordsVertices();
    std::fill(b.values.begin(), b.values.end(), std::numeric_limits<double>::quiet_NaN());

    // Surface nodes
    for (unsigned int i = 0; i < b.num_surface_nodes; ++i) {
        const Eigen::Vector3d d = u.segment<3>(b.rows[i]);
        vertices[i] = frame.TransformPointLocalToParent(ChVector3d(b.X.col(i) + m_scale * d));
        if (m_data_type == DataType::NODE_DISP_NORM)
            b.values[i] = d.norm();
    }

    // von Mises stress of the tetrahedra, averaged at the surface nodes
    if (m_data_type == DataType::ELEM_STRESS_VONMISES && !b.tetrahedra.empty()) {
        std::vector<double> sum(b.num_surface_nodes, 0.0);
        std::vector<int> count(b.num_surface_nodes, 0);
        for (const auto& tetrahedron : b.tetrahedra) {
            ChVectorN<double, 12> local;
            for (int k = 0; k < 4; ++k)
                local.segment<3>(3 * k) = u.segment<3>(b.rows[tetrahedron.nodes[k]]);
            const ChVectorN<double, 6> s = tetrahedron.stress * local;
            const double von_mises =
                std::sqrt(0.5 * ((s[0] - s[1]) * (s[0] - s[1]) + (s[1] - s[2]) * (s[1] - s[2]) + (s[2] - s[0]) * (s[2] - s[0])) + 3 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
            for (unsigned int node : tetrahedron.nodes) {
                if (node < b.num_surface_nodes) {
                    sum[node] += von_mises;
                    count[node]++;
                }
            }
        }
        for (unsigned int i = 0; i < b.num_surface_nodes; ++i)
            if (count[i])
                b.values[i] = sum[i] / count[i];
    }

    // Beams: the elastic displacement w and rotation theta of the sections, in element axes, from the cubic shape
    // functions of the Euler element; the section loads linear between the two end loads
    const bool loads = m_data_type >= DataType::ELEM_BEAM_TX;
    const int ns = b.num_sections;
    for (const auto& beam : b.beams) {
        const ChQuaternion<>& rotation = beam.data.reference_rotation;  // element axes to frame axes
        ChVectorN<double, 12> ends;
        ends << u.segment<6>(b.rows[beam.node_a]), u.segment<6>(b.rows[beam.node_b]);
        const Eigen::Vector3d ua = rotation.RotateBack(ChVector3d(ends.segment<3>(0))).eigen();
        const Eigen::Vector3d ta = rotation.RotateBack(ChVector3d(ends.segment<3>(3))).eigen();
        const Eigen::Vector3d ub = rotation.RotateBack(ChVector3d(ends.segment<3>(6))).eigen();
        const Eigen::Vector3d tb = rotation.RotateBack(ChVector3d(ends.segment<3>(9))).eigen();
        const Eigen::Vector3d xa = b.X.col(beam.node_a);
        const Eigen::Vector3d xb = b.X.col(beam.node_b);
        const double L = (xb - xa).norm();
        fea::ChFfrfRecoveredBeam recovered;
        if (loads)
            recovered = beam.data.Recover(frame, ends);
        const size_t np = beam.points.size();
        for (int k = 0; k < ns; ++k) {
            const double x = double(k) / (ns - 1);
            const double h1 = 1 - 3 * x * x + 2 * x * x * x;
            const double h2 = x - 2 * x * x + x * x * x;
            const double h3 = 3 * x * x - 2 * x * x * x;
            const double h4 = -x * x + x * x * x;
            const double d1 = (-6 * x + 6 * x * x) / L;
            const double d2 = 1 - 4 * x + 3 * x * x;
            const double d3 = (6 * x - 6 * x * x) / L;
            const double d4 = -2 * x + 3 * x * x;
            Eigen::Vector3d w, theta;
            w.x() = (1 - x) * ua.x() + x * ub.x();
            w.y() = h1 * ua.y() + h2 * L * ta.z() + h3 * ub.y() + h4 * L * tb.z();
            w.z() = h1 * ua.z() - h2 * L * ta.y() + h3 * ub.z() - h4 * L * tb.y();
            theta.x() = (1 - x) * ta.x() + x * tb.x();
            theta.y() = -(d1 * ua.z() - d2 * ta.y() + d3 * ub.z() - d4 * tb.y());
            theta.z() = d1 * ua.y() + d2 * ta.z() + d3 * ub.y() + d4 * tb.z();
            const ChVector3d center = frame.TransformPointLocalToParent(ChVector3d(xa + x * (xb - xa)) + rotation.Rotate(ChVector3d(m_scale * w)));
            ChQuaternion<> elastic;
            elastic.SetFromRotVec(ChVector3d(m_scale * theta));
            const ChQuaternion<> section = frame.GetRot() * rotation * elastic;  // section axes to absolute axes
            double value = std::numeric_limits<double>::quiet_NaN();
            if (m_data_type == DataType::NODE_DISP_NORM) {
                value = w.norm();
            } else if (loads) {
                const ChWrenchd wrench = recovered.Section(2 * x - 1);
                switch (m_data_type) {
                    case DataType::ELEM_BEAM_TX:
                        value = wrench.force.x();
                        break;
                    case DataType::ELEM_BEAM_TY:
                        value = wrench.force.y();
                        break;
                    case DataType::ELEM_BEAM_TZ:
                        value = wrench.force.z();
                        break;
                    case DataType::ELEM_BEAM_MX:
                        value = wrench.torque.x();
                        break;
                    case DataType::ELEM_BEAM_MY:
                        value = wrench.torque.y();
                        break;
                    default:
                        value = wrench.torque.z();
                        break;
                }
            }
            for (size_t p = 0; p < np; ++p) {
                vertices[beam.first_vertex + k * np + p] = center + section.Rotate(beam.points[p]);
                b.values[beam.first_vertex + k * np + p] = value;
            }
        }
    }
}

void ChFfrfVisualizationVSG::UpdateColors(Body& b) {
    auto& colors = b.trimesh->GetCoordsColors();
    for (size_t i = 0; i < colors.size(); ++i)
        colors[i] = std::isnan(b.values[i]) ? m_color : m_colormap.Get(b.values[i], m_range[0], m_range[1]);
}

}  // end namespace vsg3d
}  // end namespace chrono
