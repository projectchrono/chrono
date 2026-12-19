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

#ifndef CH_FFRF_VISUALIZATION_VSG_H
#define CH_FFRF_VISUALIZATION_VSG_H

#include <array>
#include <memory>
#include <vector>

#include "chrono/assets/ChColor.h"
#include "chrono/assets/ChColormap.h"
#include "chrono/core/ChVector2.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChSystemNSC.h"

#include "chrono_vsg/ChApiVSG.h"
#include "chrono_vsg/ChVisualSystemVSG.h"

namespace chrono {
namespace vsg3d {

class ChFfrfGuiComponentVSG;

/// @addtogroup vsg_module
/// @{

/// VSG plugin for the run-time display of floating frame of reference bodies (fea::ChFfrfBody).
/// A reduced body keeps no mesh: the plugin draws it from the data of its reduction (fea::ChFfrfReductionResult), as the
/// outer surface of its solid elements and as tubes along its Euler beams, with the draw shape of their section (a
/// circle of radius 1/200 of the body size where the data have none). At each rendered frame, a node with the reference
/// position X in the frame of the body is drawn at
/// <pre>
///    x = x_F + R_F (X + s u),   u = Psi q,
/// </pre>
/// with x_F and R_F the floating frame of the body, q its elastic coordinates, Psi its recovery basis, and s the
/// deformation scale. Between their nodes, the Euler beams follow the cubic shape functions of the Euler element.
/// Colors show the elastic displacement, the von Mises stress of the 4-node tetrahedra, or a section load of the Euler
/// beams; parts without the selected quantity have a plain color. A GUI panel selects the quantity, sets the
/// deformation scale and the color range, and shows a colorbar. Nothing is computed between rendered frames, and only
/// the drawn nodes and the elements next to them are computed. Each body is drawn as an FEA mesh of an internal system,
/// so the "FEA meshes" switch of the base GUI hides it. This plugin is available if Chrono is built with FEA.
class CH_VSG_API ChFfrfVisualizationVSG : public ChVisualSystemVSGPlugin {
  public:
    /// Quantity shown in colors (with the names of ChVisualShapeFEA).
    enum class DataType {
        NONE,                  ///< plain color only (see SetColor)
        NODE_DISP_NORM,        ///< norm of the elastic displacement u, relative to the floating (mean-axis) frame
        ELEM_STRESS_VONMISES,  ///< von Mises stress of the 4-node tetrahedra, averaged at the drawn nodes
        ELEM_BEAM_TX,          ///< axial force of the Euler beams
        ELEM_BEAM_TY,          ///< shear force of the Euler beams along the section y axis
        ELEM_BEAM_TZ,          ///< shear force of the Euler beams along the section z axis
        ELEM_BEAM_MX,          ///< torque of the Euler beams about their axis
        ELEM_BEAM_MY,          ///< bending moment of the Euler beams about the section y axis
        ELEM_BEAM_MZ           ///< bending moment of the Euler beams about the section z axis
    };

    ChFfrfVisualizationVSG();
    ~ChFfrfVisualizationVSG();

    /// Draw a reduced body, given the data of its reduction (from ChFfrfReduction or ChFfrfReductionResult::ReadFile).
    /// The plugin copies what it needs (the rows of Psi of the drawn nodes, the surface, the beams), so the data need
    /// not outlive this call. A body whose data have neither a surface nor Euler beams is not drawn. Throws
    /// std::invalid_argument if the data do not match the reduced model of the body.
    void AddBody(std::shared_ptr<fea::ChFfrfBody> body, const fea::ChFfrfReductionResult& data);

    /// Set the quantity shown in colors (default: NODE_DISP_NORM).
    /// The beam loads are those of ChFfrfRecoveredBeam::Section, in the section axes, linear along each element.
    void SetDataType(DataType type) { m_data_type = type; }

    /// Set the deformation scale s (default: 1).
    /// With s other than 1, the drawn bodies no longer meet the joints at their boundary nodes.
    void SetDeformationScale(double scale);

    /// Set the colormap (default: JET).
    void SetColormap(ChColormap::Type type);

    /// Set a fixed range of the colormap.
    void SetColormapRange(double min, double max);

    /// Take the range of the colormap at each frame from the drawn values and zero (default).
    void SetAutomaticColormapRange() { m_automatic_range = true; }

    /// Set the plain color of the parts without the selected quantity (default: gray).
    void SetColor(const ChColor& color) { m_color = color; }

    /// Set the number of sections drawn along each Euler beam element, ends included (default: 8).
    /// It applies to the bodies added after this call.
    void SetBeamResolution(int num_sections);

    /// Get the quantity shown in colors.
    DataType GetDataType() const { return m_data_type; }

    /// Get the deformation scale.
    double GetDeformationScale() const { return m_scale; }

    /// Get the range of the colormap: the fixed range, or the automatic range of the last frame.
    const ChVector2d& GetColormapRange() const { return m_range; }

  private:
    /// A 4-node tetrahedron with a drawn node, for the von Mises stress.
    struct Tetrahedron {
        std::array<unsigned int, 4> nodes;  ///< computed nodes
        ChMatrixNM<double, 6, 12> stress;   ///< stress operator (fea::ChFfrfSolidRecovery)
    };

    /// An Euler beam element, drawn as a tube.
    struct Beam {
        fea::ChFfrfBeamRecovery data;    ///< reduction data of the element
        unsigned int node_a;             ///< computed node of end A
        unsigned int node_b;             ///< computed node of end B
        unsigned int first_vertex;       ///< first vertex of the tube
        std::vector<ChVector3d> points;  ///< points of all lines of the section shape, in the section axes
    };

    /// A drawn body. The computed nodes are those whose elastic displacements the plugin computes: first the nodes of
    /// the surface, which are also the first vertices, then the other nodes of the tetrahedra next to them, then the
    /// beam nodes.
    struct Body {
        std::shared_ptr<fea::ChFfrfBody> body;
        std::shared_ptr<ChTriangleMeshConnected> trimesh;  ///< vertices: the surface nodes, then the beam tubes
        std::shared_ptr<fea::ChMesh> proxy;                ///< holder of the triangle mesh in the internal system
        std::vector<unsigned int> rows;                    ///< first row of each computed node in psi
        ChMatrixDynamic<> X;                               ///< reference positions of the computed nodes (3 x n)
        ChMatrixDynamic<> psi;                             ///< rows of Psi of the computed nodes
        unsigned int num_surface_nodes;                    ///< number of surface nodes
        int num_sections;                                  ///< number of sections drawn along each beam element
        std::vector<Tetrahedron> tetrahedra;               ///< tetrahedra with a surface node
        std::vector<Beam> beams;                           ///< Euler beam elements
        std::vector<double> values;                        ///< selected quantity at each vertex, NaN where not defined
    };

    virtual void OnAttach() override;
    virtual void OnInitialize() override;
    virtual void OnBindAssets() override;
    virtual void OnRender() override;

    /// Set the vertices of a body and the values of the selected quantity.
    void UpdateShape(Body& body);

    /// Set the colors of a body from the values of the selected quantity.
    void UpdateColors(Body& body);

    std::unique_ptr<ChSystemNSC> m_sys;  ///< internal system, with one FEA mesh for each drawn body
    std::vector<Body> m_bodies;          ///< drawn bodies
    DataType m_data_type;                ///< quantity shown in colors
    double m_scale;                      ///< deformation scale
    ChColormap::Type m_colormap_type;    ///< colormap type
    ChColormap m_colormap;               ///< colormap
    bool m_automatic_range;              ///< if true, colormap range from the values of each frame
    ChVector2d m_range;                  ///< colormap range
    ChColor m_color;                     ///< plain color
    int m_beam_resolution;               ///< number of sections drawn along each beam element

    friend class ChFfrfGuiComponentVSG;
};

/// @} vsg_module

}  // end namespace vsg3d
}  // end namespace chrono

#endif
