// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2021 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================

#pragma once

#include <string>

#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChParticleCloud.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/assets/ChColormap.h"

#include "chrono_fsi/ChApiFsi.h"
#include "chrono_fsi/sph/ChFsiSystemSPH.h"

#include "chrono_vsg/ChVisualSystemVSG.h"

// Forward declaration
#ifdef CHRONO_HAS_YAML
namespace YAML {
class Node;
}
#endif

namespace chrono {
namespace fsi {
namespace sph {

/// @addtogroup fsisph_visualization
/// @{

/// VSG-based run-time visualization system for SPH-based FSI systems.
/// Used as a plugin to a Chrono::VSG visualization system.
/// Note that using run-time visualization for an FSI system incurs the penalty of collecting positions of all
/// particles every time the Render() function is invoked.
class CH_FSI_API ChSphVisualizationVSG : public vsg3d::ChVisualSystemVSGPlugin {
  public:
    /// Rendering mode for particles and mesh objects.
    enum class RenderMode { POINTS, WIREFRAME, SOLID };

    ChSphVisualizationVSG(ChFsiSystemSPH* sysFSI);
    ChSphVisualizationVSG(ChFsiFluidSystemSPH* sysSPH);

    ~ChSphVisualizationVSG();

    virtual void OnAttach() override;
    virtual void OnInitialize() override;
    virtual void OnBindAssets() override;
    virtual void OnRender() override;

    /// Set the visibility of active boxes with specified tag to the provided value.
    /// A tag value of -1 indicates that the visibility flag should be applied to all boxes.
    void SetActiveBoxVisibility(bool vis, int tag);

    /// Set default color for fluid SPH particles (default: [0.10, 0.40, 0.65]).
    void SetColorFluidMarkers(const ChColor& col) { m_sph_color = col; }

    /// Set default color for boundary BCE markers (default: [0.65, 0.30, 0.03]).
    void SetColorBoundaryMarkers(const ChColor& col) { m_bndry_bce_color = col; }

    /// Set default color for rigid body BCE markers (default: [0.10, 0.60, 0.30]).
    void SetColorRigidBodyMarkers(const ChColor& col) { m_rigid_bce_color = col; }

    /// Set default color for flex body BCE markers (default: [0.40, 0.10, 0.65]).
    void SetColorFeaMeshMarkers(const ChColor& col) { m_flex_bce_color = col; }

    /// Get the type of the colormap currently in use.
    ChColormap::Type GetColormapType() const;

    /// Get the colormap object in current use.
    const ChColormap& GetColormap() const;

    /// Class to be used as a callback interface for dynamic coloring of SPH particles.
    class CH_FSI_API ParticleColorCallback : public ChParticleCloud::ColorCallback {
      public:
        virtual std::string GetTile() const = 0;
        virtual ChVector2d GetDataRange() const = 0;
        virtual ChColor GetColor(unsigned int n) const = 0;
        virtual bool IsBimodal() const { return false; }

        ChSphVisualizationVSG* m_vsys;
        Real3* pos;
        Real3* vel;
        Real3* prop;
        ChParticleCloud* cloud = nullptr;

      private:
        virtual ChColor get(unsigned int n, const ChParticleCloud& source_cloud) const override final { return GetColor(n); }
    };

    /// Set a callback for dynamic coloring of SPH particles.
    /// If none provided, SPH particles are rendered with a default color.
    void SetSPHColorCallback(std::shared_ptr<ParticleColorCallback> functor, ChColormap::Type type = ChColormap::Type::JET);

    /// Enable colormap GUI (default: true).
    /// A colormap GUI can be rendered only if an SPHColorCallback is defined.
    void EnableColormapGUI(bool val) { m_colormap_gui = val; }

    /// Class to be used as a callback interface for dynamic visibility of SPH particles or BCE markers.
    class CH_FSI_API MarkerVisibilityCallback : public ChParticleCloud::VisibilityCallback {
      public:
        virtual bool get(unsigned int n) const = 0;

        Real3* pos;

      private:
        virtual bool get(unsigned int n, const ChParticleCloud& source_cloud) const override final { return get(n); }
    };

    /// Set a callback for dynamic visibility of SPH particles.
    /// If none provided, all SPH particles are visible.
    void SetSPHVisibilityCallback(std::shared_ptr<MarkerVisibilityCallback> functor) { m_vis_sph_fun = functor; }

    /// Set a callback for dynamic visibility of boundary BCE markers.
    /// If none provided, all boundary BCE markers are visible.
    void SetBCEVisibilityCallback(std::shared_ptr<MarkerVisibilityCallback> functor) { m_vis_bndry_fun = functor; }

    /// Set output directory for saving frame snapshots (default: ".").
    void SetImageOutputDirectory(const std::string& dir) { m_image_dir = dir; }

    /// Enable/disable writing of frame snapshots to file.
    void SetImageOutput(bool val) { m_write_images = val; }

    /// Enable/disable rendering of fluid SPH particles (default: true).
    void EnableFluidMarkers(bool val) { m_sph_markers = val; }

    /// Set the amplitude of random display offsets of the SPH particles, as a fraction of the initial spacing (default: 0).
    /// SPH particles created on a regular grid result in moire patterns when they are rendered from a distance. These patterns
    /// disappear if each particle is displayed with a small random offset (recommended value: 0.25). The offsets are
    /// horizontal (normal to the gravitational acceleration), do not change during the simulation, and only affect rendering:
    /// particle colors and visibility are based on the actual particle positions.
    /// This function must be called before the first call to Render().
    void SetFluidMarkersDisplayOffset(double amplitude) { m_offset_amplitude = amplitude; }

    /// Enable/disable rendering of rigid-body BCE markers (default: true).
    void EnableRigidBodyMarkers(bool val) { m_rigid_bce_markers = val; }

    /// Enable/disable rendering of flex-body BCE markers (default: true).
    void EnableFeaMeshMarkers(bool val) { m_flex_bce_markers = val; }

    /// Enable/disable rendering of boundary BCE markers (default: false).
    void EnableBoundaryMarkers(bool val) { m_bndry_bce_markers = val; }

    /// Set the frame in which SPH particles and BCE markers are displayed (default: identity).
    /// A marker with position x in the SPH system is rendered at frame * x. This can be used to display an SPH problem
    /// solved in a moving reference frame (for example, one that translates with a body) at its location in the absolute
    /// frame. The frame can be changed before each call to Render(). Active domain boxes are displayed in the same frame.
    /// Velocities passed to color callbacks are not transformed, while positions passed to color and visibility callbacks
    /// are the transformed ones.
    void SetMarkersFrame(const ChFramed& frame) {
        m_markers_frame = frame;
        m_use_markers_frame = true;
    }

    /// Add additional proxy body to supplemental system.
    /// Must be called before Initialize().
    /// The provided body is set fixed to ground and it is the caller's responsibility to update the position of
    /// this body before a call to Render().
    void AddProxyBody(std::shared_ptr<ChBody> body) {
        body->SetFixed(true);
        m_sysMBS->AddBody(body);
    }

    /// Return the internal Chrono system that holds visualization shapes.
    ChSystem* GetSystem() const { return m_sysMBS; }

    /// SPH run-time visualization settings.
    struct CH_FSI_API Settings {
        enum class ParticleColoringType { NONE, HEIGHT, VELOCITY, DENSITY, PRESSURE };

        Settings();
        Settings(const Settings& other);
#ifdef CHRONO_HAS_YAML
        Settings(const YAML::Node& a);
        static Settings Read(const YAML::Node& a);
#endif
        Settings& operator=(const Settings& other);
        void PrintInfo() const;

        bool sph_markers;                                             ///< render fluid SPH particles?
        bool bndry_bce_markers;                                       ///< render boundary BCE markers?
        bool rigid_bce_markers;                                       ///< render rigid-body BCE markers?
        bool flex_bce_markers;                                        ///< render flex-body markers?
        bool active_boxes;                                            ///< render active boxes?
        bool use_splashsurf;                                          ///< use splashsurf for mesh reconstruction?
        ChFsiFluidSystemSPH::SplashsurfParameters splashsurf_params;  ///< splashsurf settings
        ChColormap::Type colormap;                                    ///< colormap for coloring callback
        std::shared_ptr<ChSphVisualizationVSG::ParticleColorCallback> color_callback;
        std::shared_ptr<ChSphVisualizationVSG::MarkerVisibilityCallback> visibility_callback_sph;
        std::shared_ptr<ChSphVisualizationVSG::MarkerVisibilityCallback> visibility_callback_bce;
    };

  private:
    /// GPU shader modes supported by the SPH particle color compute path.
    enum class ColorMode { NONE = 0, HEIGHT = 1, VELOCITY_MAG = 2, VELOCITY_X = 3, VELOCITY_Y = 4, VELOCITY_Z = 5, DENSITY = 6, PRESSURE = 7 };

    /// Tags for different particle cloud types.
    enum ParticleCloudTag { SPH = 0, BCE_WALL = 1, BCE_RIGID = 2, BCE_FLEX = 3 };

    /// Extended data for GPU-based SPH particle coloring.
    struct GpuColoringResources {
        bool initialized = false;                                      ///< true once GPU buffers are allocated
        bool active = false;                                           ///< true when compute pass runs this frame
        uint32_t workgroupSize = 256;                                  ///< compute work group size
        vsg::ref_ptr<vsg::vec4Array> positionData;                     ///< staging buffer for positions
        vsg::ref_ptr<vsg::vec4Array> velocityData;                     ///< staging buffer for velocities
        vsg::ref_ptr<vsg::vec4Array> propertyData;                     ///< staging buffer for auxiliary properties
        vsg::ref_ptr<vsg::vec4Array> uniformData;                      ///< packed uniforms for shader constants
        vsg::ref_ptr<vsg::vec4Array> colormapData;                     ///< LUT storage for active colormap
        vsg::ref_ptr<vsg::DescriptorBuffer> positionDescriptor;        ///< descriptor binding for positions
        vsg::ref_ptr<vsg::DescriptorBuffer> velocityDescriptor;        ///< descriptor binding for velocities
        vsg::ref_ptr<vsg::DescriptorBuffer> propertyDescriptor;        ///< descriptor binding for properties
        vsg::ref_ptr<vsg::DescriptorBuffer> colorDescriptor;           ///< descriptor binding for output colors
        vsg::ref_ptr<vsg::DescriptorBuffer> uniformDescriptor;         ///< descriptor binding for uniforms
        vsg::ref_ptr<vsg::DescriptorBuffer> colormapDescriptor;        ///< descriptor binding for LUT data
        vsg::ref_ptr<vsg::DescriptorSetLayout> descriptorSetLayout;    ///< layout describing binding slots
        vsg::ref_ptr<vsg::PipelineLayout> pipelineLayout;              ///< compute pipeline layout
        vsg::ref_ptr<vsg::ComputePipeline> pipeline;                   ///< compute pipeline object
        vsg::ref_ptr<vsg::DescriptorSet> descriptorSet;                ///< descriptor set shared across frames
        vsg::ref_ptr<vsg::BindDescriptorSets> bindDescriptorSets;      ///< command to bind descriptors
        vsg::ref_ptr<vsg::BindComputePipeline> bindPipeline;           ///< command to bind pipeline
        vsg::ref_ptr<vsg::Dispatch> dispatch;                          ///< command issuing the compute dispatch
        vsg::ref_ptr<vsg::PipelineBarrier> barrier;                    ///< barrier syncing compute to draw
        vsg::ref_ptr<vsg::Commands> commands;                          ///< command list submitted to compute graph
        ChColormap::Type currentColormapType = ChColormap::Type::JET;  ///< currently uploaded colormap
        uint32_t colormapResolution = 512u;                            ///< sampling resolution for colormap LUT
        bool colormapDirty = true;                                     ///< flag forcing LUT upload
        ColorMode mode = ColorMode::NONE;                              ///< last compute mode dispatched
    } m_gpu_color;

    void EnsureGpuColoringReady(size_t num_particles);
    bool InitializeGpuColoringResources(size_t num_particles);
    void UpdateGpuColoring(size_t num_particles);
    void ConfigureGpuCommands(bool enable);
    void UpdateGpuColormapBuffer();
    bool ShouldUseGpuColoring(size_t num_particles) const;
    ColorMode DetermineColorMode() const;
    bool IsColormapSupported() const;

    void ApplyDisplayOffsets(size_t num_particles);

    void BindComputationalDomain();
    void BindActiveBox(const std::shared_ptr<ChBody>& obj, const  ChAABB& aabb, int tag);

    vsg3d::ChVisualSystemVSG::ParticleCloud* GetSphParticleCloud();

    ChFsiSystemSPH* m_sysFSI;       ///< associated FSI system
    ChFsiFluidSystemSPH* m_sysSPH;  ///< associated SPH system
    ChSystem* m_sysMBS;             ///< internal Chrono system (holds proxies)

    bool m_sph_markers;        ///< render fluid SPH particles?
    bool m_bndry_bce_markers;  ///< render boundary BCE markers?
    bool m_rigid_bce_markers;  ///< render rigid-body BCE markers?
    bool m_flex_bce_markers;   ///< render flex-body markers?
    bool m_active_boxes;       ///< render active boxes?
    bool m_colormap_gui;       ///< render colormap GUI?

    std::shared_ptr<ChParticleCloud> m_sph_cloud;        ///< particle cloud proxy for SPH particles
    std::shared_ptr<ChParticleCloud> m_bndry_bce_cloud;  ///< particle cloud proxy for boundary BCE markers
    std::shared_ptr<ChParticleCloud> m_rigid_bce_cloud;  ///< particle cloud proxy for BCE markers on rigid bodies
    std::shared_ptr<ChParticleCloud> m_flex_bce_cloud;   ///< particle cloud proxy for BCE markers on flex bodies

    ChColor m_sph_color;         ///< color for SPH particles
    ChColor m_bndry_bce_color;   ///< color for boundary BCE markers
    ChColor m_rigid_bce_color;   ///< color for BCE markers on rigid bodies
    ChColor m_flex_bce_color;    ///< color for BCE markers on flex bodies
    ChColor m_active_box_color;  ///< color for active boxes

    std::unique_ptr<ChColormap> m_colormap;  ///< colormap for SPH particle false coloring
    ChColormap::Type m_colormap_type;        ///< colormap type

    std::shared_ptr<ParticleColorCallback> m_color_fun;         ///< color functor for SPH particles
    std::shared_ptr<MarkerVisibilityCallback> m_vis_sph_fun;    ///< visibility functor for SPH particles
    std::shared_ptr<MarkerVisibilityCallback> m_vis_bndry_fun;  ///< visibility functor for boundary BCE markers

    // Data for color and visibility functors
    std::vector<Real3> m_pos;   ///< SPH and BCE positions
    std::vector<Real3> m_vel;   ///< SPH and BCE positions
    std::vector<Real3> m_acc;   ///< SPH and BCE positions
    std::vector<Real3> m_frc;   ///< SPH and BCE positions
    std::vector<Real3> m_prop;  ///< SPH properties (density, pressure, viscosity)

    double m_offset_amplitude;         ///< amplitude of display offsets for SPH particles (fraction of initial spacing)
    std::vector<Real3> m_sph_offsets;  ///< display offsets for SPH particles
    std::vector<Real3> m_sph_pos;      ///< positions at which SPH particles are displayed (if using display offsets)

    int m_sph_cloud_index;  ///< cache of the SPH cloud slot inside the VSG visual system

    bool m_use_active_boxes;                     ///< active domains enabled?
    std::map<ChBody*, ChAABB> m_ad_body;         ///< body active domains
    vsg::ref_ptr<vsg::Switch> m_activeBoxScene;  ///< VSG scene containing FSI body active boxes

    bool m_write_images;      ///< if true, save snapshots
    std::string m_image_dir;  ///< directory for image files

    bool m_use_markers_frame;  ///< if true, display markers in m_markers_frame
    ChFramed m_markers_frame;  ///< frame in which markers are displayed

    friend class FSISPHStatsVSG;
};

// -----------------------------------------------------------------------------

/// Predefined SPH visibility callback based on visibility planes.
class CH_FSI_API MarkerPlanesVisibilityCallback : public ChSphVisualizationVSG::MarkerVisibilityCallback {
  public:
    /// Boolean visibility operation.
    enum class Mode {
        ANY,  ///< marker in front of ANY plane is not visible
        ALL   ///< marker in front of ALL planes is not visible
    };

    /// Visibility plane
    struct Plane {
        ChVector3d point;
        ChVector3d normal;
    };

    MarkerPlanesVisibilityCallback(const std::vector<Plane>& planes, Mode mode);

    virtual bool get(unsigned int n) const override;

  private:
    std::vector<Plane> m_planes;
    Mode m_mode;
};

// -----------------------------------------------------------------------------

/// Predefined SPH coloring based on particle height.
class CH_FSI_API ParticleHeightColorCallback : public ChSphVisualizationVSG::ParticleColorCallback {
  public:
    ParticleHeightColorCallback(double hmin, double hmax, const ChVector3d& up = ChVector3d(0, 0, 1));

    virtual std::string GetTile() const override;
    virtual ChVector2d GetDataRange() const override;
    virtual ChColor GetColor(unsigned int n) const override;

    Real3 GetUpVector() const { return m_up; }

  private:
    ChColor m_base_color;
    double m_hmin;
    double m_hmax;
    Real3 m_up;
};

/// Predefined SPH coloring based on particle velocity.
class CH_FSI_API ParticleVelocityColorCallback : public ChSphVisualizationVSG::ParticleColorCallback {
  public:
    enum class Component { X, Y, Z, NORM };

    ParticleVelocityColorCallback(double vmin, double vmax, Component component = Component::NORM);

    virtual std::string GetTile() const override;
    virtual ChVector2d GetDataRange() const override;
    virtual ChColor GetColor(unsigned int n) const override;

    Component GetComponent() const { return m_component; }

  private:
    Component m_component;
    ChColor m_base_color;
    double m_vmin;
    double m_vmax;
};

/// Predefined SPH coloring based on particle density.
class CH_FSI_API ParticleDensityColorCallback : public ChSphVisualizationVSG::ParticleColorCallback {
  public:
    ParticleDensityColorCallback(double dmin, double dmax);

    virtual std::string GetTile() const override;
    virtual ChVector2d GetDataRange() const override;
    virtual ChColor GetColor(unsigned int n) const override;

  private:
    ChColor m_base_color;
    double m_dmin;
    double m_dmax;
};

/// Predefined SPH coloring based on particle pressure.
class CH_FSI_API ParticlePressureColorCallback : public ChSphVisualizationVSG::ParticleColorCallback {
  public:
    ParticlePressureColorCallback(double pmin, double pmax, bool bimodal);

    virtual std::string GetTile() const override;
    virtual ChVector2d GetDataRange() const override;
    virtual ChColor GetColor(unsigned int n) const override;
    virtual bool IsBimodal() const override { return m_bimodal; }

  private:
    bool m_bimodal;
    ChColor m_base_color;
    ChColor m_base_color_pos;
    ChColor m_base_color_neg;
    double m_pmin;
    double m_pmax;
};

/// @} fsisph_visualization

}  // namespace sph
}  // namespace fsi
}  // namespace chrono
