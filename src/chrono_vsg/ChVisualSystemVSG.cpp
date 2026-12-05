// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2022 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// Screen capture code from https://github.com/vsg-dev/vsgExamples.git
//
// =============================================================================
// Radu Serban, Rainer Gericke
// =============================================================================

#include <algorithm>
#include <cstddef>
#include <cctype>
#include <sstream>
#include <iomanip>
#include <filesystem>

#include "chrono/utils/ChUtils.h"
#include "chrono/collision/bullet/ChCollisionUtilsBullet.h"

#include "chrono_vsg/ChVisualSystemVSG.h"
#include "chrono_vsg/impl/BaseGuiComponents.h"
#include "chrono_vsg/impl/BaseEventHandlers.h"
#include "chrono_vsg/impl/VSGnodes.h"
#include "chrono_vsg/impl/VSGvisitors.h"

using std::cout;
using std::cerr;
using std::endl;

namespace chrono {
namespace vsg3d {

// -----------------------------------------------------------------------------

class ChMainGuiVSG : public vsg::Inherit<vsg::Command, ChMainGuiVSG> {
  public:
    ChMainGuiVSG(ChVisualSystemVSG* app, vsg::ref_ptr<vsg::Options> options = {}, float tex_height = 64) : m_app(app), m_tex_height(tex_height) {
        // Create textures
        {
            auto texData = vsg::read_cast<vsg::Data>(m_app->m_logo_filename, options);
            m_app->m_logo_texture = vsgImGui::Texture::create_if(texData, texData);
        }

        for (const auto& cmap_files : ChColormap::GetFilenames()) {
            auto texData = vsg::read_cast<vsg::Data>(cmap_files.second.img_file, options);
            auto texture = vsgImGui::Texture::create_if(texData, texData);
            m_app->m_colormap_textures[cmap_files.first] = texture;
        }
    }

    // Textures must be compiled before we can use them for rendering
    void compile(vsg::Context& context) override {
        m_app->m_logo_texture->compile(context);
        for (const auto& cmap : m_app->m_colormap_textures)
            cmap.second->compile(context);
    }

    // Example here taken from the Dear ImGui comments (mostly)
    void record(vsg::CommandBuffer& cb) const override {
        // Display logo first, so GUI elements can cover it
        ImVec2 squareUV(1.0f, 1.0f);  // UV in the logo texture - usually rectangular

        if (m_app->m_show_logo) {
            const float sizey = m_tex_height;
            const float sizex = sizey * static_cast<float>(m_app->m_logo_texture->width) / m_app->m_logo_texture->height;
            const float pad = 10;

            // Copied from imgui_demo.cpp simple overlay
            ImGuiWindowFlags window_flags =
                ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;
            const ImGuiViewport* viewport = ImGui::GetMainViewport();
            ImVec2 work_pos = viewport->WorkPos;  // Use work area to avoid menu-bar/task-bar, if any!
            ImVec2 work_size = viewport->WorkSize;
            ImVec2 window_pos, window_pos_pivot;
            window_pos.x = work_pos.x + work_size.x - sizex - m_app->m_logo_pos.x() - pad;
            window_pos.y = work_pos.y + sizey + m_app->m_logo_pos.y() + pad;
            window_pos_pivot.x = 0.0f;
            window_pos_pivot.y = 1.0f;
            ImGui::SetNextWindowPos(window_pos, ImGuiCond_Always, window_pos_pivot);
            window_flags |= ImGuiWindowFlags_NoMove;
            ImGui::SetNextWindowBgAlpha(0.0f);  // Transparent background
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::Begin("vsgCS UI", nullptr, window_flags);

            // Display a rectangle from the VSG logo
            ImGui::Image(m_app->m_logo_texture->id(cb.deviceID), ImVec2(sizex, sizey), ImVec2(0.0f, 0.0f), squareUV);

            ImGui::End();
            ImGui::PopStyleVar();
        }

        // Render GUI
        if (m_app->m_show_gui) {
            for (auto& gui : m_app->m_gui) {
                if (gui->IsVisible())
                    gui->render(cb);
            }
        }
    }

    ChVisualSystemVSG* m_app;
    float m_tex_height;
};

class EventHandlerWrapper : public vsg::Inherit<vsg::Visitor, EventHandlerWrapper> {
  public:
    EventHandlerWrapper(std::shared_ptr<ChEventHandlerVSG> component, ChVisualSystemVSG* app) : m_component(component), m_app(app) {}

    void apply(vsg::KeyPressEvent& keyPress) override { m_component->process(keyPress); }
    void apply(vsg::KeyReleaseEvent& keyRelease) override { m_component->process(keyRelease); }
    void apply(vsg::ButtonPressEvent& buttonPress) override { m_component->process(buttonPress); }
    void apply(vsg::ButtonReleaseEvent& buttonRelease) override { m_component->process(buttonRelease); }
    void apply(vsg::MoveEvent& moveEvent) override { m_component->process(moveEvent); }
    void apply(vsg::TouchEvent& touchEvent) override { m_component->process(touchEvent); }
    void apply(vsg::FocusInEvent& focusIn) override { m_component->process(focusIn); }
    void apply(vsg::FocusOutEvent& focusOut) override { m_component->process(focusOut); }

  private:
    std::shared_ptr<ChEventHandlerVSG> m_component;
    ChVisualSystemVSG* m_app;
};

// -----------------------------------------------------------------------------

// Custom VertexIndexDraw variant that can request extra buffer usage flags (e.g., storage writes for GPU coloring)
class ChronoVertexIndexDraw : public vsg::Inherit<vsg::VertexIndexDraw, ChronoVertexIndexDraw> {
  public:
    ChronoVertexIndexDraw() = default;
    ChronoVertexIndexDraw(const vsg::VertexIndexDraw& rhs, const vsg::CopyOp& copyop = {}) : Inherit(rhs, copyop) {}
    ChronoVertexIndexDraw(const ChronoVertexIndexDraw& rhs, const vsg::CopyOp& copyop = {}) : Inherit(rhs, copyop), m_extraUsage(rhs.m_extraUsage) {}

    void setExtraUsage(VkBufferUsageFlags extraUsage) { m_extraUsage = extraUsage; }
    VkBufferUsageFlags getExtraUsage() const { return m_extraUsage; }

    void compile(vsg::Context& context) override {
        if (arrays.empty() || !indices)
            return;

        const auto deviceID = context.deviceID;

        bool requiresCreateAndCopy = !indices->buffer;
        if (!requiresCreateAndCopy) {
            if (indices->requiresCopy(deviceID)) {
                requiresCreateAndCopy = true;
            } else {
                for (auto& array : arrays) {
                    if (!array->buffer || array->requiresCopy(deviceID)) {
                        requiresCreateAndCopy = true;
                        break;
                    }
                }
            }
        }

        if (requiresCreateAndCopy) {
            // When the original VSG node only asked for vertex/index usage, rebuild the combined buffer with any
            // extra usage bits so compute shaders can write into the same allocation the renderer reads from
            // otherwise the color mapping wont be accurate for particles
            vsg::BufferInfoList combinedBufferInfos(arrays);
            combinedBufferInfos.push_back(indices);

            VkBufferUsageFlags usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT | m_extraUsage;
            createBufferAndTransferData(context, combinedBufferInfos, usage, VK_SHARING_MODE_EXCLUSIVE);
        }

        assignVulkanArrayData(deviceID, arrays, _vulkanData[deviceID]);
    }

  private:
    VkBufferUsageFlags m_extraUsage = 0;
};

class ReplaceVertexIndexDraw : public vsg::Inherit<vsg::Visitor, ReplaceVertexIndexDraw> {
  public:
    explicit ReplaceVertexIndexDraw(VkBufferUsageFlags extraUsage = 0) : m_extraUsage(extraUsage) {}

    vsg::ref_ptr<ChronoVertexIndexDraw> replaced_node;

    void apply(vsg::Object& object) override {
        if (replaced_node)
            return;
        object.traverse(*this);
    }

    void apply(vsg::Node& node) override {
        if (replaced_node)
            return;
        node.traverse(*this);
    }

    void apply(vsg::Group& group) override {
        if (replaced_node)
            return;
        for (auto& child : group.children) {
            if (!child)
                continue;

            if (auto vid = child.cast<vsg::VertexIndexDraw>()) {
                // Clone the original draw node but request extra usage flags so the rebuilt buffers support
                // compute shader writes (needed for GPU particle coloring!)
                auto chrono_vid = ChronoVertexIndexDraw::create(*vid);
                chrono_vid->setExtraUsage(m_extraUsage);
                for (auto& array : chrono_vid->arrays) {
                    if (array)
                        array->release();
                }
                if (chrono_vid->indices)
                    chrono_vid->indices->release();
                child = chrono_vid;
                replaced_node = chrono_vid;
                return;
            }

            child->accept(*this);
            if (replaced_node)
                return;
        }
    }

  private:
    VkBufferUsageFlags m_extraUsage;
};

// -----------------------------------------------------------------------------

struct Merge : public vsg::Inherit<vsg::Operation, Merge> {
    Merge(const vsg::Path& in_path,
          vsg::observer_ptr<vsg::Viewer> in_viewer,
          vsg::ref_ptr<vsg::Group> in_attachmentPoint,
          vsg::ref_ptr<vsg::Node> in_node,
          const vsg::CompileResult& in_compileResult)
        : path(in_path), viewer(in_viewer), attachmentPoint(in_attachmentPoint), node(in_node), compileResult(in_compileResult) {}

    vsg::Path path;
    vsg::observer_ptr<vsg::Viewer> viewer;
    vsg::ref_ptr<vsg::Group> attachmentPoint;
    vsg::ref_ptr<vsg::Node> node;
    vsg::CompileResult compileResult;

    void run() override {
        // cout << "Merge::run() path = " << path << ", " << attachmentPoint << ", " << node << endl;

        vsg::ref_ptr<vsg::Viewer> ref_viewer = viewer;
        if (ref_viewer) {
            updateViewer(*ref_viewer, compileResult);
        }

        attachmentPoint->addChild(node);
    }
};

struct LoadOperation : public vsg::Inherit<vsg::Operation, LoadOperation> {
    LoadOperation(vsg::ref_ptr<vsg::Viewer> in_viewer, vsg::ref_ptr<vsg::Group> in_attachmentPoint, const vsg::Path& in_filename, vsg::ref_ptr<vsg::Options> in_options)
        : viewer(in_viewer), attachmentPoint(in_attachmentPoint), filename(in_filename), options(in_options) {}

    vsg::observer_ptr<vsg::Viewer> viewer;
    vsg::ref_ptr<vsg::Group> attachmentPoint;
    vsg::Path filename;
    vsg::ref_ptr<vsg::Options> options;

    void run() override {
        vsg::ref_ptr<vsg::Viewer> ref_viewer = viewer;
        if (auto node = vsg::read_cast<vsg::Node>(filename, options)) {
            auto result = ref_viewer->compileManager->compile(node);
            if (result)
                ref_viewer->addUpdateOperation(Merge::create(filename, viewer, attachmentPoint, node, result));
        }
    }
};

// =============================================================================

ChVisualSystemVSG::ChVisualSystemVSG(int num_divs)
    : m_show_logo(true),
      m_logo_pos({10, 10}),
      m_logo_height(64),
      m_logo_filename(GetChronoDataFile("logo_chrono_alpha.png")),
      //
      m_yup(false),
      m_camera_up_vector(vsg::dvec3(0, 0, 1)),
      m_camera_trackball(true),
      m_capture_image(false),
      //
      m_sky_mode(SkyMode::NONE),
      m_skydome_sun_azimuth(1.15 * CH_PI),
      m_skybox_sun_azimuth(0.5 * CH_PI_2),
      m_skysphere_path("vsg/textures/vsg_skydome.jpg"),
      m_skybox_path("vsg/textures/vsg_skybox.ktx"),
      //
      m_use_shadows(false),
      m_use_fullscreen(false),
      //
      m_show_gui(true),
      m_show_base_gui(true),
      m_show_visibility_controls(true),
      //
      m_show_body_objs(true),
      m_show_link_objs(true),
      m_show_spring_dampers(true),
      m_show_fea_meshes(true),
      //
      m_show_collision(false),
      m_collision_color(ChColor(0.9f, 0.4f, 0.2f)),
      m_collision_color_changed(false),
      m_max_num_contacts(200),
      m_show_contact_normals(false),
      m_contact_normals_color(ChColor(0.16f, 0.96f, 0.23f)),
      m_contact_normals_color_changed(false),
      m_contact_normals_scale(1),
      m_show_contact_forces(false),
      m_contact_forces_color(ChColor(0.94f, 0.96f, 0.16f)),
      m_contact_forces_color_changed(false),
      m_contact_forces_scale(1),
      //
      m_show_abs_frame(false),
      m_show_ref_frames(false),
      m_show_com_frames(false),
      m_show_com_symbols(false),
      m_show_link_frames(false),
      //
      m_scale_multiplier(1),
      m_abs_frame_scale(1),
      m_ref_frame_scale(1),
      m_com_frame_scale(1),
      m_link_frame_scale(1),
      m_com_symbol_ratio(0.15),
      m_com_symbol_size_changed(false),
      //
      m_label_size(0.2),
      m_label_font_path("vsg/fonts/OpenSans-Bold.vsgb"),
      m_show_body_labels(false),
      m_show_link_labels(false),
      m_body_labels_color(ChColor(0.1f, 0.8f, 0.1f)),
      m_link_labels_color(ChColor(0.1f, 0.1f, 0.8f)),
      m_body_labels_scale(1),
      m_link_labels_scale(1),
      //
      m_frame_number(0),
      m_start_time(0),
      m_time_total(0),
      m_old_time(0),
      m_current_time(0),
      m_fps(0),
      m_target_render_fps(0),
      m_last_render_time(0) {
    // creation here allows to set entries before initialize
    m_pointpointScene = vsg::Switch::create();
    m_particleScene = vsg::Switch::create();
    m_visFixedScene = vsg::Switch::create();
    m_visMutableScene = vsg::Switch::create();
    m_collFixedScene = vsg::Switch::create();
    m_collMutableScene = vsg::Switch::create();
    m_contactNormalsScene = vsg::Switch::create();
    m_contactForcesScene = vsg::Switch::create();
    m_absFrameScene = vsg::Switch::create();
    m_refFrameScene = vsg::Switch::create();
    m_comFrameScene = vsg::Switch::create();
    m_comSymbolScene = vsg::Switch::create();
    m_bodyLabelScene = vsg::Switch::create();
    m_linkLabelScene = vsg::Switch::create();
    m_linkFrameScene = vsg::Switch::create();
    m_decoScene = vsg::Group::create();

    // set up defaults and read command line arguments to override them
    m_options = vsg::Options::create();
    m_options->paths = vsg::getEnvPaths("VSG_FILE_PATH");
    m_options->paths.push_back(GetChronoDataPath());

    m_options->setValue("image_format", vsg::CoordinateSpace::LINEAR);
    m_options->setValue("vertex_color_space", vsg::CoordinateSpace::sRGB);
    m_options->setValue("material_color_space", vsg::CoordinateSpace::LINEAR);

    // add vsgXchange's support for reading and writing 3rd party file formats, mandatory for chrono_vsg!
    m_options->add(vsgXchange::all::create());
    m_options->sharedObjects = vsg::SharedObjects::create();
    m_shapeBuilder = ShapeBuilder::create(m_options, num_divs);

    // vsg builder is used for particle visualization
    // for particles (spheres) we use Phong shaders only
    m_vsgBuilder = vsg::Builder::create();

    {
        // for COM symbols (quads) we want to use flat shaders without Z-buffering
        // we setup a custom flat shader set
        auto flatShaderSet = vsg::createFlatShadedShaderSet();
        auto depthStencilState = vsg::DepthStencilState::create();
        depthStencilState->depthTestEnable = VK_FALSE;
        flatShaderSet->defaultGraphicsPipelineStates.push_back(depthStencilState);
        m_options->shaderSets["flat"] = flatShaderSet;
    }
    {
        // for COM labels (dynamic text) we want to use text shaders without Z-buffering
        auto shaderSet = m_options->shaderSets["text"] = vsg::createTextShaderSet(m_options);
        auto depthStencilState = vsg::DepthStencilState::create();
        depthStencilState->depthTestEnable = VK_FALSE;
        shaderSet->defaultGraphicsPipelineStates.push_back(depthStencilState);
    }
    m_vsgBuilder->options = m_options;

    // default settings
    SetWindowTitle("");
    SetWindowSize(ChVector2i(800, 600));
    SetWindowPosition(ChVector2i(50, 50));
    SetCameraAngleDeg(40);
    SetLightIntensity(1.0);
    SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
#ifdef __APPLE__
    SetGuiFontSize(20.0);
#else
    SetGuiFontSize(13.0);
#endif
}

ChVisualSystemVSG::~ChVisualSystemVSG() {
    m_plugins.clear();
}

void ChVisualSystemVSG::SetOutputScreen(int screenNum) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetOutputScreen must be used before initialization!" << endl;
        return;
    }
    int maxNum = vsg::Device::maxNumDevices();
    cout << "Screens found: " << maxNum << endl;
    if (screenNum >= 0 && screenNum < maxNum) {
        m_screen_num = screenNum;
    } else {
        cerr << "Screen #" << screenNum << " cannot be used on this computer!" << endl;
        throw std::runtime_error("Screen #" + std::to_string(screenNum) + " cannot be used on this computer!");
    }
}

void ChVisualSystemVSG::EnableFullscreen(bool val) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::EnableFullscreen must be used before initialization!" << endl;
        return;
    }
    m_use_fullscreen = val;
}

size_t ChVisualSystemVSG::AddGuiComponent(std::shared_ptr<ChGuiComponentVSG> gc) {
    gc->m_vsys = this;
    m_gui.push_back(gc);
    return m_gui.size() - 1;
}

size_t ChVisualSystemVSG::AddGuiColorbar(const std::string& title, const ChVector2d& range, ChColormap::Type type, bool bimodal, float width) {
    auto gc = chrono_types::make_shared<ChColorbarGuiComponentVSG>(title, range, type, bimodal, width);
    gc->m_vsys = this;
    m_gui.push_back(gc);

    if (m_initialized)
        gc->Initialize();

    return m_gui.size() - 1;
}

std::shared_ptr<ChGuiComponentVSG> ChVisualSystemVSG::GetGuiComponent(size_t id) {
    return m_gui.at(id);
}

void ChVisualSystemVSG::SetBaseGuiVisibility(bool show_gui) {
    m_show_base_gui = show_gui;
    if (m_initialized)
        m_base_gui->SetVisibility(m_show_base_gui);
}

void ChVisualSystemVSG::ToggleBaseGuiVisibility() {
    m_show_base_gui = !m_show_base_gui;
    if (m_initialized)
        m_base_gui->SetVisibility(m_show_base_gui);
}

void ChVisualSystemVSG::AddEventHandler(std::shared_ptr<ChEventHandlerVSG> eh) {
    m_evhandler.push_back(eh);
}

void ChVisualSystemVSG::AddComputeCommands(vsg::ref_ptr<vsg::Commands> commands) {
    if (!commands || !m_computeCommandGraph || !m_viewer)
        return;

    // Schedule plugin compute work on the dedicated command graph so it executes before the render graph
    m_computeCommandGraph->addChild(commands);

    // Compile the incoming commands immediately to match current pipeline setup
    auto compileTraversal = vsg::CompileTraversal::create(*m_viewer);
    commands->accept(*compileTraversal);
}

void ChVisualSystemVSG::AttachPlugin(std::shared_ptr<ChVisualSystemVSGPlugin> plugin) {
    plugin->m_vsys = this;
    plugin->OnAttach();
    m_plugins.push_back(plugin);

    if (!m_initialized)
        return;

    plugin->OnInitialize();
    plugin->OnBindAssets();
    for (const auto& eh : plugin->m_evhandler) {
        auto evhandler_wrapper = EventHandlerWrapper::create(eh, this);
    }
}

void ChVisualSystemVSG::Quit() {
    m_viewer->close();
}

void ChVisualSystemVSG::SetGuiFontSize(float size) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetGuiFontSize can only be called before initialization!" << endl;
        return;
    }
    m_gui_font_size = size;
}

void ChVisualSystemVSG::SetWindowSize(const ChVector2i& size) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetWindowSize can only be called before initialization!" << endl;
        return;
    }
    m_windows_width = size[0];
    m_windows_height = size[1];
}

void ChVisualSystemVSG::SetWindowSize(int width, int height) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetWindowSize can only be called before initialization!" << endl;
        return;
    }
    m_windows_width = width;
    m_windows_height = height;
}

void ChVisualSystemVSG::SetWindowPosition(const ChVector2i& pos) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetWindowPosition can only be called before initialization!" << endl;
        return;
    }
    m_windows_x = pos[0];
    m_windows_y = pos[1];
}

void ChVisualSystemVSG::SetWindowPosition(int from_left, int from_top) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetWindowPosition can only be called before initialization!" << endl;
        return;
    }
    m_windows_x = from_left;
    m_windows_y = from_top;
}

void ChVisualSystemVSG::SetWindowTitle(const std::string& title) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetWindowTitle can only be called before initialization!" << endl;
        return;
    }
    m_windows_title = title;
}

void ChVisualSystemVSG::SetSkyBoxTexture(const std::string& filename, double sun_azimuth) {
    m_skybox_path = filename;
    m_skybox_sun_azimuth = sun_azimuth;
}

void ChVisualSystemVSG::SetSkyDomeTexture(const std::string& filename, double sun_azimuth) {
    m_skysphere_path = filename;
    m_skydome_sun_azimuth = sun_azimuth;
}

void ChVisualSystemVSG::EnableSkyTexture(SkyMode mode) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::EnableSkyTexture can only be called before initialization!" << endl;
        return;
    }
    m_sky_mode = mode;
}

int ChVisualSystemVSG::AddCamera(const ChVector3d& pos, ChVector3d targ) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::AddCamera can only be called before initialization!" << endl;
        return 1;
    }

    ChVector3d test = pos - targ;
    if (test.Length() == 0.0) {
        cerr << "Function ChVisualSystemVSG::AddCamera Camera Pos and Target cannot be identical!" << endl;
        cerr << "  pos    = { " << pos.x() << " ; " << pos.y() << " ; " << pos.z() << " }" << endl;
        cerr << "  target = { " << targ.x() << " ; " << targ.y() << " ; " << targ.z() << " }" << endl;
        throw std::runtime_error("Function ChVisualSystemVSG::AddCamera Camera Pos and Target cannot be identical!");
    }
    if (m_yup) {
        if (pos.x() == 0.0 && pos.z() == 0.0) {
            cout << "Function ChVisualSystemVSG::AddCamera Line of sight is parallel to up-vector! -> Corrected!!" << endl;
            m_vsg_cameraEye = vsg::dvec3(pos.x() + 1.0, pos.y(), pos.z() + 1.0);
        } else {
            m_vsg_cameraEye = vsg::dvec3(pos.x(), pos.y(), pos.z());
        }
    } else {
        if (pos.x() == 0.0 && pos.y() == 0.0) {
            cout << "Function ChVisualSystemVSG::AddCamera Line of sight is parallel to up-vector! -> Corrected!!" << endl;
            m_vsg_cameraEye = vsg::dvec3(pos.x() + 1.0, pos.y() + 1.0, pos.z());
        } else {
            m_vsg_cameraEye = vsg::dvec3(pos.x(), pos.y(), pos.z());
        }
    }
    m_vsg_cameraTarget = vsg::dvec3(targ.x(), targ.y(), targ.z());

    return 0;
}

void ChVisualSystemVSG::SetCameraPosition(int id, const ChVector3d& pos) {
    m_lookAt->eye = vsg::dvec3(pos.x(), pos.y(), pos.z());
}

void ChVisualSystemVSG::SetCameraTarget(int id, const ChVector3d& target) {
    m_lookAt->center = vsg::dvec3(target.x(), target.y(), target.z());
}

void ChVisualSystemVSG::SetCameraPosition(const ChVector3d& pos) {
    m_lookAt->eye = vsg::dvec3(pos.x(), pos.y(), pos.z());
}

void ChVisualSystemVSG::SetCameraTarget(const ChVector3d& target) {
    m_lookAt->center = vsg::dvec3(target.x(), target.y(), target.z());
}

ChVector3d ChVisualSystemVSG::GetCameraPosition() const {
    const auto& p = m_lookAt->eye;
    return ChVector3d(p.x, p.y, p.z);
}

ChVector3d ChVisualSystemVSG::GetCameraTarget() const {
    const auto& p = m_lookAt->center;
    return ChVector3d(p.x, p.y, p.z);
}

void ChVisualSystemVSG::SetCameraVertical(CameraVerticalDir upDir) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetCameraVertical can only be called before initialization!" << endl;
        return;
    }
    switch (upDir) {
        case CameraVerticalDir::Y:
            m_camera_up_vector = vsg::dvec3(0, 1, 0);
            m_yup = true;
            break;
        case CameraVerticalDir::Z:
            m_camera_up_vector = vsg::dvec3(0, 0, 1);
            m_yup = false;
            break;
    }
}

void ChVisualSystemVSG::SetLightIntensity(float intensity) {
    m_light_intensity = ChClamp(intensity, 0.0f, 1.0f);
}

void ChVisualSystemVSG::SetLightDirection(double azimuth, double elevation) {
    if (m_initialized) {
        cerr << "Function ChVisualSystemVSG::SetLightDirection can only be called before initialization!" << endl;
        return;
    }
    m_azimuth = ChClamp(azimuth, 0.0, CH_2PI);
    m_elevation = ChClamp(elevation, -CH_PI_2, CH_PI_2);
}

void ChVisualSystemVSG::Initialize() {
    if (m_initialized)
        return;

    // Let any plugins perform pre-initialization operations
    for (auto& plugin : m_plugins)
        plugin->OnInitialize();

    auto builder = vsg::Builder::create();
    builder->options = m_options;

    auto windowTraits = vsg::WindowTraits::create();
    windowTraits->windowTitle = m_windows_title;
    windowTraits->width = m_windows_width;
    windowTraits->height = m_windows_height;
    windowTraits->x = m_windows_x;
    windowTraits->y = m_windows_y;
    windowTraits->debugLayer = false;
    windowTraits->deviceExtensionNames = {VK_KHR_MULTIVIEW_EXTENSION_NAME, VK_KHR_MAINTENANCE2_EXTENSION_NAME, VK_KHR_CREATE_RENDERPASS_2_EXTENSION_NAME,
                                          VK_KHR_DEPTH_STENCIL_RESOLVE_EXTENSION_NAME};
    windowTraits->swapchainPreferences.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    windowTraits->swapchainPreferences.presentMode = VK_PRESENT_MODE_IMMEDIATE_KHR;
    windowTraits->depthImageUsage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    windowTraits->fullscreen = m_use_fullscreen;
    windowTraits->screenNum = m_screen_num;

    // The label font is the first file read from the Chrono data directory, which also provides the shaders and GUI
    // textures, so stop here if it cannot be found
    m_label_font = vsg::read_cast<vsg::Font>(m_label_font_path, m_options);
    if (!m_label_font) {
        std::string search_paths;
        for (const auto& path : m_options->paths)
            search_paths += " '" + path.string() + "'";
        std::string msg = "ChVisualSystemVSG: cannot read font file '" + m_label_font_path + "' (search paths:" + search_paths +
                          "). Call SetChronoDataPath with the Chrono data directory before creating the visual system.";
        cerr << "Error: " << msg << endl;
        throw std::runtime_error(msg);
    }

    m_scene = vsg::Group::create();

    double radius = 50.0;
    vsg::dbox bound;

    if (m_sky_mode == SkyMode::DOME) {
        vsg::Path fileName(m_skysphere_path);
        auto skyPtr = createSkysphere(fileName, m_options, m_skydome_sun_azimuth - m_azimuth, m_yup);
        if (skyPtr)
            m_scene->addChild(skyPtr);
    } else if (m_sky_mode == SkyMode::BOX) {
        vsg::Path fileName(m_skybox_path);
        auto skyPtr = createSkybox(fileName, m_options, m_skybox_sun_azimuth - m_azimuth, m_yup);
        if (skyPtr)
            m_scene->addChild(skyPtr);
    }

    auto ambientLight = vsg::AmbientLight::create();
    ambientLight->name = "ambient";
    ambientLight->color.set(1.0f, 1.0f, 1.0f);
    ambientLight->intensity = 0.1f * m_light_intensity;  // before sRGB

    auto directionalLight = vsg::DirectionalLight::create();
    directionalLight->name = "sun light";
    directionalLight->color.set(1.0f, 1.0f, 1.0f);
    directionalLight->intensity = vsg::linear_to_sRGB(m_light_intensity);
    if (m_use_shadows) {
        uint32_t numShadowsPerLight = 10;
        auto shadowSettings = vsg::HardShadows::create(numShadowsPerLight);
        directionalLight->shadowSettings = shadowSettings;
        directionalLight->intensity = 0.8f * m_light_intensity;  // try to avoid saturation due to additional lights
    }

    double se = std::sin(m_elevation);
    double ce = std::cos(m_elevation);
    double sa = std::sin(m_azimuth);
    double ca = std::cos(m_azimuth);
    if (m_yup)
        directionalLight->direction.set(-ce * ca, -se, +ce * sa);
    else
        directionalLight->direction.set(-ce * ca, -ce * sa, -se);

    /* Head Light, moves with camera orientation
    auto absoluteTransform = vsg::AbsoluteTransform::create();
    absoluteTransform->addChild(ambientLight);
    absoluteTransform->addChild(directionalLight);
    m_scene->addChild(absoluteTransform);
     */
    // Directional (Sun) Light, moves with object orientation
    m_scene->addChild(ambientLight);
    m_scene->addChild(directionalLight);
    if (m_use_shadows) {
        // helper light to improve quality of the dark side
        auto overheadLight = vsg::DirectionalLight::create();
        overheadLight->name = "head light";
        overheadLight->color.set(1.0f, 1.0f, 1.0f);
        overheadLight->intensity = 0.2f * m_light_intensity;
        if (m_yup)
            overheadLight->direction.set(-ce * ca, -se, -ce * sa);
        else
            overheadLight->direction.set(-ce * ca, -ce * sa, -se);
        auto absoluteTransform = vsg::AbsoluteTransform::create();
        absoluteTransform->addChild(overheadLight);
        m_scene->addChild(absoluteTransform);
    }
    m_scene->addChild(m_pointpointScene);
    m_scene->addChild(m_particleScene);
    m_scene->addChild(m_visFixedScene);
    m_scene->addChild(m_visMutableScene);
    m_scene->addChild(m_collFixedScene);
    m_scene->addChild(m_collMutableScene);
    m_scene->addChild(m_contactNormalsScene);
    m_scene->addChild(m_contactForcesScene);
    m_scene->addChild(m_absFrameScene);
    m_scene->addChild(m_refFrameScene);
    m_scene->addChild(m_comFrameScene);
    m_scene->addChild(m_comSymbolScene);
    m_scene->addChild(m_bodyLabelScene);
    m_scene->addChild(m_linkLabelScene);
    m_scene->addChild(m_linkFrameScene);
    m_scene->addChild(m_decoScene);

    // Let any plugins perform pre-bind operations
    for (auto& plugin : m_plugins)
        plugin->OnBindAssets();

    BindAll();
    CreateContacts();

    // create the viewer and assign window(s) to it
    m_viewer = vsg::Viewer::create();

    m_window = vsg::Window::create(windowTraits);
    if (!m_window) {
        cerr << "Error: ChVisualSystemVSG: could not create window." << endl;
        throw std::runtime_error("ChVisualSystemVSG: could not create window");
    }

    ////auto& limits = m_window->getOrCreatePhysicalDevice()->getProperties().limits;  // VkPhysicalDeviceLimits
    const auto& prop = m_window->getOrCreatePhysicalDevice()->getProperties();

    if (m_verbose) {
        cout << "----------------------------------------------------" << endl;
        cout << "* Chrono::VSG Vulkan Scene Graph 3D-Visualization" << endl;
        cout << "* GPU Name: " << prop.deviceName << endl;
        switch (prop.deviceType) {
            default:
            case VK_PHYSICAL_DEVICE_TYPE_OTHER:
                cout << "* GPU Type: VK_PHYSICAL_DEVICE_TYPE_OTHER" << endl;
                break;
            case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
                cout << "* GPU Type: VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU" << endl;
                break;
            case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
                cout << "* GPU Type: VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU" << endl;
                break;
            case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
                cout << "* GPU Type: VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU" << endl;
                break;
            case VK_PHYSICAL_DEVICE_TYPE_CPU:
                cout << "* GPU Type: VK_PHYSICAL_DEVICE_TYPE_CPU" << endl;
                break;
        }
        cout << "* Vulkan Version: " << VK_VERSION_MAJOR(VK_HEADER_VERSION_COMPLETE) << "." << VK_VERSION_MINOR(VK_HEADER_VERSION_COMPLETE) << "."
             << VK_API_VERSION_PATCH(VK_HEADER_VERSION_COMPLETE) << endl;
        cout << "* Vulkan Scene Graph Version: " << VSG_VERSION_STRING << endl;
        cout << "* Graphic Output Possible on: " << vsg::Device::maxNumDevices() << " Screens." << endl;
        cout << "----------------------------------------------------" << endl;
    }

    m_window->clearColor() = vsg::vec4CHLinear(m_background_color, 1.0f);
    m_viewer->addWindow(m_window);

    // set up the camera
    m_lookAt = vsg::LookAt::create(m_vsg_cameraEye, m_vsg_cameraTarget, m_camera_up_vector);

    double nearFarRatio = 0.001;
    auto perspective = vsg::Perspective::create(m_camera_angle_deg, static_cast<double>(m_window->extent2D().width) / static_cast<double>(m_window->extent2D().height),
                                                nearFarRatio * radius, radius * 10.0);

    m_vsg_camera = vsg::Camera::create(perspective, m_lookAt, vsg::ViewportState::create(m_window->extent2D()));

    // default sets automatic directional light
    // auto renderGraph = vsg::RenderGraph::create(m_window, m_view);
    // switches off automatic directional light setting

    m_renderGraph = vsg::createRenderGraphForView(m_window, m_vsg_camera, m_scene, VK_SUBPASS_CONTENTS_INLINE, false);
    // extend for separate render and compute graphs
    m_renderCommandGraph = vsg::CommandGraph::create(m_window, m_renderGraph);
    m_computeCommandGraph = vsg::CommandGraph::create(m_window);

    // Initialize ImGui.
    // Load the default GUI window layout from the Chrono data directory, but never save the layout (no ImGui ini file).
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    ImGui::LoadIniSettingsFromDisk(GetChronoDataFile("vsg/imgui.ini").c_str());

#ifdef __APPLE__
    // application runs on retina display by default (window 800*600 generates a viewport 1600*1200)
    // there can be reasons to switch to standard resolution
    // 1) there is no retina display
    // 2) standard resolution is demanded by MacOS (in our Irrlicht/VSG examples), set in the app bundle
    // in this case the desired font size is too big. We take the standard font instead.
    if (m_window->traits()->width != m_window->extent2D().width) {
#endif
        auto foundFontFile = vsg::findFile("vsg/fonts/Ubuntu_Mono/UbuntuMono-Regular.ttf", m_options);
        if (foundFontFile) {
            // convert native filename to UTF8 string that is compatible with ImuGUi.
            std::string c_fontFile = foundFontFile.string();

            // read the font via ImGui, which will then be current when vsgImGui::RenderImGui initializes the rest of
            // ImGui/Vulkan below
            ImGuiIO& io = ImGui::GetIO();
            auto imguiFont = io.Fonts->AddFontFromFileTTF(c_fontFile.c_str(), m_gui_font_size);
            if (!imguiFont) {
                std::string msg = "ChVisualSystemVSG: cannot load GUI font file '" + c_fontFile + "'";
                cerr << "Error: " << msg << endl;
                throw std::runtime_error(msg);
            }
        }
#ifdef __APPLE__
    } else {
        m_logo_height /= 2.0f;
        // ignore loadable ttf font
        cout << "App runs with standard resolution on the Mac. Font size setting ignored." << endl;
    }
#endif

    auto renderImGui = vsgImGui::RenderImGui::create(m_window, ChMainGuiVSG::create(this, m_options, m_logo_height));
    m_renderGraph->addChild(renderImGui);

    // Use the ImGui dark (default) style, with adjusted transparency
    ImGui::StyleColorsDark();
    auto& style = ImGui::GetStyle();
    ImVec4 bg_color = style.Colors[ImGuiCol_WindowBg];
    bg_color.w = 0.75f;
    style.Colors[ImGuiCol_WindowBg] = bg_color;
    style.Colors[ImGuiCol_ChildBg] = bg_color;
    style.Colors[ImGuiCol_TitleBg] = bg_color;

    // Create main GUI window
    m_base_gui = chrono_types::make_shared<ChBaseGuiComponentVSG>(this);
    m_base_gui->SetVisibility(m_show_base_gui);
    AddGuiComponent(m_base_gui);

    // Add the camera info GUI component (initially invisible)
    m_camera_gui = AddGuiComponent(chrono_types::make_shared<ChCameraGuiComponentVSG>(this));

    // ImGui events shall have priority to other events
    m_viewer->addEventHandler(vsgImGui::SendEventsToImGui::create());

    // Add the base keyboard event handler
    auto base_kbhandler = chrono_types::make_shared<ChBaseEventHandlerVSG>(this);
    auto base_kbhandler_wrapper = EventHandlerWrapper::create(base_kbhandler, this);

    m_viewer->addEventHandler(base_kbhandler_wrapper);

    // Add all user-specified event handlers
    for (const auto& eh : m_evhandler) {
        auto evhandler_wrapper = EventHandlerWrapper::create(eh, this);
        m_viewer->addEventHandler(evhandler_wrapper);
    }

    // Let any plugins add their event handlers
    for (auto& plugin : m_plugins) {
        for (const auto& eh : plugin->m_evhandler) {
            auto evhandler_wrapper = EventHandlerWrapper::create(eh, this);
        }
    }

    // Add event handler for window close events
    m_viewer->addEventHandler(vsg::CloseHandler::create(m_viewer));

    // Add event handler for mouse camera view manipulation
    if (m_camera_trackball)
        m_viewer->addEventHandler(vsg::Trackball::create(m_vsg_camera));

    // assign both compute and render command graphs to the viewer
    m_viewer->assignRecordAndSubmitTaskAndPresentation({m_computeCommandGraph, m_renderCommandGraph});

    // Assign a CompileTraversal to the Builders that will compile for all the views assigned to the viewer.
    // Must be done after Viewer.assignRecordAndSubmitTasksAndPresentations()
    auto compileTraversal = vsg::CompileTraversal::create(*m_viewer);
    m_shapeBuilder->assignCompileTraversal(compileTraversal);
    m_vsgBuilder->assignCompileTraversal(compileTraversal);
    vsg::ref_ptr<vsg::ResourceHints> resourceHints;
    if (!resourceHints) {
        // To help reduce the number of vsg::DescriptorPool that need to be allocated we'll provide a minimum
        // requirement via ResourceHints.
        resourceHints = vsg::ResourceHints::create();
        resourceHints->numDescriptorSets = 256;
        resourceHints->descriptorPoolSizes.push_back(VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 256});
    }

    m_viewer->compile(resourceHints);

    // Create contact creation handler
    m_contact_creator = chrono_types::make_shared<CreateContactsVSG>(this);

    // Prepare reading 3d files
    m_loadThreads = vsg::OperationThreads::create(m_numThreads, m_viewer->status);

    // Let all GUI components initialize themselves
    for (auto& gui : m_gui)
        gui->Initialize();

    m_initialized = true;
}

bool ChVisualSystemVSG::Run() {
    return m_viewer->active();
}

void ChVisualSystemVSG::Render() {
    // Frame rate limiting - decouples the simulation time step from the rendering frame rate and reduces cpu overhead
    // if set to 0, no frame rate limiting is applied
    if (m_target_render_fps > 0 && m_frame_number > 0) {
        m_timer_render.stop();
        double elapsed = m_timer_render();
        double min_frame_time = 1.0 / m_target_render_fps;

        if (elapsed < min_frame_time) {
            // Not enough wall-clock time passed - skip this frame entirely
            m_timer_render.start();
            ChVisualSystem::Render();
            return;
        }
        // Frame gate passed - timer already stopped, will be reset/started at bottom
    }

    if (m_write_images && m_frame_number > 0) {
        // Zero-pad frame numbers in file names for postprocessing
        std::ostringstream filename;
        filename << m_image_dir << "/img_" << std::setw(5) << std::setfill('0') << m_frame_number << ".png";
        WriteImageToFile(filename.str());
    }

    if (m_frame_number == 0)
        m_start_time = double(clock()) / double(CLOCKS_PER_SEC);

    // Let any plugins perform pre-rendering operations
    for (auto& plugin : m_plugins)
        plugin->OnRender();

    Update();

    if (!m_viewer->advanceToNextFrame()) {
        return;
    }

    // Let the viewer handle any events
    m_viewer->handleEvents();

    m_viewer->update();

    // Dynamic data transfer CPU->GPU for COM symbol size and body labels
    // Only update if COM symbols are actually visible to avoid unnecessary cpu to gpu data transfers
    // otherwise this is effectively marking dirty even if the symbols are hidden! (extra work)
    if (m_show_com_symbols || m_show_body_labels) {
        std::vector<ChVector3d> c_pos;
        for (auto sys : m_systems)
            CollectActiveBodyCOMPositions(sys->GetAssembly(), c_pos);

        if (m_show_com_symbols && !c_pos.empty()) {
            BindCOMSymbols(c_pos);

            auto symbol_size = m_scale_multiplier * m_com_frame_scale * m_com_symbol_ratio;
            ConvertPositions(c_pos, m_com_symbol_positions, symbol_size);
            m_com_symbol_positions->dirty();

            if (m_com_symbol_size_changed) {
                m_com_symbol_vertices->set(0, vsg::vec3(-symbol_size / 2, -symbol_size / 2, 0));
                m_com_symbol_vertices->set(1, vsg::vec3(+symbol_size / 2, -symbol_size / 2, 0));
                m_com_symbol_vertices->set(2, vsg::vec3(+symbol_size / 2, +symbol_size / 2, 0));
                m_com_symbol_vertices->set(3, vsg::vec3(-symbol_size / 2, +symbol_size / 2, 0));
                m_com_symbol_vertices->dirty();
                m_com_symbol_size_changed = false;
            }
        }

        if (m_show_body_labels && !c_pos.empty()) {
            BindBodyLabels();

            auto label_size = m_body_labels_scale * m_label_size;

            for (size_t iPos = 0; iPos < c_pos.size(); iPos++) {
                m_body_labels_layout[iPos]->horizontal = vsg::vec3(label_size, 0, 0);
                m_body_labels_layout[iPos]->vertical = vsg::vec3(0, label_size, 0);
                m_body_labels_layout[iPos]->position = vsg::vec3(c_pos[iPos].x(), c_pos[iPos].y() - label_size / 2, c_pos[iPos].z());
                m_body_labels_layout[iPos]->color = vsg::vec4CHLinear(m_body_labels_color, 1.0f);
                m_body_labels_text[iPos]->setup(0, m_options);
            }
        }
    }

    // Dynamic data transfer CPU->GPU for link labels
    // Only update if link labels are actually visible to avoid expensive CPU work - the !m_link_labels_empty test
    // doesn't condition this code comprehensively. If the link labels are empty, the for loop won't run, but the
    // CollectLinkFramePositions will still be called needlessly.
    if (m_show_link_labels) {
        std::vector<ChVector3d> c_pos;
        for (auto sys : m_systems)
            CollectLinkFramePositions(sys->GetAssembly(), c_pos);

        if (!c_pos.empty()) {
            BindLinkLabels();

            auto label_size = m_link_labels_scale * m_label_size;

            for (size_t iPos = 0; iPos < c_pos.size(); iPos++) {
                m_link_labels_layout[iPos]->horizontal = vsg::vec3(label_size, 0, 0);
                m_link_labels_layout[iPos]->vertical = vsg::vec3(0, label_size, 0);
                m_link_labels_layout[iPos]->position = vsg::vec3(c_pos[iPos].x(), c_pos[iPos].y() - label_size / 2, c_pos[iPos].z());
                m_link_labels_layout[iPos]->color = vsg::vec4CHLinear(m_link_labels_color, 1.0f);
                m_link_labels_text[iPos]->setup(0, m_options);
            }
        }
    }

    // Dynamic data transfer CPU->GPU for line models
    if (m_collision_color_changed) {
        for (const auto& colors : m_collision_colors) {
            for (auto& c : *colors)
                c = vsg::vec4CH(m_collision_color);
            colors->dirty();
        }
        m_collision_color_changed = false;
    }

    // Dynamic data transfer for contact colors
    if (m_contact_normals_color_changed) {
        for (const auto& colors : m_contact_normals_colors) {
            for (auto& c : *colors)
                c = vsg::vec3CH(m_contact_normals_color);
            colors->dirty();
        }
        m_contact_normals_color_changed = false;
    }

    if (m_contact_forces_color_changed) {
        for (const auto& colors : m_contact_forces_colors) {
            for (auto& c : *colors)
                c = vsg::vec3CH(m_contact_forces_color);
            colors->dirty();
        }
        m_contact_forces_color_changed = false;
    }

    // Update particle transforms and colors not supplied by a compute shader.
    if (!m_clouds.empty()) {
        auto hide_pos = m_lookAt->eye - (m_lookAt->center - m_lookAt->eye) * 0.1;
        for (const auto& cloud : m_clouds) {
            if (cloud.dynamic_positions) {
                // Write particle positions in bulk via raw pointers to avoid per-element temporary objects
                const size_t count = cloud.positions->size();
                auto* pos_data = cloud.positions->data();

                for (size_t k = 0; k < count; ++k) {
                    if (cloud.pcloud->IsVisible(static_cast<unsigned int>(k))) {
                        const auto& src = cloud.pcloud->GetParticlePos(static_cast<unsigned int>(k));
                        pos_data[k].set(static_cast<float>(src.x()), static_cast<float>(src.y()), static_cast<float>(src.z()));
                    } else {
                        pos_data[k] = hide_pos;
                    }
                }
                cloud.positions->dirty();
            }
            if (cloud.dynamic_colors && !cloud.use_compute_colors) {
                unsigned int k = 0;
                for (auto& color : *cloud.colors)
                    color = vsg::vec4CH(cloud.pcloud->GetVisualColor(k++));
                cloud.colors->dirty();
            }
        }
    }

    // Dynamic data transfer CPU->GPU for deformable meshes
    // To speed up cpu-gpu - treat ChVector3d arrays as contiguous arrays for bulk conversion over to gpu
    for (auto& def_mesh : m_def_meshes) {
        if (def_mesh.dynamic_vertices) {
            const auto& new_vertices = def_mesh.mesh_soup ? def_mesh.trimesh->GetFaceVertices() : def_mesh.trimesh->GetCoordsVertices();
            assert(def_mesh.vertices->size() == new_vertices.size());

            const size_t count = new_vertices.size();
            if (count > 0) {
                // ChVector3d stores 3 doubles contiguously, cast to raw double* and float* with less overhead
                const double* src_ptr = new_vertices[0].data();
                float* dst_ptr = reinterpret_cast<float*>(def_mesh.vertices->data());

                // convert 3*count doubles to floats with tight loop
                const size_t total_components = count * 3;
                for (size_t i = 0; i < total_components; ++i) {
                    dst_ptr[i] = static_cast<float>(src_ptr[i]);
                }

                def_mesh.vertices->dirty();
            }
        }

        if (def_mesh.dynamic_normals) {
            const auto& new_normals = def_mesh.mesh_soup ? def_mesh.trimesh->GetFaceNormals() : def_mesh.trimesh->GetAverageNormals();
            assert(def_mesh.normals->size() == new_normals.size());

            const size_t count = new_normals.size();
            if (count > 0) {
                const double* src_ptr = new_normals[0].data();
                float* dst_ptr = reinterpret_cast<float*>(def_mesh.normals->data());

                const size_t total_components = count * 3;
                for (size_t i = 0; i < total_components; ++i) {
                    dst_ptr[i] = static_cast<float>(src_ptr[i]);
                }

                def_mesh.normals->dirty();
            }
        }

        // TODO: - could be converted to the VSG compute shader which particles use, but would only benefit with
        // large meshes when this loop is significant compared to the rest of the frame time
        if (def_mesh.dynamic_colors) {
            const auto& new_colors = def_mesh.mesh_soup ? def_mesh.trimesh->GetFaceColors() : def_mesh.trimesh->GetCoordsColors();
            assert(def_mesh.colors->size() == new_colors.size());

            const size_t count = new_colors.size();
            if (count > 0) {
                // ChColor is 12 bytes (3 floats), but need to give to the gpu with vec4 (16 bytes) for alignment
                // copy element-wise with manual unroll
                const ChColor* src_ptr = new_colors.data();
                float* dst_ptr = reinterpret_cast<float*>(def_mesh.colors->data());

                // Manual unroll (RGBA = 4 components)
                for (size_t k = 0; k < count; ++k) {
                    const size_t idx = k * 4;
                    dst_ptr[idx + 0] = src_ptr[k].R;
                    dst_ptr[idx + 1] = src_ptr[k].G;
                    dst_ptr[idx + 2] = src_ptr[k].B;
                    dst_ptr[idx + 3] = 1.0f;  // Alpha channel (ChColor has no transparency)
                }
                def_mesh.colors->dirty();
            }
        }
    }

    m_viewer->recordAndSubmit();

    if (m_capture_image) {
        ExportScreenImage();
        m_capture_image = false;
    }

    m_viewer->present();
    m_frame_number++;

    if (m_frame_number > 1) {
        m_timer_render.stop();
        m_time_total = .5 * m_timer_render() + .5 * m_time_total;
        m_current_time = m_time_total;
        m_current_time = m_current_time * 0.5 + m_old_time * 0.5;
        m_old_time = m_current_time;
        m_fps = 1.0 / m_current_time;
    }

    ChVisualSystem::Render();

    m_timer_render.reset();
    m_timer_render.start();
}

void ChVisualSystemVSG::SetBodyObjVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_visFixedScene->children) {
        ObjectType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == ObjectType::BODY && (c_tag == tag || tag == -1))
            child.mask = vis;
    }

    for (auto& child : m_visMutableScene->children) {
        ObjectType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == ObjectType::BODY && (c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetLinkObjVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_visFixedScene->children) {
        ObjectType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == ObjectType::LINK && (c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetFeaMeshVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_visMutableScene->children) {
        ObjectType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == ObjectType::FEA && (c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetSpringVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_pointpointScene->children) {
        PointPointType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == PointPointType::SPRING && (c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetSegmentVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_pointpointScene->children) {
        PointPointType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == PointPointType::SEGMENT && (c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetParticleCloudVisibility(bool vis, int tag) {
    // Remember requested visibility even before the scene graph is constructed so late clouds inherit it
    // otherwise it causes issues with clouds added after initialization
    if (tag == -1) {
        m_default_cloud_visibility = vis;
        m_cloud_visibility_overrides.clear();
    } else {
        m_cloud_visibility_overrides[tag] = vis;
    }

    if (!m_initialized)
        return;

    for (auto& child : m_particleScene->children) {
        int c_tag;
        if (!child.node->getValue("Tag", c_tag))
            continue;

        if (tag == -1) {
            // Apply the stored preference to every cloud when toggling the global state
            child.mask = GetDesiredCloudVisibility(c_tag);
        } else if (c_tag == tag) {
            child.mask = vis;
        }
    }
}

bool ChVisualSystemVSG::GetDesiredCloudVisibility(int tag) const {
    // Resolve the desired visibility using the tag override, falling back to global default
    auto it = m_cloud_visibility_overrides.find(tag);
    if (it != m_cloud_visibility_overrides.end())
        return it->second;
    return m_default_cloud_visibility;
}

void ChVisualSystemVSG::SetCollisionVisibility(bool vis, int tag) {
    m_show_collision = vis;

    if (!m_initialized)
        return;

    for (auto& child : m_collFixedScene->children) {
        int c_tag;
        child.node->getValue("Tag", c_tag);
        if (c_tag == tag || tag == -1)
            child.mask = vis;
    }

    for (auto& child : m_collMutableScene->children) {
        int c_tag;
        child.node->getValue("Tag", c_tag);
        if (c_tag == tag || tag == -1)
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetCollisionColor(const ChColor& color) {
    m_collision_color = color;

    if (m_initialized)
        m_collision_color_changed = true;
}

void ChVisualSystemVSG::SetContactNormalsVisibility(bool vis, int tag) {
    m_show_contact_normals = vis;

    if (!m_initialized)
        return;

    for (auto& child : m_contactNormalsScene->children) {
        int c_tag;
        child.node->getValue("Tag", c_tag);
        if (c_tag == tag || tag == -1)
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetContactNormalsColor(const ChColor& color) {
    m_contact_normals_color = color;

    if (m_initialized)
        m_contact_normals_color_changed = true;
}

void ChVisualSystemVSG::SetContactNormalsScale(double length) {
    m_contact_normals_scale = length;
}

void ChVisualSystemVSG::SetContactForcesVisibility(bool vis, int tag) {
    m_show_contact_forces = vis;

    if (!m_initialized)
        return;

    for (auto& child : m_contactForcesScene->children) {
        int c_tag;
        child.node->getValue("Tag", c_tag);
        if (c_tag == tag || tag == -1)
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetContactForcesColor(const ChColor& color) {
    m_contact_forces_color = color;

    if (m_initialized)
        m_contact_forces_color_changed = true;
}

void ChVisualSystemVSG::SetContactForcesScale(double length) {
    m_contact_forces_scale = length;
}

void ChVisualSystemVSG::SetAbsFrameScale(double axis_length) {
    m_abs_frame_scale = axis_length;
}

void ChVisualSystemVSG::ToggleAbsFrameVisibility() {
    m_show_abs_frame = !m_show_abs_frame;

    if (m_initialized) {
        for (auto& child : m_absFrameScene->children)
            child.mask = m_show_abs_frame;
    }
}

void ChVisualSystemVSG::SetRefFrameScale(double axis_length) {
    m_ref_frame_scale = axis_length;
}

void ChVisualSystemVSG::SetRefFrameVisibility(bool vis, int tag) {
    m_show_ref_frames = vis;

    if (!m_initialized)
        return;

    for (auto& child : m_refFrameScene->children) {
        ObjectType type;
        int c_tag;
        child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        if (type == ObjectType::BODY && (c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::SetCOMFrameScale(double axis_length) {
    m_com_frame_scale = axis_length;
}

void ChVisualSystemVSG::SetCOMFrameVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_comFrameScene->children) {
        ////ObjectType type;
        int c_tag;
        ////child.node->getValue("Type", type);
        child.node->getValue("Tag", c_tag);
        ////if (type == ObjectType::BODY && (c_tag == tag || tag == -1))
        if ((c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::ToggleCOMSymbolVisibility() {
    m_show_com_symbols = !m_show_com_symbols;
    m_comSymbolScene->setAllChildren(m_show_com_symbols);
}

void ChVisualSystemVSG::SetLinkFrameScale(double axis_length) {
    m_link_frame_scale = axis_length;
}

void ChVisualSystemVSG::SetLinkFrameVisibility(bool vis, int tag) {
    if (!m_initialized)
        return;

    for (auto& child : m_linkFrameScene->children) {
        int c_tag;
        child.node->getValue("Tag", c_tag);
        if ((c_tag == tag || tag == -1))
            child.mask = vis;
    }
}

void ChVisualSystemVSG::ToggleBodyLabelVisibility() {
    m_show_body_labels = !m_show_body_labels;
    m_bodyLabelScene->setAllChildren(m_show_body_labels);
}

void ChVisualSystemVSG::SetBodyLabelsColor(const ChColor& color) {
    m_body_labels_color = color;
}

void ChVisualSystemVSG::SetBodyLabelsScale(double length) {
    m_body_labels_scale = length;
}

void ChVisualSystemVSG::ToggleLinkLabelVisibility() {
    m_show_link_labels = !m_show_link_labels;
    m_linkLabelScene->setAllChildren(m_show_link_labels);
}

void ChVisualSystemVSG::SetLinkLabelsColor(const ChColor& color) {
    m_link_labels_color = color;
}

void ChVisualSystemVSG::SetLinkLabelsScale(double length) {
    m_link_labels_scale = length;
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::WriteImageToFile(const std::string& filename) {
    m_image_filename = filename;
    m_capture_image = true;
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::CollectActiveBodyCOMPositions(const ChAssembly& assembly, std::vector<ChVector3d>& positions) {
    std::vector<ChVector3d> local_positions;
    for (const auto& body : assembly.GetBodies()) {
        if (body->IsActive())
            local_positions.push_back(body->GetFrameCOMToAbs().GetPos());
    }

    for (const auto& item : assembly.GetOtherPhysicsItems()) {
        if (const auto& assmbly = std::dynamic_pointer_cast<soa::ChSoaAssembly>(item)) {
            for (const auto& mbody : assmbly->getBodies()) {
                local_positions.push_back(mbody->getAbsCOMLoc());
            }
        }
    }

    positions.insert(positions.end(), local_positions.begin(), local_positions.end());

    for (const auto& item : assembly.GetOtherPhysicsItems()) {
        if (const auto& assmbly = std::dynamic_pointer_cast<ChAssembly>(item))
            CollectActiveBodyCOMPositions(*assmbly, positions);
    }
}

void ChVisualSystemVSG::CollectLinkFramePositions(const ChAssembly& assembly, std::vector<ChVector3d>& positions) {
    std::vector<ChVector3d> local_positions;
    for (const auto& link : assembly.GetLinks()) {
        local_positions.push_back(link->GetFrame2Abs().GetPos());
    }
    positions.insert(positions.end(), local_positions.begin(), local_positions.end());

    for (const auto& item : assembly.GetOtherPhysicsItems()) {
        if (const auto& assmbly = std::dynamic_pointer_cast<ChAssembly>(item))
            CollectLinkFramePositions(*assmbly, positions);
    }
}

void ChVisualSystemVSG::ConvertPositions(const std::vector<ChVector3d>& c, vsg::ref_ptr<vsg::vec4Array> v, double w) {
    assert(c.size() == v->size());
    for (size_t i = 0; i < c.size(); i++)
        v->set(i, vsg::vec4CH(c[i], w));
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::BindCOMSymbols(const std::vector<ChVector3d>& c_pos) {
    // Decide whether or not the node (child) in the COM symbol scene must be created:
    // - Create the node in the COM symbol scene if it was not already created
    // - Delete all children in the COM symbol scene and recreate the node if there is a change in the number of active bodies
    bool create_node = false;
    if (m_comSymbolScene->children.size() == 0) {
        create_node = true;
    } else if (!m_com_symbol_positions || c_pos.size() != m_com_symbol_positions->size()) {
        m_comSymbolScene->children.clear();
        create_node = true;
    }
    if (!create_node)
        return;

    if (m_com_symbol_positions && c_pos.size() != m_com_symbol_positions->size() && m_comSymbolScene->children.size() > 0) {
        m_comSymbolScene->children.clear();
    }

    auto symbol_texture_filename = GetChronoDataFile("vsg/textures/COM_symbol.png");
    auto symbol_size = m_scale_multiplier * m_com_frame_scale * m_com_symbol_ratio;

    vsg::GeometryInfo geomInfo;
    geomInfo.dx.set(symbol_size, 0.0f, 0.0f);
    geomInfo.dy.set(0.0f, symbol_size, 0.0f);
    geomInfo.dz.set(0.0f, 0.0f, 1.0f);

    vsg::StateInfo stateInfo;
    stateInfo.blending = true;
    stateInfo.billboard = true;
    stateInfo.lighting = false;
    stateInfo.image = vsg::read_cast<vsg::Data>(symbol_texture_filename, m_options);
    if (stateInfo.image)  // color texture, authored in sRGB
        stateInfo.image->properties.format = vsg::uNorm_to_sRGB(stateInfo.image->properties.format);

    // Convert body COM positions to VSG array
    auto v_pos = vsg::vec4Array::create(c_pos.size());
    ConvertPositions(c_pos, v_pos, symbol_size);
    geomInfo.positions = v_pos;

    auto node = m_vsgBuilder->createQuad(geomInfo, stateInfo);
    m_comSymbolScene->addChild(m_show_com_symbols, node);

    // Find vertices of the symbol quad, to set the size dynamically, there is no transform matrix
    m_com_symbol_vertices = vsg::visit<FindVec3BufferData<0>>(node).getBufferData();
    m_com_symbol_vertices->properties.dataVariance = vsg::DYNAMIC_DATA;

    // Cache the VSG positions for COM symbols, if there are any active bodies
    // These positions will be dynamically updated during rendering
    if (!c_pos.empty()) {
        m_com_symbol_positions = vsg::visit<FindVec4BufferData<4>>(node).getBufferData();
        m_com_symbol_positions->properties.dataVariance = vsg::DYNAMIC_DATA;
    }
}

void ChVisualSystemVSG::BindBodyLabels() {
    bool create_label_nodes = false;
    if (m_bodyLabelScene->children.size() == 0) {
        create_label_nodes = true;
    } else if (m_bodyLabelScene->children.size() != m_body_labels.size()) {
        m_bodyLabelScene->children.clear();
        m_body_labels_text.clear();
        m_body_labels_layout.clear();
        create_label_nodes = true;
    }
    if (!create_label_nodes)
        return;

    for (const auto& text : m_body_labels) {
        auto layout = vsg::StandardLayout::create();
        auto dynamic_text = vsg::Text::create();
        dynamic_text->technique = vsg::GpuLayoutTechnique::create();
        layout->billboard = true;
        layout->horizontalAlignment = vsg::StandardLayout::CENTER_ALIGNMENT;
        layout->verticalAlignment = vsg::StandardLayout::TOP_ALIGNMENT;
        layout->position = vsg::vec3(0.0, 0.0, 0.0);
        layout->horizontal = vsg::vec3(m_label_size, 0.0, 0.0);
        layout->vertical = vsg::vec3(0.0, m_label_size, 0.0);
        layout->color = vsg::vec4CHLinear(m_body_labels_color, 1.0f);
        dynamic_text->text = text;
        dynamic_text->font = m_label_font;
        dynamic_text->layout = layout;
        dynamic_text->setup(0, m_options);

        m_body_labels_layout.push_back(layout);
        m_body_labels_text.push_back(dynamic_text);
        m_bodyLabelScene->addChild(m_show_body_labels, dynamic_text);
    }

    if (m_shapeBuilder->m_compileTraversal)
        m_shapeBuilder->m_compileTraversal->compile(m_bodyLabelScene);
}

void ChVisualSystemVSG::BindLinkLabels() {
    bool create_label_nodes = false;
    if (m_linkLabelScene->children.size() == 0) {
        create_label_nodes = true;
    } else if (m_linkLabelScene->children.size() != m_link_labels.size()) {
        m_linkLabelScene->children.clear();
        create_label_nodes = true;
    }
    if (!create_label_nodes)
        return;

    for (const auto& text : m_link_labels) {
        auto layout = vsg::StandardLayout::create();
        auto dynamic_text = vsg::Text::create();
        dynamic_text->technique = vsg::GpuLayoutTechnique::create();
        layout->billboard = true;
        layout->horizontalAlignment = vsg::StandardLayout::CENTER_ALIGNMENT;
        layout->verticalAlignment = vsg::StandardLayout::TOP_ALIGNMENT;
        layout->position = vsg::vec3(0.0, 0.0, 0.0);
        layout->horizontal = vsg::vec3(m_label_size, 0.0, 0.0);
        layout->vertical = vsg::vec3(0.0, m_label_size, 0.0);
        layout->color = vsg::vec4CHLinear(m_link_labels_color, 1.0f);
        dynamic_text->text = text;
        dynamic_text->font = m_label_font;
        dynamic_text->layout = layout;
        dynamic_text->setup(0, m_options);

        m_link_labels_layout.push_back(layout);
        m_link_labels_text.push_back(dynamic_text);
        m_linkLabelScene->addChild(m_show_link_labels, dynamic_text);
    }

    if (m_shapeBuilder->m_compileTraversal)
        m_shapeBuilder->m_compileTraversal->compile(m_linkLabelScene);
}

void ChVisualSystemVSG::BindItem(std::shared_ptr<ChPhysicsItem> item) {
    ChAssertAlways(m_initialized);

    if (auto body = std::dynamic_pointer_cast<ChBody>(item)) {
        BindBody(body);
        return;
    }

    if (auto link = std::dynamic_pointer_cast<ChLinkBase>(item)) {
        BindLink(link);
        return;
    }

#ifdef CHRONO_FEA
    if (auto mesh = std::dynamic_pointer_cast<fea::ChMesh>(item)) {
        BindMesh(mesh);
        return;
    }
#endif

    if (const auto& pcloud = std::dynamic_pointer_cast<ChParticleCloud>(item)) {
        BindParticleCloud(pcloud);
        return;
    }

    if (const auto& assmbly = std::dynamic_pointer_cast<ChAssembly>(item)) {
        BindAssembly(*assmbly);
        return;
    }

    if (item->GetVisualModel()) {
        BindVisualShapesMutable(item, ObjectType::OTHER);
        BindPointPoint(item);
    }
}

void ChVisualSystemVSG::BindAll() {
    {
        auto transform = vsg::MatrixTransform::create();
        transform->matrix = vsg::dmat4CH(ChFramed(), m_scale_multiplier * m_abs_frame_scale);
        vsg::Mask mask = m_show_abs_frame;
        auto node = m_shapeBuilder->createFrameSymbol(transform, 2, false, 1.0f);
        node->setValue("Transform", transform);
        m_absFrameScene->addChild(mask, node);
    }

    for (auto sys : m_systems) {
        BindAssembly(sys->GetAssembly());
    }

    std::vector<ChVector3d> c_pos;
    for (auto sys : m_systems)
        CollectActiveBodyCOMPositions(sys->GetAssembly(), c_pos);
    BindCOMSymbols(c_pos);
    BindBodyLabels();
    BindLinkLabels();
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::ExcludeFromBinding(std::shared_ptr<ChBody> body) {
    m_excluded_bodies.insert(body.get());
}

void ChVisualSystemVSG::BindBody(const std::shared_ptr<ChBody>& body) {
    if (m_excluded_bodies.count(body.get()) > 0)
        return;

    if (!body->IsFixed()) {
        BindReferenceFrame(body, ObjectType::BODY);
        BindBodyCOMFrame(body);
        CreateBodyLabel(body);
    }
    BindVisualShapesMutable(body, ObjectType::BODY);   // bind any mutable visual meshes in the body visual model
    BindVisualShapesFixed(body, ObjectType::BODY);     // bind all other visual shapes in the body visual model
    BindCollisionShapesMutable(body, body->GetTag());  // bind any mutable collision meshes in the body collision model
    BindCollisionShapesFixed(body, body->GetTag());    // bind all other collision shapes in the body collision model
}

void ChVisualSystemVSG::BindMobilizedBody(const std::shared_ptr<soa::ChSoaMobilizedBody>& mbody) {
    if (!mbody->isGround()) {
        BindReferenceFrame(mbody);
        BindCOMFrame(mbody);
        BindLinkFrame(mbody);
        CreateBodyLabel(mbody);
    }
    BindVisualShapesMutable(mbody, ObjectType::BODY);    // bind any mutable visual meshes in the body visual model
    BindVisualShapesFixed(mbody, ObjectType::BODY);      // bind all other visual shapes in the body visual model
    BindCollisionShapesMutable(mbody, mbody->GetTag());  // bind any mutable collision meshes in the body collision model
    BindCollisionShapesFixed(mbody, mbody->GetTag());    // bind all other collision shapes in the body collision model
}

void ChVisualSystemVSG::BindLink(const std::shared_ptr<ChLinkBase>& link) {
    BindLinkFrame(link);
    CreateLinkLabel(link);
    BindPointPoint(link);
    BindVisualShapesFixed(link, ObjectType::LINK);
}

#ifdef CHRONO_FEA
void ChVisualSystemVSG::BindMesh(const std::shared_ptr<fea::ChMesh>& mesh) {
    mesh->UpdateVisualModel();
    BindVisualShapesMutable(mesh, ObjectType::FEA);
}
#endif

void ChVisualSystemVSG::BindSoaAssembly(const std::shared_ptr<soa::ChSoaAssembly>& soa) {
    for (const auto& mbody : soa->getBodies())
        BindMobilizedBody(mbody);
}

void ChVisualSystemVSG::BindAssembly(const ChAssembly& assembly) {
    for (const auto& body : assembly.GetBodies())
        BindBody(body);

    for (const auto& link : assembly.GetLinks())
        BindLink(link);

#ifdef CHRONO_FEA
    for (const auto& mesh : assembly.GetMeshes())
        BindMesh(mesh);
#endif

    for (const auto& item : assembly.GetOtherPhysicsItems()) {
        BindVisualShapesMutable(item, ObjectType::OTHER);
        BindPointPoint(item);
        if (const auto& pcloud = std::dynamic_pointer_cast<ChParticleCloud>(item))
            BindParticleCloud(pcloud);
        if (const auto& soa = std::dynamic_pointer_cast<soa::ChSoaAssembly>(item))
            BindSoaAssembly(soa);
        if (const auto& assmbly = std::dynamic_pointer_cast<ChAssembly>(item))
            BindAssembly(*assmbly);
    }
}

void ChVisualSystemVSG::BindVisualShapesFixed(const std::shared_ptr<ChObj>& obj, ObjectType type) {
    const auto& vis_model = obj->GetVisualModel();
    const auto& vis_frame = obj->GetVisualModelFrame();

    if (!vis_model)
        return;

    // Important for update: keep the correct scene-graph hierarchy
    //     modelGroup->model_transform->shapes_group

    auto vis_model_group = vsg::Group::create();

    // Create a group to hold the shapes with their sub-transforms
    auto vis_shapes_group = vsg::Group::create();

    // Populate the group with fixed shapes in the visual model
    PopulateVisualShapesFixed(vis_shapes_group, vis_model);

    if (vis_shapes_group->children.empty())
        return;

    // Create transform and initialize with current frame
    auto vis_model_transform = vsg::MatrixTransform::create();
    vis_model_transform->matrix = vsg::dmat4CH(vis_frame);
    // Enable frustum culling means we're not wasting rendering resources on things out of frame
    vis_model_transform->subgraphRequiresLocalFrustum = true;

    if (m_options->sharedObjects) {
        m_options->sharedObjects->share(vis_model_group);
        m_options->sharedObjects->share(vis_model_transform);
    }
    vis_model_transform->addChild(vis_shapes_group);
    vis_model_group->addChild(vis_model_transform);

    vis_model_group->setValue("Object", obj);
    vis_model_group->setValue("Type", type);
    vis_model_group->setValue("Tag", obj->GetTag());
    vis_model_group->setValue("Transform", vis_model_transform);

    // Add the group to the global holder
    vsg::Mask mask;
    switch (type) {
        case ObjectType::BODY:
            mask = m_show_body_objs;
            break;
        case ObjectType::LINK:
            mask = m_show_link_objs;
            break;
        default:
            mask = true;
            break;
    }
    m_visFixedScene->addChild(mask, vis_model_group);
}

void ChVisualSystemVSG::BindVisualShapesMutable(const std::shared_ptr<ChObj>& obj, ObjectType type) {
    const auto& vis_model = obj->GetVisualModel();

    if (!vis_model)
        return;

    auto vis_model_group = vsg::Group::create();

    // Create a group to hold the shapes with their sub-transforms
    auto vis_shapes_group = vsg::Group::create();

    // Populate the group with mutable shapes in the visual model
    PopulateVisualShapesMutable(vis_shapes_group, vis_model);

    if (vis_shapes_group->children.empty())
        return;

    const auto& vis_frame = obj->GetVisualModelFrame();

    // Create transform and initialize with current frame
    auto vis_model_transform = vsg::MatrixTransform::create();
    vis_model_transform->matrix = vsg::dmat4CH(vis_frame);
    // Enable frustum culling means we're not wasting rendering resources on things out of frame
    vis_model_transform->subgraphRequiresLocalFrustum = true;

    if (m_options->sharedObjects) {
        m_options->sharedObjects->share(vis_model_group);
        m_options->sharedObjects->share(vis_model_transform);
    }
    vis_model_transform->addChild(vis_shapes_group);
    vis_model_group->addChild(vis_model_transform);

    vis_model_group->setValue("Object", obj);
    vis_model_group->setValue("Type", type);
    vis_model_group->setValue("Tag", obj->GetTag());
    vis_model_group->setValue("Transform", vis_model_transform);

    // Add the group to the global holder
    vsg::Mask mask;
    switch (type) {
        case ObjectType::BODY:
            mask = m_show_body_objs;
            break;
        case ObjectType::FEA:
            mask = m_show_fea_meshes;
            break;
        default:
        case ObjectType::OTHER:
            mask = true;
            break;
    }
    m_visMutableScene->addChild(mask, vis_model_group);
}

void ChVisualSystemVSG::BindCollisionShapesFixed(const std::shared_ptr<ChContactable>& obj, int tag) {
    const auto& coll_model = obj->GetCollisionModel();
    const auto& coll_frame = obj->GetCollisionModelFrame();

    if (!coll_model)
        return;

    if (coll_model->GetShapeInstances().empty())
        return;

    // Important for update: keep the correct scene-graph hierarchy
    //     modelGroup->model_transform->shapes_group

    // Create a group to hold this collision model
    auto coll_model_group = vsg::Group::create();

    // Create a group to hold the shapes with their sub-transforms
    auto coll_shapes_group = vsg::Group::create();

    // Populate the group with fixed shapes in the collision model
    PopulateCollisionShapeFixed(coll_shapes_group, coll_model);

    if (coll_shapes_group->children.size() == 0)
        return;

    // Attach a transform to the group and initialize it with the body current position
    auto vis_model_transform = vsg::MatrixTransform::create();
    vis_model_transform->matrix = vsg::dmat4CH(coll_frame);
    vis_model_transform->subgraphRequiresLocalFrustum = true;  // Enable frustum culling to reduce recordAndSubmit overhead
    if (m_options->sharedObjects) {
        m_options->sharedObjects->share(coll_model_group);
        m_options->sharedObjects->share(vis_model_transform);
    }
    vis_model_transform->addChild(coll_shapes_group);
    coll_model_group->addChild(vis_model_transform);

    // Set group properties
    coll_model_group->setValue("Object", obj);
    coll_model_group->setValue("Tag", tag);
    coll_model_group->setValue("Transform", vis_model_transform);

    // Find colors array in current collision model group and set them to dynamic.
    auto colors = vsg::visit<FindVec4BufferData<3>>(coll_model_group).getBufferData();
    colors->properties.dataVariance = vsg::DYNAMIC_DATA;
    m_collision_colors.push_back(colors);

    // Add the group to the global holder
    vsg::Mask mask = m_show_collision;
    m_collFixedScene->addChild(mask, coll_model_group);
}

void ChVisualSystemVSG::BindCollisionShapesMutable(const std::shared_ptr<ChContactable>& obj, int tag) {
    const auto& coll_model = obj->GetCollisionModel();
    const auto& coll_frame = obj->GetCollisionModelFrame();

    if (!coll_model)
        return;

    if (coll_model->GetShapeInstances().empty())
        return;

    // Important for update: keep the correct scene-graph hierarchy
    //     modelGroup->model_transform->shapes_group

    // Create a group to hold this collision model
    auto coll_model_group = vsg::Group::create();

    // Create a group to hold the shapes with their sub-transforms
    auto coll_shapes_group = vsg::Group::create();

    // Populate the group with mutable shapes in the collision model
    PopulateCollisionShapeMutable(coll_shapes_group, coll_model);

    if (coll_shapes_group->children.size() == 0)
        return;

    // Attach a transform to the group and initialize it with the body current position
    auto vis_model_transform = vsg::MatrixTransform::create();
    vis_model_transform->matrix = vsg::dmat4CH(coll_frame);
    vis_model_transform->subgraphRequiresLocalFrustum = true;  // Enable frustum culling to reduce recordAndSubmit overhead
    if (m_options->sharedObjects) {
        m_options->sharedObjects->share(coll_model_group);
        m_options->sharedObjects->share(vis_model_transform);
    }
    vis_model_transform->addChild(coll_shapes_group);
    coll_model_group->addChild(vis_model_transform);

    // Set group properties
    coll_model_group->setValue("Object", obj);
    coll_model_group->setValue("Tag", tag);
    coll_model_group->setValue("Transform", vis_model_transform);

    // Find colors array in current collision model group and set them to dynamic.
    auto colors = vsg::visit<FindVec4BufferData<3>>(coll_model_group).getBufferData();
    colors->properties.dataVariance = vsg::DYNAMIC_DATA;
    m_collision_colors.push_back(colors);

    // Add the group to the global holder
    vsg::Mask mask = m_show_collision;
    m_collMutableScene->addChild(mask, coll_model_group);
}

// Utility function for creating a frame with its X axis defined by 2 points.
ChFrame<> PointPointFrame(const ChVector3d& P1, const ChVector3d& P2, double& dist) {
    ChVector3d dir = P2 - P1;
    dist = dir.Length();
    dir.Normalize();
    ChVector3d mx, my, mz;
    dir.GetDirectionAxesAsX(my, mz, mx);
    ChMatrix33<> R_CS;
    R_CS.SetFromDirectionAxes(mx, my, mz);

    return ChFrame<>(0.5 * (P2 + P1), R_CS);
}

void ChVisualSystemVSG::BindPointPoint(const std::shared_ptr<ChObj>& obj) {
    const auto& vis_model = obj->GetVisualModel();

    if (!vis_model)
        return;

    vsg::Mask mask_segments = m_show_spring_dampers;
    vsg::Mask mask_springs = m_show_spring_dampers;

    for (auto& shape_instance : vis_model->GetShapeInstances()) {
        auto& shape = shape_instance.shape;

        if (auto segshape = std::dynamic_pointer_cast<ChVisualShapeSegment>(shape)) {
            double length;
            auto X = PointPointFrame(segshape->GetPoint1Abs(), segshape->GetPoint2Abs(), length);
            std::shared_ptr<ChVisualMaterial> material = shape->GetMaterials().empty() ? ChVisualMaterial::Default() : shape->GetMaterial(0);

            auto transform = vsg::MatrixTransform::create();
            transform->matrix = vsg::dmat4CH(X, ChVector3d(1, length, 1));
            auto group = m_shapeBuilder->CreateUnitSegment(material, transform, 2.0f);
            group->setValue("Type", PointPointType::SEGMENT);
            group->setValue("Tag", obj->GetTag());
            group->setValue("Shape", shape);
            group->setValue("Transform", transform);
            m_pointpointScene->addChild(mask_segments, group);
        } else if (auto sprshape = std::dynamic_pointer_cast<ChVisualShapeSpring>(shape)) {
            // VSG generates spring coils procedurally on GPU, so disable expensive CPU geometry updates
            sprshape->SetGeometryUpdatesDisabled(true);

            auto rad = sprshape->GetRadius();
            auto turns = sprshape->GetTurns();
            auto resolution = sprshape->GetResolution();
            double length;
            auto X = PointPointFrame(sprshape->GetPoint1Abs(), sprshape->GetPoint2Abs(), length);
            std::shared_ptr<ChVisualMaterial> material = shape->GetMaterials().empty() ? ChVisualMaterial::Default() : shape->GetMaterial(0);

            auto transform = vsg::MatrixTransform::create();
            transform->matrix = vsg::dmat4CH(X, ChVector3d(rad, length, rad));
            auto group = m_shapeBuilder->CreateSpringShape(material, transform, resolution, turns, 2.0f);
            group->setValue("Type", PointPointType::SPRING);
            group->setValue("Tag", obj->GetTag());
            group->setValue("Shape", shape);
            group->setValue("Transform", transform);
            m_pointpointScene->addChild(mask_springs, group);
        }
    }
}

void ChVisualSystemVSG::BindParticleCloud(const std::shared_ptr<ChParticleCloud>& pcloud) {
    const auto& vis_model = pcloud->GetVisualModel();
    auto num_particles = pcloud->GetNumParticles();

    if (!vis_model)
        return;

    // Search for an appropriate rendering shape
    auto shape = vis_model->GetShape(0);
    bool wireframe = vis_model->UseWireframe(0);
    ChVisualShape::Type shape_type = ChVisualShape::Type::UNKNOWN_SHAPE;
    ChVector3d shape_size(0);
    switch (shape->GetType()) {
        case ChVisualShape::Type::SPHERE: {
            auto sph = std::static_pointer_cast<ChVisualShapeSphere>(shape);
            shape_type = ChVisualShape::Type::SPHERE;
            shape_size = ChVector3d(2 * sph->GetRadius());
            break;
        }
        case ChVisualShape::Type::ELLIPSOID: {
            auto ell = std::static_pointer_cast<ChVisualShapeEllipsoid>(shape);
            shape_type = ChVisualShape::Type::ELLIPSOID;
            shape_size = ell->GetAxes();
            break;
        }
        case ChVisualShape::Type::BOX: {
            auto box = std::static_pointer_cast<ChVisualShapeBox>(shape);
            shape_type = ChVisualShape::Type::BOX;
            shape_size = box->GetLengths();
            break;
        }
        case ChVisualShape::Type::CAPSULE: {
            auto cap = std::static_pointer_cast<ChVisualShapeCapsule>(shape);
            double rad = cap->GetRadius();
            double height = cap->GetHeight();
            shape_type = ChVisualShape::Type::CAPSULE;
            shape_size = ChVector3d(2 * rad, 2 * rad, height + 2 * rad);
            break;
        }
        case ChVisualShape::Type::CYLINDER: {
            auto cyl = std::static_pointer_cast<ChVisualShapeCylinder>(shape);
            double rad = cyl->GetRadius();
            double height = cyl->GetHeight();
            shape_type = ChVisualShape::Type::CYLINDER;
            shape_size = ChVector3d(2 * rad, 2 * rad, height);
            break;
        }
        case ChVisualShape::Type::CONE: {
            auto cone = std::static_pointer_cast<ChVisualShapeCone>(shape);
            double rad = cone->GetRadius();
            double height = cone->GetHeight();
            shape_type = ChVisualShape::Type::CONE;
            shape_size = ChVector3d(2 * rad, 2 * rad, height);
            break;
        }
    }

    if (shape_type == ChVisualShape::Type::UNKNOWN_SHAPE)
        return;

    // Search for the base color
    ChColor shape_color;
    if (shape->GetNumMaterials() > 0)
        shape_color = shape->GetMaterial(0)->GetDiffuseColor();
    else
        shape_color = ChVisualMaterial::Default()->GetDiffuseColor();

    // Create an new entry in the set of Chrono::VSG particle clouds
    ParticleCloud cloud;
    cloud.pcloud = pcloud;
    cloud.dynamic_positions = pcloud->IsActive();
    cloud.dynamic_colors = pcloud->UseDynamicColors();

    // Set up geometry and state info for vsgBuilder
    vsg::GeometryInfo geomInfo;
    geomInfo.dx.set((float)shape_size.x(), 0, 0);
    geomInfo.dy.set(0, (float)shape_size.y(), 0);
    geomInfo.dz.set(0, 0, (float)shape_size.z());

    if (cloud.dynamic_colors) {
        cloud.colors = vsg::vec4Array::create(num_particles);
        geomInfo.colors = cloud.colors;
        for (size_t k = 0; k < num_particles; k++)
            cloud.colors->set(k, vsg::vec4(0, 0, 0, 1));
        cloud.colors->properties.dataVariance = vsg::DYNAMIC_DATA;
    } else {
        geomInfo.color = vsg::vec4CHLinear(shape_color, 1.0f);
    }

    cloud.positions = vsg::vec3Array::create(num_particles);
    geomInfo.positions = cloud.positions;
    for (unsigned int k = 0; k < num_particles; k++)
        cloud.positions->set(k, vsg::vec3CH(pcloud->GetParticlePos(k)));
    if (cloud.dynamic_positions) {
        cloud.positions->properties.dataVariance = vsg::DYNAMIC_DATA;
    }

    vsg::StateInfo stateInfo;
    stateInfo.wireframe = wireframe;
    stateInfo.instance_positions_vec3 = true;

    // Add child node for this cloud
    vsg::ref_ptr<vsg::Node> node = nullptr;
    switch (shape_type) {
        case ChVisualShape::Type::SPHERE:
        case ChVisualShape::Type::ELLIPSOID:
            node = m_vsgBuilder->createSphere(geomInfo, stateInfo);
            break;
        case ChVisualShape::Type::BOX:
            node = m_vsgBuilder->createBox(geomInfo, stateInfo);
            break;
        case ChVisualShape::Type::CAPSULE:
            node = m_vsgBuilder->createCapsule(geomInfo, stateInfo);
            break;
        case ChVisualShape::Type::CYLINDER:
            node = m_vsgBuilder->createCylinder(geomInfo, stateInfo);
            break;
        case ChVisualShape::Type::CONE:
            node = m_vsgBuilder->createCone(geomInfo, stateInfo);
            break;
        default:
            break;
    }

    if (node) {
        VkBufferUsageFlags extraUsage = 0;
        if (cloud.dynamic_colors)
            extraUsage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;

        if (extraUsage != 0) {
            // We need color buffers that are both vertex inputs and storage buffers so the compute shader can
            // overwrite particle colors; standard VSG nodes were only request vertex usage, so these get replaced here
            ReplaceVertexIndexDraw replacer(extraUsage);
            node->accept(replacer);

            if (replacer.replaced_node) {
                if (m_vsgBuilder->compileTraversal) {
                    m_vsgBuilder->compileTraversal->compile(node);
                } else if (m_viewer) {
                    replacer.replaced_node->accept(*vsg::CompileTraversal::create(*m_viewer));
                }
            }
        }

        node->setValue("Tag", pcloud->GetTag());

        // Seed the scene graph node with the cached visibility choice for its tag - so that the visibility is consistent
        // (since OnInitialize calls SetParticleCloudVisibility before the VSG scene has bound geometry)
        vsg::Mask mask = GetDesiredCloudVisibility(pcloud->GetTag());
        m_particleScene->addChild(mask, node);

        cloud.geometry_node = node;

        // Capture BufferInfo handles for instance data so plugins can share GPU buffers
        FindVertexArrayBufferInfo<4> positionVisitor;
        node->accept(positionVisitor);
        cloud.position_bufferInfo = positionVisitor.bufferInfo;
        if (cloud.dynamic_colors) {
            FindVertexArrayBufferInfo<3> colorVisitor;
            node->accept(colorVisitor);
            cloud.color_bufferInfo = colorVisitor.bufferInfo;
        }
    }
    m_clouds.push_back(cloud);
}

void ChVisualSystemVSG::BindReferenceFrame(const std::shared_ptr<ChObj>& obj, ObjectType type) {
    auto transform = vsg::MatrixTransform::create();
    transform->matrix = vsg::dmat4CH(obj->GetVisualModelFrame(), m_scale_multiplier * m_ref_frame_scale);
    vsg::Mask mask = m_show_ref_frames;
    auto node = m_shapeBuilder->createFrameSymbol(transform, 2, false, 1.0f);
    node->setValue("Object", obj);
    node->setValue("Type", type);
    node->setValue("Tag", obj->GetTag());
    node->setValue("Transform", transform);
    m_refFrameScene->addChild(mask, node);
}

void ChVisualSystemVSG::BindBodyCOMFrame(const std::shared_ptr<ChBody>& body) {
    auto com_transform = vsg::MatrixTransform::create();
    com_transform->matrix = vsg::dmat4CH(body->GetFrameCOMToAbs(), m_scale_multiplier * m_com_frame_scale);
    vsg::Mask mask = m_show_com_frames;
    auto com_node = m_shapeBuilder->createFrameSymbol(com_transform, 2, true, 1.0f);
    com_node->setValue("Body", body);
    com_node->setValue("Tag", body->GetTag());
    com_node->setValue("MobilizedBody", nullptr);
    com_node->setValue("Transform", com_transform);
    m_comFrameScene->addChild(mask, com_node);
}

void ChVisualSystemVSG::BindCOMFrame(const std::shared_ptr<soa::ChSoaMobilizedBody>& mbody) {
    auto cog_transform = vsg::MatrixTransform::create();
    cog_transform->matrix = vsg::dmat4CH(mbody->getAbsCOMPos(), m_com_frame_scale);
    vsg::Mask mask = m_show_com_frames;
    auto cog_node = m_shapeBuilder->createFrameSymbol(cog_transform, 1.0f, 1.0f, true);
    cog_node->setValue("Body", nullptr);
    cog_node->setValue("MobilizedBody", mbody);
    cog_node->setValue("Transform", cog_transform);
    m_comFrameScene->addChild(mask, cog_node);
}

void ChVisualSystemVSG::CreateBodyLabel(const std::shared_ptr<ChBody>& body) {
    auto body_name_vsg = vsg::stringValue::create(body->GetName());
    m_body_labels.push_back(body_name_vsg);
}

void ChVisualSystemVSG::CreateBodyLabel(const std::shared_ptr<soa::ChSoaMobilizedBody>& mbody) {
    // Use default body name if not set
    static int mbody_num = 0;
    std::string mbody_name = mbody->GetName();
    if (mbody_name.empty()) {
        mbody_num++;
        mbody_name = "_mbody_" + std::to_string(mbody_num);
    }
    auto mbody_name_vsg = vsg::stringValue::create(mbody_name);
    m_body_labels.push_back(mbody_name_vsg);
}

void ChVisualSystemVSG::BindLinkFrame(const std::shared_ptr<ChLinkBase>& link) {
    vsg::Mask mask = m_show_link_frames;
    LinkType type = LinkType::LINK;
    {
        auto link_transform = vsg::MatrixTransform::create();
        link_transform->matrix = vsg::dmat4CH(link->GetFrame1Abs(), m_scale_multiplier * m_link_frame_scale);
        auto link_node = m_shapeBuilder->createFrameSymbol(link_transform, 1, true, 0.75f);
        link_node->setValue("Type", type);
        link_node->setValue("Link", link);
        link_node->setValue("Tag", link->GetTag());
        link_node->setValue("Body", 1);
        link_node->setValue("Transform", link_transform);
        m_linkFrameScene->addChild(mask, link_node);
    }
    {
        auto link_transform = vsg::MatrixTransform::create();
        link_transform->matrix = vsg::dmat4CH(link->GetFrame2Abs(), m_scale_multiplier * m_link_frame_scale);
        auto link_node = m_shapeBuilder->createFrameSymbol(link_transform, 1, true, 0.5f);
        link_node->setValue("Type", type);
        link_node->setValue("Link", link);
        link_node->setValue("Tag", link->GetTag());
        link_node->setValue("Body", 2);
        link_node->setValue("Transform", link_transform);
        m_linkFrameScene->addChild(mask, link_node);
    }
}

void ChVisualSystemVSG::BindLinkFrame(const std::shared_ptr<soa::ChSoaMobilizedBody> mbody) {
    vsg::Mask mask = m_show_link_frames;
    LinkType type = LinkType::MOBILIZER;
    {
        auto link_transform = vsg::MatrixTransform::create();
        link_transform->matrix = vsg::dmat4CH(mbody->getAbsInboardFrame(), m_scale_multiplier * m_link_frame_scale);
        auto link_node = m_shapeBuilder->createFrameSymbol(link_transform, 1, true, 0.75f);
        link_node->setValue("Type", type);
        link_node->setValue("MobilizedBody", mbody);
        link_node->setValue("Body", 1);
        link_node->setValue("Transform", link_transform);
        m_linkFrameScene->addChild(mask, link_node);
    }
    {
        auto link_transform = vsg::MatrixTransform::create();
        link_transform->matrix = vsg::dmat4CH(mbody->getAbsOutboardFrame(), m_scale_multiplier * m_link_frame_scale);
        auto link_node = m_shapeBuilder->createFrameSymbol(link_transform, 1, true, 0.5f);
        link_node->setValue("Type", type);
        link_node->setValue("MobilizedBody", mbody);
        link_node->setValue("Body", 2);
        link_node->setValue("Transform", link_transform);
        m_linkFrameScene->addChild(mask, link_node);
    }
}

void ChVisualSystemVSG::CreateLinkLabel(const std::shared_ptr<ChLinkBase>& link) {
    auto link_name_vsg = vsg::stringValue::create(link->GetName());
    m_link_labels.push_back(link_name_vsg);
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::PopulateVisualShapesFixed(vsg::ref_ptr<vsg::Group> group, std::shared_ptr<ChVisualModel> model) {
    for (const auto& shape_instance : model->GetShapeInstances()) {
        const auto& shape = shape_instance.shape;
        const auto& X_SM = shape_instance.frame;
        bool wireframe = shape_instance.wireframe;
        bool double_faced = shape->IsDoubleFaced();

        if (!shape->IsVisible())
            continue;

        // Material for primitive shapes (assumed at most one defined)
        std::shared_ptr<ChVisualMaterial> material = shape->GetMaterials().empty() ? ChVisualMaterial::Default() : shape->GetMaterial(0);

        switch (shape->GetType()) {
            case ChVisualShape::Type::BOX: {
                auto box = std::static_pointer_cast<ChVisualShapeBox>(shape);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, box->GetHalflengths());
                // We have boxes and dice. Dice take cube textures, boxes take 6 identical textures.
                // Use a die if a kd map exists and its name contains "cubetexture". Otherwise, use a box.
                auto grp = !material->GetKdTexture().empty() && material->GetKdTexture().find("cubetexture") != std::string::npos
                               ? m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::DIE, material, transform, double_faced, wireframe)
                               : m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::BOX, material, transform, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::SPHERE: {
                auto sphere = std::static_pointer_cast<ChVisualShapeSphere>(shape);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, sphere->GetRadius());
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::SPHERE, material, transform, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::ELLIPSOID: {
                auto ellipsoid = std::static_pointer_cast<ChVisualShapeEllipsoid>(shape);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ellipsoid->GetSemiaxes());
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::SPHERE, material, transform, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::CYLINDER: {
                auto cylinder = std::static_pointer_cast<ChVisualShapeCylinder>(shape);
                double rad = cylinder->GetRadius();
                double height = cylinder->GetHeight();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ChVector3d(rad, rad, height));
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::CYLINDER, material, transform, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::CAPSULE: {
                auto capsule = std::static_pointer_cast<ChVisualShapeCapsule>(shape);
                double rad = capsule->GetRadius();
                double height = capsule->GetHeight();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ChVector3d(rad, rad, rad / 2 + height / 4));
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::CAPSULE, material, transform, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::CONE: {
                auto cone = std::static_pointer_cast<ChVisualShapeCone>(shape);
                double rad = cone->GetRadius();
                double height = cone->GetHeight();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ChVector3d(rad, rad, height));
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::CONE, material, transform, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::ROUNDEDBOX: {
                auto rbox = std::static_pointer_cast<ChVisualShapeRoundedBox>(shape);
                const ChVector3d& lengths = rbox->GetLengths();
                double sradius = rbox->GetSphereRadius();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto grp = m_shapeBuilder->CreatePbrRoundedShape(ChVisualShape::Type::ROUNDEDBOX, material, transform,  //
                                                                 lengths, sradius,                                      //
                                                                 double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::ROUNDEDCYL: {
                auto rcyl = std::static_pointer_cast<ChVisualShapeRoundedCylinder>(shape);
                double radius = rcyl->GetRadius();
                double height = rcyl->GetHeight();
                double sradius = rcyl->GetSphereRadius();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto grp = m_shapeBuilder->CreatePbrRoundedShape(ChVisualShape::Type::ROUNDEDCYL, material, transform,  //
                                                                 ChVector3d(radius, radius, height), sradius,           //
                                                                 double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::TRIANGLEMESH: {
                auto trimesh = std::static_pointer_cast<ChVisualShapeTriangleMesh>(shape);
                if (trimesh->IsMutable())  // already treated as deformable mesh
                    break;
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, trimesh->GetScale());
                auto grp = trimesh->GetNumMaterials() > 0
                               ? m_shapeBuilder->CreateTrimeshPbrMatShape(trimesh->GetMesh(), transform, trimesh->GetMaterials(), double_faced, wireframe)
                               : m_shapeBuilder->CreateTrimeshColShape(trimesh->GetMesh(), transform, trimesh->GetColor(), trimesh->GetOpacity(), double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            case ChVisualShape::Type::MODELFILE: {
                auto model_file = std::static_pointer_cast<ChVisualShapeModelFile>(shape);
                const auto& filename = model_file->GetFilename();
                const auto& scale = model_file->GetScale();

                auto ext = std::filesystem::path(filename).extension().string();
                ChQuaterniond rot = (ext == ".obj" || ext == ".OBJ" || ext == ".stl" || ext == ".STL") ? QUNIT : QuatFromAngleX(-CH_PI_2);

                size_t objHashValue = m_stringHash(filename);
                auto grp = vsg::Group::create();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(ChFrame<>(X_SM.GetPos(), X_SM.GetRot() * rot), scale);
                grp->addChild(transform);
                // needed, when BindAll() is called after Initialization
                // vsg::observer_ptr<vsg::Viewer> observer_viewer(m_viewer);
                // m_loadThreads->add(LoadOperation::create(observer_viewer, transform, filename, m_options));
                std::map<size_t, vsg::ref_ptr<vsg::Node>>::iterator objIt;
                objIt = m_objCache.find(objHashValue);
                if (objIt == m_objCache.end()) {
                    auto node = vsg::read_cast<vsg::Node>(filename, m_options);
                    if (node) {
                        transform->addChild(node);
                        group->addChild(grp);
                        m_objCache[objHashValue] = node;
                    }
                } else {
                    transform->addChild(m_objCache[objHashValue]);
                    group->addChild(grp);
                }
                break;
            }
            case ChVisualShape::Type::LINE: {
                auto line = std::static_pointer_cast<ChVisualShapeLine>(shape);
                auto geometry = line->GetLineGeometry();
                auto num_points = line->GetNumRenderPoints();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                group->addChild(m_shapeBuilder->CreateLineShape(geometry, material, transform, num_points));
                break;
            }
            case ChVisualShape::Type::PATH: {
                auto path = std::static_pointer_cast<ChVisualShapePath>(shape);
                auto geometry = path->GetPathGeometry();
                auto num_points = path->GetNumRenderPoints();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                group->addChild(m_shapeBuilder->CreatePathShape(geometry, material, transform, num_points));
                break;
            }
            case ChVisualShape::Type::SURFACE: {
                auto surface = std::static_pointer_cast<ChVisualShapeSurface>(shape);
                auto geometry = surface->GetSurfaceGeometry();
                auto resolution_u = surface->GetResolutionU();
                auto resolution_v = surface->GetResolutionV();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto grp = m_shapeBuilder->CreatePbrSurfaceShape(geometry, material, transform, resolution_u, resolution_v, double_faced, wireframe);
                group->addChild(grp);
                break;
            }
            default: {
                ChVisualShape::ReportUnsupported(shape->GetType(), "Chrono::VSG");
                break;
            }
        }
    }
}

void ChVisualSystemVSG::PopulateVisualShapesMutable(vsg::ref_ptr<vsg::Group> group, std::shared_ptr<ChVisualModel> model) {
    for (auto& shape_instance : model->GetShapeInstances()) {
        auto& shape = shape_instance.shape;

        if (!shape->IsMutable())
            continue;

        const auto& X_SM = shape_instance.frame;

        //// RADU TODO: process glyphs
        //// For now, only treat the trimeshes in the visual model

        if (shape->GetType() != ChVisualShape::Type::TRIANGLEMESH)
            continue;

        auto trimesh = std::static_pointer_cast<ChVisualShapeTriangleMesh>(shape);

        if (trimesh->GetMesh()->GetNumTriangles() == 0)
            continue;

        bool double_faced = trimesh->IsDoubleFaced();
        bool wireframe = trimesh->IsWireframe();

        auto transform = vsg::MatrixTransform::create();
        transform->matrix = vsg::dmat4CH(X_SM, trimesh->GetScale());
        auto child = trimesh->GetNumMaterials() > 0
                         ? m_shapeBuilder->CreateTrimeshPbrMatShape(trimesh->GetMesh(), transform, trimesh->GetMaterials(), double_faced, wireframe)
                         : m_shapeBuilder->CreateTrimeshColShape(trimesh->GetMesh(), transform, trimesh->GetColor(), trimesh->GetOpacity(), double_faced, wireframe);

        group->addChild(child);

        // Load deformable mesh data (for CPU->GPU transfer)

        DeformableMesh def_mesh;
        def_mesh.trimesh = trimesh->GetMesh();
        def_mesh.mesh_soup = true;

        def_mesh.vertices = vsg::visit<FindVec3BufferData<0>>(child).getBufferData();
        assert(def_mesh.vertices->size() == 3 * trimesh->GetMesh()->GetNumTriangles());
        def_mesh.vertices->properties.dataVariance = vsg::DYNAMIC_DATA;
        def_mesh.dynamic_vertices = true;

        if (!trimesh->IsWireframe()) {
            def_mesh.normals = vsg::visit<FindVec3BufferData<1>>(child).getBufferData();
            assert(def_mesh.normals->size() == def_mesh.vertices->size());
            def_mesh.normals->properties.dataVariance = vsg::DYNAMIC_DATA;
            def_mesh.dynamic_normals = true;
        } else {
            def_mesh.dynamic_normals = false;
        }

        if (trimesh->GetNumMaterials() == 0) {
            def_mesh.colors = vsg::visit<FindVec4BufferData<3>>(child).getBufferData();
            assert(def_mesh.colors->size() == def_mesh.vertices->size());
            def_mesh.colors->properties.dataVariance = vsg::DYNAMIC_DATA;
            def_mesh.dynamic_colors = true;
        } else {
            def_mesh.dynamic_colors = false;
        }

        m_def_meshes.push_back(def_mesh);
    }
}

void ChVisualSystemVSG::PopulateCollisionShapeFixed(vsg::ref_ptr<vsg::Group> group, std::shared_ptr<ChCollisionModel> model) {
    // Default visualization material for collision shapes
    auto material = chrono_types::make_shared<ChVisualMaterial>();
    material->SetDiffuseColor(m_collision_color);

    for (const auto& shape_instance : model->GetShapeInstances()) {
        const auto& shape = shape_instance.shape;
        const auto& X_SM = shape_instance.frame;

        switch (shape->GetType()) {
            case ChCollisionShape::Type::BOX: {
                auto box = std::static_pointer_cast<ChCollisionShapeBox>(shape);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, box->GetHalflengths());
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::BOX, material, transform, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::SPHERE: {
                auto sphere = std::static_pointer_cast<ChCollisionShapeSphere>(shape);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, sphere->GetRadius());
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::SPHERE, material, transform, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::ELLIPSOID: {
                auto ellipsoid = std::static_pointer_cast<ChCollisionShapeEllipsoid>(shape);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ellipsoid->GetSemiaxes());
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::SPHERE, material, transform, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::CYLINDER: {
                auto cylinder = std::static_pointer_cast<ChCollisionShapeCylinder>(shape);
                double rad = cylinder->GetRadius();
                double height = cylinder->GetHeight();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ChVector3d(rad, rad, height));
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::CYLINDER, material, transform, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::CAPSULE: {
                auto capsule = std::static_pointer_cast<ChCollisionShapeCapsule>(shape);
                double rad = capsule->GetRadius();
                double height = capsule->GetHeight();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ChVector3d(rad, rad, rad / 2 + height / 4));
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::CAPSULE, material, transform, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::CONE: {
                auto cone = std::static_pointer_cast<ChCollisionShapeCone>(shape);
                double rad = cone->GetRadius();
                double height = cone->GetHeight();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM, ChVector3d(rad, rad, height));
                auto grp = m_shapeBuilder->CreatePbrShape(ChVisualShape::Type::CONE, material, transform, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::ROUNDEDBOX: {
                auto rbox = std::static_pointer_cast<ChCollisionShapeRoundedBox>(shape);
                const ChVector3d& lengths = rbox->GetLengths();
                double sradius = rbox->GetSweepRadius();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto grp = m_shapeBuilder->CreatePbrRoundedShape(ChVisualShape::Type::ROUNDEDBOX, material, transform, lengths, sradius, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::ROUNDEDCYL: {
                auto rcyl = std::static_pointer_cast<ChCollisionShapeRoundedCylinder>(shape);
                double radius = rcyl->GetRadius();
                double height = rcyl->GetHeight();
                double sradius = rcyl->GetSweepRadius();
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto grp = m_shapeBuilder->CreatePbrRoundedShape(ChVisualShape::Type::ROUNDEDCYL, material, transform, ChVector3d(radius, radius, height), sradius, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::TRIANGLEMESH: {
                auto trimesh = std::static_pointer_cast<ChCollisionShapeTriangleMesh>(shape);
                if (trimesh->IsMutable())  // already treated as deformable mesh
                    break;
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto trimesh_connected = std::dynamic_pointer_cast<ChTriangleMeshConnected>(trimesh->GetMesh());
                if (!trimesh_connected)  //// TODO: ChTriangleMeshSoup
                    break;
                auto grp = m_shapeBuilder->CreateTrimeshColShape(trimesh_connected, transform, m_collision_color, 1.0f, true, true);
                group->addChild(grp);
                break;
            }
            case ChCollisionShape::Type::CONVEXHULL: {
                auto hull = std::static_pointer_cast<ChCollisionShapeConvexHull>(shape);
                if (hull->IsMutable())  // already treated as deformable mesh
                    break;
                auto trimesh_connected = chrono_types::make_shared<ChTriangleMeshConnected>();
                bt_utils::ChConvexHullLibraryWrapper::ComputeHull(hull->GetPoints(), *trimesh_connected);
                auto transform = vsg::MatrixTransform::create();
                transform->matrix = vsg::dmat4CH(X_SM);
                auto grp = m_shapeBuilder->CreateTrimeshColShape(trimesh_connected, transform, m_collision_color, 1.0f, true, true);
                group->addChild(grp);
                break;
            }
            default: {
                ChCollisionShape::ReportUnsupported(shape->GetType(), "Chrono::VSG");
                break;
            }
        }
    }
}

void ChVisualSystemVSG::PopulateCollisionShapeMutable(vsg::ref_ptr<vsg::Group> group, std::shared_ptr<ChCollisionModel> model) {
    // Default visualization material for collision shapes
    auto material = chrono_types::make_shared<ChVisualMaterial>();
    material->SetDiffuseColor(m_collision_color);

    for (const auto& shape_instance : model->GetShapeInstances()) {
        const auto& shape = shape_instance.shape;

        if (!shape->IsMutable())
            continue;

        const auto& X_SM = shape_instance.frame;

        //// RADU TODO: process convex hulls and triangle mesh soup
        //// For now, only treat the trimeshes in the collision model

        auto trimesh = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(shape);
        if (!trimesh)  //// TODO: ChCollisionShapeConvexHull
            continue;

        if (trimesh->GetMesh()->GetNumTriangles() == 0)
            continue;

        auto transform = vsg::MatrixTransform::create();
        transform->matrix = vsg::dmat4CH(X_SM);
        auto trimesh_connected = std::dynamic_pointer_cast<ChTriangleMeshConnected>(trimesh->GetMesh());
        if (!trimesh_connected)  //// TODO: ChTriangleMeshSoup
            continue;

        auto child = m_shapeBuilder->CreateTrimeshColShape(trimesh_connected, transform, m_collision_color, 1.0f, true, true);
        group->addChild(child);

        // Load deformable mesh data (for CPU->GPU transfer)
        // No need to transfer normals (always wireframe) nor colors (no false-coloring)

        DeformableMesh def_mesh;
        def_mesh.trimesh = trimesh_connected;
        def_mesh.mesh_soup = true;

        def_mesh.vertices = vsg::visit<FindVec3BufferData<0>>(child).getBufferData();
        assert(def_mesh.vertices->size() == 3 * trimesh->GetMesh()->GetNumTriangles());
        def_mesh.vertices->properties.dataVariance = vsg::DYNAMIC_DATA;
        def_mesh.dynamic_vertices = true;

        def_mesh.dynamic_normals = false;
        def_mesh.dynamic_colors = false;

        m_def_meshes.push_back(def_mesh);
    }
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::Update() {
    if (m_show_abs_frame) {
        for (auto& child : m_absFrameScene->children) {
            vsg::ref_ptr<vsg::MatrixTransform> transform;
            if (!child.node->getValue("Transform", transform))
                continue;

            transform->matrix = vsg::dmat4CH(ChFramed(), m_scale_multiplier * m_abs_frame_scale);
        }
    }

    // Update VSG nodes for object reference frame visualization
    for (auto& child : m_refFrameScene->children) {
        std::shared_ptr<ChObj> obj;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Object", obj))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;

        transform->matrix = vsg::dmat4CH(obj->GetVisualModelFrame(), m_scale_multiplier * m_ref_frame_scale);
    }

    // Update VSG nodes for body COM visualization
    for (auto& child : m_comFrameScene->children) {
        std::shared_ptr<ChBody> body;
        std::shared_ptr<soa::ChSoaMobilizedBody> mbody;
        vsg::ref_ptr<vsg::MatrixTransform> transform;

        if (!child.node->getValue("Transform", transform))
            continue;

        if (child.node->getValue("Body", body))
            transform->matrix = vsg::dmat4CH(body->GetFrameCOMToAbs(), m_scale_multiplier * m_com_frame_scale);
        else if (child.node->getValue("MobilizedBody", mbody))
            transform->matrix = vsg::dmat4CH(mbody->getAbsCOMPos(), m_scale_multiplier * m_com_frame_scale);
        else
            continue;
    }

    // Update VSG nodes for link frame visualization
    for (auto& child : m_linkFrameScene->children) {
        LinkType type;
        int body;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Type", type))
            continue;
        if (!child.node->getValue("Body", body))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;

        switch (type) {
            case LinkType::LINK: {
                std::shared_ptr<ChLinkBase> link;
                if (!child.node->getValue("Link", link))
                    continue;

                if (body == 1)
                    transform->matrix = vsg::dmat4CH(link->GetFrame1Abs(), m_scale_multiplier * m_link_frame_scale);
                else
                    transform->matrix = vsg::dmat4CH(link->GetFrame2Abs(), m_scale_multiplier * m_link_frame_scale);

                break;
            }
            case LinkType::MOBILIZER: {
                std::shared_ptr<soa::ChSoaMobilizedBody> mbody;
                if (!child.node->getValue("MobilizedBody", mbody))
                    continue;
                if (body == 1)
                    transform->matrix = vsg::dmat4CH(mbody->getAbsInboardFrame(), m_scale_multiplier * m_link_frame_scale);
                else
                    transform->matrix = vsg::dmat4CH(mbody->getAbsOutboardFrame(), m_scale_multiplier * m_link_frame_scale);

                break;
            }
        }
    }

    // Update all VSG nodes with object visualization assets
    for (const auto& child : m_visFixedScene->children) {
        std::shared_ptr<ChObj> obj;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Object", obj))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;
        transform->matrix = vsg::dmat4CH(obj->GetVisualModelFrame());
    }

    for (const auto& child : m_visMutableScene->children) {
        ObjectType type;
        std::shared_ptr<ChObj> obj;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Type", type))
            continue;
        if (type != ObjectType::BODY && type != ObjectType::LINK)
            continue;
        if (!child.node->getValue("Object", obj))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;
        transform->matrix = vsg::dmat4CH(obj->GetVisualModelFrame());
    }

    // Update all VSG nodes with point-point visualization assets
    for (const auto& child : m_pointpointScene->children) {
        std::shared_ptr<ChVisualShape> shape;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Shape", shape))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;

        if (auto segshape = std::dynamic_pointer_cast<ChVisualShapeSegment>(shape)) {
            double length;
            auto X = PointPointFrame(segshape->GetPoint1Abs(), segshape->GetPoint2Abs(), length);
            transform->matrix = vsg::dmat4CH(X, ChVector3d(0, length, 0));
        } else if (auto sprshape = std::dynamic_pointer_cast<ChVisualShapeSpring>(shape)) {
            double rad = sprshape->GetRadius();
            double length;
            auto X = PointPointFrame(sprshape->GetPoint1Abs(), sprshape->GetPoint2Abs(), length);
            transform->matrix = vsg::dmat4CH(X, ChVector3d(rad, length, rad));
        }
    }

    // Update all VSG nodes with collision visualization
    for (const auto& child : m_collFixedScene->children) {
        std::shared_ptr<ChContactable> obj;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Object", obj))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;
        transform->matrix = vsg::dmat4CH(obj->GetCollisionModelFrame());
    }

    for (const auto& child : m_collMutableScene->children) {
        std::shared_ptr<ChContactable> obj;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        if (!child.node->getValue("Object", obj))
            continue;
        if (!child.node->getValue("Transform", transform))
            continue;
        transform->matrix = vsg::dmat4CH(obj->GetCollisionModelFrame());
    }

    // Update all VSG nodes with contact visualization
    if (m_show_contact_normals || m_show_contact_forces) {
        // Reset contact drawer
        m_contact_creator->Reset();

        // Traverse contacts and update VSG nodes
        unsigned int num_contacts = 0;
        for (auto sys : m_systems) {
            sys->GetContactContainer()->ReportAllContacts(m_contact_creator);
            num_contacts += sys->GetNumContacts();
        }

        // Set visibility of VSG contact nodes (always hide the "extra" contact nodes)
        for (unsigned int i = 0; i < m_max_num_contacts; i++) {
            vsg::Mask mask_normals = m_show_contact_normals;
            vsg::Mask mask_forces = m_show_contact_forces;
            if (i >= num_contacts) {
                mask_normals = false;
                mask_forces = false;
            }
            m_contactNormalsScene->children[i].mask = mask_normals;
            m_contactForcesScene->children[i].mask = mask_forces;
        }
    }
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::CreateContacts() {
    ChFramed X;
    vsg::ref_ptr<vsg::MatrixTransform> transform;

    for (unsigned int i = 0; i < m_max_num_contacts; i++) {
        auto material = chrono_types::make_shared<ChVisualMaterial>();
        material->SetDiffuseColor(m_contact_normals_color);
        vsg::Mask mask = m_show_contact_normals;

        transform = vsg::MatrixTransform::create();
        transform->matrix = vsg::dmat4CH(X, ChVector3d(0, 1, 0));
        auto group = m_shapeBuilder->CreateUnitSegment(material, transform, 1.0f, true);
        group->setValue("Transform", transform);

        auto colors = vsg::visit<FindVec3BufferData<1>>(group).getBufferData();
        colors->properties.dataVariance = vsg::DYNAMIC_DATA;
        m_contact_normals_colors.push_back(colors);

        m_contactNormalsScene->addChild(mask, group);
    }

    for (unsigned int i = 0; i < m_max_num_contacts; i++) {
        auto material = chrono_types::make_shared<ChVisualMaterial>();
        material->SetDiffuseColor(m_contact_forces_color);
        vsg::Mask mask = m_show_contact_forces;

        transform = vsg::MatrixTransform::create();
        transform->matrix = vsg::dmat4CH(X, ChVector3d(0, 1, 0));
        auto group = m_shapeBuilder->CreateUnitSegment(material, transform, 1.0f, true);
        group->setValue("Transform", transform);

        auto colors = vsg::visit<FindVec3BufferData<1>>(group).getBufferData();
        colors->properties.dataVariance = vsg::DYNAMIC_DATA;
        m_contact_forces_colors.push_back(colors);

        m_contactForcesScene->addChild(mask, group);
    }
}

ChVisualSystemVSG::CreateContactsVSG::CreateContactsVSG(ChVisualSystemVSG* app) : m_app(app), m_crt_contact(0) {}

void ChVisualSystemVSG::CreateContactsVSG::Reset() {
    m_crt_contact = 0;
}

bool ChVisualSystemVSG::CreateContactsVSG::OnReportContact(const ChVector3d& pA,
                                                           const ChVector3d& pB,
                                                           const ChMatrix33<>& plane_coord,
                                                           double distance,
                                                           double eff_Radius,
                                                           const ChVector3d& react_forces,
                                                           const ChVector3d& react_torques,
                                                           ChContactable* modA,
                                                           ChContactable* modB,
                                                           int constraint_offset) {
    // If we reached the allotted number of contact nodes, return now and stop scanning contacts
    if (m_crt_contact >= m_app->m_max_num_contacts)
        return false;

    if (m_app->m_show_contact_normals) {
        auto len = m_app->m_contact_normals_scale;
        auto X = PointPointFrame(pB, pB - plane_coord.GetAxisX() * len, len);

        auto child = m_app->m_contactNormalsScene->children[m_crt_contact];

        vsg::ref_ptr<vsg::MatrixTransform> transform;
        child.node->getValue("Transform", transform);
        transform->matrix = vsg::dmat4CH(X, ChVector3d(0, len, 0));
    }

    if (m_app->m_show_contact_forces) {
        auto scaled_force = react_forces / 1000;
        auto vec = plane_coord * (scaled_force * m_app->m_contact_forces_scale);
        auto len = vec.Length();
        auto X = PointPointFrame(pA, pA + vec, len);

        auto child = m_app->m_contactForcesScene->children[m_crt_contact];

        vsg::ref_ptr<vsg::MatrixTransform> transform;
        child.node->getValue("Transform", transform);
        transform->matrix = vsg::dmat4CH(X, ChVector3d(0, len, 0));
    }

    m_crt_contact++;

    // Continue scanning contacts
    return true;
}

/*
 *
 * TODO: this version does not work with current VSG if shadows are enabled.
 * This is because there are issues with creating nodes after initialization of the shadow processing!
 *

ChVisualSystemVSG::CreateContactsVSG::CreateContactsVSG(ChVisualSystemVSG* app)
    : m_app(app), m_num_existing_normals_nodes(0), m_num_existing_forces_nodes(0) {
    m_mat_normals = chrono_types::make_shared<ChVisualMaterial>();
    m_mat_normals->SetDiffuseColor(m_app->m_contact_normals_color);
    m_mat_forces = chrono_types::make_shared<ChVisualMaterial>();
    m_mat_forces->SetDiffuseColor(m_app->m_contact_forces_color);
}

void ChVisualSystemVSG::CreateContactsVSG::Reset() {
    m_num_existing_normals_nodes = m_app->m_contactNormalsScene->children.size();
    m_num_existing_forces_nodes = m_app->m_contactForcesScene->children.size();
    m_crt_normals_node = 0;
    m_crt_forces_node = 0;
}

bool ChVisualSystemVSG::CreateContactsVSG::OnReportContact(const ChVector3d& pA,
                                                           const ChVector3d& pB,
                                                           const ChMatrix33<>& plane_coord,
                                                           double distance,
                                                           double eff_Radius,
                                                           const ChVector3d& react_forces,
                                                           const ChVector3d& react_torques,
                                                           ChContactable* modA,
                                                           ChContactable* modB) {
    if (m_app->m_show_contact_normals) {
        auto len = m_app->m_contact_normals_scale;
        auto X = PointPointFrame(pB, pB - plane_coord.GetAxisX() * len, len);
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        vsg::Mask mask = m_app->m_show_contact_normals;

        if (m_crt_normals_node < m_num_existing_normals_nodes) {
            auto child = m_app->m_contactNormalsScene->children[m_crt_normals_node];
            child.node->getValue("Transform", transform);
            transform->matrix = vsg::dmat4CH(X, ChVector3d(0, len, 0));
        } else {
            transform = vsg::MatrixTransform::create();
            transform->matrix = vsg::dmat4CH(X, ChVector3d(0, len, 0));
            auto group = m_app->m_shapeBuilder->CreateUnitSegment(m_mat_normals, transform, 1.0f);
            group->setValue("Transform", transform);
            m_app->m_contactNormalsScene->addChild(mask, group);
        }

        m_crt_normals_node++;
    }

    if (m_app->m_show_contact_forces) {
        auto vec = plane_coord * (react_forces * m_app->m_contact_forces_scale);
        auto len = vec.Length();
        auto X = PointPointFrame(pA, pA + vec, len);
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        vsg::Mask mask = m_app->m_show_contact_forces;

        if (m_crt_forces_node < m_num_existing_forces_nodes) {
            auto child = m_app->m_contactForcesScene->children[m_crt_normals_node];
            child.node->getValue("Transform", transform);
            transform->matrix = vsg::dmat4CH(X, ChVector3d(0, len, 0));
        } else {
            transform = vsg::MatrixTransform::create();
            transform->matrix = vsg::dmat4CH(X, ChVector3d(0, len, 0));
            auto group = m_app->m_shapeBuilder->CreateUnitSegment(m_mat_forces, transform, 1.0f);
            group->setValue("Transform", transform);
            m_app->m_contactForcesScene->addChild(mask, group);
        }

        m_crt_forces_node++;
    }

    // Continue scanning contacts
    return true;
}
*/

void ChVisualSystemVSG::OnSetup(ChSystem* sys) {
    //// RADU TODO
    ////    delete VSG elements associated with physics items no longer present in the system
}

int ChVisualSystemVSG::AddVisualModel(std::shared_ptr<ChVisualModel> model, const ChFrame<>& frame) {
    // Important for update: keep the correct scene-graph hierarchy
    //     model_group->model_transform->shapes_group

    // Create a group to hold this visual model
    auto vis_model_group = vsg::Group::create();

    // Create a group to hold the shapes with their sub-transforms
    auto vis_shapes_group = vsg::Group::create();

    // Populate the group with shapes in the visual model
    PopulateVisualShapesFixed(vis_shapes_group, model);

    // Attach a transform to the group and initialize it with the provided frame
    auto vis_model_transform = vsg::MatrixTransform::create();
    vis_model_transform->matrix = vsg::dmat4CH(frame);
    vis_model_transform->subgraphRequiresLocalFrustum = true;  // Enable frustum culling to reduce recordAndSubmit overhead
    if (m_options->sharedObjects) {
        m_options->sharedObjects->share(vis_model_group);
        m_options->sharedObjects->share(vis_model_transform);
    }
    vis_model_transform->addChild(vis_shapes_group);
    vis_model_group->addChild(vis_model_transform);

    // Set group properties
    vis_model_group->setValue("Transform", vis_model_transform);

    // Add the group to the global holder
    m_decoScene->addChild(vis_model_group);

    return m_decoScene->children.size() - 1;
}

int ChVisualSystemVSG::AddVisualModel(std::shared_ptr<ChVisualShape> shape, const ChFrame<>& frame) {
    auto model = chrono_types::make_shared<ChVisualModel>();
    model->AddShape(shape);
    return AddVisualModel(model, frame);
}

void ChVisualSystemVSG::UpdateVisualModel(int id, const ChFrame<>& frame) {
    if (id == -1 || id >= m_decoScene->children.size()) {
        return;
    }

    auto model_group = m_decoScene->children[id];
    vsg::ref_ptr<vsg::MatrixTransform> transform;
    if (!model_group->getValue("Transform", transform))
        return;

    transform->matrix = vsg::dmat4CH(frame);
}

// -----------------------------------------------------------------------------

void ChVisualSystemVSG::AddGrid(double x_step, double y_step, int nx, int ny, ChCoordsysd pos, ChColor col) {
    m_decoScene->addChild(m_shapeBuilder->CreateGrid(x_step, y_step, nx, ny, pos, col));
}

void ChVisualSystemVSG::ExportScreenImage() {
    // code taken from vsgExamples vsgscreenshot.cpp

    auto width = m_window->extent2D().width;
    auto height = m_window->extent2D().height;

    auto device = m_window->getDevice();
    auto physicalDevice = m_window->getPhysicalDevice();
    auto swapchain = m_window->getSwapchain();

    // get the color buffer image of the previous rendered frame as the current frame hasn't been rendered yet.  The 1
    // in window->imageIndex(1) means image from 1 frame ago.
    auto sourceImage = m_window->imageView(m_window->imageIndex(1))->image;

    VkFormat sourceImageFormat = swapchain->getImageFormat();
    VkFormat targetImageFormat = sourceImageFormat;

    //
    // 1) Check to see if Blit is supported.
    //
    VkFormatProperties srcFormatProperties;
    vkGetPhysicalDeviceFormatProperties(*(physicalDevice), sourceImageFormat, &srcFormatProperties);

    VkFormatProperties destFormatProperties;
    vkGetPhysicalDeviceFormatProperties(*(physicalDevice), VK_FORMAT_R8G8B8A8_SRGB, &destFormatProperties);

    bool supportsBlit =
        ((srcFormatProperties.optimalTilingFeatures & VK_FORMAT_FEATURE_BLIT_SRC_BIT) != 0) && ((destFormatProperties.linearTilingFeatures & VK_FORMAT_FEATURE_BLIT_DST_BIT) != 0);

    if (supportsBlit) {
        // we can automatically convert the image format when using Blit, so take advantage of it to ensure RGBA
        targetImageFormat = VK_FORMAT_R8G8B8A8_SRGB;
    }

    //
    // 2) create image to write to
    //
    auto destinationImage = vsg::Image::create();
    destinationImage->imageType = VK_IMAGE_TYPE_2D;
    destinationImage->format = targetImageFormat;
    destinationImage->extent.width = width;
    destinationImage->extent.height = height;
    destinationImage->extent.depth = 1;
    destinationImage->arrayLayers = 1;
    destinationImage->mipLevels = 1;
    destinationImage->initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    destinationImage->samples = VK_SAMPLE_COUNT_1_BIT;
    destinationImage->tiling = VK_IMAGE_TILING_LINEAR;
    destinationImage->usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT;

    destinationImage->compile(device);

    // Use host-cached memory if available: reading back from uncached (write-combined) memory is very slow.
    auto memoryRequirements = destinationImage->getMemoryRequirements(device->deviceID);
    vsg::ref_ptr<vsg::DeviceMemory> deviceMemory;
    try {
        deviceMemory =
            vsg::DeviceMemory::create(device, memoryRequirements, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
    } catch (const vsg::Exception&) {
        deviceMemory = vsg::DeviceMemory::create(device, memoryRequirements, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    }

    destinationImage->bind(deviceMemory, 0);

    //
    // 3) create command buffer and submit to graphics queue
    //
    auto commands = vsg::Commands::create();

    // 3.a) transition destinationImage to transfer destination initialLayout
    auto transitionDestinationImageToDestinationLayoutBarrier = vsg::ImageMemoryBarrier::create(0,                                     // srcAccessMask
                                                                                                VK_ACCESS_TRANSFER_WRITE_BIT,          // dstAccessMask
                                                                                                VK_IMAGE_LAYOUT_UNDEFINED,             // oldLayout
                                                                                                VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,  // newLayout
                                                                                                VK_QUEUE_FAMILY_IGNORED,               // srcQueueFamilyIndex
                                                                                                VK_QUEUE_FAMILY_IGNORED,               // dstQueueFamilyIndex
                                                                                                destinationImage,                      // image
                                                                                                VkImageSubresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}  // subresourceRange
    );

    // 3.b) transition swapChainImage from present to transfer source initialLayout
    auto transitionSourceImageToTransferSourceLayoutBarrier = vsg::ImageMemoryBarrier::create(VK_ACCESS_MEMORY_READ_BIT,                                      // srcAccessMask
                                                                                              VK_ACCESS_TRANSFER_READ_BIT,                                    // dstAccessMask
                                                                                              VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,                                // oldLayout
                                                                                              VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,                           // newLayout
                                                                                              VK_QUEUE_FAMILY_IGNORED,                                        // srcQueueFamilyIndex
                                                                                              VK_QUEUE_FAMILY_IGNORED,                                        // dstQueueFamilyIndex
                                                                                              sourceImage,                                                    // image
                                                                                              VkImageSubresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}  // subresourceRange
    );

    auto cmd_transitionForTransferBarrier = vsg::PipelineBarrier::create(VK_PIPELINE_STAGE_TRANSFER_BIT,                        // srcStageMask
                                                                         VK_PIPELINE_STAGE_TRANSFER_BIT,                        // dstStageMask
                                                                         0,                                                     // dependencyFlags
                                                                         transitionDestinationImageToDestinationLayoutBarrier,  // barrier
                                                                         transitionSourceImageToTransferSourceLayoutBarrier     // barrier
    );

    commands->addChild(cmd_transitionForTransferBarrier);

    if (supportsBlit) {
        // 3.c.1) if Blit using vkCmdBlitImage
        VkImageBlit region{};
        region.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        region.srcSubresource.layerCount = 1;
        region.srcOffsets[0] = VkOffset3D{0, 0, 0};
        region.srcOffsets[1] = VkOffset3D{static_cast<int32_t>(width), static_cast<int32_t>(height), 1};
        region.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        region.dstSubresource.layerCount = 1;
        region.dstOffsets[0] = VkOffset3D{0, 0, 0};
        region.dstOffsets[1] = VkOffset3D{static_cast<int32_t>(width), static_cast<int32_t>(height), 1};

        auto blitImage = vsg::BlitImage::create();
        blitImage->srcImage = sourceImage;
        blitImage->srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        blitImage->dstImage = destinationImage;
        blitImage->dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        blitImage->regions.push_back(region);
        blitImage->filter = VK_FILTER_NEAREST;

        commands->addChild(blitImage);
    } else {
        // 3.c.2) else use vkCmdCopyImage

        VkImageCopy region{};
        region.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        region.srcSubresource.layerCount = 1;
        region.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        region.dstSubresource.layerCount = 1;
        region.extent.width = width;
        region.extent.height = height;
        region.extent.depth = 1;

        auto copyImage = vsg::CopyImage::create();
        copyImage->srcImage = sourceImage;
        copyImage->srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        copyImage->dstImage = destinationImage;
        copyImage->dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        copyImage->regions.push_back(region);

        commands->addChild(copyImage);
    }

    // 3.d) transition destination image from transfer destination layout to general layout to enable mapping to image
    // DeviceMemory
    auto transitionDestinationImageToMemoryReadBarrier = vsg::ImageMemoryBarrier::create(VK_ACCESS_TRANSFER_WRITE_BIT,                                   // srcAccessMask
                                                                                         VK_ACCESS_MEMORY_READ_BIT,                                      // dstAccessMask
                                                                                         VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,                           // oldLayout
                                                                                         VK_IMAGE_LAYOUT_GENERAL,                                        // newLayout
                                                                                         VK_QUEUE_FAMILY_IGNORED,                                        // srcQueueFamilyIndex
                                                                                         VK_QUEUE_FAMILY_IGNORED,                                        // dstQueueFamilyIndex
                                                                                         destinationImage,                                               // image
                                                                                         VkImageSubresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}  // subresourceRange
    );

    // 3.e) transition swap chain image back to present
    auto transitionSourceImageBackToPresentBarrier = vsg::ImageMemoryBarrier::create(VK_ACCESS_TRANSFER_READ_BIT,                                    // srcAccessMask
                                                                                     VK_ACCESS_MEMORY_READ_BIT,                                      // dstAccessMask
                                                                                     VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,                           // oldLayout
                                                                                     VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,                                // newLayout
                                                                                     VK_QUEUE_FAMILY_IGNORED,                                        // srcQueueFamilyIndex
                                                                                     VK_QUEUE_FAMILY_IGNORED,                                        // dstQueueFamilyIndex
                                                                                     sourceImage,                                                    // image
                                                                                     VkImageSubresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}  // subresourceRange
    );

    auto cmd_transitionFromTransferBarrier = vsg::PipelineBarrier::create(VK_PIPELINE_STAGE_TRANSFER_BIT,                 // srcStageMask
                                                                          VK_PIPELINE_STAGE_TRANSFER_BIT,                 // dstStageMask
                                                                          0,                                              // dependencyFlags
                                                                          transitionDestinationImageToMemoryReadBarrier,  // barrier
                                                                          transitionSourceImageBackToPresentBarrier       // barrier
    );

    commands->addChild(cmd_transitionFromTransferBarrier);

    auto fence = vsg::Fence::create(device);
    auto queueFamilyIndex = physicalDevice->getQueueFamily(VK_QUEUE_GRAPHICS_BIT);
    auto commandPool = vsg::CommandPool::create(device, queueFamilyIndex);
    auto queue = device->getQueue(queueFamilyIndex);

    vsg::submitCommandsToQueue(commandPool, fence, 100000000000, queue, [&](vsg::CommandBuffer& commandBuffer) { commands->record(commandBuffer); });

    //
    // 4) map image and copy
    //
    VkImageSubresource subResource{VK_IMAGE_ASPECT_COLOR_BIT, 0, 0};
    VkSubresourceLayout subResourceLayout;
    vkGetImageSubresourceLayout(*device, destinationImage->vk(device->deviceID), &subResource, &subResourceLayout);

    // Copy the mapped memory into a CPU array before encoding, in a single sequential pass: the image writers read each
    // pixel several times, which is very slow from memory that is not host-cached. The mapped memory is not contiguous
    // like vsg::Array2D if rows are padded, so map it as a flat ubyteArray (unmapped on destruction) and copy row by row.
    size_t destRowWidth = width * sizeof(vsg::ubvec4);
    auto mappedData =
        vsg::MappedData<vsg::ubyteArray>::create(deviceMemory, subResourceLayout.offset, 0, vsg::Data::Properties{targetImageFormat}, subResourceLayout.rowPitch * height);
    auto imageData = vsg::ubvec4Array2D::create(width, height, vsg::Data::Properties{targetImageFormat});
    for (uint32_t row = 0; row < height; ++row) {
        std::memcpy(imageData->dataPointer(row * width), mappedData->dataPointer(row * subResourceLayout.rowPitch), destRowWidth);
    }

    // Make the image opaque. The alpha channel of the color buffer holds blending results for translucent objects; it
    // is ignored on screen, but image viewers would show those objects washed out over the viewer background.
    switch (targetImageFormat) {
        case VK_FORMAT_R8G8B8A8_UNORM:
        case VK_FORMAT_R8G8B8A8_SRGB:
        case VK_FORMAT_B8G8R8A8_UNORM:
        case VK_FORMAT_B8G8R8A8_SRGB:
            for (auto& pixel : *imageData)
                pixel.a = 255;
            break;
        default:
            break;
    }

    if (!vsg::write(imageData, m_image_filename, m_options)) {
        cout << "Failed to write color buffer to " << m_image_filename << endl;
    }
}

}  // namespace vsg3d
}  // namespace chrono
