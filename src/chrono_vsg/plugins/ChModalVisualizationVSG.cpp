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

#include "chrono/utils/ChConstants.h"

#include "chrono_vsg/plugins/ChModalVisualizationVSG.h"

namespace chrono {
namespace vsg3d {

// -----------------------------------------------------------------------------

// GUI panel of the modal visualization plugin
class ChModalGuiComponentVSG : public ChGuiComponentVSG {
  public:
    ChModalGuiComponentVSG(ChModalVisualizationVSG* plugin) : m_plugin(plugin) {}

    virtual void render(vsg::CommandBuffer& cb) override {
        // Start out at the right side of the window, below the logo (only the initial position is set)
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - GUI_PADDING, viewport->WorkPos.y + 100.0f), ImGuiCond_FirstUseEver, ImVec2(1.0f, 0.0f));
        // Fixed width, so that the panel does not grow past the right edge as its contents change
        ImGui::SetNextWindowSize(ImVec2(280.0f, 0.0f));
        ImGui::Begin("Modes");

        int num_modes = m_plugin->GetNumModes();
        if (num_modes == 0) {
            ImGui::TextUnformatted("No modes");
            ImGui::End();
            return;
        }

        ImGui::PushItemWidth(150.0f);

        int mode = m_plugin->GetMode();
        if (ImGui::SliderInt("Mode", &mode, 1, num_modes))
            m_plugin->SetMode(mode);

        int i = m_plugin->m_mode;
        if (i < m_plugin->m_freq.size())
            ImGui::Text("Frequency: %.4g", m_plugin->m_freq(i));
        if (i < m_plugin->m_damping_ratios.size())
            ImGui::Text("Damping ratio: %.3g", m_plugin->m_damping_ratios(i));

        double amplitude = m_plugin->m_amplitude;
        if (ImGui::InputDouble("Amplitude", &amplitude, 0.0, 0.0, "%.3g"))
            m_plugin->SetAmplitude(amplitude);

        double speed_factor = m_plugin->m_speed_factor;
        if (ImGui::InputDouble("Speed factor", &speed_factor, 0.0, 0.0, "%.3g"))
            m_plugin->SetSpeedFactor(speed_factor);

        bool fixed_frequency = m_plugin->m_fixed_frequency;
        if (ImGui::Checkbox("Fixed frequency", &fixed_frequency))
            m_plugin->SetFixedFrequency(fixed_frequency);

        ImGui::PopItemWidth();
        ImGui::End();
    }

  private:
    ChModalVisualizationVSG* m_plugin;
};

// -----------------------------------------------------------------------------

ChModalVisualizationVSG::ChModalVisualizationVSG() : m_assembly(nullptr), m_mode(0), m_amplitude(1.0), m_speed_factor(1.0), m_fixed_frequency(false) {}

void ChModalVisualizationVSG::AttachAssembly(const ChAssembly& assembly, const ChMatrixDynamic<double>& eigvects, const ChVectorDynamic<double>& freq) {
    AttachAssembly(assembly, ChMatrixDynamic<std::complex<double>>(eigvects.cast<std::complex<double>>()), freq);
}

void ChModalVisualizationVSG::AttachAssembly(const ChAssembly& assembly, const ChMatrixDynamic<std::complex<double>>& eigvects, const ChVectorDynamic<double>& freq) {
    RestoreInitialState();

    // The animation sets the state of the assembly, which a system exposes only as const
    m_assembly = const_cast<ChAssembly*>(&assembly);
    UpdateModes(eigvects, freq);
    ResetInitialState();
}

void ChModalVisualizationVSG::UpdateModes(const ChMatrixDynamic<double>& eigvects, const ChVectorDynamic<double>& freq) {
    UpdateModes(ChMatrixDynamic<std::complex<double>>(eigvects.cast<std::complex<double>>()), freq);
}

void ChModalVisualizationVSG::UpdateModes(const ChMatrixDynamic<std::complex<double>>& eigvects, const ChVectorDynamic<double>& freq) {
    m_eigvects = eigvects;
    m_freq = freq;
    m_damping_ratios.resize(0);
    SetMode(1);
}

void ChModalVisualizationVSG::UpdateModes(const ChMatrixDynamic<std::complex<double>>& eigvects,
                                          const ChVectorDynamic<double>& freq,
                                          const ChVectorDynamic<double>& damping_ratios) {
    UpdateModes(eigvects, freq);
    m_damping_ratios = damping_ratios;
}

void ChModalVisualizationVSG::SetMode(int mode) {
    m_mode = std::clamp(mode - 1, 0, std::max(0, GetNumModes() - 1));
}

void ChModalVisualizationVSG::SetAmplitude(double amplitude) {
    m_amplitude = std::max(0.0, amplitude);
}

void ChModalVisualizationVSG::SetSpeedFactor(double speed_factor) {
    m_speed_factor = std::max(0.0, speed_factor);
}

void ChModalVisualizationVSG::SetFixedFrequency(bool val) {
    m_fixed_frequency = val;
}

void ChModalVisualizationVSG::ResetInitialState() {
    if (!m_assembly)
        return;

    m_assembly->Setup();
    m_x0.setZero(m_assembly->GetNumCoordsPosLevel(), nullptr);
    ChStateDelta v;
    v.setZero(m_assembly->GetNumCoordsVelLevel(), nullptr);
    double time;
    m_assembly->IntStateGather(0, m_x0, 0, v, time);

    ResetTimer();
}

void ChModalVisualizationVSG::ResetTimer() {
    m_timer.start(true);
}

void ChModalVisualizationVSG::RestoreInitialState() {
    if (!m_assembly || m_x0.size() != m_assembly->GetNumCoordsPosLevel())
        return;

    ChStateDelta v;
    v.setZero(m_assembly->GetNumCoordsVelLevel(), nullptr);
    m_assembly->IntStateScatter(0, m_x0, 0, v, m_assembly->GetChTime(), UpdateFlags::UPDATE_ALL);
}

// -----------------------------------------------------------------------------

void ChModalVisualizationVSG::OnInitialize() {
    m_vsys->AddGuiComponent(chrono_types::make_shared<ChModalGuiComponentVSG>(this));
    ResetTimer();
}

void ChModalVisualizationVSG::OnRender() {
    if (!m_assembly || GetNumModes() == 0 || m_mode >= m_freq.size())
        return;

    int nx = (int)m_assembly->GetNumCoordsPosLevel();
    int nv = (int)m_assembly->GetNumCoordsVelLevel();
    if (m_x0.size() != nx || m_eigvects.rows() < nv)
        return;

    // Mode shape: the velocity-level part of the eigenvector, normalized to unit length
    ChVectorDynamic<std::complex<double>> u = m_eigvects.col(m_mode).head(nv);
    double norm = u.norm();
    if (norm == 0)
        return;
    u /= norm;

    double f = m_fixed_frequency ? 1.0 : m_freq(m_mode);
    double angle = CH_2PI * f * m_speed_factor * m_timer.GetTimeSeconds();

    ChStateDelta dx;
    dx.setZero(nv, nullptr);
    dx = m_amplitude * (u.real() * std::sin(angle) + u.imag() * std::cos(angle));

    ChState x;
    x.setZero(nx, nullptr);
    ChStateDelta v;
    v.setZero(nv, nullptr);
    m_assembly->IntStateIncrement(0, x, m_x0, 0, dx);
    m_assembly->IntStateScatter(0, x, 0, v, m_assembly->GetChTime(), UpdateFlags::UPDATE_ALL);
}

}  // end namespace vsg3d
}  // end namespace chrono
