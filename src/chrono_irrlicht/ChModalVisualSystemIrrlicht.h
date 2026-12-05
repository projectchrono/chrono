// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Dario Mangoni
// =============================================================================
//
// Irrlicht-based visualization wrapper for modal analysis. This class is derived
// from ChVisualSystemIrrlicht and provides functionality to draw mode shapes
// =============================================================================

#ifndef CH_MODAL_VISUAL_SYSTEM_IRRLICHT_H
#define CH_MODAL_VISUAL_SYSTEM_IRRLICHT_H

#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChUtils.h"

#include "chrono_irrlicht/ChVisualSystemIrrlicht.h"

namespace chrono {
namespace irrlicht {

/// @addtogroup irrlicht_module
/// @{

template <typename ScalarType>
class ChModalVisualSystemIrrlicht;

/// Custom Irrlicht event receiver for modal analysis visualization.
template <typename ScalarType>
class ChModalEventReceiver : public irr::IEventReceiver {
  public:
    // Construct a custom event receiver.
    ChModalEventReceiver(ChModalVisualSystemIrrlicht<ScalarType>* vsys) : m_modal_vsys(vsys) {}

    virtual bool OnEvent(const irr::SEvent& event) {
        // Process GUI events
        if (event.EventType == irr::EET_GUI_EVENT) {
            irr::s32 id = event.GUIEvent.Caller->getID();

            switch (event.GUIEvent.EventType) {
                case irr::gui::EGET_EDITBOX_ENTER:
                    switch (id) {
                        case 9927: {
                            double val = atof(
                                irr::core::stringc(((irr::gui::IGUIEditBox*)event.GUIEvent.Caller)->getText()).c_str());
                            m_modal_vsys->SetAmplitude(val);

                        } break;
                        case 9928: {
                            double val = atof(
                                irr::core::stringc(((irr::gui::IGUIEditBox*)event.GUIEvent.Caller)->getText()).c_str());
                            m_modal_vsys->SetSpeedFactor(val);

                        } break;
                    }
                    break;

                case irr::gui::EGET_SCROLL_BAR_CHANGED:
                    switch (id) {
                        case 9926: {
                            int mode_sel = ((irr::gui::IGUIScrollBar*)event.GUIEvent.Caller)->getPos();
                            m_modal_vsys->SetMode(mode_sel);
                        } break;
                    }
                    break;

                case irr::gui::EGET_CHECKBOX_CHANGED:
                    switch (id) {
                        case 9929: {
                            bool fix_freq = ((irr::gui::IGUICheckBox*)event.GUIEvent.Caller)->isChecked();
                            m_modal_vsys->SetFixedFrequency(fix_freq);
                        } break;
                    }
                    break;

                default:
                    break;
            }
        }

        return false;
    }

  private:
    ChModalVisualSystemIrrlicht<ScalarType>* m_modal_vsys;
};

/// Customized Chrono Irrlicht visualization for modal analysis.
template <typename ScalarType>
class ChModalVisualSystemIrrlicht : public ChVisualSystemIrrlicht {
  public:
    ChModalVisualSystemIrrlicht() {
        SetWindowSize(1024, 768);
        SetWindowTitle("Modal analysis");
    }

    virtual ~ChModalVisualSystemIrrlicht();

    /// Initialize the visualization system.
    virtual void Initialize() override;

    virtual void BeginScene(bool backBuffer, bool zBuffer) override;

    using ChVisualSystemIrrlicht::BeginScene;

    /// Render the Irrlicht scene and additional visual elements.
    virtual void Render() override;

    /// Set the mode to be visualized.
    /// The mode is specified as a 1-based index.
    void SetMode(int mode);

    /// Reset the timer used to generate the mode shape animation.
    void ResetTimer() { m_timer.reset(); }

    /// Set the amplitude of the mode shape animation.
    /// Eigenvectors are normalized and then multiplied by this amplitude.
    void SetAmplitude(double amplitude);

    /// Set the speed factor of the mode shape animation.
    /// The frequency is multiplied by this factor.
    void SetSpeedFactor(double speed_factor);

    /// Fix the frequency of the mode shape animation.
    /// The frequency is then fixed to 1.
    /// This is useful to visualize the mode shape without the frequency effect.
    /// The speed factor is still applied.
    void SetFixedFrequency(bool val);

    /// Reset the initial state by retrieving the current state of the assembly.
    void ResetInitialState();

    /// Attach the assembly to be visualized, with its eigenvectors and frequencies.
    /// The eigenvectors and frequencies typically come from ChModalAnalysisUndamped or ChModalAnalysisDamped. The
    /// current state of the assembly becomes the state about which the modes are animated.
    void AttachAssembly(const ChAssembly& assembly,
                        const ChMatrixDynamic<ScalarType>& eigvects,
                        const ChVectorDynamic<double>& freq);

    /// Update the eigenvectors and frequencies.
    void UpdateModes(const ChMatrixDynamic<ScalarType>& eigvects, const ChVectorDynamic<double>& freq);

    /// Update the eigenvectors, frequencies, and damping ratios.
    template <typename U = ScalarType>
    typename std::enable_if<std::is_same<U, std::complex<double>>::value, void>::type UpdateModes(
        const ChMatrixDynamic<ScalarType>& eigvects,
        const ChVectorDynamic<double>& freq,
        const ChVectorDynamic<double>& damping_ratios);

  protected:
    ChAssembly* m_assembly = nullptr;
    const ChMatrixDynamic<ScalarType>* m_eigvects = nullptr;
    const ChVectorDynamic<double>* m_freq = nullptr;
    const ChVectorDynamic<double>* m_damping_ratios = nullptr;

    mutable int m_selected_mode = 0;  ///< currently selected mode
    ChTimer m_timer;                  ///< timer for mode shape animation

    ChState m_assembly_initial_state;  ///< initial state of the assembly
    double m_amplitude = 1.0;          ///< amplitude scaling of the mode shape animation
    double m_speed_factor = 1.0;       ///< speed factor of the mode shape animation
    bool m_fixed_frequency = false;    ///< fix the frequency of the animation

    /// Get the mode shape at a specified angle from an eigenvector (real eigvect).
    template <typename U = ScalarType>
    typename std::enable_if<std::is_same<U, double>::value, ChVectorDynamic<double>>::type GetModeShape(
        const ChVectorDynamic<double>& eigv,
        double angle) {
        return eigv.stableNormalized() * sin(angle);
    }

    /// Get the mode shape at a specified angle from an eigenvector (complex eigvect).
    template <typename U = ScalarType>
    typename std::enable_if<std::is_same<U, std::complex<double>>::value, ChVectorDynamic<double>>::type GetModeShape(
        const ChVectorDynamic<std::complex<double>>& eigv,
        double angle) {
        return eigv.stableNormalized().real() * sin(angle) + eigv.stableNormalized().imag() * cos(angle);
    }

    // UI components (created in Initialize)
    irr::gui::IGUIScrollBar* m_gui_selected_mode = nullptr;
    irr::gui::IGUIStaticText* m_gui_selected_mode_info = nullptr;
    irr::gui::IGUIEditBox* m_gui_amplitude = nullptr;
    irr::gui::IGUIEditBox* m_gui_speed_factor = nullptr;
    irr::gui::IGUICheckBox* m_gui_fixed_frequency = nullptr;
    ChModalEventReceiver<ScalarType>* m_receiver = nullptr;
};

//// ChModalVisualSystemIrrlicht definitions ////

template <typename ScalarType>
ChModalVisualSystemIrrlicht<ScalarType>::~ChModalVisualSystemIrrlicht() {
    delete m_receiver;
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::Initialize() {
    bool m_modal_initialized = m_initialized;
    ChVisualSystemIrrlicht::Initialize();
    if (m_modal_initialized)
        return;

    ResetInitialState();

    // Set the modal event receiver
    m_receiver = new ChModalEventReceiver<ScalarType>(this);
    AddUserEventReceiver(m_receiver);

    auto guienv = GetDevice()->getGUIEnvironment();

    auto gui = GetGUI();

    auto g_tab2 = gui->AddTab(L"Modal");

    guienv->addStaticText(L"Amplitude", irr::core::rect<irr::s32>(10, 10, 100, 10 + 15), false, false, g_tab2);
    m_gui_amplitude = guienv->addEditBox(L"", irr::core::rect<irr::s32>(100, 10, 140, 10 + 15), true, g_tab2, 9927);
    SetAmplitude(m_amplitude);

    guienv->addStaticText(L"Speed Factor", irr::core::rect<irr::s32>(10, 25, 100, 25 + 15), false, false, g_tab2);
    m_gui_speed_factor = guienv->addEditBox(L"", irr::core::rect<irr::s32>(100, 25, 140, 25 + 15), true, g_tab2, 9928);
    SetSpeedFactor(m_speed_factor);

    guienv->addStaticText(L"Fix frequency", irr::core::rect<irr::s32>(10, 40, 100, 25 + 15 + 15), false, false, g_tab2);
    m_gui_fixed_frequency = guienv->addCheckBox(m_fixed_frequency, irr::core::rect<irr::s32>(100, 40, 120, 25 + 15 + 15), g_tab2, 9929, L"Fix frequency");
    SetFixedFrequency(m_fixed_frequency);

    guienv->addStaticText(L"Mode", irr::core::rect<irr::s32>(10, 65, 100, 50 + 15 + 15), false, false, g_tab2);
    m_gui_selected_mode = GetGUIEnvironment()->addScrollBar(true, irr::core::rect<irr::s32>(10, 80, 200, 65 + 15 + 15), g_tab2, 9926);
    m_gui_selected_mode->setMin(1);
    m_gui_selected_mode->setMax(m_eigvects ? (irr::s32)m_eigvects->cols() : 1);
    m_gui_selected_mode->setSmallStep(1);
    m_gui_selected_mode->setLargeStep(10);
    m_gui_selected_mode_info = GetGUIEnvironment()->addStaticText(L"", irr::core::rect<irr::s32>(10, 65 + 15 + 15, 200, 65 + 15 + 45 + 15), false, false, g_tab2);

    m_gui_selected_mode->setEnabled(true);
    m_gui_selected_mode_info->setEnabled(true);
    m_gui_amplitude->setEnabled(true);
    m_gui_speed_factor->setEnabled(true);

    // Show the selected mode of an assembly attached before the GUI was created
    SetMode(m_selected_mode + 1);
}

template <typename ScalarType>
inline void ChModalVisualSystemIrrlicht<ScalarType>::BeginScene(bool backBuffer, bool zBuffer) {
    ChVisualSystemIrrlicht::BeginScene(backBuffer, zBuffer);

    // Nothing to animate until an assembly and modes that match it are attached
    if (!m_assembly || !m_eigvects || m_selected_mode >= m_eigvects->cols() || m_selected_mode >= m_freq->size() || m_eigvects->rows() < m_assembly->GetNumCoordsVelLevel() ||
        m_assembly_initial_state.size() != m_assembly->GetNumCoordsPosLevel())
        return;

    // check if the timer is running, if not, start it

    if (m_timer.GetTimeMilliseconds() == 0.0)
        m_timer.start();

    double angle =
        m_speed_factor * CH_2PI * (m_fixed_frequency ? 1.0 : m_freq->coeff(m_selected_mode)) * m_timer.GetTimeSeconds();

    ChState assembly_state_new;
    ChStateDelta assembly_state_delta;
    ChStateDelta assembly_v_dummy;

    // The animation keeps the time of the assembly and its items
    double time = m_assembly->GetChTime();

    assembly_state_new.setZero(m_assembly->GetNumCoordsPosLevel(), nullptr);
    assembly_state_delta.setZero(m_assembly->GetNumCoordsVelLevel(), nullptr);
    assembly_v_dummy.setZero(m_assembly->GetNumCoordsVelLevel(), nullptr);

    assembly_state_delta = m_amplitude * GetModeShape<>(m_eigvects->col(m_selected_mode), angle);

    m_assembly->IntStateIncrement(0, assembly_state_new, m_assembly_initial_state, 0, assembly_state_delta);
    m_assembly->IntStateScatter(0, assembly_state_new, 0, assembly_v_dummy, time, UpdateFlags::UPDATE_ALL);

    m_assembly->Update(time, UpdateFlags::UPDATE_ALL);

    OnUpdate(m_systems[0]);
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::Render() {
    ChVisualSystemIrrlicht::Render();
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::ResetInitialState() {
    if (!m_assembly)
        return;

    m_assembly->Setup();
    m_assembly_initial_state.setZero(m_assembly->GetNumCoordsPosLevel(), nullptr);

    ChStateDelta dummy_state_delta;
    dummy_state_delta.setZero(m_assembly->GetNumCoordsVelLevel(), nullptr);

    double time;
    m_assembly->IntStateGather(0, m_assembly_initial_state, 0, dummy_state_delta, time);

    m_timer.reset();
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::SetMode(int mode) {
    int num_modes = m_eigvects ? (int)m_eigvects->cols() : 0;
    m_selected_mode = ChClamp(mode - 1, 0, std::max(0, num_modes - 1));

    // The GUI is created in Initialize
    if (!m_gui_selected_mode || num_modes == 0)
        return;

    m_gui_selected_mode->setPos(m_selected_mode + 1);

    char message[50];
    if (m_damping_ratios)
        snprintf(message, sizeof(message), "n = %i\nf = %.3g\nz = %.2g", m_selected_mode + 1, (*m_freq)[m_selected_mode], (*m_damping_ratios)[m_selected_mode]);
    else
        snprintf(message, sizeof(message), "n = %i\nf = %.3g", m_selected_mode + 1, (*m_freq)[m_selected_mode]);
    m_gui_selected_mode_info->setText(irr::core::stringw(message).c_str());
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::SetAmplitude(double amplitude) {
    m_amplitude = std::max(0.0, amplitude);
    if (!m_gui_amplitude)
        return;
    char message[50];
    snprintf(message, sizeof(message), "%g", m_amplitude);
    m_gui_amplitude->setText(irr::core::stringw(message).c_str());
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::SetSpeedFactor(double speed_factor) {
    m_speed_factor = std::max(0.0, speed_factor);
    if (!m_gui_speed_factor)
        return;
    char message[50];
    snprintf(message, sizeof(message), "%g", m_speed_factor);
    m_gui_speed_factor->setText(irr::core::stringw(message).c_str());
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::SetFixedFrequency(bool val) {
    m_fixed_frequency = val;
    if (m_gui_fixed_frequency)
        m_gui_fixed_frequency->setChecked(m_fixed_frequency);
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::AttachAssembly(const ChAssembly& assembly,
                                                             const ChMatrixDynamic<ScalarType>& eigvects,
                                                             const ChVectorDynamic<double>& freq) {
    m_assembly = const_cast<ChAssembly*>(&assembly);

    UpdateModes(eigvects, freq);
    ResetInitialState();
}

template <typename ScalarType>
void ChModalVisualSystemIrrlicht<ScalarType>::UpdateModes(const ChMatrixDynamic<ScalarType>& eigvects,
                                                          const ChVectorDynamic<double>& freq) {
    m_eigvects = &eigvects;
    m_freq = &freq;
    m_damping_ratios = nullptr;

    // The GUI is created in Initialize; the modes are numbered from 1
    if (m_gui_selected_mode) {
        m_gui_selected_mode->setMin(1);  // required to refit the scale
        m_gui_selected_mode->setMax((irr::s32)m_eigvects->cols());
    }
    SetMode(1);
}

template <typename ScalarType>
template <typename U>
typename std::enable_if<std::is_same<U, std::complex<double>>::value, void>::type
ChModalVisualSystemIrrlicht<ScalarType>::UpdateModes(const ChMatrixDynamic<ScalarType>& eigvects,
                                                     const ChVectorDynamic<double>& freq,
                                                     const ChVectorDynamic<double>& damping_ratios) {
    m_damping_ratios = &damping_ratios;
    UpdateModes(eigvects, freq);

    SetMode(1);  // required to print the damping ratio
}

/// @} irrlicht_module

}  // end namespace irrlicht
}  // end namespace chrono

#endif
