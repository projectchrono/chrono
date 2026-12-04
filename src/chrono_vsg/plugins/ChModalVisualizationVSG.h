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

#ifndef CH_MODAL_VISUALIZATION_VSG_H
#define CH_MODAL_VISUALIZATION_VSG_H

#include <complex>

#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChTimer.h"
#include "chrono/physics/ChAssembly.h"

#include "chrono_vsg/ChApiVSG.h"
#include "chrono_vsg/ChVisualSystemVSG.h"

namespace chrono {
namespace vsg3d {

class ChModalGuiComponentVSG;

/// @addtogroup vsg_module
/// @{

/// VSG plugin for the run-time display of the mode shapes of an assembly.
/// At each frame, the plugin sets the positions of the assembly to
/// <pre>
///    x(t) = x0 + A (Re(u) sin(w t) + Im(u) cos(w t))
/// </pre>
/// and its velocities to zero. Here x0 is the initial state of the assembly, u the eigenvector of the selected mode
/// (its velocity-level part, normalized to unit length), A the amplitude, w = 2 pi f s, with f the frequency of the
/// mode (or 1, see SetFixedFrequency) and s the speed factor, and t the wall-clock time in seconds. A GUI panel selects
/// the mode, sets the amplitude, the speed factor and the fixed frequency, and shows the frequency and, if available,
/// the damping ratio of the selected mode.
/// The modes typically come from ChModalAnalysisUndamped (real eigenvectors) or ChModalAnalysisDamped (complex
/// eigenvectors).
class CH_VSG_API ChModalVisualizationVSG : public ChVisualSystemVSGPlugin {
  public:
    ChModalVisualizationVSG();
    ~ChModalVisualizationVSG() {}

    /// Attach the assembly whose modes are displayed, with real eigenvectors and their frequencies.
    /// The current state of the assembly becomes the state about which the modes are animated. An assembly attached
    /// before is first returned to its initial state.
    void AttachAssembly(const ChAssembly& assembly, const ChMatrixDynamic<double>& eigvects, const ChVectorDynamic<double>& freq);

    /// Attach the assembly whose modes are displayed, with complex eigenvectors and their frequencies.
    /// The current state of the assembly becomes the state about which the modes are animated. An assembly attached
    /// before is first returned to its initial state.
    void AttachAssembly(const ChAssembly& assembly, const ChMatrixDynamic<std::complex<double>>& eigvects, const ChVectorDynamic<double>& freq);

    /// Replace the modes with real eigenvectors and their frequencies.
    void UpdateModes(const ChMatrixDynamic<double>& eigvects, const ChVectorDynamic<double>& freq);

    /// Replace the modes with complex eigenvectors and their frequencies.
    void UpdateModes(const ChMatrixDynamic<std::complex<double>>& eigvects, const ChVectorDynamic<double>& freq);

    /// Replace the modes with complex eigenvectors, their frequencies, and their damping ratios.
    void UpdateModes(const ChMatrixDynamic<std::complex<double>>& eigvects, const ChVectorDynamic<double>& freq, const ChVectorDynamic<double>& damping_ratios);

    /// Select the mode to display, with a 1-based index.
    void SetMode(int mode);

    /// Set the amplitude A of the animation (default: 1).
    void SetAmplitude(double amplitude);

    /// Set the speed factor s of the animation (default: 1).
    void SetSpeedFactor(double speed_factor);

    /// Animate every mode with f = 1, so that only the speed factor sets the animation frequency (default: false).
    void SetFixedFrequency(bool val);

    /// Take the current state of the assembly as the state about which the modes are animated.
    void ResetInitialState();

    /// Restart the animation from t = 0.
    void ResetTimer();

    /// Get the number of modes.
    int GetNumModes() const { return (int)m_eigvects.cols(); }

    /// Get the selected mode, with a 1-based index.
    int GetMode() const { return m_mode + 1; }

  private:
    virtual void OnInitialize() override;
    virtual void OnRender() override;

    /// Set the positions of the attached assembly to x0 and its velocities to zero.
    void RestoreInitialState();

    ChAssembly* m_assembly;                            ///< assembly whose modes are displayed
    ChMatrixDynamic<std::complex<double>> m_eigvects;  ///< eigenvectors, one per column
    ChVectorDynamic<double> m_freq;                    ///< frequencies of the modes
    ChVectorDynamic<double> m_damping_ratios;          ///< damping ratios of the modes (empty if not provided)
    ChState m_x0;                                      ///< state about which the modes are animated

    int m_mode;              ///< selected mode (0-based index)
    double m_amplitude;      ///< amplitude A
    double m_speed_factor;   ///< speed factor s
    bool m_fixed_frequency;  ///< if true, animate with f = 1
    ChTimer m_timer;         ///< wall-clock timer of the animation

    friend class ChModalGuiComponentVSG;
};

/// @} vsg_module

}  // end namespace vsg3d
}  // end namespace chrono

#endif
