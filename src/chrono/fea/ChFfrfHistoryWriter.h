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
// Authors: Dan Negrut
// =============================================================================
//
// CSV time history of a ChFfrfBody.
//
// =============================================================================

#ifndef CH_FFRF_HISTORY_WRITER_H
#define CH_FFRF_HISTORY_WRITER_H

#include <fstream>
#include <memory>
#include <string>

#include "chrono/core/ChApiCE.h"
#include "chrono/fea/ChFfrfBody.h"

namespace chrono {
namespace fea {

/// @addtogroup fea_ffrf
/// @{

/// CSV time history of one ChFfrfBody, one row per call to Write.
/// Values are in the units of the model and the header has plain column names: t (time); x, y, z (frame position,
/// absolute); e0 to e3 (orientation quaternion, frame to absolute); vx, vy, vz (frame velocity, absolute); wx, wy, wz
/// (angular velocity, frame basis, radians per time); q0, q1, ... (elastic coordinates in ChFfrfReducedModel order:
/// boundary translations are lengths, boundary rotations radians, modal and gravity amplitudes are lengths times the
/// square root of a mass, because their shapes are mass orthonormal); qd0, qd1, ... (their rates); kinetic_energy and
/// elastic_energy. Interface forces are those of the user's links and loads and are not written here; the six
/// mean-axis multipliers are internal to the floating frame and are not physical reactions, so they are not written
/// either.
/// Recover the fields offline from q with ChFfrfReductionResult::Recover or WriteVTK.
class ChApi ChFfrfHistoryWriter {
  public:
    /// Create the file and write the header row. Throws if the file cannot be created.
    ChFfrfHistoryWriter(std::shared_ptr<ChFfrfBody> body, const std::string& file);

    /// Append one row for the body's current state. Throws if the row cannot be written.
    void Write(double time);

    /// Flush and close the file; throws if the last rows could not be written. Without this call the file is closed
    /// when the writer is destroyed, and a failure of that final flush goes unreported.
    void Close();

  private:
    std::shared_ptr<ChFfrfBody> m_body;
    std::string m_file;
    std::ofstream m_stream;
};

/// @} fea_ffrf

}  // namespace fea
}  // namespace chrono

#endif
