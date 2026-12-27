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
// Definition of CSV (comma-separated values) Chrono output database.
//
// =============================================================================

#ifndef CH_OUTPUT_CSV_H
#define CH_OUTPUT_CSV_H

#include <fstream>
#include <ostream>
#include <string>
#include <vector>

#include "chrono/input_output/ChOutput.h"

namespace chrono {

/// @addtogroup chrono_io
/// @{

/// CSV (comma-separated values) Chrono output database.
/// The output is a single table, with one row per output frame and one column per scalar quantity; it can be read
/// directly by spreadsheet programs and data analysis tools. The first column is the time. The first row contains the
/// column names:
/// - an output channel has one column, named `<channel> [<units>]` (or `<channel>` for a dimensionless quantity);
/// - a model component has one column for each of its output quantities, named `<component>.<quantity>` (for example,
///   `chassis.pos_x`). A component with no name is identified by its type and identifier (for example, `body_12`).
///
/// Orientations are written as Tait-Bryan extrinsic X-Y-Z angles. Joint reactions are expressed in the joint frames.
/// Each row is written to the file as soon as it is complete, so that the results are available during a simulation and
/// are not lost if the simulation is interrupted. The output mode (see ChOutput::Mode) does not apply to this format.
/// The set of components and channels must be the same at every output frame.
class ChApi ChOutputCSV : public ChOutput {
  public:
    /// Create an output DB in CSV format and associate it with an output file.
    /// Note: the output file name will be `<out_dir>/<out_file_stem>.csv`.
    ChOutputCSV(const std::string& out_dir, const std::string& out_file_stem);

    /// Create an output DB in CSV format and associate it with the given output stream.
    ChOutputCSV(std::ostream& stream);

    ~ChOutputCSV() {}

  private:
    virtual void WriteTimeStamp(int frame, double time) override;
    virtual void WriteBodies(const std::vector<std::shared_ptr<ChBody>>& bodies) override;
    virtual void WriteMarkers(const std::vector<std::shared_ptr<ChMarker>>& markers) override;
    virtual void WriteShafts(const std::vector<std::shared_ptr<ChShaft>>& shafts) override;
    virtual void WriteJoints(const std::vector<std::shared_ptr<ChLink>>& joints) override;
    virtual void WriteCouples(const std::vector<std::shared_ptr<ChShaftsCouple>>& couples) override;
    virtual void WriteLinSprings(const std::vector<std::shared_ptr<ChLinkTSDA>>& springs) override;
    virtual void WriteRotSprings(const std::vector<std::shared_ptr<ChLinkRSDA>>& springs) override;
    virtual void WriteBodyBodyLoads(const std::vector<std::shared_ptr<ChLoadBodyBody>>& loads) override;
    virtual void WriteLinMotors(const std::vector<std::shared_ptr<ChLinkMotorLinear>>& motors) override;
    virtual void WriteRotMotors(const std::vector<std::shared_ptr<ChLinkMotorRotation>>& motors) override;
#ifdef CHRONO_FEA
    virtual void WriteMeshNodes(const std::vector<ChAssembly::Components::MeshNodes>& mesh_nodes) override;
#endif
    virtual void WriteChannels(const std::vector<Channel>& channels) override;
    virtual void WriteFrameEnd() override;

    /// Append a scalar to the current row (and its column name, while processing the first frame).
    void Add(const std::string& name, double value);

    /// Append the components of a vector to the current row.
    void Add(const std::string& name, const ChVector3d& value);

    std::ofstream m_file_stream;
    std::ostream& m_stream;

    bool m_has_header;                 ///< true once the row with column names was written
    std::vector<std::string> m_names;  ///< column names
    std::vector<double> m_row;         ///< values in the current row
};

/// @} chrono_io

}  // end namespace chrono

#endif
