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
// Reader for unconstrained solid models exported by Nastran-family codes (bulk data, OUTPUT4 KGG
// and MGG, F06 degree-of-freedom table).
//
// =============================================================================

#ifndef CH_FFRF_NASTRAN_LOADER_H
#define CH_FFRF_NASTRAN_LOADER_H

#include <string>
#include <vector>

#include "chrono/core/ChApiCE.h"
#include "chrono/fea/ChFfrfReduction.h"

namespace chrono {
namespace fea {

/// @addtogroup fea_ffrf
/// @{

/// Unconstrained, displacement-only FE model read from a Nastran-family export.
/// Pass it to ChFfrfReduction::BuildFromMatrices (with tetrahedra for stress recovery). Node i of the matrices is grid
/// grid_ids[i]. Units are those of the deck: nothing is converted. Before reduction the model must use the same
/// coherent unit system as the system it joins; any conversion must cover positions, M, K and the tetrahedron
/// moduli together.
struct ChApi ChFfrfNastranModel {
    std::vector<int> grid_ids;                  ///< external grid IDs in ascending order
    ChMatrixDynamic<> positions;                ///< N x 3 grid positions in the basic coordinate system
    ChSparseMatrix M;                           ///< 3N square translational mass, row 3i + k for grid i and axis k
    ChSparseMatrix K;                           ///< 3N square translational stiffness, same order
    std::vector<ChFfrfTetrahedron> tetrahedra;  ///< CTETRA in card order, for stress recovery (moduli in deck units)
    std::vector<int> element_ids;               ///< external element ID of each tetrahedron

    /// Node-table index of an external grid ID, for selecting boundary nodes.
    unsigned int GetNodeIndex(int grid_id) const;
};

/// Reader for the supported export profile, tested with MYSTRAN 16.0.0.
/// - bulk data: GRID cards in the basic coordinate system, four-node tetrahedra (CTETRA, PSOLID, MAT1), small-field or
///   free-field format. Any other bulk data card is rejected, since rigid elements and MPCs are not part of KGG.
///   Constraints (SPC, SPC1, the GRID PS field) are not imported; recreate them on boundary nodes in the Chrono system.
/// - OUTPUT4 file: KGG and MGG in binary, real double precision, non-sparse format
///   (Executive Control: OUTPUT4 KGG,MGG,,,//-1/21).
/// - F06 file: the degree-of-freedom table sorted on grid point (Bulk Data: PARAM,PRTDOF,1), which maps the G-set rows
///   of KGG and MGG to grid components; it is read, not inferred from the order of the GRID cards.
/// Rotational grid components must carry no stiffness or mass.
class ChApi ChFfrfNastranLoader {
  public:
    /// Read the bulk data deck, the OUTPUT4 file with KGG and MGG, and the F06 file of the same run.
    static ChFfrfNastranModel Load(const std::string& bdf_file, const std::string& op4_file, const std::string& f06_file);
};

/// @} fea_ffrf

}  // namespace fea
}  // namespace chrono

#endif
