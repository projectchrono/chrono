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
// Contributors: Dan Negrut
// =============================================================================
//
// CSV time history of a ChFfrfBody.
//
// =============================================================================

#include <iomanip>
#include <stdexcept>

#include "chrono/fea/ChFfrfHistoryWriter.h"

namespace chrono {
namespace fea {

ChFfrfHistoryWriter::ChFfrfHistoryWriter(std::shared_ptr<ChFfrfBody> body, const std::string& file) : m_body(body), m_file(file), m_stream(file) {
    if (!m_body || !m_stream)
        throw std::invalid_argument("FFRF history file " + file + " cannot be created or the body is null");
    // Plain column names: the writer does not know the model's unit system (see the class documentation).
    m_stream << std::setprecision(17) << "t,x,y,z,e0,e1,e2,e3,vx,vy,vz,wx,wy,wz";
    const int nq = int(m_body->GetReducedModel().Kbar.rows());
    for (int k = 0; k < nq; ++k)
        m_stream << ",q" << k;
    for (int k = 0; k < nq; ++k)
        m_stream << ",qd" << k;
    m_stream << ",kinetic_energy,elastic_energy\n";
}

void ChFfrfHistoryWriter::Write(double time) {
    const auto& e = m_body->Evaluate();
    const ChFrame<> frame = m_body->GetFrame();
    const ChVector3d v = frame.GetRotMat() * ChVector3d(e.z.head<3>());
    const ChQuaternion<>& r = frame.GetRot();
    m_stream << time << ',' << frame.GetPos().x() << ',' << frame.GetPos().y() << ',' << frame.GetPos().z() << ',' << r.e0() << ',' << r.e1() << ',' << r.e2() << ',' << r.e3()
             << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << e.z[3] << ',' << e.z[4] << ',' << e.z[5];
    for (int k = 0; k < e.q.size(); ++k)
        m_stream << ',' << e.q[k];
    for (int k = 0; k < e.qd.size(); ++k)
        m_stream << ',' << e.qd[k];
    m_stream << ',' << 0.5 * e.z.dot(e.Mz * e.z) << ',' << 0.5 * e.q.dot(m_body->GetReducedModel().Kbar * e.q) << '\n';
    if (!m_stream)
        throw std::runtime_error("FFRF history file " + m_file + " could not be written");
}

void ChFfrfHistoryWriter::Close() {
    m_stream.close();
    if (!m_stream)
        throw std::runtime_error("FFRF history file " + m_file + " could not be written completely");
}

}  // namespace fea
}  // namespace chrono
