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
// A wheeled vehicle with a flexible ladder frame, on SCM soil.
//
// Chrono's LMTV truck has two rigid chassis bodies (cab and cargo bed) joined by a revolute joint with a torsion spring.
// Here the two bodies rest on a steel ladder frame (two rails, six cross members, Euler beams with a channel section),
// modeled with floating frame of reference (FFRF) bodies. The truck drives over two mounds under diagonally opposite
// wheels, which twist the frame, and through a transverse trough, which bends it. The frame is colored by its vertical
// bending moment.
//
// How the frame is built (class FlexibleFrameConnector, which takes the place of the LMTV's chassis connector):
//   1. BuildReduced: the frame's beam mesh is reduced with ChFfrfReduction::BuildWithRotations, in a separate system
//      that holds only the mesh, to one FFRF body whose boundary nodes are the nodes the chassis bodies rest on. The body
//      keeps at least the requested vibration modes (more if a group of repeated frequencies must be completed) and up
//      to three gravity shapes (static deflections under the frame's own weight); the demo prints the numbers kept.
//      With --bodies 2 or 4, the mesh is first cut into pieces, each reduced to its own FFRF body that also keeps the
//      nodes it shares with a neighbor; shared nodes are joined by fixed links. ChFfrfBody::Initialize places each body.
//      The frame starts at rest, as the vehicle does.
//   2. Mount: each chassis body rests on the frame at two stations through six scalar constraints (ChLinkMateGeneric at
//      boundary nodes, statically determinate), so the body rides on the frame without stiffening it.
//   3. ChassisFrontWithoutFrame, ChassisRearWithoutFrame: the frame's mass is moved out of the two chassis bodies, so the
//      vehicle keeps the stock LMTV's total mass and center of mass, and its inertia within a few kg m^2.
//   4. Measure: every 0.01 s of simulated time, ChFfrfReductionResult::Recover gives the frame's node motion and beam
//      section loads, from which the demo computes the frame twist, sag and largest rail bending moment.
// main() then calls ComputeCollisions and DoAssembly(ACCELERATION), for consistent initial accelerations and reactions.
//
// A displacement-only model from another finite element code, for example a solid model, can take the place of the
// beam mesh in step 1 (ChFfrfReduction::BuildFromMatrices; ChFfrfNastranLoader reads the files listed in its header).
// Its boundary nodes have no rotations (ChFfrfBody::GetBoundaryNodesXYZ), so the mounts become ChLinkNodeFrameGeneric
// links, the links between bodies ChLinkNodeNode links, and step 4 uses the recovered node motion (and stresses, if the
// model includes tetrahedra) instead of beam section loads.
//
// Options:
//   --frame ffrf|mesh|torsion   FFRF bodies (default); the same beam mesh, unreduced; or the stock torsion spring
//   --bodies 1|2|4              number of FFRF bodies (default 1)
//   --modes N                   vibration modes kept per FFRF body (default 8)
//   --integrator euler|hht      linearized implicit Euler (default) or HHT
//   --step h                    step size in seconds (default 0.001)
//   --time T                    simulated time in seconds (default 15)
//   --novis                     run without graphics
//   --movie                     write one image every 1/30 s of simulated time (needs the run-time view)
//   --out dir                   output directory (files of an earlier run there are overwritten, not removed)
//
// Output: history.csv, one row every 0.01 s of simulated time: the vehicle's position and speed; the frame twist (roll
// of the rear axle station relative to the front axle station, about the frame axis), sag (drop of the frame's middle
// below the line joining the axle stations) and largest vertical bending moment at the rail element ends (from the
// deformation, without damping forces), nan for sag and moment with --frame torsion; the soil forces on each tire
// (vertical, and along the vehicle); Newton iterations so far; the largest link constraint violation (translations of
// the mounts in m, and for the fixed links between FFRF bodies also the rotation part); the largest normalized residual
// of the FFRF bodies' mean-axis conditions. Also one component file per FFRF body, and with --movie the images in frames/.
//
// With --frame mesh the same beam mesh runs unreduced, for comparison. On this course, the FFRF frame's largest twist,
// sag and rail moment while driving are within about 0.5 % of the unreduced mesh's, for one, two or four FFRF bodies
// with 8 or 16 modes each. The two run at similar speeds here (which one is faster depends on the machine), because this
// frame's mesh is small (76 nodes). FFRF bodies are meant for large component meshes (solid or shell models, or a model
// from another finite element code): for a given number of kept modes and boundary nodes, the cost of solving an FFRF
// body's equations does not depend on the size of its source mesh (the recovery of the full field for output and display
// does).
//
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/ChVersion.h"
#include "chrono/assets/ChVisualShapeFEA.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChTimer.h"
#include "chrono/fea/ChBeamSectionEuler.h"
#include "chrono/fea/ChBeamSectionShape.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

#include "chrono_vehicle/ChVehicleVisualSystem.h"
#include "chrono_vehicle/driver/ChPathFollowerDriver.h"
#include "chrono_vehicle/terrain/SCMTerrain.h"
#include "chrono_vehicle/utils/ChVehiclePath.h"

#include "chrono_models/vehicle/mtv/FMTV_ChassisFront.h"
#include "chrono_models/vehicle/mtv/FMTV_RigidTire.h"
#include "chrono_models/vehicle/mtv/LMTV_ChassisRear.h"
#include "chrono_models/vehicle/mtv/LMTV_Vehicle.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_EngineSimpleMap.h"

#ifdef CHRONO_PARDISO_MKL
    #include "chrono_pardisomkl/ChSolverPardisoMKL.h"
#endif

#ifdef CHRONO_VSG
    #include "chrono_vehicle/visualization/ChScmVisualizationVSG.h"
    #include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicleVisualSystemVSG.h"
    #include "chrono_vsg/plugins/ChFfrfVisualizationVSG.h"
#endif

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;
using namespace chrono::vehicle::fmtv;

// -----------------------------------------------------------------------------
// The ladder frame, in the chassis reference frame of the LMTV (x forward, y left, z up, origin at the front axle
// center). Two rails and six cross members, all the same steel channel. The rails follow the rails of the M1078 meshes
// that the LMTV model draws: channels 200 mm deep, web outside with its outer face at |y| = 0.45 m, from z = 0.37 m to
// z = 0.57 m, from x = 1.2 m to x = -4.9 m.

enum class FrameModel { FFRF, FULL_MESH, TORSION_SPRING };

constexpr double channel_depth = 0.200, channel_width = 0.055;     // channel 200 x 55 mm, 8 mm thick
constexpr double channel_centroid = 0.01279;                       // distance of the centroid from the web's outer face
constexpr double channel_mass_per_length = 18.4632;                // kg/m
constexpr double rail_y = 0.45 - channel_centroid, rail_z = 0.47;  // beam axis through the centroid
constexpr double frame_front = 1.2, frame_rear = -4.9;
constexpr double max_element_length = 0.25;
constexpr double front_axle_x = 0.0, rear_axle_x = -3.9;
constexpr double cab_rear_x = -1.5;    // second support station of the front chassis body (cab)
constexpr double bed_front_x = -2.25;  // second support station of the rear chassis body (cargo bed)
constexpr double split_x = -1.85;      // the LMTV's connector plane: frame mass ahead of it belongs to the front body
constexpr std::array<double, 6> cross_members = {1.0, front_axle_x, cab_rear_x, bed_front_x, rear_axle_x, -4.8};
constexpr std::array<double, 3> possible_cuts = {-0.75, split_x, -3.1};  // where the frame may be cut into FFRF bodies

// Steel channel 200 x 55 x 8 mm (E = 210 GPa, G = 80.8 GPa, 7850 kg/m^3), thin-walled section properties about the
// centroid; element y axis vertical, so vertical bending is about the section z axis. The beam axis passes through the
// centroid; the offsets of the shear center and of the centroid from the web are ignored. The draw shape is the
// channel's outline; web_side (+1 or -1) puts the web on the +z or -z side of the section.
std::shared_ptr<ChBeamSectionRayleighAdvancedGeneric> ChannelSection(double beta, double web_side) {
    auto section = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
    section->SetAxialRigidity(4.9392e8);
    section->SetTorsionRigidityX(4052.68);
    section->SetBendingRigidityY(1.12105e5);
    section->SetBendingRigidityZ(2.57623e6);
    section->SetMassPerUnitLength(channel_mass_per_length);
    section->SetInertiasPerUnitLength(0.0041906, 0.096302, 0);
    section->SetArtificialJyyJzzFactor(0);
    section->SetRayleighDamping(beta);
    const double half = 0.5 * channel_depth;
    const double web = web_side * channel_centroid;
    const double tip = -web_side * (channel_width - channel_centroid);
    section->SetDrawShape(chrono_types::make_shared<ChBeamSectionShapePolyline>(
        std::vector<std::vector<ChVector3d>>{{{0, -half, web}, {0, half, web}}, {{0, half, web}, {0, half, tip}}, {{0, -half, web}, {0, -half, tip}}}));
    return section;
}

struct LadderGeometry {
    std::vector<ChVector3d> nodes;             // node positions, chassis frame
    std::vector<std::array<int, 2>> elements;  // node pairs
    std::vector<int> side;                     // per element: +1 left rail, -1 right rail, 0 cross member
    std::map<std::string, int> mounts;         // nodes where the chassis bodies rest on the frame
    std::array<int, 6> gauges;                 // rail nodes at the front axle, middle (split_x) and rear axle: left, right

    LadderGeometry() {
        // Rail stations: every key station, subdivided so that no element exceeds max_element_length
        std::set<double> keys = {frame_front, frame_rear};
        keys.insert(cross_members.begin(), cross_members.end());
        keys.insert(possible_cuts.begin(), possible_cuts.end());
        std::vector<double> sorted(keys.rbegin(), keys.rend());  // front to rear
        std::vector<double> stations;
        for (size_t i = 0; i + 1 < sorted.size(); ++i) {
            int n = (int)std::ceil((sorted[i] - sorted[i + 1]) / max_element_length - 1e-9);
            for (int k = 0; k < n; ++k)
                stations.push_back(sorted[i] + (sorted[i + 1] - sorted[i]) * k / n);
        }
        stations.push_back(sorted.back());

        for (int s : {+1, -1}) {
            for (size_t i = 0; i < stations.size(); ++i) {
                nodes.emplace_back(stations[i], s * rail_y, rail_z);
                if (i > 0) {
                    elements.push_back({(int)nodes.size() - 2, (int)nodes.size() - 1});
                    side.push_back(s);
                }
            }
        }
        for (double x : cross_members) {
            int previous = Find(x, rail_y);
            for (int k = 1; k <= 4; ++k) {
                int next = Find(x, -rail_y);
                if (k < 4) {
                    next = (int)nodes.size();
                    nodes.emplace_back(x, rail_y - 2 * rail_y * k / 4.0, rail_z);
                }
                elements.push_back({previous, next});
                side.push_back(0);
                previous = next;
            }
        }
        for (auto [name, x] : std::vector<std::pair<std::string, double>>{{"front_axle", front_axle_x}, {"rear_axle", rear_axle_x}}) {
            mounts[name + "_left"] = Find(x, rail_y);
            mounts[name + "_center"] = Find(x, 0);
            mounts[name + "_right"] = Find(x, -rail_y);
        }
        mounts["cab_rear_center"] = Find(cab_rear_x, 0);
        mounts["bed_front_center"] = Find(bed_front_x, 0);
        gauges = {Find(front_axle_x, rail_y), Find(front_axle_x, -rail_y), Find(split_x, rail_y), Find(split_x, -rail_y), Find(rear_axle_x, rail_y), Find(rear_axle_x, -rail_y)};
    }

    int Find(double x, double y) const {
        for (int i = 0; i < (int)nodes.size(); ++i)
            if (std::abs(nodes[i].x() - x) < 1e-9 && std::abs(nodes[i].y() - y) < 1e-9)
                return i;
        throw std::runtime_error("ladder node not found");
    }

    // Mass, center of mass and inertia (about the center of mass, chassis axes) of the frame part with x > split_x
    // (front) or x < split_x (rear), each element taken as a slender rod. Mass and center of mass equal those of the
    // simulated frame. The inertia differs by a few kg m^2 (the beam elements lump their mass at the nodes and add the
    // section's rotary inertia), small against the chassis bodies' inertias (2.4e3 to 5.2e3 kg m^2).
    void MassShare(bool front, double& mass, ChVector3d& com, ChMatrix33<>& inertia) const {
        mass = 0;
        ChVector3d first(0);
        ChMatrix33<> about_origin(0);
        for (const auto& element : elements) {
            auto a = nodes[element[0]], b = nodes[element[1]];
            auto mid = 0.5 * (a + b);
            if ((mid.x() > split_x) != front)
                continue;
            double length = (b - a).Length(), m = channel_mass_per_length * length;
            auto d = (b - a) / length;
            ChMatrix33<> rod = (m * length * length / 12) * (ChMatrix33<>(1) - TensorProduct(d, d));
            ChMatrix33<> shift = m * (mid.Length2() * ChMatrix33<>(1) - TensorProduct(mid, mid));
            about_origin += rod + shift;
            first += m * mid;
            mass += m;
        }
        com = first / mass;
        ChMatrix33<> shift = mass * (com.Length2() * ChMatrix33<>(1) - TensorProduct(com, com));
        inertia = about_origin - shift;
    }
};

// Remove a part (mass m, center c, inertia J about c) from a rigid body (mass M, center C, inertia I about C).
void RemovePart(double& M, ChVector3d& C, ChMatrix33<>& I, double m, const ChVector3d& c, const ChMatrix33<>& J) {
    // The return type forces evaluation: an Eigen expression returned by auto would refer to destroyed temporaries.
    auto shift = [](double mass, const ChVector3d& r) -> ChMatrix33<> { return mass * (r.Length2() * ChMatrix33<>(1) - TensorProduct(r, r)); };
    ChMatrix33<> about_origin = I + shift(M, C) - J - shift(m, c);
    ChVector3d first = M * C - m * c;
    M -= m;
    C = first / M;
    I = about_origin - shift(M, C);
}

// -----------------------------------------------------------------------------
// LMTV chassis bodies without the frame: the LMTV's chassis masses include the frame, which here is a separate,
// flexible body. The vehicle keeps the stock LMTV's total mass and center of mass, and its inertia within a few kg m^2.

class ChassisFrontWithoutFrame : public FMTV_ChassisFront {
  public:
    ChassisFrontWithoutFrame(const std::string& name, const LadderGeometry& ladder) : FMTV_ChassisFront(name) {
        m_mass = m_body_mass;
        m_com = m_body_COM_loc;
        m_inertia = m_body_inertia;
        double m;
        ChVector3d c;
        ChMatrix33<> J;
        ladder.MassShare(true, m, c, J);
        RemovePart(m_mass, m_com, m_inertia, m, c, J);
    }

  protected:
    virtual double GetBodyMass() const override { return m_mass; }
    virtual ChMatrix33<> GetBodyInertia() const override { return m_inertia; }
    virtual ChFrame<> GetBodyCOMFrame() const override { return ChFrame<>(m_com, QUNIT); }

  private:
    double m_mass;
    ChVector3d m_com;
    ChMatrix33<> m_inertia;
};

class ChassisRearWithoutFrame : public LMTV_ChassisRear {
  public:
    ChassisRearWithoutFrame(const std::string& name, const LadderGeometry& ladder) : LMTV_ChassisRear(name) {
        m_mass = m_body_mass;
        m_com = m_body_COM_loc;
        m_inertia = m_body_inertia;
        double m;
        ChVector3d c;
        ChMatrix33<> J;
        ladder.MassShare(false, m, c, J);
        RemovePart(m_mass, m_com, m_inertia, m, c, J);
    }

  protected:
    virtual double GetBodyMass() const override { return m_mass; }
    virtual ChMatrix33<> GetBodyInertia() const override { return m_inertia; }
    virtual ChFrame<> GetBodyCOMFrame() const override { return ChFrame<>(m_com, QUNIT); }

  private:
    double m_mass;
    ChVector3d m_com;
    ChMatrix33<> m_inertia;
};

// -----------------------------------------------------------------------------
// The chassis connector that replaces the LMTV's torsion spring: the flexible ladder frame, either reduced to FFRF
// bodies or as the full beam mesh, with each chassis body resting on it.

// Largest of two values; nan if either is nan (std::max would keep the first value), so that a failed run is detected
double MaxOrNan(double a, double b) {
    return (std::isnan(a) || std::isnan(b)) ? std::numeric_limits<double>::quiet_NaN() : std::max(a, b);
}

// Largest absolute entry of a vector; nan if any entry is not finite (Eigen's maximum does not reliably return nan)
double MaxAbs(const ChVectorDynamic<>& v) {
    return v.allFinite() ? v.lpNorm<Eigen::Infinity>() : std::numeric_limits<double>::quiet_NaN();
}

struct FrameMeasures {
    double twist = 0;        // roll of the rear axle station relative to the front axle station, about the frame axis (rad)
    double sag = 0;          // drop of the frame's middle (x = split_x) below the line joining the axle stations (m)
    double peak_moment = 0;  // largest vertical bending moment in the rails (N m)
};

class FlexibleFrameConnector : public ChChassisConnector {
  public:
    struct Piece {
        std::vector<int> node_ids, element_ids;  // ladder numbering, in the order of the piece's source mesh
        ChFfrfReductionResult data;
        std::shared_ptr<ChFfrfBody> body;
    };

    FlexibleFrameConnector(const std::string& name, const LadderGeometry& ladder, FrameModel model, double beta, const std::vector<double>& cuts, int num_modes)
        : ChChassisConnector(name), m_ladder(ladder), m_model(model), m_beta(beta), m_cuts(cuts), m_num_modes(num_modes) {}

    virtual std::string GetTemplateName() const override { return "FlexibleFrameConnector"; }

    virtual void Initialize(std::shared_ptr<ChChassis> front, std::shared_ptr<ChChassisRear> rear) override {
        auto sys = front->GetSystem();
        ChFrame<> to_abs = front->GetBody()->GetFrameRefToAbs();
        if (m_model == FrameModel::FFRF)
            BuildReduced(sys, to_abs);
        else
            BuildFullMesh(sys, to_abs);
        Mount(sys, front->GetBody(), "front_axle", "cab_rear_center");
        Mount(sys, rear->GetBody(), "rear_axle", "bed_front_center");
        ChPart::Initialize();
    }

    const std::vector<Piece>& GetPieces() const { return m_pieces; }
    std::shared_ptr<ChMesh> GetMesh() const { return m_mesh; }

    FrameMeasures Measure() const {
        // Current node positions and rail bending moments, from the FFRF bodies or from the mesh
        std::vector<ChVector3d> pos(m_ladder.nodes.size());
        FrameMeasures measures;
        auto rail_moment = [&](int element, double mz) {
            if (m_ladder.side[element] != 0)
                measures.peak_moment = MaxOrNan(measures.peak_moment, std::abs(mz));
        };
        if (m_model == FrameModel::FFRF) {
            for (const auto& piece : m_pieces) {
                auto state = piece.data.Recover(piece.body->GetFrame(), piece.body->Evaluate().q);
                for (size_t i = 0; i < piece.node_ids.size(); ++i)
                    pos[piece.node_ids[i]] = state.nodes[i].GetPos();
                for (size_t i = 0; i < piece.element_ids.size(); ++i)
                    for (double eta : {-1.0, 1.0})
                        rail_moment(piece.element_ids[i], state.beams[i].Section(eta).torque.z());
            }
        } else {
            for (size_t i = 0; i < m_nodes.size(); ++i)
                pos[i] = m_nodes[i]->GetPos();
            for (size_t e = 0; e < m_elements.size(); ++e)
                for (double eta : {-1.0, 1.0}) {
                    ChVector3d force, torque;
                    m_elements[e]->EvaluateSectionForceTorque(eta, force, torque);
                    rail_moment((int)e, torque.z());
                }
        }
        const auto& g = m_ladder.gauges;
        auto front = 0.5 * (pos[g[0]] + pos[g[1]]), middle = 0.5 * (pos[g[2]] + pos[g[3]]), rear = 0.5 * (pos[g[4]] + pos[g[5]]);
        auto axis = (rear - front).GetNormalized();
        auto f = pos[g[0]] - pos[g[1]], r = pos[g[4]] - pos[g[5]];
        f -= axis * Vdot(axis, f);
        r -= axis * Vdot(axis, r);
        measures.twist = std::atan2(Vdot(Vcross(f, r), -axis), Vdot(f, r));
        auto lateral = (f + r).GetNormalized();
        auto up = Vcross(lateral, axis);
        auto chord = front + axis * Vdot(middle - front, axis);
        measures.sag = -Vdot(middle - chord, up);
        return measures;
    }

  private:
    std::shared_ptr<ChBeamSectionRayleighAdvancedGeneric> Section(int element, double beta) {
        int side = m_ladder.side[element];
        auto& section = m_sections[side + 1];
        if (!section)
            section = ChannelSection(beta, side == -1 ? -1 : 1);
        return section;
    }

    // Ladder node frames have their y axis vertical, so the element y axis is vertical.
    std::shared_ptr<ChElementBeamEuler> MakeElement(std::shared_ptr<ChNodeFEAxyzrot> a,
                                                    std::shared_ptr<ChNodeFEAxyzrot> b,
                                                    std::shared_ptr<ChBeamSectionRayleighAdvancedGeneric> section) {
        auto beam = chrono_types::make_shared<ChElementBeamEuler>();
        beam->SetNodes(a, b);
        ChMatrix33<> rotation;
        rotation.SetFromAxisX(b->GetPos() - a->GetPos(), a->GetRot().GetAxisY());
        beam->SetNodeAreferenceRot(rotation.GetQuaternion().GetConjugate() * a->GetRot());
        beam->SetNodeBreferenceRot(rotation.GetQuaternion().GetConjugate() * b->GetRot());
        beam->SetSection(section);
        return beam;
    }

    // The frame cut into FFRF bodies at m_cuts; each body is reduced from its own beam mesh, keeping as boundary nodes
    // the nodes it shares with a neighbor and the mount nodes. Shared nodes are joined by fixed links.
    void BuildReduced(ChSystem* sys, const ChFrame<>& to_abs) {
        std::vector<double> bounds = {1e9};
        bounds.insert(bounds.end(), m_cuts.begin(), m_cuts.end());
        bounds.push_back(-1e9);
        std::vector<std::vector<int>> owners(m_ladder.nodes.size());
        for (int p = 0; p + 1 < (int)bounds.size(); ++p) {
            Piece piece;
            std::set<int> ids;
            for (int e = 0; e < (int)m_ladder.elements.size(); ++e) {
                const auto& element = m_ladder.elements[e];
                double x = 0.5 * (m_ladder.nodes[element[0]].x() + m_ladder.nodes[element[1]].x());
                if (x < bounds[p] && x > bounds[p + 1]) {
                    piece.element_ids.push_back(e);
                    ids.insert(element.begin(), element.end());
                }
            }
            piece.node_ids.assign(ids.begin(), ids.end());
            for (int id : piece.node_ids)
                owners[id].push_back(p);
            m_pieces.push_back(std::move(piece));
        }
        // The cuts must pass through rail nodes, not through elements or along them: every element must lie in exactly
        // one body, and none may cross a cut
        std::vector<int> count(m_ladder.elements.size(), 0);
        for (const auto& piece : m_pieces)
            for (int e : piece.element_ids)
                ++count[e];
        if (std::any_of(count.begin(), count.end(), [](int c) { return c != 1; }))
            throw std::runtime_error("a beam element of the frame lies on a cut");
        for (const auto& element : m_ladder.elements) {
            double xa = m_ladder.nodes[element[0]].x(), xb = m_ladder.nodes[element[1]].x();
            for (double cut : m_cuts)
                if (std::min(xa, xb) < cut - 1e-9 && std::max(xa, xb) > cut + 1e-9)
                    throw std::runtime_error("a cut of the frame passes through a beam element");
        }
        std::set<int> mounts;
        for (const auto& [name, id] : m_ladder.mounts)
            mounts.insert(id);
        std::vector<std::map<int, std::shared_ptr<ChNodeFEAxyzrot>>> ports(m_pieces.size());
        for (int p = 0; p < (int)m_pieces.size(); ++p) {
            auto& piece = m_pieces[p];
            // Holds the source mesh during the reduction only. Its contact method must be that of the vehicle's system: a
            // system's constructor sets the default collision envelope for all shapes created later, here the tires.
            ChSystemSMC source;
            auto mesh = chrono_types::make_shared<ChMesh>();
            std::map<int, std::shared_ptr<ChNodeFEAxyzrot>> nodes;
            std::vector<int> boundary_ids;
            std::vector<std::shared_ptr<ChNodeFEAxyzrot>> boundary;
            for (int id : piece.node_ids) {
                auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(m_ladder.nodes[id], QuatFromAngleX(CH_PI_2)));
                nodes[id] = node;
                mesh->AddNode(node);
                if (owners[id].size() > 1 || mounts.count(id)) {
                    boundary_ids.push_back(id);
                    boundary.push_back(node);
                }
            }
            for (int e : piece.element_ids)
                mesh->AddElement(MakeElement(nodes.at(m_ladder.elements[e][0]), nodes.at(m_ladder.elements[e][1]), Section(e, 0)));
            source.Add(mesh);
            source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
            source.Setup();
            piece.data = ChFfrfReduction::BuildWithRotations(*mesh, boundary, m_num_modes, true);
            ChFfrfReduction::SetRayleighDamping(piece.data.model, 0, m_beta);
            piece.body = chrono_types::make_shared<ChFfrfBody>(piece.data.model);
            sys->Add(piece.body);
            piece.body->Initialize(to_abs * ChFrame<>(piece.data.reference_center, QUNIT));
            const auto& live = piece.body->GetBoundaryNodesXYZrot();
            for (size_t i = 0; i < boundary_ids.size(); ++i)
                ports[p][boundary_ids[i]] = live[i];
        }
        for (int id = 0; id < (int)owners.size(); ++id) {
            if (owners[id].size() == 2) {
                auto a = ports[owners[id][0]].at(id), b = ports[owners[id][1]].at(id);
                auto link = chrono_types::make_shared<ChLinkMateFix>();
                link->Initialize(a, b, ChFrame<>(a->GetPos(), QUNIT));
                sys->AddLink(link);
            }
        }
        for (int id : mounts)
            m_ports[id] = ports[owners[id].front()].at(id);
    }

    // The unreduced frame: the same beam mesh as the FFRF bodies' source meshes, in one piece.
    void BuildFullMesh(ChSystem* sys, const ChFrame<>& to_abs) {
        m_mesh = chrono_types::make_shared<ChMesh>();
        for (const auto& pos : m_ladder.nodes) {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(to_abs * ChFrame<>(pos, QuatFromAngleX(CH_PI_2)));
            m_nodes.push_back(node);
            m_mesh->AddNode(node);
        }
        for (int e = 0; e < (int)m_ladder.elements.size(); ++e) {
            const auto& element = m_ladder.elements[e];
            auto beam = MakeElement(m_nodes[element[0]], m_nodes[element[1]], Section(e, m_beta));
            m_mesh->AddElement(beam);
            m_elements.push_back(beam);
        }
        sys->Add(m_mesh);
        for (const auto& [name, id] : m_ladder.mounts)
            m_ports[id] = m_nodes[id];
    }

    // Statically determinate support of a rigid chassis body on the frame: at the axle station the cross-member center
    // fixes x and y and each rail fixes z; at the second station the cross-member center fixes y and z. Six equations
    // for the six coordinates of the body, so the body rides on the frame without stiffening it. The directions are
    // those of the chassis body (the link's second body).
    void Mount(ChSystem* sys, std::shared_ptr<ChBodyAuxRef> body, const std::string& axle, const std::string& other) {
        auto add = [&](const std::string& name, bool x, bool y, bool z) {
            auto node = m_ports.at(m_ladder.mounts.at(name));
            auto link = chrono_types::make_shared<ChLinkMateGeneric>(x, y, z, false, false, false);
            link->Initialize(node, body, ChFrame<>(node->GetPos(), body->GetRot()));
            sys->AddLink(link);
        };
        add(axle + "_center", true, true, false);
        add(axle + "_left", false, false, true);
        add(axle + "_right", false, false, true);
        add(other, false, true, true);
    }

    const LadderGeometry& m_ladder;
    FrameModel m_model;
    double m_beta;
    std::vector<double> m_cuts;
    int m_num_modes;
    std::array<std::shared_ptr<ChBeamSectionRayleighAdvancedGeneric>, 3> m_sections;  // right rail, cross member, left rail
    std::vector<Piece> m_pieces;
    std::map<int, std::shared_ptr<ChNodeFEAxyzrot>> m_ports;  // mount nodes, by ladder node
    std::shared_ptr<ChMesh> m_mesh;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> m_nodes;
    std::vector<std::shared_ptr<ChElementBeamEuler>> m_elements;
};

// -----------------------------------------------------------------------------
// The LMTV with the flexible frame: the stock LMTV vehicle, with its two chassis bodies lightened by the frame's mass
// and its torsion-spring connector replaced by the frame. Every other subsystem is the stock LMTV's.

class LMTV_FlexibleFrame : public LMTV_Vehicle {
  public:
    LMTV_FlexibleFrame(ChSystem* sys, const LadderGeometry& ladder, FrameModel model, double beta, const std::vector<double>& cuts, int num_modes)
        : LMTV_Vehicle(sys, false, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM) {
        if (model == FrameModel::TORSION_SPRING)
            return;
        m_chassis = chrono_types::make_shared<ChassisFrontWithoutFrame>("ChassisFront", ladder);
        m_chassis_rear[0] = chrono_types::make_shared<ChassisRearWithoutFrame>("ChassisRear", ladder);
        m_frame = chrono_types::make_shared<FlexibleFrameConnector>("LadderFrame", ladder, model, beta, cuts, num_modes);
        m_chassis_connectors[0] = m_frame;
    }

    std::shared_ptr<FlexibleFrameConnector> GetFrame() const { return m_frame; }

  private:
    std::shared_ptr<FlexibleFrameConnector> m_frame;
};

// The M1078 meshes draw the frame rails (and plates between them behind the cab) as part of the cab and of the cargo
// bed, so they would move rigidly with those bodies. Remove these faces: the only frame on screen is the flexible one.
// A face is removed if all its vertices lie in the frame's envelope (chassis frame): the channels' outer faces at
// |y| = 0.45 m and their flanges at z = 0.37 m and z = 0.57 m, with 5 mm to spare.
void RemoveFrameFaces(std::shared_ptr<ChBody> body) {
    for (auto& instance : body->GetVisualModel()->GetShapeInstances()) {
        auto shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(instance.shape);
        if (!shape)
            continue;
        auto mesh = shape->GetMesh();
        const auto& vertices = mesh->GetCoordsVertices();
        auto& faces = mesh->GetIndicesVertices();
        std::vector<bool> keep(faces.size());
        for (size_t i = 0; i < faces.size(); ++i) {
            bool in_frame = true;
            for (int k = 0; k < 3; ++k) {
                auto p = instance.frame * vertices[faces[i][k]];
                in_frame = in_frame && std::abs(p.y()) < 0.455 && p.z() > 0.36 && p.z() < 0.575;
            }
            keep[i] = !in_frame;
        }
        auto filter = [&](auto& list) {
            if (list.size() != keep.size())
                return;
            size_t n = 0;
            for (size_t i = 0; i < list.size(); ++i)
                if (keep[i])
                    list[n++] = list[i];
            list.resize(n);
        };
        filter(mesh->GetIndicesNormals());
        filter(mesh->GetIndicesUV());
        filter(mesh->GetIndicesColors());
        filter(mesh->GetIndicesMaterials());
        filter(faces);
    }
}

// -----------------------------------------------------------------------------
// The course: flat soil with two mounds under diagonally opposite wheels, one wheelbase apart, so that the rear-left
// and front-right wheels climb at the same time and twist the frame, then a transverse trough that bends it.

constexpr double course_start = -8, course_end = 32, course_half_width = 5;
constexpr double mound_x = 6, mound_height = 0.2, mound_radius = 0.5, trough_x = 18, trough_depth = 0.15;
constexpr double track = 2.005;

double CourseHeight(double x, double y) {
    auto mound = [](double dx, double dy) { return mound_height * std::exp(-(dx * dx + dy * dy) / (mound_radius * mound_radius)); };
    double dx = x - trough_x;
    return mound(x - mound_x, y - 0.5 * track) + mound(x - (mound_x - rear_axle_x), y + 0.5 * track) - trough_depth * std::exp(-dx * dx / (0.6 * 0.6));
}

ChTriangleMeshConnected CourseMesh() {
    constexpr double spacing = 0.1;
    ChTriangleMeshConnected mesh;
    auto vertex = [&](int i, int j) {
        double x = course_start + i * spacing, y = -course_half_width + j * spacing;
        return ChVector3d(x, y, CourseHeight(x, y));
    };
    int nx = (int)std::lround((course_end - course_start) / spacing);
    int ny = (int)std::lround(2 * course_half_width / spacing);
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j) {
            mesh.AddTriangle(vertex(i, j), vertex(i + 1, j), vertex(i + 1, j + 1));
            mesh.AddTriangle(vertex(i, j), vertex(i + 1, j + 1), vertex(i, j + 1));
        }
    return mesh;
}

// -----------------------------------------------------------------------------

int Run(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    // Options
    FrameModel frame_model = FrameModel::FFRF;
    bool render = true, movie = false, euler = true;
    int num_bodies = 1, num_modes = 8;
    double step = 1e-3, duration = 15, target_speed = 2;
    std::string out_dir = GetChronoOutputPath() + "SCM_FLEXIBLE_FRAME";
    const char* usage =
        "Options: --frame ffrf|mesh|torsion  --bodies 1|2|4  --modes N  --integrator euler|hht  --step h  --time T  --novis  --movie  --out dir\n"
        "(files of an earlier run in the output directory are overwritten, not removed)\n";
    try {
        for (int i = 1; i < argc; ++i) {
            std::string arg = argv[i];
            auto value = [&]() -> std::string {
                if (i + 1 >= argc)
                    throw std::invalid_argument(arg + " needs a value");
                return argv[++i];
            };
            auto check = [&](bool ok, const std::string& what) {
                if (!ok)
                    throw std::invalid_argument(arg + ": " + what);
            };
            auto number = [&](const std::string& v) {
                size_t used = 0;
                double x = std::stod(v, &used);
                check(used == v.size() && std::isfinite(x), "number expected, got " + v);
                return x;
            };
            if (arg == "--frame") {
                std::string v = value();
                check(v == "ffrf" || v == "mesh" || v == "torsion", "ffrf, mesh or torsion expected");
                frame_model = v == "mesh" ? FrameModel::FULL_MESH : v == "torsion" ? FrameModel::TORSION_SPRING : FrameModel::FFRF;
            } else if (arg == "--bodies") {
                double v = number(value());
                num_bodies = (int)std::clamp(v, -1.0, 1e6);
                check(v == num_bodies, "integer expected");
                check(num_bodies == 1 || num_bodies == 2 || num_bodies == 4, "1, 2 or 4 expected");
            } else if (arg == "--modes") {
                double v = number(value());
                num_modes = (int)std::clamp(v, -1.0, 1e6);
                check(v == num_modes && num_modes >= 1, "positive integer expected");
            } else if (arg == "--integrator") {
                std::string v = value();
                check(v == "euler" || v == "hht", "euler or hht expected");
                euler = v == "euler";
            } else if (arg == "--step") {
                step = number(value());
                check(step > 0 && step <= 0.01, "step between 0 and 0.01 s expected (the output interval)");
            } else if (arg == "--time") {
                duration = number(value());
                check(duration > 0 && duration <= 1e5, "time between 0 and 1e5 s expected");
            } else if (arg == "--out") {
                out_dir = value();
            } else if (arg == "--novis") {
                render = false;
            } else if (arg == "--movie") {
                movie = true;
            } else if (arg == "--help") {
                std::cout << usage;
                return 0;
            } else {
                throw std::invalid_argument("unknown option " + arg);
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Invalid command line (" << e.what() << ")\n" << usage;
        return 1;
    }
#ifndef CHRONO_VSG
    render = false;  // the run-time view needs the VSG module
#endif
    if (movie && !render) {
        std::cerr << "--movie needs the run-time view (VSG, without --novis)" << std::endl;
        return 1;
    }
    if (duration < step || duration / step > 1e9) {
        std::cerr << "--time must hold at least one step and at most 1e9 steps" << std::endl;
        return 1;
    }
    std::vector<double> cuts;
    if (num_bodies == 2)
        cuts = {split_x};
    else if (num_bodies == 4)
        cuts.assign(possible_cuts.begin(), possible_cuts.end());
    const char* frame_names[] = {"FFRF bodies", "full beam mesh", "LMTV torsion spring"};
    std::cout << "Frame model: " << frame_names[(int)frame_model];
    if (frame_model == FrameModel::FFRF)
        std::cout << " (" << num_bodies << (num_bodies == 1 ? " body, " : " bodies, ") << num_modes << " modes each)";
    std::cout << "; " << (euler ? "linearized implicit Euler" : "HHT") << ", step " << step << " s, " << duration << " s" << std::endl;

    // Stiffness-proportional damping of the frame's deformation (s)
    const double frame_beta = 1e-3;

    // The system, with a direct sparse solver, as FFRF bodies require
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
#ifdef CHRONO_PARDISO_MKL
    auto solver = chrono_types::make_shared<ChSolverPardisoMKL>();
#else
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
#endif
    solver->LockSparsityPattern(true);
    sys.SetSolver(solver);
    // Time stepping. The default, linearized implicit Euler (one linearized solve per step) at 1 ms, gives this run's
    // peaks of frame twist, sag and rail moment within 1 % of HHT at a step 16 times smaller (checked with the unreduced
    // mesh and with one and four FFRF bodies), and costs about 40 to 60 % of HHT at 1 ms, which takes about four Newton
    // iterations per step.
    std::shared_ptr<ChTimestepperHHT> hht;
    if (euler) {
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    } else {
        sys.SetTimestepperType(ChTimestepper::Type::HHT);
        hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
        hht->SetAlpha(-0.1);
        hht->SetMaxIters(30);
        hht->SetAbsTolerances(1e-4, 1e2);
        hht->SetStepControl(false);
        hht->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
    }
    auto implicit = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());

    // The vehicle, with the map-based engine and automatic transmission and rigid tires with the tire mesh as contact
    // shape (SCM ray casts on triangle meshes are exact)
    LadderGeometry ladder;
    LMTV_FlexibleFrame vehicle(&sys, ladder, frame_model, frame_beta, cuts, num_modes);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.62), QUNIT));
    if (render) {
        vehicle.SetChassisVisualizationType(VisualizationType::MESH);
        vehicle.SetChassisRearVisualizationType(VisualizationType::MESH);
        if (frame_model != FrameModel::TORSION_SPRING) {
            RemoveFrameFaces(vehicle.GetChassisBody());
            RemoveFrameFaces(vehicle.GetChassisRearBody(0));
            // Draw the cargo bed translucent, so the flexible frame below it stays in view
            for (auto& instance : vehicle.GetChassisRearBody(0)->GetVisualModel()->GetShapeInstances())
                for (auto& material : instance.shape->GetMaterials())
                    material->SetOpacity(0.3f);
        }
        vehicle.SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
        vehicle.SetSteeringVisualizationType(VisualizationType::PRIMITIVES);
        vehicle.SetWheelVisualizationType(VisualizationType::MESH);
    }
    auto engine = chrono_types::make_shared<FMTV_EngineSimpleMap>("Engine");
    auto transmission = chrono_types::make_shared<FMTV_AutomaticTransmissionSimpleMap>("Transmission");
    vehicle.InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission));
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            vehicle.InitializeTire(chrono_types::make_shared<FMTV_RigidTire>(wheel->GetName() + "_tire", true), wheel, render ? VisualizationType::MESH : VisualizationType::NONE);
    // The vehicle's mass properties do not include chassis connectors, so the frame's mass is added here
    vehicle.InitializeInertiaProperties();
    std::cout << "Vehicle mass: " << vehicle.GetMass() << " kg (chassis bodies, axles, wheels, tires)";
    auto frame = vehicle.GetFrame();
    if (frame) {
        double m, frame_mass = 0;
        ChVector3d c;
        ChMatrix33<> J;
        ladder.MassShare(true, m, c, J);
        frame_mass += m;
        ladder.MassShare(false, m, c, J);
        frame_mass += m;
        std::cout << " + frame " << frame_mass << " kg = " << vehicle.GetMass() + frame_mass << " kg";
    }
    std::cout << std::endl;
    std::cout << "Frame mesh: " << ladder.nodes.size() << " nodes, " << ladder.elements.size() << " beam elements" << std::endl;
    if (frame_model == FrameModel::FFRF)
        for (size_t p = 0; p < frame->GetPieces().size(); ++p)
            std::cout << "FFRF body " << p << ": " << frame->GetPieces()[p].node_ids.size() << " mesh nodes, " << frame->GetPieces()[p].body->GetBoundaryNodesXYZrot().size()
                      << " boundary nodes, " << frame->GetPieces()[p].data.num_dynamic_modes << " vibration modes, " << frame->GetPieces()[p].data.num_gravity_shapes
                      << " gravity shapes" << std::endl;

    // SCM soil: Wong's LETE sand
    SCMTerrain terrain(&sys, render);
    terrain.SetReferenceFrame(ChCoordsys<>(ChVector3d(0.5 * (course_start + course_end), 0, 0), QUNIT));  // SCM centers the mesh in x and y
    terrain.SetSoilParameters(5301e3,                                                                     // Bekker Kphi
                              102e3,                                                                      // Bekker Kc
                              0.793,                                                                      // Bekker n exponent
                              1.3e3,                                                                      // Mohr cohesion (Pa)
                              31.1,                                                                       // Mohr friction angle (degrees)
                              1.2e-2,                                                                     // Janosi shear parameter (m)
                              4e8,                                                                        // elastic stiffness per unit area (Pa/m)
                              3e4);                                                                       // vertical damping per unit area (Pa s/m)
    if (render) {
        terrain.GetMesh()->SetWireframe(false);
        terrain.GetMesh()->SetColor(ChColor(0.80f, 0.70f, 0.52f));
    }
    terrain.Initialize(CourseMesh(), 0.04);
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            terrain.AddActiveDomain(wheel->GetSpindle(), VNULL, ChVector3d(1.4, 0.6, 1.4));

    // Driver: straight line along x; settle 1 s, then reach the target speed in 2 s
    auto path = StraightLinePath(ChVector3d(-10, 0, 0.6), ChVector3d(100, 0, 0.6), 1);
    ChPathFollowerDriver driver(vehicle, path, "straight", 0);
    driver.GetSteeringController().SetLookAheadDistance(5.0);
    driver.GetSteeringController().SetGains(0.5, 0, 0);
    driver.GetSpeedController().SetGains(0.4, 0.1, 0);
    driver.Initialize();

    // Consistent initial accelerations and reactions of the whole system
    sys.ComputeCollisions();
    if (sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION) != AssemblyAnalysis::ExitFlag::SUCCESS) {
        std::cerr << "Initial assembly failed" << std::endl;
        return 1;
    }

    // Output
    if (!CreateOutputDirectory(out_dir)) {
        std::cerr << "Cannot create " << out_dir << std::endl;
        return 1;
    }
    // The FFRF bodies as component files: ChFfrfReductionResult::ReadFile loads one in a later run, in place of the
    // reduction (the file holds the reduced model and the data that recovers node motion and beam section loads)
    if (frame_model == FrameModel::FFRF)
        for (size_t p = 0; p < frame->GetPieces().size(); ++p)
            frame->GetPieces()[p].data.WriteFile(out_dir + "/frame_body_" + std::to_string(p) + ".json");
    std::ofstream history(out_dir + "/history.csv");
    if (!history) {
        std::cerr << "Cannot write " << out_dir << "/history.csv" << std::endl;
        return 1;
    }
    history << "time_s,x_m,speed_m_s,twist_rad,sag_m,peak_rail_moment_N_m,FL_Fz_N,FR_Fz_N,RL_Fz_N,RR_Fz_N,FL_Fx_N,FR_Fx_N,RL_Fx_N,RR_Fx_N,"
               "newton_iterations,link_violation,mean_axis_residual\n";

    std::shared_ptr<ChVehicleVisualSystem> vis;
#ifdef CHRONO_VSG
    if (render) {
        auto vis_vsg = chrono_types::make_shared<ChWheeledVehicleVisualSystemVSG>();
        vis_vsg->SetWindowTitle("LMTV with a flexible ladder frame on SCM soil");
        vis_vsg->SetWindowSize(1600, 900);
        vis_vsg->AttachVehicle(&vehicle);
        vis_vsg->AttachDriver(&driver);
        vis_vsg->AttachTerrain(&terrain);
        vis_vsg->AttachPlugin(chrono_types::make_shared<ChScmVisualizationVSG>(&terrain));
        if (frame_model == FrameModel::FFRF) {
            auto ffrf_vis = chrono_types::make_shared<vsg3d::ChFfrfVisualizationVSG>();
            for (const auto& piece : frame->GetPieces())
                ffrf_vis->AddBody(piece.body, piece.data);
            ffrf_vis->SetDataType(vsg3d::ChFfrfVisualizationVSG::DataType::ELEM_BEAM_MZ);
            ffrf_vis->SetColormapRange(-15e3, 15e3);
            vis_vsg->AttachPlugin(ffrf_vis);
        } else if (frame_model == FrameModel::FULL_MESH) {
            auto mesh_vis = chrono_types::make_shared<ChVisualShapeFEA>();
            mesh_vis->SetFEMdataType(ChVisualShapeFEA::DataType::ELEM_BEAM_MZ);
            mesh_vis->SetColormapRange(-15e3, 15e3);
            mesh_vis->SetSmoothFaces(true);
            frame->GetMesh()->AddVisualShapeFEA(mesh_vis);
            for (auto& instance : frame->GetMesh()->GetVisualModel()->GetShapeInstances())
                instance.shape->SetDoubleFaced(true);  // the channel's walls are open surfaces
        }
        vis_vsg->SetChaseCamera(ChVector3d(-1.9, 0, 0.6), 8.0, 1.2);
        vis_vsg->SetChaseCameraAngle(-0.6);  // behind the truck, on its left
        vis_vsg->EnableSkyTexture(SkyMode::DOME);
        vis_vsg->SetCameraAngleDeg(40);
        vis_vsg->SetLightIntensity(1.0f);
        vis_vsg->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
        vis_vsg->EnableShadows();
        vis_vsg->Initialize();
        vis_vsg->Advance(5.0);  // the chase camera, a first-order filter, reaches its place behind the truck at rest
        if (movie) {
            // Movie frames: hide the interactive panels and keep one colorbar for the rail bending moment
            vis_vsg->SetBaseGuiVisibility(false);
            vis_vsg->SetTargetRenderFPS(0);  // render every requested image, however fast the simulation runs
            size_t bar = vis_vsg->AddGuiColorbar("Vertical bending moment in the frame (N m)", ChVector2d(-15e3, 15e3), ChColormap::Type::JET, true);
            for (size_t i = 0; i < bar; ++i)
                vis_vsg->GetGuiComponent(i)->SetVisibility(false);
            vis_vsg->GetGuiComponent(bar)->SetVisibility(frame_model != FrameModel::TORSION_SPRING);
            vis_vsg->Render();  // VSG draws the GUI panels from its second frame on; the movie starts with that frame
        }
        vis = vis_vsg;
    }
#endif
    if (movie && !CreateOutputDirectory(out_dir + "/frames")) {
        std::cerr << "Cannot create " << out_dir << "/frames" << std::endl;
        return 1;
    }

    // Simulation loop. Output, console lines and images are scheduled by simulated time (every 0.01 s, 0.5 s and 1/30 s);
    // an event is due at the first step that reaches its time, within half a step.
    const int steps = (int)std::lround(duration / step);  // the run ends at the whole step nearest to the requested time
    auto due = [step](double time, double& next, double interval) {
        if (time < next - 0.5 * step)
            return false;
        next += interval;
        return true;
    };
    double next_sample = 0, next_print = 0, next_image = 0;
    int frame_number = 0, completed = 0;
    ChTimer timer;
    timer.start();
    std::cout << std::fixed << std::setprecision(4) << "time_s x_m speed_m_s twist_rad sag_mm peak_moment_kN_m FL_kN FR_kN RL_kN RR_kN" << std::endl;
    for (int k = 0; k <= steps; ++k) {
        double time = sys.GetChTime();
        if (vis && due(time, next_image, 1.0 / 30)) {
            if (!vis->Run())
                break;
            vis->Render();
            if (movie) {  // VSG writes this frame's image during the next Render
                std::ostringstream name;
                name << out_dir << "/frames/img_" << std::setw(5) << std::setfill('0') << frame_number++ << ".png";
                vis->WriteImageToFile(name.str());
            }
        }
        if (due(time, next_sample, 0.01)) {
            FrameMeasures measures;
            if (frame) {
                measures = frame->Measure();
            } else {
                auto relative = vehicle.GetChassisBody()->GetRot().GetConjugate() * vehicle.GetChassisRearBody(0)->GetRot();
                measures.twist = relative.GetRotVec().x();
                measures.sag = measures.peak_moment = std::numeric_limits<double>::quiet_NaN();  // no frame
            }
            std::array<double, 4> load, traction;  // soil force on each tire: vertical, and along the vehicle
            int w = 0;
            for (auto& axle : vehicle.GetAxles())
                for (auto& wheel : axle->GetWheels()) {
                    ChVector3d force, torque;
                    terrain.GetContactForceBody(wheel->GetSpindle(), force, torque);
                    traction[w] = Vdot(force, vehicle.GetChassisBody()->GetRot().GetAxisX());
                    load[w++] = force.z();
                }
            // Solver health: Newton iterations so far, the largest link violation (frame joints and mounts) and the
            // largest residual of the FFRF bodies' mean-axis conditions (normalized)
            double violation = 0, mean_axis = 0;
            for (auto& link : sys.GetLinks())
                if (link->GetConstraintViolation().size() > 0)
                    violation = MaxOrNan(violation, MaxAbs(link->GetConstraintViolation()));
            if (frame_model == FrameModel::FFRF)
                for (const auto& piece : frame->GetPieces())
                    mean_axis = MaxOrNan(mean_axis, MaxAbs(piece.body->Evaluate().constraint));
            // Stop if any recorded quantity is not finite (sag and moment are nan by design without a frame)
            double sum = vehicle.GetPos().x() + vehicle.GetSpeed() + measures.twist + violation + mean_axis;
            for (int i = 0; i < 4; ++i)
                sum += load[i] + traction[i];
            if (frame)
                sum += measures.sag + measures.peak_moment;
            if (!std::isfinite(sum)) {
                std::cerr << "The simulation diverged at t = " << time << " s" << std::endl;
                return 1;
            }
            history << std::setprecision(8) << time << ',' << vehicle.GetPos().x() << ',' << vehicle.GetSpeed() << ',' << measures.twist << ',' << measures.sag << ','
                    << measures.peak_moment;
            for (double f : load)
                history << ',' << f;
            for (double f : traction)
                history << ',' << f;
            history << ',' << (implicit ? implicit->GetNumIterations() : 0) << ',' << violation << ',' << mean_axis << '\n';
            if (due(time, next_print, 0.5))
                std::cout << std::setprecision(4) << time << ' ' << vehicle.GetPos().x() << ' ' << vehicle.GetSpeed() << ' ' << measures.twist << ' ' << 1e3 * measures.sag << ' '
                          << 1e-3 * measures.peak_moment << ' ' << 1e-3 * load[0] << ' ' << 1e-3 * load[1] << ' ' << 1e-3 * load[2] << ' ' << 1e-3 * load[3] << std::endl;
        }
        if (k == steps)
            break;

        driver.SetDesiredSpeed(target_speed * std::clamp((time - 1.0) / 2.0, 0.0, 1.0));
        DriverInputs inputs = driver.GetInputs();
        driver.Synchronize(time);
        terrain.Synchronize(time);
        vehicle.Synchronize(time, inputs, terrain);
        if (vis)
            vis->Synchronize(time, inputs);
        driver.Advance(step);
        terrain.Advance(step);
        vehicle.Advance(step);
        if (vis)
            vis->Advance(step);
        sys.DoStepDynamics(step);  // the vehicle does not own the system, so the demo advances it
        ++completed;
        if (hht && hht->GetNumTerminated() > 0) {
            std::cerr << "HHT did not converge at t = " << sys.GetChTime() << std::endl;
            return 1;
        }
    }
    timer.stop();
    history.flush();
    if (!history) {
        std::cerr << "Writing " << out_dir << "/history.csv failed" << std::endl;
        return 1;
    }
    if (movie && vis->Run())
        vis->Render();  // writes the last requested image
    std::cout << "Wall time " << timer() << " s for " << completed << " steps";
    if (completed < steps)
        std::cout << " (stopped early; " << steps << " requested)";
    std::cout << "; " << (implicit ? implicit->GetNumIterations() : 0) << " Newton iterations" << std::endl;
    return 0;
}

int main(int argc, char* argv[]) {
    try {
        return Run(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
