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
// Component model file of a floating-frame reduction: a versioned JSON document holding everything ChFfrfBody and
// ChFfrfReductionResult::Recover use, and the surface and the section shapes for display. Matrices are objects
// {"rows", "cols", "data"} with row-major data; quaternions are [e0, e1, e2, e3]; the surface is a flat list of node
// indices, three per triangle; a section shape is a list of polylines, each a flat list [y0, z0, y1, z1, ...]. Numbers
// are written in their shortest round-trip form and parsed at full precision, so a read reproduces the written doubles
// exactly.
//
// =============================================================================

#include <cmath>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

#include "chrono/ChVersion.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChFfrfSurface.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/ostreamwrapper.h"
#include "chrono_thirdparty/rapidjson/prettywriter.h"

namespace chrono {
namespace fea {
namespace {
const char* const format_name = "chrono-ffrf-component";
const int format_version = 1;

using Writer = rapidjson::PrettyWriter<rapidjson::OStreamWrapper>;

void WriteNumber(Writer& writer, double value) {
    if (!writer.Double(value))
        throw std::invalid_argument("FFRF component file cannot store a nonfinite value");
}

void WriteMatrix(Writer& writer, const char* key, const ChMatrixDynamic<>& a) {
    writer.Key(key);
    writer.StartObject();
    writer.Key("rows");
    writer.Int(int(a.rows()));
    writer.Key("cols");
    writer.Int(int(a.cols()));
    writer.Key("data");
    writer.StartArray();
    for (int i = 0; i < a.rows(); ++i)
        for (int j = 0; j < a.cols(); ++j)
            WriteNumber(writer, a(i, j));
    writer.EndArray();
    writer.EndObject();
}

void WriteQuaternions(Writer& writer, const char* key, const std::vector<ChQuaternion<>>& q) {
    writer.Key(key);
    writer.StartArray();
    for (const auto& r : q)
        for (int k = 0; k < 4; ++k)
            WriteNumber(writer, r[k]);
    writer.EndArray();
}

void WriteIndices(Writer& writer, const char* key, const std::vector<unsigned int>& indices) {
    writer.Key(key);
    writer.StartArray();
    for (auto i : indices)
        writer.Uint(i);
    writer.EndArray();
}

// Reading: every accessor names the file and the entry in its message.
class Reader {
  public:
    explicit Reader(const std::string& file) : file(file) {}

    const rapidjson::Value& Member(const rapidjson::Value& v, const char* key) const {
        if (!v.IsObject() || !v.HasMember(key))
            Fail(std::string("lacks the entry '") + key + "'");
        return v[key];
    }
    unsigned int Count(const rapidjson::Value& v, const char* key) const {
        const auto& value = Member(v, key);
        if (!value.IsUint())
            Fail(std::string("entry '") + key + "' is not a nonnegative integer");
        return value.GetUint();
    }
    std::vector<double> Numbers(const rapidjson::Value& v, const char* key, size_t size) const {
        const auto& value = Member(v, key);
        if (!value.IsArray() || value.Size() != size)
            Fail(std::string("entry '") + key + "' is not an array of " + std::to_string(size) + " numbers");
        std::vector<double> numbers;
        numbers.reserve(size);
        for (const auto& x : value.GetArray()) {
            if (!x.IsNumber() || !std::isfinite(x.GetDouble()))
                Fail(std::string("entry '") + key + "' holds a nonnumeric or nonfinite value");
            numbers.push_back(x.GetDouble());
        }
        return numbers;
    }
    std::vector<unsigned int> Indices(const rapidjson::Value& v, const char* key, unsigned int bound) const {
        const auto& value = Member(v, key);
        if (!value.IsArray())
            Fail(std::string("entry '") + key + "' is not an array");
        std::vector<unsigned int> indices;
        for (const auto& x : value.GetArray()) {
            if (!x.IsUint() || x.GetUint() >= bound)
                Fail(std::string("entry '") + key + "' holds an index outside [0, " + std::to_string(bound) + ")");
            indices.push_back(x.GetUint());
        }
        return indices;
    }
    // A negative expected size accepts any size; Rbar may also be empty (no damping).
    ChMatrixDynamic<> Matrix(const rapidjson::Value& v, const char* key, int rows, int cols, bool may_be_empty = false) const {
        const auto& value = Member(v, key);
        const unsigned int rows_read = Count(value, "rows"), cols_read = Count(value, "cols");
        if (rows_read > unsigned(std::numeric_limits<int>::max()) || cols_read > unsigned(std::numeric_limits<int>::max()))
            Fail(std::string("matrix '") + key + "' is too large");
        const int r = int(rows_read), c = int(cols_read);
        if (!(may_be_empty && r == 0 && c == 0) && ((rows >= 0 && r != rows) || (cols >= 0 && c != cols)))
            Fail(std::string("matrix '") + key + "' is " + std::to_string(r) + " x " + std::to_string(c) + ", inconsistent with the rest of the model");
        auto data = Numbers(value, "data", size_t(r) * c);
        ChMatrixDynamic<> a(r, c);
        for (int i = 0; i < r; ++i)
            for (int j = 0; j < c; ++j)
                a(i, j) = data[size_t(i) * c + j];
        return a;
    }
    std::vector<ChQuaternion<>> Quaternions(const rapidjson::Value& v, const char* key, size_t count) const {
        auto data = Numbers(v, key, 4 * count);
        std::vector<ChQuaternion<>> q;
        for (size_t i = 0; i < count; ++i) {
            q.emplace_back(data[4 * i], data[4 * i + 1], data[4 * i + 2], data[4 * i + 3]);
            if (std::abs(q.back().Length() - 1) > 1e-12)
                Fail(std::string("entry '") + key + "' holds a quaternion that is not of unit length");
        }
        return q;
    }
    // Polylines of y, z pairs, each with at least two points.
    std::shared_ptr<ChBeamSectionShape> SectionShape(const rapidjson::Value& v, const char* key) const {
        const auto& value = Member(v, key);
        if (!value.IsArray() || value.Empty())
            Fail(std::string("entry '") + key + "' is not a nonempty array of lines");
        std::vector<std::vector<ChVector3d>> lines;
        for (const auto& line : value.GetArray()) {
            if (!line.IsArray() || line.Size() < 4 || line.Size() % 2)
                Fail(std::string("entry '") + key + "' holds a line that is not a list of at least two (y, z) points");
            std::vector<ChVector3d> points;
            for (rapidjson::SizeType i = 0; i < line.Size(); i += 2) {
                if (!line[i].IsNumber() || !line[i + 1].IsNumber() || !std::isfinite(line[i].GetDouble()) || !std::isfinite(line[i + 1].GetDouble()))
                    Fail(std::string("entry '") + key + "' holds a nonnumeric or nonfinite value");
                points.emplace_back(0, line[i].GetDouble(), line[i + 1].GetDouble());
            }
            lines.push_back(std::move(points));
        }
        return chrono_types::make_shared<ChBeamSectionShapePolyline>(lines);
    }
    [[noreturn]] void Fail(const std::string& what) const { throw std::invalid_argument("FFRF component file " + file + " " + what + ""); }

  private:
    std::string file;
};
}  // namespace

void ChFfrfReductionResult::WriteFile(const std::string& file) const {
    std::ofstream stream(file);
    if (!stream)
        throw std::invalid_argument("FFRF component file " + file + " cannot be created");
    rapidjson::OStreamWrapper wrapper(stream);
    Writer writer(wrapper);
    writer.SetFormatOptions(rapidjson::kFormatSingleLineArray);
    writer.StartObject();
    writer.Key("format");
    writer.String(format_name);
    writer.Key("version");
    writer.Int(format_version);
    writer.Key("producer");
    writer.String((std::string("Chrono ") + CHRONO_VERSION + " ChFfrfReduction").c_str());
    writer.Key("reference_center");
    writer.StartArray();
    for (int k = 0; k < 3; ++k)
        WriteNumber(writer, reference_center[k]);
    writer.EndArray();
    WriteIndices(writer, "node_dof_offsets", node_dof_offsets);
    WriteMatrix(writer, "reference_positions", reference_positions);
    WriteQuaternions(writer, "reference_rotations", reference_rotations);
    writer.Key("surface");
    writer.StartArray();
    for (const auto& triangle : surface)
        for (unsigned int node : triangle)
            writer.Uint(node);
    writer.EndArray();
    WriteIndices(writer, "boundary_indices", boundary_indices);
    writer.Key("num_requested_modes");
    writer.Uint(num_requested_modes);
    writer.Key("num_dynamic_modes");
    writer.Uint(num_dynamic_modes);
    writer.Key("num_gravity_shapes");
    writer.Uint(num_gravity_shapes);
    WriteMatrix(writer, "fixed_interface_eigenvalues", fixed_interface_eigenvalues.transpose());
    WriteMatrix(writer, "Psi", Psi);
    writer.Key("model");
    writer.StartObject();
    WriteMatrix(writer, "boundary_reference", model.boundary_reference);
    WriteQuaternions(writer, "boundary_rotations", model.boundary_rotations);
    WriteMatrix(writer, "Mbar", model.Mbar);
    WriteMatrix(writer, "Kbar", model.Kbar);
    WriteMatrix(writer, "Rbar", model.Rbar);
    WriteMatrix(writer, "Gamma", model.Gamma);
    WriteMatrix(writer, "M0", model.M0);
    WriteMatrix(writer, "C", model.C);
    WriteMatrix(writer, "H", model.H);
    writer.EndObject();
    writer.Key("beam_recovery");
    writer.StartArray();
    for (const auto& beam : beam_recovery) {
        writer.StartObject();
        writer.Key("element_index");
        writer.Uint(beam.element_index);
        writer.Key("node_a");
        writer.Uint(beam.node_a);
        writer.Key("node_b");
        writer.Uint(beam.node_b);
        WriteQuaternions(writer, "reference_rotation", {beam.reference_rotation});
        // The section shape as polylines of y, z pairs; lines of fewer than two points draw nothing and are left out.
        std::vector<std::vector<ChVector3d>> lines;
        if (beam.section_shape)
            for (unsigned int i = 0; i < beam.section_shape->GetNumLines(); ++i) {
                std::vector<ChVector3d> points(beam.section_shape->GetNumPoints(i));
                beam.section_shape->GetPoints(i, points);
                if (points.size() >= 2)
                    lines.push_back(std::move(points));
            }
        if (!lines.empty()) {
            writer.Key("section_shape");
            writer.StartArray();
            for (const auto& line : lines) {
                writer.StartArray();
                for (const auto& point : line) {
                    WriteNumber(writer, point.y());
                    WriteNumber(writer, point.z());
                }
                writer.EndArray();
            }
            writer.EndArray();
        }
        WriteMatrix(writer, "stiffness", beam.stiffness);
        writer.EndObject();
    }
    writer.EndArray();
    writer.Key("solid_recovery");
    writer.StartArray();
    for (const auto& solid : solid_recovery) {
        writer.StartObject();
        writer.Key("element_index");
        writer.Uint(solid.element_index);
        WriteIndices(writer, "nodes", {solid.nodes.begin(), solid.nodes.end()});
        WriteMatrix(writer, "stress", solid.stress);
        writer.EndObject();
    }
    writer.EndArray();
    writer.EndObject();
    stream << '\n';
    stream.close();  // flush, so that a failed final write is detected
    if (!stream)
        throw std::invalid_argument("FFRF component file " + file + " could not be written completely");
}

ChFfrfReductionResult ChFfrfReductionResult::ReadFile(const std::string& file) {
    std::ifstream stream(file);
    if (!stream)
        throw std::invalid_argument("FFRF component file " + file + " cannot be opened");
    std::stringstream buffer;
    buffer << stream.rdbuf();
    const Reader read(file);
    rapidjson::Document document;
    document.Parse<rapidjson::kParseFullPrecisionFlag>(buffer.str().c_str());
    if (document.HasParseError() || !document.IsObject())
        read.Fail("is not valid JSON");
    const auto& format = read.Member(document, "format");
    if (!format.IsString() || std::string(format.GetString()) != format_name || read.Count(document, "version") != format_version)
        read.Fail(std::string("is not a ") + format_name + " document of version " + std::to_string(format_version));

    ChFfrfReductionResult result;
    auto center = read.Numbers(document, "reference_center", 3);
    result.reference_center = ChVector3d(center[0], center[1], center[2]);
    result.reference_positions = read.Matrix(document, "reference_positions", -1, 3);
    const int n = int(result.reference_positions.rows());
    result.node_dof_offsets = read.Indices(document, "node_dof_offsets", std::numeric_limits<unsigned int>::max());
    if (n == 0 || int(result.node_dof_offsets.size()) != n + 1 || result.node_dof_offsets[0] != 0)
        read.Fail("has node DOF offsets inconsistent with the node table");
    for (int i = 0; i < n; ++i) {
        const unsigned int stride = result.node_dof_offsets[i + 1] - result.node_dof_offsets[i];
        if (result.node_dof_offsets[i + 1] < result.node_dof_offsets[i] || (stride != 3 && stride != 6))
            read.Fail("has a node with other than 3 or 6 DOFs");
    }
    result.reference_rotations = read.Quaternions(document, "reference_rotations", n);
    result.boundary_indices = read.Indices(document, "boundary_indices", n);
    if (std::set<unsigned int>(result.boundary_indices.begin(), result.boundary_indices.end()).size() != result.boundary_indices.size())
        read.Fail("repeats a boundary node");
    result.num_requested_modes = read.Count(document, "num_requested_modes");
    result.num_dynamic_modes = read.Count(document, "num_dynamic_modes");
    result.num_gravity_shapes = read.Count(document, "num_gravity_shapes");
    result.fixed_interface_eigenvalues = read.Matrix(document, "fixed_interface_eigenvalues", 1, int(result.num_dynamic_modes)).transpose();
    result.Psi = read.Matrix(document, "Psi", int(result.node_dof_offsets.back()), -1);
    const int nq = int(result.Psi.cols()), nb = int(result.boundary_indices.size());

    const auto& model = read.Member(document, "model");
    result.model.boundary_reference = read.Matrix(model, "boundary_reference", nb, 3);
    const auto& rotations = read.Member(model, "boundary_rotations");
    result.model.boundary_rotations = read.Quaternions(model, "boundary_rotations", rotations.IsArray() && rotations.Size() ? nb : 0);
    const int stride = result.model.boundary_rotations.empty() ? 3 : 6;
    if (nq != stride * nb + int(result.num_dynamic_modes + result.num_gravity_shapes))
        read.Fail("has a basis whose column count does not match its boundary, mode and gravity-shape counts");
    result.model.Mbar = read.Matrix(model, "Mbar", nq, nq);
    result.model.Kbar = read.Matrix(model, "Kbar", nq, nq);
    result.model.Rbar = read.Matrix(model, "Rbar", nq, nq, true);
    result.model.Gamma = read.Matrix(model, "Gamma", nq, 6);
    result.model.M0 = read.Matrix(model, "M0", 6 + nq, 6 + nq);
    result.model.C = read.Matrix(model, "C", 3 * nq, 6 + nq);
    result.model.H = read.Matrix(model, "H", 3 * nq, 3 * nq);

    const auto& beams = read.Member(document, "beam_recovery");
    if (!beams.IsArray())
        read.Fail("entry 'beam_recovery' is not an array");
    for (const auto& value : beams.GetArray()) {
        ChFfrfBeamRecovery beam;
        beam.element_index = read.Count(value, "element_index");
        beam.node_a = read.Count(value, "node_a");
        beam.node_b = read.Count(value, "node_b");
        if (beam.node_a >= unsigned(n) || beam.node_b >= unsigned(n) || result.node_dof_offsets[beam.node_a + 1] - result.node_dof_offsets[beam.node_a] != 6 ||
            result.node_dof_offsets[beam.node_b + 1] - result.node_dof_offsets[beam.node_b] != 6)
            read.Fail("has a beam whose end nodes are not 6-DOF nodes of the table");
        beam.reference_rotation = read.Quaternions(value, "reference_rotation", 1)[0];
        if (value.HasMember("section_shape"))
            beam.section_shape = read.SectionShape(value, "section_shape");
        beam.stiffness = read.Matrix(value, "stiffness", 12, 12);
        result.beam_recovery.push_back(beam);
    }
    const auto& solids = read.Member(document, "solid_recovery");
    if (!solids.IsArray())
        read.Fail("entry 'solid_recovery' is not an array");
    for (const auto& value : solids.GetArray()) {
        ChFfrfSolidRecovery solid;
        solid.element_index = read.Count(value, "element_index");
        const auto nodes = read.Indices(value, "nodes", n);
        if (nodes.size() != 4)
            read.Fail("has a tetrahedron without four nodes");
        for (int i = 0; i < 4; ++i) {
            if (result.node_dof_offsets[nodes[i] + 1] - result.node_dof_offsets[nodes[i]] != 3)
                read.Fail("has a tetrahedron on a node with rotations");
            solid.nodes[i] = nodes[i];
        }
        solid.stress = read.Matrix(value, "stress", 6, 12);
        result.solid_recovery.push_back(solid);
    }
    if (document.HasMember("surface")) {
        const auto nodes = read.Indices(document, "surface", n);
        if (nodes.size() % 3)
            read.Fail("entry 'surface' does not hold triangles (a multiple of three node indices)");
        for (size_t i = 0; i < nodes.size(); i += 3)
            result.surface.push_back({nodes[i], nodes[i + 1], nodes[i + 2]});
    } else {
        // Without the entry, the surface is that of the tetrahedra.
        ffrf_surface::SurfaceBuilder surface;
        for (const auto& solid : result.solid_recovery)
            surface.AddTetrahedron(solid.nodes, result.reference_positions);
        result.surface = surface.Build(result.reference_positions);
    }
    return result;
}

}  // namespace fea
}  // namespace chrono
