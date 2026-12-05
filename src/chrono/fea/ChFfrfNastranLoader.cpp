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
// Reader for unconstrained solid models exported by Nastran-family codes (bulk data, OUTPUT4 KGG
// and MGG, F06 degree-of-freedom table).
//
// =============================================================================

#include "chrono/fea/ChFfrfNastranLoader.h"
#include "chrono/core/ChVector3.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace chrono {
namespace fea {
namespace {
std::string Trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \r\n");
    return first == std::string::npos ? std::string() : s.substr(first, s.find_last_not_of(" \r\n") - first + 1);
}

std::string Upper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::toupper(c)); });
    return s;
}

// Free field when the line has commas, otherwise eight-character small fields.
std::vector<std::string> Fields(const std::string& line) {
    std::vector<std::string> fields;
    if (line.find(',') != std::string::npos) {
        std::stringstream stream(line);
        std::string field;
        while (std::getline(stream, field, ','))
            fields.push_back(Trim(field));
    } else {
        for (size_t i = 0; i < line.size() && fields.size() < 10; i += 8)
            fields.push_back(Trim(line.substr(i, 8)));
    }
    fields.resize(std::max<size_t>(fields.size(), 10));
    return fields;
}

// Nastran reals may omit the E of the exponent (1.5-3) or use D.
double Real(const std::string& text, const std::string& where) {
    std::string s = Upper(text);
    std::replace(s.begin(), s.end(), 'D', 'E');
    if (s.find('E') == std::string::npos) {
        const auto sign = s.find_first_of("+-", 1);
        if (sign != std::string::npos)
            s.insert(sign, "E");
    }
    size_t used = 0;
    double value = 0;
    try {
        value = std::stod(s, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (s.empty() || used != s.size() || !std::isfinite(value))
        throw std::invalid_argument("Nastran " + where + " has the unreadable real '" + text + "'");
    return value;
}

// Blank integer fields default to zero, as in Nastran.
int Integer(const std::string& text, const std::string& where) {
    if (text.empty())
        return 0;
    size_t used = 0;
    int value = 0;
    try {
        value = std::stoi(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used != text.size())
        throw std::invalid_argument("Nastran " + where + " has the unreadable integer '" + text + "'");
    return value;
}

// The cards the reader uses: grid positions, and the four-node tetrahedra with their isotropic materials.
struct BulkData {
    std::map<int, ChVector3d> grids;
    std::vector<std::array<int, 6>> tetrahedra;          // element ID, property ID, four grid IDs
    std::map<int, int> properties;                       // PSOLID: property ID to material ID
    std::map<int, std::pair<double, double>> materials;  // MAT1: material ID to (E, nu)
};

BulkData ReadBulkData(const std::string& file) {
    std::ifstream in(file);
    if (!in)
        throw std::invalid_argument("Nastran bulk data file " + file + " cannot be opened");
    static const std::set<std::string> supported = {"GRID", "CTETRA", "PSOLID", "MAT1", "PARAM", "EIGRL", "EIGR", "SPC", "SPC1", "SPCADD"};
    BulkData data;
    auto& grids = data.grids;
    bool bulk = false;
    std::string line;
    for (int number = 1; std::getline(in, line); ++number) {
        line = line.substr(0, line.find('$'));
        if (!bulk) {
            const std::string text = Upper(Trim(line));
            bulk = text.rfind("BEGIN", 0) == 0 && text.find("BULK") != std::string::npos;
            continue;
        }
        if (Trim(line).empty())
            continue;
        const std::string where = "bulk data line " + std::to_string(number);
        if (line.find('\t') != std::string::npos)
            throw std::invalid_argument("Nastran " + where + " contains a tab");
        // A continuation has a blank, '+' or '*' first field, or starts with a comma.
        if (line[0] == '+' || line[0] == '*' || line[0] == ',' || Trim(line.substr(0, 8)).empty())
            continue;
        auto fields = Fields(line);
        const std::string name = Upper(fields[0]);
        if (name == "ENDDATA")
            break;
        if (!supported.count(name))
            throw std::invalid_argument("Nastran " + where + " has the card '" + fields[0] +
                                        "', outside the supported profile; supported: GRID, CTETRA, PSOLID, MAT1 (rigid elements and MPCs are not part of KGG)");
        if (name == "PARAM" && Upper(fields[1]) == "WTMASS")
            throw std::invalid_argument("Nastran " + where + " sets PARAM WTMASS; give densities in mass units instead");
        if (name == "CTETRA") {
            // Fields 7 and 8 hold G5 and G6 of the ten-node tetrahedron, whose midside nodes the profile excludes.
            if (!fields[7].empty() || !fields[8].empty())
                throw std::invalid_argument("Nastran " + where + " defines a ten-node CTETRA");
            data.tetrahedra.push_back(
                {Integer(fields[1], where), Integer(fields[2], where), Integer(fields[3], where), Integer(fields[4], where), Integer(fields[5], where), Integer(fields[6], where)});
        } else if (name == "PSOLID") {
            data.properties[Integer(fields[1], where)] = Integer(fields[2], where);
        } else if (name == "MAT1") {
            // Any two of E, G and nu define the isotropic material.
            const bool e = !fields[2].empty(), g = !fields[3].empty(), nu = !fields[4].empty();
            if (int(e) + int(g) + int(nu) < 2)
                throw std::invalid_argument("Nastran " + where + " gives fewer than two of E, G and NU");
            const double young = e ? Real(fields[2], where) : 2 * (1 + Real(fields[4], where)) * Real(fields[3], where);
            const double poisson = nu ? Real(fields[4], where) : young / (2 * Real(fields[3], where)) - 1;
            data.materials[Integer(fields[1], where)] = {young, poisson};
        }
        if (name != "GRID")
            continue;
        const int id = Integer(fields[1], where);
        if (id <= 0 || Integer(fields[2], where) != 0 || Integer(fields[6], where) != 0 || Integer(fields[8], where) != 0)
            throw std::invalid_argument("Nastran " + where + " defines a grid with a nonpositive ID, a coordinate system other than basic, or a superelement");
        const ChVector3d x(Real(fields[3], where), Real(fields[4], where), Real(fields[5], where));
        if (!grids.emplace(id, x).second)
            throw std::invalid_argument("Nastran " + where + " repeats grid " + std::to_string(id) + "");
    }
    if (!bulk || grids.empty())
        throw std::invalid_argument("Nastran bulk data file " + file + " has no BEGIN BULK section with GRID cards");
    return data;
}

// One Fortran unformatted record, bracketed by 4-byte length markers.
bool ReadRecord(std::ifstream& in, std::vector<char>& body, const std::string& file) {
    int32_t head = 0, tail = -1;
    if (!in.read(reinterpret_cast<char*>(&head), 4))
        return false;
    if (head < 0 || head > (1 << 30))
        throw std::invalid_argument("OUTPUT4 file " + file + " has an invalid record marker; export in binary (OUTPUT4 ...//-1/unit), little-endian, 4-byte markers");
    body.resize(head);
    if (!in.read(body.data(), head) || !in.read(reinterpret_cast<char*>(&tail), 4) || tail != head)
        throw std::invalid_argument("OUTPUT4 file " + file + " has a truncated or damaged record; export in binary (OUTPUT4 ...//-1/unit), little-endian, 4-byte markers");
    return true;
}

std::map<std::string, ChSparseMatrix> ReadOutput4(const std::string& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in)
        throw std::invalid_argument("OUTPUT4 file " + file + " cannot be opened");
    std::map<std::string, ChSparseMatrix> matrices;
    std::vector<char> record;
    while (ReadRecord(in, record, file)) {
        // Header: columns, rows, form, type, and an 8-character name. A negative row count marks the sparse format.
        int32_t header[4];
        if (record.size() != 24)
            throw std::invalid_argument("OUTPUT4 file " + file + " has a header record of unexpected size; export in binary, non-sparse format");
        std::memcpy(header, record.data(), 16);
        const std::string name = Trim(std::string(record.data() + 16, 8));
        const int ncol = header[0], nrow = header[1];
        if (ncol <= 0 || nrow <= 0 || header[3] != 2)
            throw std::invalid_argument("OUTPUT4 matrix " + name + " is sparse-format, empty or not real double precision; export the non-sparse real double format");
        std::vector<Eigen::Triplet<double>> entries;
        while (true) {
            int32_t column[3];
            if (!ReadRecord(in, record, file) || record.size() < 12)
                throw std::invalid_argument("OUTPUT4 matrix " + name + " ends before its last column");
            std::memcpy(column, record.data(), 12);
            if (column[0] > ncol)
                break;  // trailer record
            const int first = column[1] - 1, count = column[2] / 2;
            if (column[0] < 1 || first < 0 || column[2] < 0 || column[2] % 2 || record.size() != 12 + 8 * size_t(count) || first + count > nrow)
                throw std::invalid_argument("OUTPUT4 matrix " + name + " column " + std::to_string(column[0]) + " is malformed; export the non-sparse real double format");
            for (int i = 0; i < count; ++i) {
                double value;
                std::memcpy(&value, record.data() + 12 + 8 * i, 8);
                // Reject here: later filtering of rotational components must not hide a corrupted value.
                if (!std::isfinite(value))
                    throw std::invalid_argument("OUTPUT4 matrix " + name + " column " + std::to_string(column[0]) + " has a nonfinite entry");
                if (value != 0)
                    entries.emplace_back(first + i, column[0] - 1, value);
            }
        }
        ChSparseMatrix matrix(nrow, ncol);
        matrix.setFromTriplets(entries.begin(), entries.end());
        matrices[name] = std::move(matrix);
    }
    return matrices;
}

// G-set row (1-based) of components 1 to 6 of each grid, from the F06 table sorted on grid point. Entry lines read
// "<grid>-<component> <internal>-<component> <G> ..." for component 1 and "-<component> -<component> <G> ..." after it.
std::map<int, std::array<int, 6>> ReadDofTable(const std::string& file) {
    std::ifstream in(file);
    if (!in)
        throw std::invalid_argument("F06 file " + file + " cannot be opened");
    std::string line;
    bool found = false;
    while (!found && std::getline(in, line))
        found = Upper(line).find("DEGREE OF FREEDOM TABLE SORTED ON GRID POINT") != std::string::npos;
    if (!found)
        throw std::invalid_argument("F06 file " + file + " has no degree-of-freedom table sorted on grid point; add PARAM,PRTDOF,1 to the bulk data");
    std::map<int, std::array<int, 6>> table;
    int grid = 0;
    bool started = false;
    while (std::getline(in, line)) {
        std::istringstream tokens(line);
        std::string first, internal;
        int g = 0;
        if (!(tokens >> first))
            continue;
        const auto dash = first.rfind('-');
        const bool entry = dash != std::string::npos && dash + 2 == first.size() && std::isdigit((unsigned char)first.back()) && bool(tokens >> internal >> g);
        if (!entry) {
            if (started)
                break;  // end of the table
            continue;   // column headings
        }
        started = true;
        const int component = first.back() - '0';
        if (dash > 0)
            grid = Integer(first.substr(0, dash), "F06 degree-of-freedom table");
        if (grid <= 0 || component < 1 || component > 6)
            throw std::invalid_argument("F06 degree-of-freedom table row '" + Trim(line) + "' is not a grid component; scalar points are not supported");
        auto& dofs = table.emplace(grid, std::array<int, 6>{}).first->second;
        if (dofs[component - 1] != 0)
            throw std::invalid_argument("F06 degree-of-freedom table repeats grid " + std::to_string(grid) + "; print one table (PARAM,PRTDOF,1)");
        dofs[component - 1] = g;
    }
    return table;
}
}  // namespace

unsigned int ChFfrfNastranModel::GetNodeIndex(int grid_id) const {
    auto found = std::lower_bound(grid_ids.begin(), grid_ids.end(), grid_id);
    if (found == grid_ids.end() || *found != grid_id)
        throw std::invalid_argument("Nastran grid " + std::to_string(grid_id) + " is not in the model");
    return unsigned(found - grid_ids.begin());
}

ChFfrfNastranModel ChFfrfNastranLoader::Load(const std::string& bdf_file, const std::string& op4_file, const std::string& f06_file) {
    const auto bulk = ReadBulkData(bdf_file);
    const auto& grids = bulk.grids;
    const auto dofs = ReadDofTable(f06_file);
    const auto matrices = ReadOutput4(op4_file);
    const int n = int(grids.size()), ng = 6 * n;
    auto kgg = matrices.find("KGG"), mgg = matrices.find("MGG");
    if (kgg == matrices.end() || mgg == matrices.end())
        throw std::invalid_argument("OUTPUT4 file " + op4_file + " lacks KGG or MGG; export both (OUTPUT4 KGG,MGG,,,//-1/21)");
    if (int(dofs.size()) != n || kgg->second.rows() != ng || kgg->second.cols() != ng || mgg->second.rows() != ng || mgg->second.cols() != ng)
        throw std::invalid_argument("Nastran bulk data, F06 table and OUTPUT4 matrices describe different grid sets; export all three from one run of the same deck");

    // Node-table row for each G-set row, -1 for a rotational component.
    ChFfrfNastranModel model;
    model.positions.resize(n, 3);
    std::vector<int> row(ng, -2);
    std::vector<std::pair<int, int>> source(ng);
    int i = 0;
    for (const auto& grid : grids) {
        auto found = dofs.find(grid.first);
        for (int c = 0; c < 6; ++c) {
            const int g = found == dofs.end() ? 0 : found->second[c];
            if (g < 1 || g > ng || row[g - 1] != -2)
                throw std::invalid_argument("F06 degree-of-freedom table lacks, repeats or misnumbers grid " + std::to_string(grid.first) + " component " + std::to_string(c + 1) +
                                            "");
            row[g - 1] = c < 3 ? 3 * i + c : -1;
            source[g - 1] = std::make_pair(grid.first, c + 1);
        }
        model.grid_ids.push_back(grid.first);
        model.positions.row(i++) = grid.second.eigen().transpose();
    }
    auto translational = [&](const ChSparseMatrix& a, const std::string& name) {
        double scale = 0;
        for (int k = 0; k < a.nonZeros(); ++k)
            scale = std::max(scale, std::abs(a.valuePtr()[k]));
        std::vector<Eigen::Triplet<double>> entries;
        for (int r = 0; r < a.outerSize(); ++r)
            for (ChSparseMatrix::InnerIterator it(a, r); it; ++it) {
                if (row[r] >= 0 && row[it.col()] >= 0)
                    entries.emplace_back(row[r], row[it.col()], it.value());
                else if (std::abs(it.value()) > 1e-12 * scale) {
                    const auto& g = source[row[r] < 0 ? r : int(it.col())];
                    throw std::invalid_argument(name + " has an entry on rotational component " + std::to_string(g.second) + " of grid " + std::to_string(g.first) +
                                                "; only displacement-only (solid) elements are supported");
                }
            }
        ChSparseMatrix result(3 * n, 3 * n);
        result.setFromTriplets(entries.begin(), entries.end());
        return result;
    };
    model.K = translational(kgg->second, "KGG");
    model.M = translational(mgg->second, "MGG");
    for (const auto& tet : bulk.tetrahedra) {
        auto property = bulk.properties.find(tet[1]);
        auto material = property == bulk.properties.end() ? bulk.materials.end() : bulk.materials.find(property->second);
        if (material == bulk.materials.end())
            throw std::invalid_argument("Nastran CTETRA " + std::to_string(tet[0]) + " has no PSOLID and MAT1");
        ChFfrfTetrahedron element;
        for (int k = 0; k < 4; ++k)
            element.nodes[k] = model.GetNodeIndex(tet[2 + k]);
        element.young_modulus = material->second.first;
        element.poisson_ratio = material->second.second;
        model.tetrahedra.push_back(element);
        model.element_ids.push_back(tet[0]);
    }
    return model;
}

}  // namespace fea
}  // namespace chrono
