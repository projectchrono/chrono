// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================

#pragma once

#include <climits>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "chrono/gpu/ChGpuPrimitives.h"

namespace chrono {
namespace fsi {
namespace sph {

/// Exclusive ends within each marker, body and node group.
struct SphWorldEnd {
    unsigned int soil;
    unsigned int walls;
    unsigned int bodies;
    unsigned int nodes1D;
    unsigned int nodes2D;
    unsigned int markers1D;
    unsigned int markers2D;
};

/// Host-side plan for packing one or more distinct beds without staging repeated copies on the CPU.
struct SphWorldPlan {
    std::vector<SphWorldEnd> ends;
    std::vector<unsigned int> sources;  ///< first world using each terrain
    unsigned int input_soil = 0;
    unsigned int input_walls = 0;
    bool uniform = true;

    void AddWorld(std::size_t soil, std::size_t walls, std::size_t bodies, unsigned int source) {
        const auto last = ends.empty() ? SphWorldEnd{} : ends.back();
        if (!soil || source > ends.size())
            throw std::invalid_argument("Each world requires a nonempty terrain and a valid template");
        if (soil > INT_MAX - last.soil - last.walls || walls > INT_MAX - last.soil - last.walls - soil || bodies > INT_MAX - last.bodies)
            throw std::overflow_error("CRM batch exceeds the supported index range");
        if (source == ends.size()) {
            input_soil += static_cast<unsigned int>(soil);
            input_walls += static_cast<unsigned int>(walls);
        } else {
            const auto start = source ? ends[source - 1] : SphWorldEnd{};
            if (sources[source] != source || ends[source].soil - start.soil != soil || ends[source].walls - start.walls != walls)
                throw std::invalid_argument("Invalid CRM terrain template");
        }
        if (!ends.empty() && (soil != ends[0].soil || walls != ends[0].walls || bodies != ends[0].bodies))
            uniform = false;
        ends.push_back(last);
        ends.back().soil += static_cast<unsigned int>(soil);
        ends.back().walls += static_cast<unsigned int>(walls);
        ends.back().bodies += static_cast<unsigned int>(bodies);
        sources.push_back(source);
    }

    /// Append a mesh to the current world. Empty ranges are retained for worlds without meshes.
    void AddMesh(bool cable, unsigned int nodes, std::size_t markers) {
        if (ends.empty())
            throw std::logic_error("Add a CRM world before registering a mesh");
        auto& end = ends.back();
        auto& n = cable ? end.nodes1D : end.nodes2D;
        auto& m = cable ? end.markers1D : end.markers2D;
        if (!nodes || !markers)
            throw std::invalid_argument("CRM mesh has no coupled nodes or BCE markers");
        if (nodes > INT_MAX - n || markers > INT_MAX - m)
            throw std::overflow_error("CRM batch exceeds the mesh index range");
        n += nodes;
        m += static_cast<unsigned int>(markers);
        uniform = false;
    }

    /// Upload distinct terrain fields once. Repeated beds copy from the first device slice.
    /// Moving markers already follow world order within each group.
    template <class Input, class Output, class Copy>
    void Upload(const Input& src, Output& dst, Copy copy) const {
        if (ends.empty() || ends.size() == 1) {
            copy(src.begin(), src.size(), dst.begin());
            return;
        }
        const auto total = ends.back();
        unsigned int soil = 0;
        unsigned int walls = input_soil;
        SphWorldEnd prev{};
        for (std::size_t i = 0; i < ends.size(); ++i) {
            const auto n = ends[i].soil - prev.soil;
            const auto b = ends[i].walls - prev.walls;
            auto out = dst.begin() + prev.soil;
            auto wall_out = dst.begin() + total.soil + prev.walls;
            if (sources[i] == i) {
                copy(src.begin() + soil, n, out);
                if (b)
                    copy(src.begin() + walls, b, wall_out);
                soil += n;
                walls += b;
            } else {
                const auto first = sources[i] ? ends[sources[i] - 1] : SphWorldEnd{};
                copy(dst.begin() + first.soil, n, out);
                if (b)
                    copy(dst.begin() + total.soil + first.walls, b, wall_out);
            }
            prev = ends[i];
        }
        if (src.size() > walls)
            copy(src.begin() + walls, src.size() - walls, dst.begin() + total.soil + total.walls);
    }
};

/// Layout of CRM worlds in a single SPH solve. The original ordering is
/// [soil][fixed BCE][rigid BCE][1D BCE][2D BCE], with worlds consecutive within each group.
struct SphWorldLayout {
    unsigned int count;
    unsigned int soil_per_world;
    unsigned int walls_per_world;
    unsigned int bodies_per_world;
    unsigned int cells_per_world;
    unsigned int total_soil;
    unsigned int total_walls;
    const SphWorldEnd* ends;  ///< null for single worlds and uniform rigid batches
    unsigned int first1D;
    unsigned int first2D;

    static SphWorldLayout Create(unsigned int count,
                                 std::size_t soil,
                                 std::size_t walls,
                                 unsigned int bodies,
                                 int3 grid,
                                 const SphWorldEnd* ends = nullptr,
                                 unsigned int first1D = UINT_MAX,
                                 unsigned int first2D = UINT_MAX) {
        if (count == 0 || (count > 1 && soil == 0) || (!ends && (soil % count || walls % count || bodies % count)))
            throw std::invalid_argument("Invalid CRM world ranges");
        if (soil > INT_MAX || walls > INT_MAX - soil)
            throw std::overflow_error("CRM batch exceeds the marker index range.");

        // calcGridHash uses signed local cell arithmetic. The sorted key is unsigned, with UINT_MAX reserved.
        if (grid.x <= 0 || grid.y <= 0 || grid.z <= 0 || grid.x > INT_MAX / grid.y / grid.z)
            throw std::overflow_error("Invalid CRM world grid size.");
        unsigned int cells = grid.x * grid.y * grid.z;
        if (cells > UINT_MAX / count)
            throw std::overflow_error("CRM batch exceeds the cell key range.");
        return {count,
                static_cast<unsigned int>(soil / count),
                static_cast<unsigned int>(walls / count),
                bodies / count,
                cells,
                static_cast<unsigned int>(soil),
                static_cast<unsigned int>(walls),
                ends,
                first1D,
                first2D};
    }

    /// First rigid body whose active domain can affect a marker in this world.
    __host__ __device__ unsigned int FirstBody(unsigned int world) const { return ends && world ? ends[world - 1].bodies : world * bodies_per_world; }

    /// Local cell indices are wrapped before the world offset is applied.
    __host__ __device__ unsigned int CellKey(unsigned int world, unsigned int local) const { return world * cells_per_world + local; }

    /// Rigid markers map through body IDs. Flexible markers use their own group offsets.
    __host__ __device__ unsigned int WorldOf(unsigned int original, const unsigned int* rigid_body_ids) const {
        if (count == 1)
            return 0;
        const bool soil = original < total_soil;
        const bool rigid = original >= total_soil + total_walls && original < first1D;
        unsigned int index = original;
        if (original >= first1D)
            index -= original >= first2D ? first2D : first1D;
        else if (rigid)
            index = rigid_body_ids[original - total_soil - total_walls];
        else if (!soil)
            index -= total_soil;
        if (!ends)
            return index / (soil ? soil_per_world : (rigid ? bodies_per_world : walls_per_world));
        // Upper bound skips empty ranges. This lookup is outside the particle pair loops.
        unsigned int lo = 0;
        unsigned int hi = count;
        while (lo < hi) {
            unsigned int mid = lo + (hi - lo) / 2;
            const auto& end = ends[mid];
            auto limit = soil ? end.soil : (rigid ? end.bodies : end.walls);
            if (original >= first1D)
                limit = original >= first2D ? end.markers2D : end.markers1D;
            if (index < limit)
                hi = mid;
            else
                lo = mid + 1;
        }
        return lo;
    }

    /// Recover the world once per sorted particle, before traversing its neighboring cells.
    __host__ __device__ unsigned int CellBase(unsigned int key) const { return count == 1 ? 0 : key - key % cells_per_world; }
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono
