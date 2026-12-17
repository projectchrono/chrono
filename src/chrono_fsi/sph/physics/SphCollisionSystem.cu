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
// Author: Arman Pazouki, Milad Rakhsha, Wei Hu, Radu Serban
// =============================================================================
//
// Base class for processing proximity in fsi system.
// =============================================================================

#include <thrust/scan.h>
#include <thrust/sort.h>
#include <fstream>
#include "chrono_fsi/sph/physics/SphCollisionSystem.cuh"
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/utils/SphUtilsDevice.cuh"

namespace chrono {
namespace fsi {
namespace sph {

void CopyParametersToDevice_SphCollisionSystem(std::shared_ptr<ChFsiParamsSPH> paramsH, std::shared_ptr<Counters> countersH) {
    gpuMemcpyToSymbolAsync(paramsD, paramsH.get(), sizeof(ChFsiParamsSPH));
    gpuCheckError();
    gpuMemcpyToSymbolAsync(countersD, countersH.get(), sizeof(Counters));
    gpuCheckError();
}

// =============================================================================

// Create the active list
// Writes only if active - thus active list has all active particles at the front
// The index's are the index of the original particle arrangement
// After the active particles, random values that were initialized are stored
__global__ void fillActiveListD(const uint* __restrict__ prefixSum, const int32_t* __restrict__ extendedActivityIdD, uint* __restrict__ activeListD, uint numAllMarkers) {
    uint tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= numAllMarkers)
        return;

    // Check if the value is 1 (active)
    if (extendedActivityIdD[tid] == 1) {
        uint writePos = prefixSum[tid];  // an integer in [0..(numActive-1)]
        activeListD[writePos] = tid;
    }
}

// calcHashD :
// 1. Get particle index determined by the block and thread we are in.
// 2. From x, y, z position, determine which bin it is in.
// 3. Calculate hash from bin index.
// 4. Store hash and particle index associated with it.
// Again only the active particles are stored upfront in gridMarkerHashD and gridMarkerIndexD
__global__ void calcHashD(uint* gridMarkerHashD,    // gridMarkerHash Store particle hash here
                          uint* gridMarkerIndexD,   // gridMarkerIndex Store particle index here
                          const uint* activeListD,  // active list
                          const Real4* posRad,      // positions of all particles (SPH and BCE)
                          const Real4* rhoPresMu,   // densities of all particles (SPH and BCE)
                          const uint* rigid_body_ids,
                          uint numActive,  // number of active particles
                          volatile bool* error_flag) {
    // Calculate the index of where the particle is stored in posRad.
    uint globalIndex = blockIdx.x * blockDim.x + threadIdx.x;
    if (globalIndex >= numActive)
        return;

    uint index = activeListD[globalIndex];
    Real3 p = mR3(posRad[index]);

    if (!IsFinite(p)) {
        printf("[calcHashD] index %d position is NaN\n", index);
        *error_flag = true;
        return;
    }

    if (IsFluidParticle(rhoPresMu[index].w) && OutsideFluidGuard(p)) {
        printf("[calcHashD] fluid particle %u (%f %f %f) more than 40h outside the domain\n", index, p.x, p.y, p.z);
        *error_flag = true;
        return;
    }

    // Get x,y,z bin index in grid
    int3 gridPos = calcGridPos(p);
    // Calculate a hash from the bin index
    uint hash = calcGridHash(gridPos);

    // The per-cell arrays are indexed with this hash, so it must lie inside the grid. The bin
    // reduction in calcGridHash makes that true for any input; this checks it rather than
    // trusting it, because an out-of-range hash writes outside those arrays with no other
    // symptom (no fault, no diagnostic, plausible results).
    uint numCells = (uint)(paramsD.gridSize.x * paramsD.gridSize.y * paramsD.gridSize.z);
    if (hash >= numCells) {
        printf("[calcHashD] index %u (%f %f %f) produced cell hash %u outside the grid (%u cells)\n",  //
               index, p.x, p.y, p.z, hash, numCells);
        *error_flag = true;
        return;
    }

    // Store grid hash
    // grid hash is a scalar cell ID
    const auto& worlds = countersD.worlds;
    gridMarkerHashD[globalIndex] = worlds.CellKey(worlds.WorldOf(index, rigid_body_ids), hash);
    // Store particle index associated to the hash we stored in gridMarkerHashD
    gridMarkerIndexD[globalIndex] = index;
}

__global__ void findCellStartEndD(uint* cellStartD,        // output: cell start index
                                  uint* cellEndD,          // output: cell end index
                                  uint* gridMarkerHashD,   // input: sorted grid hashes
                                  uint* gridMarkerIndexD,  // input: sorted particle indices
                                  uint numActive) {
    extern __shared__ uint sharedHash[];  // blockSize + 1 elements
    // Get the particle index the current thread is supposed to be looking at.
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    uint hash;

    if (index >= numActive)
        return;

    hash = gridMarkerHashD[index];
    if (hash == UINT_MAX)
        return;
    // Load hash data into shared memory so that we can look at neighboring
    // particle's hash value without loading two hash values per thread
    sharedHash[threadIdx.x + 1] = hash;

    // first thread in block must load neighbor particle hash
    if (index > 0 && threadIdx.x == 0)
        sharedHash[0] = gridMarkerHashD[index - 1];

    __syncthreads();
    if (index > 0 && sharedHash[threadIdx.x] == UINT_MAX)
        return;

    // If this particle has a different cell index to the previous
    // particle then it must be the first particle in the cell,
    // so store the index of this particle in the cell. As it
    // isn't the first particle, it must also be the cell end of
    // the previous particle's cell.
    if (index == 0 || hash != sharedHash[threadIdx.x]) {
        cellStartD[hash] = index;
        if (index > 0)
            cellEndD[sharedHash[threadIdx.x]] = index;
    }

    if (index == numActive - 1)
        cellEndD[hash] = index + 1;
}

__global__ void OriginalToSortedD(uint* mapOriginalToSorted, uint* gridMarkerIndex, uint numActive) {
    uint id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= numActive)
        return;

    uint index = gridMarkerIndex[id];

    mapOriginalToSorted[index] = id;
}

__global__ void reorderDataD(const uint* __restrict__ gridMarkerIndexD,
                             Real4* __restrict__ sortedPosRadD,
                             Real3* __restrict__ sortedVelMasD,
                             Real4* __restrict__ sortedRhoPreMuD,
                             Real3* __restrict__ sortedTauXxYyZzD,
                             Real3* __restrict__ sortedTauXyXzYzD,
                             Real3* __restrict__ sortedPcEvSvD,
                             int32_t* __restrict__ activityIdentifierSortedD,
                             const Real4* __restrict__ posRadD,
                             const Real3* __restrict__ velMasD,
                             const Real4* __restrict__ rhoPresMuD,
                             const Real3* __restrict__ tauXxYyZzD,
                             const Real3* __restrict__ tauXyXzYzD,
                             const Real3* __restrict__ pcEvSvD,
                             const int32_t* __restrict__ activityIdentifierOriginalD,
                             uint numActive) {
    uint tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= numActive)
        return;

    uint originalIndex = gridMarkerIndexD[tid];

    // Read from original arrays
    Real4 posRadVal = posRadD[originalIndex];
    Real3 velMasVal = velMasD[originalIndex];
    Real4 rhoPreMuVal = rhoPresMuD[originalIndex];
    int32_t activityIdentifierVal = activityIdentifierOriginalD[originalIndex];

    if (!IsFinite(mR3(posRadVal))) {
        printf("Error! reorderDataD_ActiveOnly: posRad is NAN at original index %u\n", originalIndex);
    }

    // Write to sorted arrays at index 'tid'
    sortedPosRadD[tid] = posRadVal;
    sortedVelMasD[tid] = velMasVal;
    sortedRhoPreMuD[tid] = rhoPreMuVal;
    activityIdentifierSortedD[tid] = activityIdentifierVal;

    // For CRM only
    if (paramsD.physics_problem == PhysicsProblem::CRM) {
        Real3 tauXxYyZzVal = tauXxYyZzD[originalIndex];
        Real3 tauXyXzYzVal = tauXyXzYzD[originalIndex];
        Real3 pcEvSvVal = pcEvSvD[originalIndex];

        if (!IsFinite(tauXxYyZzVal)) {
            printf("Error! reorderDataD_ActiveOnly: tauXxYyZz is NAN at original index %u\n", originalIndex);
        }

        sortedTauXxYyZzD[tid] = tauXxYyZzVal;
        sortedTauXyXzYzD[tid] = tauXyXzYzVal;
        sortedPcEvSvD[tid] = pcEvSvVal;
    }
}

// =============================================================================

__global__ void neighborSearchNum(const Real4* sortedPosRad, const uint* sorted_keys, const uint* cellStart, const uint* cellEnd, const uint numActive, uint* numNeighborsPerPart) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive) {
        return;
    }

    Real3 posRadA = mR3(sortedPosRad[index]);
    int3 gridPos = calcGridPos(posRadA);
    const uint cell_base = countersD.worlds.CellBase(sorted_keys[index]);
    // The kernel support radius, as in the force loops. A grid cell is at least this long, so the
    // 3 x 3 x 3 block of cells around the particle's cell holds all its neighbors.
    Real SuppRadii = paramsD.h_multiplier * paramsD.h;
    Real SqRadii = SuppRadii * SuppRadii;
    // The write pass always stores self first, even for a rigid marker outside the non-periodic grid.
    uint j_num = 1;

    for (int z = -1; z <= 1; z++) {
        for (int y = -1; y <= 1; y++) {
            for (int x = -1; x <= 1; x++) {
                int3 neighborPos = gridPos + mI3(x, y, z);
                // Check if we need to skip this neighbor position (out of bounds for non-periodic dimensions)
                if (neighborPos.x < paramsD.minBounds.x || neighborPos.x > paramsD.maxBounds.x || neighborPos.y < paramsD.minBounds.y || neighborPos.y > paramsD.maxBounds.y ||
                    neighborPos.z < paramsD.minBounds.z || neighborPos.z > paramsD.maxBounds.z) {
                    continue;
                }
                uint gridHash = cell_base + calcGridHash(neighborPos);
                uint startIndex = cellStart[gridHash];
                uint endIndex = cellEnd[gridHash];
                for (uint j = startIndex; j < endIndex; j++) {
                    if (j == index)
                        continue;
                    Real3 posRadB = mR3(sortedPosRad[j]);
                    Real3 dist3 = Distance(posRadA, posRadB);
                    Real dd = dist3.x * dist3.x + dist3.y * dist3.y + dist3.z * dist3.z;
                    if (dd < SqRadii) {
                        j_num++;
                    }
                }
            }
        }
    }
    numNeighborsPerPart[index] = j_num;
}

__global__ void neighborSearchID(const Real4* sortedPosRad,
                                 const uint* sorted_keys,
                                 const uint* cellStart,
                                 const uint* cellEnd,
                                 const uint numActive,
                                 const uint* numNeighborsPerPart,
                                 uint* neighborList) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive) {
        return;
    }
    Real3 posRadA = mR3(sortedPosRad[index]);
    int3 gridPos = calcGridPos(posRadA);
    const uint cell_base = countersD.worlds.CellBase(sorted_keys[index]);
    // Same radius as in neighborSearchNum, which sized the list
    Real SuppRadii = paramsD.h_multiplier * paramsD.h;
    Real SqRadii = SuppRadii * SuppRadii;
    uint j_num = 1;
    neighborList[numNeighborsPerPart[index]] = index;

    for (int z = -1; z <= 1; z++) {
        for (int y = -1; y <= 1; y++) {
            for (int x = -1; x <= 1; x++) {
                int3 neighborPos = gridPos + mI3(x, y, z);
                // Check if we need to skip this neighbor position (out of bounds for non-periodic dimensions)
                if (neighborPos.x < paramsD.minBounds.x || neighborPos.x > paramsD.maxBounds.x || neighborPos.y < paramsD.minBounds.y || neighborPos.y > paramsD.maxBounds.y ||
                    neighborPos.z < paramsD.minBounds.z || neighborPos.z > paramsD.maxBounds.z) {
                    continue;
                }
                uint gridHash = cell_base + calcGridHash(neighborPos);
                uint startIndex = cellStart[gridHash];
                uint endIndex = cellEnd[gridHash];
                for (uint j = startIndex; j < endIndex; j++) {
                    if (j != index) {
                        Real3 posRadB = mR3(sortedPosRad[j]);
                        Real3 dist3 = Distance(posRadA, posRadB);
                        Real dd = dist3.x * dist3.x + dist3.y * dist3.y + dist3.z * dist3.z;
                        if (dd < SqRadii) {
                            neighborList[numNeighborsPerPart[index] + j_num] = j;
                            j_num++;
                        }
                    }
                }
            }
        }
    }
}

// =============================================================================

SphCollisionSystem::SphCollisionSystem(FsiDataManager& data_mgr) : m_data_mgr(data_mgr), m_errflagD(nullptr), m_sphMarkersD(nullptr) {
    // Allocated once here rather than on every ArrangeData call: that runs every step, and a
    // device allocation plus free per step is pure overhead for a one-byte flag.
    gpuMallocErrorFlag(m_errflagD);
}

SphCollisionSystem::~SphCollisionSystem() {
    gpuFreeErrorFlag(m_errflagD);
}

void SphCollisionSystem::Initialize() {
    gpuMemcpyToSymbolAsync(paramsD, m_data_mgr.paramsH.get(), sizeof(ChFsiParamsSPH));
    gpuMemcpyToSymbolAsync(countersD, m_data_mgr.countersH.get(), sizeof(Counters));
}

void SphCollisionSystem::ArrangeData(std::shared_ptr<SphMarkerDataD> sphMarkersD, std::shared_ptr<SphMarkerDataD> sortedSphMarkersD) {
    gpuResetErrorFlag(m_errflagD);

    m_sphMarkersD = sphMarkersD;  //// TODO RADU: why is this cached?!?!

    // Create active list where all active particles are at the front of the array
    uint numThreads, numBlocks;
    computeGridSize((uint)m_data_mgr.countersH->numAllMarkers, 1024, numBlocks, numThreads);

    fillActiveListD<<<numBlocks, numThreads>>>(U1CAST(m_data_mgr.prefixSumExtendedActivityIdD), INT_32CAST(m_data_mgr.extendedActivityIdentifierOriginalD),
                                               U1CAST(m_data_mgr.activeListD), (uint)m_data_mgr.countersH->numAllMarkers);

    // Reset cell size
    const auto& worlds = m_data_mgr.countersH->worlds;
    const size_t numCells = size_t(worlds.count) * worlds.cells_per_world;
    m_data_mgr.markersProximity_D->cellStartD.resize(numCells);
    m_data_mgr.markersProximity_D->cellEndD.resize(numCells);

    // Calculate Hash
    computeGridSize((uint)m_data_mgr.countersH->numExtendedParticles, 1024, numBlocks, numThreads);
    calcHashD<<<numBlocks, numThreads>>>(U1CAST(m_data_mgr.markersProximity_D->gridMarkerHashD), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD),
                                         U1CAST(m_data_mgr.activeListD), mR4CAST(m_sphMarkersD->posRadD), mR4CAST(m_sphMarkersD->rhoPresMuD),
                                         thrust::raw_pointer_cast(m_data_mgr.rigid_BCEsolids_D.data()), (uint)m_data_mgr.countersH->numExtendedParticles, m_errflagD);
    gpuCheckErrorFlag(m_errflagD, "calcHashD");

    // Sort Particles based on Hash
    thrust::sort_by_key(m_data_mgr.markersProximity_D->gridMarkerHashD.begin(), m_data_mgr.markersProximity_D->gridMarkerHashD.begin() + m_data_mgr.countersH->numExtendedParticles,
                        m_data_mgr.markersProximity_D->gridMarkerIndexD.begin());

    // Find the start index and the end index of the sorted array in each cell
    thrust::fill(m_data_mgr.markersProximity_D->cellStartD.begin(), m_data_mgr.markersProximity_D->cellStartD.end(), 0);
    thrust::fill(m_data_mgr.markersProximity_D->cellEndD.begin(), m_data_mgr.markersProximity_D->cellEndD.end(), 0);

    // TODO - Check if 256 is optimal here
    computeGridSize((uint)m_data_mgr.countersH->numExtendedParticles, 256, numBlocks, numThreads);
    uint smemSize = sizeof(uint) * (numThreads + 1);
    findCellStartEndD<<<numBlocks, numThreads, smemSize>>>(U1CAST(m_data_mgr.markersProximity_D->cellStartD), U1CAST(m_data_mgr.markersProximity_D->cellEndD),
                                                           U1CAST(m_data_mgr.markersProximity_D->gridMarkerHashD), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD),
                                                           (uint)m_data_mgr.countersH->numExtendedParticles);

    // Launch a kernel to find the location of original particles in the sorted arrays
    // This is faster than using thrust::sort_by_key()
    computeGridSize((uint)m_data_mgr.countersH->numExtendedParticles, 1024, numBlocks, numThreads);
    OriginalToSortedD<<<numBlocks, numThreads>>>(U1CAST(m_data_mgr.markersProximity_D->mapOriginalToSorted), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD),
                                                 (uint)m_data_mgr.countersH->numExtendedParticles);

    // Reorder the arrays according to the sorted index of all particles
    computeGridSize((uint)m_data_mgr.countersH->numExtendedParticles, 1024, numBlocks, numThreads);
    reorderDataD<<<numBlocks, numThreads>>>(
        U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD), mR4CAST(sortedSphMarkersD->posRadD), mR3CAST(sortedSphMarkersD->velMasD), mR4CAST(sortedSphMarkersD->rhoPresMuD),
        mR3CAST(sortedSphMarkersD->tauXxYyZzD), mR3CAST(sortedSphMarkersD->tauXyXzYzD), mR3CAST(sortedSphMarkersD->pcEvSvD), INT_32CAST(m_data_mgr.activityIdentifierSortedD),
        mR4CAST(m_sphMarkersD->posRadD), mR3CAST(m_sphMarkersD->velMasD), mR4CAST(m_sphMarkersD->rhoPresMuD), mR3CAST(m_sphMarkersD->tauXxYyZzD),
        mR3CAST(m_sphMarkersD->tauXyXzYzD), mR3CAST(m_sphMarkersD->pcEvSvD), INT_32CAST(m_data_mgr.activityIdentifierOriginalD), (uint)m_data_mgr.countersH->numExtendedParticles);
    gpuCheckError();
}

// A large batch can run out of 32-bit neighbor offsets before running out of memory.
// Saturate the prefix sum so we can reject it before the list-writing pass.
struct AddNeighborCounts {
    __host__ __device__ uint operator()(uint a, uint b) const { return b > UINT_MAX - a ? UINT_MAX : a + b; }
};

void SphCollisionSystem::NeighborSearch(std::shared_ptr<SphMarkerDataD> sortedSphMarkersD) {
    uint numActive = (uint)m_data_mgr.countersH->numExtendedParticles;
    uint numBlocksShort, numThreadsShort;
    computeGridSize(numActive, 1024, numBlocksShort, numThreadsShort);

    // Only the compacted prefix participates in the scan. The first pass overwrites every count.
    auto counts = m_data_mgr.numNeighborsPerPart.begin();
    thrust::fill(counts + numActive, counts + numActive + 1, 0);

    // start neighbor search
    // first pass
    neighborSearchNum<<<numBlocksShort, numThreadsShort>>>(mR4CAST(sortedSphMarkersD->posRadD), U1CAST(m_data_mgr.markersProximity_D->gridMarkerHashD),
                                                           U1CAST(m_data_mgr.markersProximity_D->cellStartD), U1CAST(m_data_mgr.markersProximity_D->cellEndD), numActive,
                                                           U1CAST(m_data_mgr.numNeighborsPerPart));

    // In-place exclusive scan for num of neighbors
    if (m_data_mgr.countersH->worlds.count > 1)
        thrust::exclusive_scan(counts, counts + numActive + 1, counts, 0u, AddNeighborCounts());
    else
        thrust::exclusive_scan(counts, counts + numActive + 1, counts);
    const uint total = m_data_mgr.numNeighborsPerPart[numActive];
    // Some force kernels use signed loop indices.
    if (total > INT_MAX)
        throw std::overflow_error("SPH neighbor list exceeds the offset range. Reduce the batch size.");
    if (total > 0) {
        m_data_mgr.neighborList.resize(total);
        // The second pass overwrites every list entry, including self.
        neighborSearchID<<<numBlocksShort, numThreadsShort>>>(mR4CAST(sortedSphMarkersD->posRadD), U1CAST(m_data_mgr.markersProximity_D->gridMarkerHashD),
                                                              U1CAST(m_data_mgr.markersProximity_D->cellStartD), U1CAST(m_data_mgr.markersProximity_D->cellEndD), numActive,
                                                              U1CAST(m_data_mgr.numNeighborsPerPart), U1CAST(m_data_mgr.neighborList));
    }
}

}  // namespace sph
}  // end namespace fsi
}  // end namespace chrono
