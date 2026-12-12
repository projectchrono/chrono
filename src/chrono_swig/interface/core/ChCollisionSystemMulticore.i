%{
#include "chrono/collision/multicore/ChCollisionSystemMulticore.h"

using namespace chrono;
%}

// Of the broadphase and narrowphase classes, wrap only the enums that select their algorithms.
// The classes themselves work on the multicore math types (real3, vec2, ...), which are not wrapped.
// Keep the enumerators in the order of ChBroadphase.h and ChNarrowphase.h: C# takes their values from here.
namespace chrono {

%nodefaultctor ChBroadphase;
class ChBroadphase {
  public:
    enum class GridType { FIXED_RESOLUTION, FIXED_BIN_SIZE, FIXED_DENSITY };
};

%nodefaultctor ChNarrowphase;
class ChNarrowphase {
  public:
    enum class Algorithm { MPR, PRIMS, HYBRID };
};

}  // end namespace chrono

// Returns pairs of shape IDs in the multicore math type vec2
%ignore chrono::ChCollisionSystemMulticore::GetOverlappingPairs;

// Parse the header file to generate wrappers
%include "../../../chrono/collision/multicore/ChCollisionSystemMulticore.h"
