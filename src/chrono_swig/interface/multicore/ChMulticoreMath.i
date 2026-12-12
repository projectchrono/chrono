%{
#include "chrono/multicore_math/real.h"
#include "chrono/multicore_math/real3.h"
#include "chrono/multicore_math/types.h"

using namespace chrono;
%}

// Chrono::Multicore uses the multicore math types of Chrono_core in its settings and results.
// Their headers are not parsed: real3 and vec3 keep their components in a union with SIMD types.
// Only the constructors and the components are declared here, plus conversions to the Chrono vectors.

typedef unsigned int uint;

namespace chrono {

// ChConfig.h always defines USE_COLLISION_DOUBLE
typedef double real;

/// Chrono::Multicore triplet (3-dimensional vector).
class real3 {
  public:
    real3();
    explicit real3(real a);
    real3(real a, real b, real c);

    real x;
    real y;
    real z;
};

/// Chrono::Multicore integer triplet.
class vec3 {
  public:
    vec3();
    vec3(int a);
    vec3(int a, int b, int c);

    int x;
    int y;
    int z;
};

}  // end namespace chrono

%extend chrono::real3 {
    real3(const chrono::ChVector3d& v) { return new chrono::real3(v.x(), v.y(), v.z()); }
    chrono::ChVector3d ToChVector() const { return chrono::ChVector3d($self->x, $self->y, $self->z); }
}

%extend chrono::vec3 {
    vec3(const chrono::ChVector3i& v) { return new chrono::vec3(v.x(), v.y(), v.z()); }
    chrono::ChVector3i ToChVector() const { return chrono::ChVector3i($self->x, $self->y, $self->z); }
}

%template(vector_real3) std::vector<chrono::real3>;
