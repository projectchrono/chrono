%{
#include "chrono_vsg/plugins/ChForceNetworkVSG.h"

using namespace chrono::vsg3d;
%}

// Of ChForceNetworkVSG, which VSG plugins use to draw contact force networks, wrap only the rendering mode.
// The class itself works on VSG types, which are not wrapped.
// Keep the enumerators in the order of ChForceNetworkVSG.h: C# takes their values from here.

namespace chrono {
namespace vsg3d {

%nodefaultctor ChForceNetworkVSG;
%nodefaultdtor ChForceNetworkVSG;
class ChForceNetworkVSG {
  public:
    /// Rendering mode for network segments.
    enum class Mode { LINES, CYLINDERS };
};

}  // end namespace vsg3d
}  // end namespace chrono
