%{
#include "chrono_vsg/utils/ChInstancedShapesVSG.h"

using namespace chrono;
using namespace chrono::vsg3d;
%}

// Of ChInstancedShapesVSG, which VSG plugins use to draw bodies as GPU instances, wrap only the shape source and the
// callbacks for the body colors and visibility. The class itself works on VSG types, which are not wrapped.
// Keep the enumerators in the order of ChInstancedShapesVSG.h: C# takes their values from here.

%shared_ptr(chrono::vsg3d::ChInstancedShapesVSG::ColorCallback)
%shared_ptr(chrono::vsg3d::ChInstancedShapesVSG::VisibilityCallback)

%feature("director") chrono::vsg3d::ChInstancedShapesVSG::ColorCallback;
%feature("director") chrono::vsg3d::ChInstancedShapesVSG::VisibilityCallback;

%rename(ChInstancedShapesVSG_ColorCallback) chrono::vsg3d::ChInstancedShapesVSG::ColorCallback;
%rename(ChInstancedShapesVSG_VisibilityCallback) chrono::vsg3d::ChInstancedShapesVSG::VisibilityCallback;

namespace chrono {
namespace vsg3d {

%nodefaultctor ChInstancedShapesVSG;
%nodefaultdtor ChInstancedShapesVSG;
class ChInstancedShapesVSG {
  public:
    /// Source of the shapes drawn for each body.
    enum class ShapeSource { COLLISION, VISUAL };

    /// Callback interface for per-body colors.
    class ColorCallback {
      public:
        virtual ~ColorCallback();

        /// Return the color of the specified body.
        virtual ChColor GetColor(const ChBody& body) const = 0;
    };

    /// Callback interface for per-body visibility.
    class VisibilityCallback {
      public:
        virtual ~VisibilityCallback();

        /// Return true if the specified body is visible.
        virtual bool IsVisible(const ChBody& body) const = 0;
    };
};

}  // end namespace vsg3d
}  // end namespace chrono
