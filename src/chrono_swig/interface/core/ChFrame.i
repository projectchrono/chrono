%{
#include "chrono/core/ChFrame.h"
%}
 
%import "ChMatrix33.i" 

/* Parse the header file to generate wrappers */
%include "../../../chrono/core/ChFrame.h"    

%shared_ptr(chrono::ChFrame<double>)

#ifdef SWIGPYTHON
// A pose recovered in Python may be a temporary. Keep its storage alive
// when the caller saves its position or orientation.
%pythonappend chrono::ChFrame<double>::GetPos %{ val._ch_parent = self %}
%pythonappend chrono::ChFrame<double>::GetRot %{ val._ch_parent = self %}
#endif
%template(ChFramed) chrono::ChFrame<double>; 
// %template(ChFramef) chrono::ChFrame<float>; 

//%rename(__rshift__) chrono::ChFrame<double>::operator>>;

%extend chrono::ChVector3<double>{
		public:
					// Workaround because mixed 'out of class' operators  
                    // not supported in Swig
			chrono::ChVector3<double> operator>> (chrono::ChFrame<double>& mframe) const
			{
					return mframe.TransformPointLocalToParent(*$self);
			}
			
		};
