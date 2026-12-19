%{

/* Includes the header in the wrapper code */
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"

using namespace chrono;

%}



// The C++ function takes a unique pointer, which has no counterpart in the wrappers. Replace it with one that copies the
// contact force law provided by the library.
%ignore chrono::ChSystemSMC::SetContactForceTorqueAlgorithm(std::unique_ptr<ChContactForceTorqueSMC>&&);

/* Parse the header file to generate wrappers */
%include "../../../chrono/physics/ChSystemSMC.h"    
%include "../../../chrono/physics/ChContactForcePhysicalSMC.h"

%extend chrono::ChSystemSMC {
    void SetContactForceTorqueAlgorithm(const chrono::ChContactForcePhysicalSMC& algorithm) {
        $self->SetContactForceTorqueAlgorithm(std::make_unique<chrono::ChContactForcePhysicalSMC>(algorithm));
    }
}


