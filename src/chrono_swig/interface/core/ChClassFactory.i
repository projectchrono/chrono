%{

/* Includes the header in the wrapper code */
#include "chrono/core/ChClassFactory.h"

using namespace chrono;

%}

// Trick to disable a macro that stops SWIG
#define CH_CREATE_MEMBER_DETECTOR(ArchiveInConstructor)
#define CH_CREATE_MEMBER_DETECTOR(ArchiveOutConstructor)
#define CH_CREATE_MEMBER_DETECTOR(ArchiveOut)
#define CH_CREATE_MEMBER_DETECTOR(ArchiveIn)
#define CH_CREATE_MEMBER_DETECTOR(ArchiveContainerName)


%ignore CH_UPCASTING;
%ignore CH_UPCASTING_SANITIZED;
%ignore CH_FACTORY_REGISTER;
%ignore chrono::ChClassRegistrationBase;
%ignore chrono::ChCastingMap;
%ignore chrono::getVoidPointer;

/* Parse the header file to generate wrappers */
%include "../../../chrono/core/ChClassFactory.h"

// Disable macros that are not needed in the wrapper code
#undef CH_FACTORY_REGISTER
#undef CH_UPCASTING
#undef CH_UPCASTING_SANITIZED
#undef CH_CLASS_VERSION
#define CH_FACTORY_REGISTER(classname)
#define CH_UPCASTING(FROM, TO)
#define CH_UPCASTING_SANITIZED(FROM, TO, UNIQUETAG)
#define CH_CLASS_VERSION(classname, version)