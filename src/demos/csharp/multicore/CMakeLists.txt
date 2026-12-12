if(NOT CH_ENABLE_MODULE_MULTICORE)
  return()
endif()

if(NOT (CH_ENABLE_MODULE_IRRLICHT OR CH_ENABLE_MODULE_VSG))
  message(STATUS "Warning: the Multicore C# projects require Chrono::Irrlicht or Chrono::VSG")
  return()
endif()

set(DEMOS
    demo_CS_MCORE_ballsNSC
)

# ----------------------------------------------------------------------

set(MODULE_LIST)
list(APPEND MODULE_LIST "core")
list(APPEND MODULE_LIST "multicore")
if(CH_ENABLE_MODULE_IRRLICHT)
  list(APPEND MODULE_LIST "irrlicht")
endif()
if(CH_ENABLE_MODULE_VSG)
  list(APPEND MODULE_LIST "vsg")
endif()

set(CHRONO_CSHARP_SOURCES)
set(_chrono_csharp_source_desc "")
# Wrapper DLL saves embedding .cs files into every exe
if(CHRONO_CSHARP_USING_WRAPPER)
  set(_chrono_csharp_source_desc "using chrono_csharp_wrapper.dll")
else()
  CollectCSharpFiles(CHRONO_CSHARP_SOURCES "${MODULE_LIST}")
  list(LENGTH CHRONO_CSHARP_SOURCES NUM_CSHARP_FILES)
  set(_chrono_csharp_source_desc "embedding ${NUM_CSHARP_FILES} SWIG sources")
endif()

message(STATUS "  C# multicore demos;  ${_chrono_csharp_source_desc}")

# ----------------------------------------------------------------------

foreach(PROGRAM ${DEMOS})
  add_executable(${PROGRAM} "${PROGRAM}.cs" ${CHRONO_CSHARP_SOURCES})
  chrono_configure_csharp_demo(${PROGRAM})

  # Add preprocessor defines based on available visual modules
  if(CH_ENABLE_MODULE_IRRLICHT)
    set_property(TARGET ${PROGRAM} PROPERTY VS_DOTNET_REFERENCES_COPY_LOCAL TRUE)
    target_compile_options(${PROGRAM} PRIVATE "/define:CHRONO_IRRLICHT")
  endif()
  if(CH_ENABLE_MODULE_VSG)
    target_compile_options(${PROGRAM} PRIVATE "/define:CHRONO_VSG")
  endif()
endforeach()
