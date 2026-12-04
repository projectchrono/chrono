#===============================================================================
# CMake configuration file for the Chrono irrlicht module
# 
# Cannot be used stand-alone (it's loaded by CMake config. file in parent dir.)
#===============================================================================

option(CH_ENABLE_MODULE_IRRLICHT "Enable the Chrono Irrlicht module" OFF)

# Return now if this module is not enabled
if(NOT CH_ENABLE_MODULE_IRRLICHT)
  return()
endif()

message(STATUS "\n==== Chrono Irrlicht module ====\n")

#-------------------------------------------------------------------------------
# List all the files in the Chrono_irrlicht lib

set(IRR_SOURCE_FILES
  ChIrrCamera.cpp
  ChIrrMeshTools.cpp
  ChIrrTools.cpp
  ChIrrSkyBoxSceneNode.cpp
  ChIrrGUI.cpp
  ChVisualSystemIrrlicht.cpp
  ChIrrNodeModel.cpp
  ChIrrNodeShape.cpp
)

set(IRR_HEADER_FILES
  ChApiIrr.h
  ChIrrTools.h
  ChIrrCamera.h
  ChIrrMeshTools.h
  ChIrrEffects.h
  ChIrrSkyBoxSceneNode.h
  ChIrrGUI.h
  ChVisualSystemIrrlicht.h
  ChModalVisualSystemIrrlicht.h
  ChIrrNodeModel.h
  ChIrrNodeShape.h
)

# Objective-C++ helper needed to reach Irrlicht's Cocoa view (see ChIrrMacOS.h).
if(APPLE)
  list(APPEND IRR_SOURCE_FILES ChIrrMacOS.mm)
  list(APPEND IRR_HEADER_FILES ChIrrMacOS.h)
  set_source_files_properties(ChIrrMacOS.mm PROPERTIES LANGUAGE CXX COMPILE_FLAGS "-x objective-c++ -fobjc-arc")
endif()

source_group("" FILES ${IRR_SOURCE_FILES} ${IRR_HEADER_FILES})

#-------------------------------------------------------------------------------
# Find the Irrlicht library

find_package(Irrlicht MODULE REQUIRED)

if(NOT Irrlicht_FOUND)
  message("WARNING: Irrlicht not found; disabling Chrono::Irrlicht")
  return()
endif()

set(CH_IRRLICHT_INCLUDE_DIR "${IRRLICHT_INCLUDE_DIR}" PARENT_SCOPE)
set(CH_IRRLICHT_LIBRARY "${IRRLICHT_LIBRARY}" PARENT_SCOPE)
set(CH_IRRLICHT_DLL "${IRRLICHT_DLL}" PARENT_SCOPE)

#-------------------------------------------------------------------------------
# Create the Chrono_irrlicht library

add_library(Chrono_irrlicht ${IRR_SOURCE_FILES} ${IRR_HEADER_FILES})
add_library(Chrono::irrlicht ALIAS Chrono_irrlicht)

set_target_properties(Chrono_irrlicht PROPERTIES DEBUG_POSTFIX ${CH_DEBUG_POSTFIX})

if(CH_WHOLE_PROG_OPT)
  set_target_properties(Chrono_irrlicht PROPERTIES COMPILE_FLAGS "/GL")
  set_target_properties(Chrono_irrlicht PROPERTIES LINK_FLAGS "/LTCG")
endif()

if (CH_STATIC)
  set_target_properties(Chrono_irrlicht PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

if(MSVC)
  set_target_properties(Chrono_irrlicht PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
endif()

if(MSVC)
  set_target_properties(Chrono_irrlicht PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
endif()

target_compile_definitions(Chrono_irrlicht PRIVATE $<$<COMPILE_LANGUAGE:CXX>:CH_API_COMPILE_IRRLICHT>)
target_compile_definitions(Chrono_irrlicht PRIVATE $<$<COMPILE_LANGUAGE:CXX>:IGNORE_DEPRECATED_WARNING>)

target_link_libraries(Chrono_irrlicht PRIVATE Chrono_core)
target_link_libraries(Chrono_irrlicht PUBLIC Irrlicht::Irrlicht)

if(${CMAKE_SYSTEM_NAME} MATCHES "Darwin")
  # Cocoa and OpenGL are needed by ChIrrMacOS.mm.
  find_library(COCOA_LIBRARY Cocoa REQUIRED)
  find_library(OPENGL_FRAMEWORK OpenGL REQUIRED)
  target_link_libraries(Chrono_irrlicht PRIVATE ${MAC_LIBS} ${COCOA_LIBRARY} ${OPENGL_FRAMEWORK})
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
elseif(MSVC)
  target_compile_options(Chrono_irrlicht PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/wd4996>)  # deprecated function or class member
else()
  target_compile_options(Chrono_irrlicht PUBLIC $<$<COMPILE_LANGUAGE:CXX>:-Wno-stringop-overflow>)
endif()

install(TARGETS Chrono_irrlicht
  EXPORT ChronoTargets
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  INCLUDES DESTINATION include/chrono_irrlicht
)

#-------------------------------------------------------------------------------
# Install files
#-------------------------------------------------------------------------------

# Old way
install(FILES ${IRR_HEADER_FILES}
        DESTINATION include/chrono_irrlicht)

# Install files for ChronoConfig (in both build and install trees)
file(COPY "${CMAKE_SOURCE_DIR}/cmake/FindIrrlicht.cmake" DESTINATION ${CMAKE_BINARY_DIR}/cmake/)
install(FILES "${CMAKE_SOURCE_DIR}/cmake/FindIrrlicht.cmake" DESTINATION ${CH_CONFIG_INSTALL_PATH})