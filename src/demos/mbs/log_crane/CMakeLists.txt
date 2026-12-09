#=============================================================================
# CMake configuration file for the MBS log crane demos.
#=============================================================================

set(DEMOS demo_MBS_electromechanical_log_crane)

set(MODEL_FILES
    model/PatuCrane.cpp
    model/PatuCrane.h
)

#--------------------------------------------------------------

set(LIBS Chrono_core)

if(CH_ENABLE_MODULE_IRRLICHT)
    list(APPEND LIBS Chrono_irrlicht)
endif()

if(CH_ENABLE_MODULE_VSG)
    list(APPEND LIBS Chrono_vsg)
endif()

if(CH_ENABLE_MODULE_POSTPROCESS)
    list(APPEND LIBS Chrono_postprocess)
endif()

#--------------------------------------------------------------

foreach(PROGRAM ${DEMOS})
    add_executable(${PROGRAM} ${PROGRAM}.cpp ${MODEL_FILES})
    source_group("" FILES ${PROGRAM}.cpp)
    source_group("model" FILES ${MODEL_FILES})

    target_include_directories(${PROGRAM} PRIVATE ${CMAKE_CURRENT_LIST_DIR})

    set_target_properties(${PROGRAM} PROPERTIES FOLDER demos)
    if(APPLE)
        set_target_properties(${PROGRAM} PROPERTIES MACOSX_BUNDLE_INFO_PLIST ${MACOSX_BUNDLE_INFO_PLIST})
    endif()
    if(MSVC)
        set_target_properties(${PROGRAM} PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
    endif()
    set_property(TARGET ${PROGRAM} PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:${PROGRAM}>")

    target_link_libraries(${PROGRAM} ${LIBS})

    install(TARGETS ${PROGRAM} CONFIGURATIONS Release DESTINATION ${CH_INSTALL_DEMO})
endforeach()
