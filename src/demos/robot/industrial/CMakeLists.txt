# Test programs for Industrial simulation
# ------------------------------------------------------------------------------

set(DEMOS "")

if(CH_ENABLE_MODULE_IRRLICHT)
  list(APPEND DEMOS demo_ROBOT_Industrial)
  set(demo_ROBOT_Industrial_LIBS Chrono_irrlicht)
endif()

if(CH_ENABLE_MODULE_VSG)
  list(APPEND DEMOS demo_ROBOT_Industrial_SCARA)
  set(demo_ROBOT_Industrial_SCARA_LIBS Chrono_vsg)
endif()

# ------------------------------------------------------------------------------
# Add all executables
# ------------------------------------------------------------------------------

foreach(PROGRAM ${DEMOS})
    add_executable(${PROGRAM} "${PROGRAM}.cpp")
    source_group(""  FILES "${PROGRAM}.cpp")

    if(APPLE)
      set_target_properties(${PROGRAM} PROPERTIES MACOSX_BUNDLE_INFO_PLIST ${MACOSX_BUNDLE_INFO_PLIST})
    endif()
    set_property(TARGET ${PROGRAM} PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:${PROGRAM}>")
    
    if(MSVC)
      set_target_properties(${PROGRAM} PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
    endif()

    target_link_libraries(${PROGRAM}
                          Chrono_core
                          ${${PROGRAM}_LIBS}
                          ChronoModels_robot)

    install(TARGETS ${PROGRAM} CONFIGURATIONS Release DESTINATION ${CH_INSTALL_DEMO})
endforeach()