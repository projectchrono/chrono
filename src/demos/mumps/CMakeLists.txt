set(MUMPS_DEMOS
    demo_MUMPS_MumpsEngine
)

 
# MESSAGE(STATUS "Demo programs for Mumps module...")

# ---------------------------------------------------------------------

foreach(PROGRAM ${MUMPS_DEMOS})
    # MESSAGE(STATUS "...add ${PROGRAM}")
    source_group("" FILES ${PROGRAM}.cpp)

    add_executable(${PROGRAM} ${PROGRAM}.cpp)
    set_target_properties(${PROGRAM} PROPERTIES 
                          FOLDER demos)
    set_property(TARGET ${PROGRAM} PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:${PROGRAM}>")
    target_link_libraries(${PROGRAM} Chrono_core Chrono_mumps)

    if(MSVC)
        set_target_properties(${PROGRAM} PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
    endif()

    install(TARGETS ${PROGRAM} CONFIGURATIONS Release DESTINATION ${CH_INSTALL_DEMO})
endforeach()
