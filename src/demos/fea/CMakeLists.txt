#--------------------------------------------------------------
# List all FEA demos that do have no other dependencies
set(FEA_DEMOS
    demo_FEA_basic
    demo_FEA_dynamics
    demo_FEA_loads_statics
    demo_FEA_ffrf_ladder
    demo_FEA_ffrf_boom
    demo_FEA_ffrf_substructuring
)

# Add demos that require IRRLICHT run-time visualization
if(CH_ENABLE_MODULE_IRRLICHT)
    set(FEA_DEMOS ${FEA_DEMOS}
        demo_FEA_truss
    )
    if(CH_ENABLE_MODULE_PARDISO_MKL)
       set(FEA_DEMOS ${FEA_DEMOS}
           demo_FEA_beams_static
           demo_FEA_beams_extrude
           demo_FEA_beamsIGA
           demo_FEA_cosimulate_load
       )
    endif()
    if(CH_ENABLE_MODULE_PARDISO_MKL AND CH_ENABLE_MODULE_FEA_MULTIPHYSICS)
       set(FEA_DEMOS ${FEA_DEMOS}
           demo_FEA_multiphysics
           demo_FEA_multiphysics_custom
           demo_FEA_multiphysics_contacts
           demo_FEA_multiphysics_viscous
       )
    endif()
endif()

# Add demos that require VSG run-time visualization
if(CH_ENABLE_MODULE_VSG)
    set(FEA_DEMOS ${FEA_DEMOS}
        demo_FEA_ffrf_visualization
    )
    if(CH_ENABLE_MODULE_PARDISO_MKL)
    set(FEA_DEMOS ${FEA_DEMOS}
        demo_FEA_checkpoint
    )
    endif()
endif()

# Add demos that require run-time visualization (IRRLICHT or VSG)
if(CH_ENABLE_MODULE_IRRLICHT OR CH_ENABLE_MODULE_VSG)
    set(FEA_DEMOS ${FEA_DEMOS}
        demo_FEA_thermal
        demo_FEA_electrostatics
        demo_FEA_contacts_SMC
        demo_FEA_explicit_projected
        demo_FEA_cables
        demo_FEA_cables_curved
        demo_FEA_shellsANCF_3423_3443
        demo_FEA_shellsANCF_3833
        demo_FEA_hexaANCF_3813
        demo_FEA_loads_dynamics
        demo_FEA_modal_analysis
    )
    if(CH_ENABLE_MODULE_MUMPS)
       set(FEA_DEMOS ${FEA_DEMOS}
           demo_FEA_cablesMUMPS
       )
    endif()
    if(CH_ENABLE_MODULE_PARDISO_MKL)
       set(FEA_DEMOS ${FEA_DEMOS}
           demo_FEA_beamsEuler
           demo_FEA_beams_constr
           demo_FEA_cablesMKL
           demo_FEA_abaqus_wheel
           demo_FEA_shellsReissner
           demo_FEA_shellsBST
           demo_FEA_contacts_NSC
           demo_FEA_contactsANCF_SMC
           demo_FEA_hexaANCF_3813_9
           demo_FEA_beamsANCF
       )
    endif()
    if(CH_ENABLE_MODULE_PARDISO_MKL AND CH_ENABLE_MODULE_POSTPROCESS)
       set(FEA_DEMOS ${FEA_DEMOS}
           demo_FEA_beams_rotor
       )
    endif()

endif()

set(UTILS "FEAvisualization.h")

#--------------------------------------------------------------

# Set include paths, compiler & linker flags, and libraries

include_directories(${CMAKE_CURRENT_SOURCE_DIR})
list(APPEND LIBS Chrono_core)

if(CH_ENABLE_MODULE_IRRLICHT)
  list(APPEND LIBS "Chrono_irrlicht")
endif()

if(CH_ENABLE_MODULE_VSG)
  list(APPEND LIBS "Chrono_vsg")
endif()

if(CH_ENABLE_MODULE_PARDISO_MKL)
  list(APPEND LIBS "Chrono_pardisomkl")
endif()

if(CH_ENABLE_MODULE_MUMPS)
  list(APPEND LIBS "Chrono_mumps")
endif()

if(CH_ENABLE_MODULE_POSTPROCESS)
  list(APPEND LIBS "Chrono_postprocess")
endif()

#--------------------------------------------------------------

message(STATUS "Add demo programs for FEA module")

foreach(PROGRAM ${FEA_DEMOS})
    add_executable(${PROGRAM} ${PROGRAM}.cpp ${UTILS})
    source_group(""  FILES ${PROGRAM}.cpp ${UTILS})

    set_target_properties(${PROGRAM} PROPERTIES FOLDER demos)
    if(APPLE)
      set_target_properties(${PROGRAM} PROPERTIES MACOSX_BUNDLE_INFO_PLIST ${MACOSX_BUNDLE_INFO_PLIST})
    endif()
    set_property(TARGET ${PROGRAM} PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:${PROGRAM}>")
    target_link_libraries(${PROGRAM} ${LIBS})
    if(MSVC)
      set_target_properties(${PROGRAM} PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
    endif()
    
    install(TARGETS ${PROGRAM} CONFIGURATIONS Release DESTINATION ${CH_INSTALL_DEMO})
endforeach(PROGRAM)

