set(TESTS
)

if(CH_ENABLE_MODULE_FEA)
    set(TESTS ${TESTS}
        utest_MOD_archive
        utest_MOD_curved_beam
        utest_MOD_cache_reduced
        utest_MOD_node_accumulators
        utest_MOD_reduction
        utest_MOD_rigid_motion
        utest_MOD_section_forces
        utest_MOD_slewing_beam
    )
endif()

set(LIBS Chrono_core Chrono_modal)

if(CH_ENABLE_MODULE_PARDISO_MKL)
    list(APPEND LIBS Chrono_pardisomkl)
endif()

message(STATUS "Add unit test programs for MODAL module")
build_utests(YES "${TESTS}" "modal" "${LIBS}")
