set(TESTS
    utest_CH_slider_pend
    utest_CH_double_pend
    utest_CH_shafts
    utest_CH_compute_contact
    utest_CH_assembly
    utest_CH_assembly_contact
    utest_CH_composite_inertia
    utest_CH_prismatic_spring
    utest_CH_remove_items
    utest_CH_body_auxref
    utest_CH_added_mass_update
    utest_CH_applied_loads
    utest_CH_item_lifecycle
    utest_CH_checkpoint
    utest_CH_spring_jacobians
    utest_CH_link_lock_brake
    utest_CH_link_motors
)

if(CH_ENABLE_MODULE_PARDISO_MKL)
  set(TESTS ${TESTS}
    utest_CH_gears
  )
endif()

set(LIBS Chrono_core)
if(CH_ENABLE_MODULE_PARDISO_MKL)
    list(APPEND LIBS Chrono_pardisomkl)
endif()


message(STATUS "Add unit test programs for PHYSICS module")
build_utests(YES "${TESTS}" "physics" "${LIBS}")
