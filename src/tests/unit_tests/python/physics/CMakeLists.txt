SET(TESTS
    pyutest_CH_compute_contact
    pyutest_CH_python_callbacks
    pyutest_CH_system_state
)

set(LIBS Chrono_core)
if(CH_ENABLE_MODULE_PARDISO_MKL)
    list(APPEND LIBS Chrono_pardisomkl)
endif()

MESSAGE(STATUS "Add PyChrono unit test programs for PHYSICS module")
build_pyutests(YES "${TESTS}" "${LIBS}")
