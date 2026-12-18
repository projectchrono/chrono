set(TESTS
    pyutest_MCORE_system
)

set(LIBS Chrono_core Chrono_multicore)

message(STATUS "Add PyChrono unit test programs for MULTICORE module")
build_pyutests(YES "${TESTS}" "${LIBS}")
