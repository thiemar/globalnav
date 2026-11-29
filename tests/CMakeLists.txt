target_compile_options(globalnav_core PRIVATE ${MUCORE_HOST_SANITIZERS})
target_compile_options(globalnav_dronecan PRIVATE ${MUCORE_HOST_SANITIZERS})

function(globalnav_test name)
    mucore_add_host_test(${name} ${ARGN})
    target_include_directories(${name} PRIVATE "${GLOBALNAV_ROOT}/src" "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(${name} PRIVATE globalnav_core)
endfunction()

globalnav_test(test_core test_core.cpp)
globalnav_test(test_gnss_time test_gnss_time.cpp)
globalnav_test(test_ublox test_ublox.cpp)
globalnav_test(test_node test_node.cpp)
