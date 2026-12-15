cmake_minimum_required(VERSION 3.16)
project(marshal_ros_bench VERSION 0.1.0 LANGUAGES C)

option(MARSHAL_ROS_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
	set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
if(MARSHAL_ROS_SANITIZE)
	add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
	add_link_options(-fsanitize=address,undefined)
endif()

find_package(marshal REQUIRED)
find_package(marshal_msg_schemas REQUIRED)
# zenoh-c with shared memory and the unstable API (for example, the "standalone" release archive):
#   -DCMAKE_PREFIX_PATH=/path/to/zenoh-c   (contains lib/cmake/zenohc)
find_package(zenohc QUIET)

include(GNUInstallDirs)
set(BENCH_DEST ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}) # location that ros2 run uses

function(bench_program name)
	add_executable(${name} src/${name}.c)
	target_link_libraries(${name} PRIVATE marshal::marshal marshal_msg_schemas::marshal_msg_schemas ${ARGN})
	install(TARGETS ${name} DESTINATION ${BENCH_DEST})
endfunction()

bench_program(step1_roundtrip)   # one process: C struct -> Marshal -> static handle -> C struct
bench_program(step2_shm)         # two processes with POSIX shared memory
bench_program(pubprof)           # time of each publish step
bench_program(split_inbuf)       # time of the in-buffer create, transform and finish steps
if(zenohc_FOUND)
	bench_program(zbench zenohc::lib) # CDR and Marshal through Zenoh SHM
	# find libzenohc.so after the install step, if zenoh-c is not in the workspace
	set_target_properties(zbench PROPERTIES INSTALL_RPATH_USE_LINK_PATH ON)
	install(PROGRAMS scripts/run_zbench.sh scripts/run_zbench_multi.sh DESTINATION ${BENCH_DEST})
else()
	message(STATUS "zenoh-c not found: zbench is not built (set CMAKE_PREFIX_PATH to a zenoh-c install)")
endif()
install(PROGRAMS scripts/summarize_zbench.py DESTINATION ${BENCH_DEST})
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
	add_test(NAME roundtrip COMMAND step1_roundtrip)
	add_test(NAME shm_two_process COMMAND step2_shm 64 48 1000 3)
	set_tests_properties(roundtrip shm_two_process PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
endif()
