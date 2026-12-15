cmake_minimum_required(VERSION 3.16)
project(marshal_msg_schemas VERSION 0.1.0 LANGUAGES C)
# Headers only: C structs that are compatible with rosidl, and Marshal schema text for the test messages.
add_library(marshal_msg_schemas INTERFACE)
add_library(marshal_msg_schemas::marshal_msg_schemas ALIAS marshal_msg_schemas)
target_include_directories(marshal_msg_schemas INTERFACE
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>)
include(GNUInstallDirs)
install(TARGETS marshal_msg_schemas EXPORT marshal_msg_schemasTargets)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT marshal_msg_schemasTargets NAMESPACE marshal_msg_schemas:: FILE marshal_msg_schemasConfig.cmake
	DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/marshal_msg_schemas)
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/marshal_msg_schemas)
