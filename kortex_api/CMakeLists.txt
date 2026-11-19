cmake_minimum_required(VERSION 3.8)
project(kortex_api)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

# Prebuilt Kortex C++ API 2.8.0. libKortexApiCpp.a already contains protobuf 3.5.1.
# Do not link the system protobuf, or the two copies will disagree.
set(KORTEX_API_ARCHIVE "${CMAKE_CURRENT_SOURCE_DIR}/lib/release/libKortexApiCpp.a")
if(NOT EXISTS "${KORTEX_API_ARCHIVE}")
  message(FATAL_ERROR "Kortex static library not found: ${KORTEX_API_ARCHIVE}")
endif()

add_library(kortex_api INTERFACE)
target_include_directories(kortex_api SYSTEM INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/client>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/client_stubs>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/common>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/messages>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/client>
  $<INSTALL_INTERFACE:include/client_stubs>
  $<INSTALL_INTERFACE:include/common>
  $<INSTALL_INTERFACE:include/messages>
)
target_compile_definitions(kortex_api INTERFACE _OS_UNIX)
target_link_libraries(kortex_api INTERFACE
  $<BUILD_INTERFACE:${KORTEX_API_ARCHIVE}>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_PREFIX}/lib/libKortexApiCpp.a>
  Threads::Threads
)

install(FILES "${KORTEX_API_ARCHIVE}" DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS kortex_api EXPORT export_kortex_api)

ament_export_targets(export_kortex_api HAS_LIBRARY_TARGET)
ament_export_dependencies(Threads)

ament_package()
