cmake_minimum_required(VERSION 3.20)
project(csros2_native C)

# Native libraries for CSharpROS2. The C bridges under bridges/ are taken from
# swift-ros2 (Apache-2.0) unchanged; the source lists and defines mirror
# swift-ros2's Package.swift so both ports run the same native code.

option(CSROS2_BUILD_ZENOH "Build csros2_zenoh (zenoh-pico + zenoh bridge)" ON)
option(CSROS2_BUILD_DDS "Build csros2_dds (CycloneDDS bridge; needs CycloneDDS)" OFF)
option(CSROS2_STATIC "Build csros2_zenoh and csros2_dds as static libraries (iOS)" OFF)
if(CSROS2_STATIC)
  set(CSROS2_LIBRARY_TYPE STATIC)
else()
  set(CSROS2_LIBRARY_TYPE SHARED)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

if(WIN32)
  set(CSROS2_PLATFORM_DEFINE ZENOH_WINDOWS=1)
elseif(APPLE)
  set(CSROS2_PLATFORM_DEFINE ZENOH_MACOS=1)
else()
  set(CSROS2_PLATFORM_DEFINE ZENOH_LINUX=1)
endif()

if(CSROS2_BUILD_ZENOH)
  set(ZP ${CMAKE_CURRENT_SOURCE_DIR}/vendor/zenoh-pico)
  set(ZP_DIRS api collections net protocol runtime session transport utils
      system/common link/config link/multicast link/unicast link/transport/common)
  set(ZP_SOURCES
      ${ZP}/src/link/link.c
      ${ZP}/src/link/endpoint.c
      ${ZP}/src/link/transport/tcp/address.c
      ${ZP}/src/link/transport/udp/address.c
      ${ZP}/src/link/transport/upper/serial_protocol.c
      ${ZP}/src/link/transport/upper/tls_stream.c)
  foreach(d ${ZP_DIRS})
    file(GLOB_RECURSE s ${ZP}/src/${d}/*.c)
    list(APPEND ZP_SOURCES ${s})
  endforeach()
  if(WIN32)
    file(GLOB_RECURSE s ${ZP}/src/system/windows/*.c)
    list(APPEND ZP_SOURCES ${s}
         ${ZP}/src/link/transport/tcp/tcp_windows.c
         ${ZP}/src/link/transport/udp/udp_windows.c
         ${ZP}/src/link/transport/udp/udp_multicast_windows.c)
  else()
    file(GLOB_RECURSE s ${ZP}/src/system/unix/*.c)
    list(APPEND ZP_SOURCES ${s}
         ${ZP}/src/link/transport/udp/raweth_unix.c
         ${ZP}/src/link/transport/tcp/tcp_posix.c
         ${ZP}/src/link/transport/udp/udp_posix.c
         ${ZP}/src/link/transport/udp/udp_multicast_posix.c
         ${ZP}/src/link/transport/serial/tty_posix.c)
  endif()

  add_library(csros2_zenoh ${CSROS2_LIBRARY_TYPE} ${ZP_SOURCES} bridges/zenoh/zenoh_bridge.c)
  target_include_directories(csros2_zenoh PRIVATE ${ZP}/include ${ZP}/src bridges/zenoh/include)
  target_compile_definitions(csros2_zenoh PRIVATE
      ${CSROS2_PLATFORM_DEFINE} Z_FEATURE_LINK_TCP=1 Z_FEATURE_LIVELINESS=1)
  if(MSVC)
    target_compile_options(csros2_zenoh PRIVATE /W1 /wd4996 /utf-8 /experimental:c11atomics)
  endif()
  if(WIN32)
    target_link_libraries(csros2_zenoh PRIVATE Ws2_32 Iphlpapi)
  else()
    find_package(Threads REQUIRED)
    target_link_libraries(csros2_zenoh PRIVATE Threads::Threads)
  endif()
endif()

if(CSROS2_BUILD_DDS)
  find_package(CycloneDDS REQUIRED)
  add_library(csros2_dds ${CSROS2_LIBRARY_TYPE}
      bridges/dds/dds_bridge.c bridges/dds/raw_cdr_sertype.c
      bridges/signalmask/signal_mask_scope.c)
  target_include_directories(csros2_dds PRIVATE bridges/dds/include bridges/signalmask/include)
  target_compile_definitions(csros2_dds PRIVATE DDS_AVAILABLE=1)
  target_link_libraries(csros2_dds PRIVATE CycloneDDS::ddsc)
  # dds_bridge.c uses GCC/Clang extensions (__attribute__); on Windows build it with
  # clang-cl (`-T ClangCL`), as swift-ros2 builds it with Swift's clang.
  if(MSVC AND CMAKE_C_COMPILER_ID STREQUAL "Clang")
    target_compile_options(csros2_dds PRIVATE -Wno-invalid-token-paste -Wno-everything)
  elseif(MSVC)
    message(FATAL_ERROR "csros2_dds needs clang-cl on Windows: configure with -T ClangCL")
  endif()
endif()

# csros2_rcl: the rcl bridge (bridges/rcl) against a ROS 2 install, plus the DDS bridge
# sources for the RCL backend's route-(b) raw-CDR fallback (swift-ros2's SwiftROS2RCL
# imports CDDSBridge). The DDS bridge links the install's own CycloneDDS, the one
# rmw_cyclonedds_cpp uses, as swift-ros2's Linux RCL build does. Source lists, include
# layout (one -I per include/<pkg>) and library list mirror swift-ros2's Package.swift
# (CRclBridge, rclLinuxLinkerFlags).
option(CSROS2_BUILD_RCL "Build csros2_rcl (rcl bridge; needs a ROS 2 install)" OFF)
set(CSROS2_ROS2_PREFIX "" CACHE PATH "ROS 2 install prefix (e.g. C:/pixi_ws/ros2-windows)")

if(CSROS2_BUILD_RCL)
  if(NOT CSROS2_ROS2_PREFIX OR NOT EXISTS "${CSROS2_ROS2_PREFIX}/include/rcl")
    message(FATAL_ERROR "CSROS2_BUILD_RCL needs CSROS2_ROS2_PREFIX pointing at a ROS 2 install")
  endif()
  file(TO_CMAKE_PATH "${CSROS2_ROS2_PREFIX}" ROS2_PREFIX)

  add_library(csros2_rcl SHARED
      bridges/rcl/rcl_bridge.c bridges/rcl/rcl_subscription.c bridges/rcl/rcl_service.c
      bridges/rcl/rcl_client.c bridges/rcl/rcl_action_server.c bridges/rcl/rcl_action_client.c
      bridges/rcl/rcl_graph.c bridges/rcl/crcl_zeroing_allocator.c
      bridges/rcl/Generated/crcl_marshal_registry.c bridges/rcl/Generated/crcl_srv_registry.c
      bridges/rcl/Generated/crcl_action_registry.c
      bridges/signalmask/signal_mask_scope.c
      bridges/dds/dds_bridge.c bridges/dds/raw_cdr_sertype.c)
  target_include_directories(csros2_rcl PRIVATE
      bridges/rcl/include bridges/signalmask/include bridges/dds/include)
  if(WIN32)
    # pthread subset for the bridge's wait threads (see compat/win32/pthread.h).
    target_include_directories(csros2_rcl PRIVATE compat/win32)
  endif()
  file(GLOB ROS2_INCLUDE_SUBDIRS LIST_DIRECTORIES true "${ROS2_PREFIX}/include/*")
  target_include_directories(csros2_rcl PRIVATE "${ROS2_PREFIX}/include")
  foreach(d ${ROS2_INCLUDE_SUBDIRS})
    if(IS_DIRECTORY "${d}")
      target_include_directories(csros2_rcl PRIVATE "${d}")
    endif()
  endforeach()
  target_compile_definitions(csros2_rcl PRIVATE DDS_AVAILABLE=1)

  set(RCL_MSG_PACKAGES action_msgs geometry_msgs sensor_msgs std_msgs std_srvs tf2_msgs
      builtin_interfaces rcl_interfaces example_interfaces)
  # Optional packages: the generated registries guard their entries with these defines.
  foreach(opt audio_common_msgs point_cloud_interfaces)
    if(EXISTS "${ROS2_PREFIX}/include/${opt}")
      list(APPEND RCL_MSG_PACKAGES ${opt})
      string(TOUPPER "CSROS2_HAS_${opt}" opt_define)
      target_compile_definitions(csros2_rcl PRIVATE ${opt_define})
      message(STATUS "csros2_rcl: ${opt} found")
    else()
      message(STATUS "csros2_rcl: ${opt} not found; its registry entries are left out")
    endif()
  endforeach()

  set(RCL_LIBS rcl rmw rmw_implementation rcutils rcl_action rosidl_runtime_c
      rosidl_typesupport_c rosidl_typesupport_introspection_c ddsc)
  foreach(p ${RCL_MSG_PACKAGES})
    list(APPEND RCL_LIBS ${p}__rosidl_typesupport_c ${p}__rosidl_generator_c)
  endforeach()
  foreach(l ${RCL_LIBS})
    find_library(CSROS2_RCL_LIB_${l} NAMES ${l} PATHS "${ROS2_PREFIX}/lib" "${ROS2_PREFIX}/Lib" NO_DEFAULT_PATH)
    if(NOT CSROS2_RCL_LIB_${l})
      message(FATAL_ERROR "csros2_rcl: library ${l} not found under ${ROS2_PREFIX}")
    endif()
    target_link_libraries(csros2_rcl PRIVATE ${CSROS2_RCL_LIB_${l}})
  endforeach()

  if(MSVC AND CMAKE_C_COMPILER_ID STREQUAL "Clang")
    # Same reason as csros2_dds (dds_bridge.c uses __attribute__); clang-cl also makes the
    # bridge's error buffer thread-local (rcl_bridge.c's CRCL_THREAD_LOCAL uses __thread).
    target_compile_options(csros2_rcl PRIVATE -Wno-invalid-token-paste -Wno-everything)
  elseif(MSVC)
    message(FATAL_ERROR "csros2_rcl needs clang-cl on Windows: configure with -T ClangCL")
  else()
    find_package(Threads REQUIRED)
    target_link_libraries(csros2_rcl PRIVATE Threads::Threads)
  endif()
endif()
