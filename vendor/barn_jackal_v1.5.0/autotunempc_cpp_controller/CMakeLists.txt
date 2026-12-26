cmake_minimum_required(VERSION 3.16)
project(autotunempc_cpp_controller LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 99)

# Portable target-architecture detection (zero host-locked x86 SIMD flags).
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" AUTOTUNEMPC_PROC)
if(AUTOTUNEMPC_PROC MATCHES "^(aarch64|arm64)$")
  set(AUTOTUNEMPC_TARGET_ARCH "arm64")
elseif(AUTOTUNEMPC_PROC MATCHES "^(x86_64|amd64)$")
  set(AUTOTUNEMPC_TARGET_ARCH "x86_64")
else()
  set(AUTOTUNEMPC_TARGET_ARCH "${AUTOTUNEMPC_PROC}")
endif()
message(STATUS "autotunempc_cpp_controller: target architecture = ${AUTOTUNEMPC_TARGET_ARCH} (portable -O3)")

set(AUTOTUNEMPC_USE_ACADOS "AUTO" CACHE STRING "Link generated acados SQP-RTI solver: AUTO, ON, or OFF")
set(AUTOTUNEMPC_BUILD_NAV2_PLUGIN "AUTO" CACHE STRING "Build native nav2_core::Controller plugin: AUTO, ON, or OFF")
option(AUTOTUNEMPC_BUNDLE_ACADOS_LIBS "Copy acados/hpipm/blasfeo shared libs into install/lib for RPATH portability" OFF)
option(AUTOTUNEMPC_BUILD_ROS2 "Build ROS 2 LifecycleNode (disable for standalone core-only C++ builds)" ON)

# RPATH hygiene: resolve bundled shared libs via $ORIGIN/../lib without LD_LIBRARY_PATH hacks.
set(CMAKE_SKIP_BUILD_RPATH FALSE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

# Locate acados installation if requested.
set(ACADOS_PREFIX "")
if(DEFINED ENV{ACADOS_SOURCE_DIR} AND EXISTS "$ENV{ACADOS_SOURCE_DIR}/include/acados_c/ocp_nlp_interface.h")
  set(ACADOS_PREFIX "$ENV{ACADOS_SOURCE_DIR}")
elseif(EXISTS "/opt/acados/include/acados_c/ocp_nlp_interface.h")
  set(ACADOS_PREFIX "/opt/acados")
elseif(DEFINED ENV{HOME} AND EXISTS "$ENV{HOME}/.local/acados/include/acados_c/ocp_nlp_interface.h")
  set(ACADOS_PREFIX "$ENV{HOME}/.local/acados")
endif()

set(HAS_ACADOS_C FALSE)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/acados_solver_exported_mpc.c")
  set(HAS_ACADOS_C TRUE)
endif()

set(USE_ACADOS FALSE)
if(AUTOTUNEMPC_USE_ACADOS STREQUAL "ON")
  if(NOT HAS_ACADOS_C OR ACADOS_PREFIX STREQUAL "")
    message(FATAL_ERROR "AUTOTUNEMPC_USE_ACADOS=ON requires c_generated_code/acados_solver_exported_mpc.c and ACADOS_SOURCE_DIR (or /opt/acados)")
  endif()
  set(USE_ACADOS TRUE)
elseif(AUTOTUNEMPC_USE_ACADOS STREQUAL "AUTO")
  if(HAS_ACADOS_C AND NOT ACADOS_PREFIX STREQUAL "")
    set(USE_ACADOS TRUE)
  endif()
endif()

if(UNIX AND NOT APPLE)
  # Emit transitive DT_RPATH so bundled libacados.so resolves libhpipm/libblasfeo/libqpOASES_e
  # from $ORIGIN / $ORIGIN/.. / $ORIGIN/../lib without LD_LIBRARY_PATH.
  add_link_options("-Wl,--disable-new-dtags")
endif()

if(USE_ACADOS)
  set(ACADOS_LIB_DIR "${ACADOS_PREFIX}/lib")
  set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/..;$ORIGIN/../lib;${ACADOS_LIB_DIR}")
  message(STATUS "autotunempc_cpp_controller: linking acados SQP-RTI from ${ACADOS_PREFIX}")
else()
  set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/..;$ORIGIN/../lib")
  message(STATUS "autotunempc_cpp_controller: using built-in zero-dependency CasADi C99 fallback solver")
endif()

# 1. Isolated third-party generated C99 sources (CasADi + optional acados).
set(GEN_C_SOURCES
  c_generated_code/mpc_f_disc.c
)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpc_f_disc_terrain.c")
  list(APPEND GEN_C_SOURCES c_generated_code/mpc_f_disc_terrain.c)
endif()
if(USE_ACADOS)
  file(GLOB_RECURSE ACADOS_GEN_C
    "c_generated_code/acados_solver_exported_mpc.c"
    "c_generated_code/exported_mpc_model/*.c"
    "c_generated_code/exported_mpc_constraints/*.c"
    "c_generated_code/exported_mpc_cost/*.c"
  )
  list(APPEND GEN_C_SOURCES ${ACADOS_GEN_C})
else()
  list(APPEND GEN_C_SOURCES
    c_generated_code/mpc_jac.c
    c_generated_code/mpc_bundle.c
  )
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpc_jac_terrain.c")
    list(APPEND GEN_C_SOURCES c_generated_code/mpc_jac_terrain.c)
  endif()
endif()

add_library(autotunempc_generated_c STATIC ${GEN_C_SOURCES})
set_target_properties(autotunempc_generated_c PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(autotunempc_generated_c PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code>
)
target_compile_options(autotunempc_generated_c PRIVATE -O3 -Wno-unused-parameter -Wno-unused-variable -Wno-sign-compare)
if(USE_ACADOS)
  target_include_directories(autotunempc_generated_c PUBLIC
    "${ACADOS_PREFIX}/include"
    "${ACADOS_PREFIX}/include/acados"
    "${ACADOS_PREFIX}/include/blasfeo/include"
    "${ACADOS_PREFIX}/include/hpipm/include"
  )
endif()

# 2. Decoupled C++20 Core Library (ZERO ROS 2 dependencies).
add_library(autotunempc_core STATIC
  src/field_guards.cpp
  src/observer.cpp
  src/solver_adapter.cpp
  src/controller_engine.cpp
)
set_target_properties(autotunempc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(autotunempc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(autotunempc_core PRIVATE -O3 -Wall -Wextra -Werror)
target_link_libraries(autotunempc_core PUBLIC autotunempc_generated_c m)
if(USE_ACADOS)
  target_compile_definitions(autotunempc_core PUBLIC AUTOTUNEMPC_USE_ACADOS=1)
  target_link_directories(autotunempc_core PUBLIC "${ACADOS_LIB_DIR}")
  target_link_libraries(autotunempc_core PUBLIC acados hpipm blasfeo)
  if(EXISTS "${ACADOS_LIB_DIR}/libqpOASES_e.so")
    target_link_libraries(autotunempc_core PUBLIC qpOASES_e)
  endif()
endif()

# 3. ROS 2 LifecycleNode & ament_cmake integration.
if(AUTOTUNEMPC_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)

  add_executable(autotunempc_cpp_node src/mpc_lifecycle_node.cpp)
  target_compile_options(autotunempc_cpp_node PRIVATE -O3 -Wall -Wextra -Werror)
  target_link_libraries(autotunempc_cpp_node autotunempc_core)
  ament_target_dependencies(autotunempc_cpp_node
    rclcpp
    rclcpp_lifecycle
    lifecycle_msgs
    geometry_msgs
    nav_msgs
    sensor_msgs
    std_msgs
    diagnostic_msgs
    tf2
    tf2_ros
  )

  install(TARGETS autotunempc_cpp_node
    DESTINATION lib/${PROJECT_NAME}
  )

  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/skid_steer_odom_node.cpp")
    add_executable(skid_steer_odom_node src/skid_steer_odom_node.cpp)
    target_compile_options(skid_steer_odom_node PRIVATE -O3 -Wall -Wextra -Werror)
    target_link_libraries(skid_steer_odom_node autotunempc_core)
    ament_target_dependencies(skid_steer_odom_node
      rclcpp
      nav_msgs
      sensor_msgs
      tf2
      tf2_ros
    )
    install(TARGETS skid_steer_odom_node
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()
  install(TARGETS autotunempc_core autotunempc_generated_c
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(DIRECTORY include/ DESTINATION include)
  install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
  install(FILES METHODS_AND_TUNING.md README.md LICENSE.txt THIRD_PARTY_LICENSES.txt THIRD_PARTY_NOTICES.txt DESTINATION share/${PROJECT_NAME})
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE-COMMERCIAL.txt")
    install(FILES LICENSE-COMMERCIAL.txt DESTINATION share/${PROJECT_NAME})
  endif()
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE-INDIE-RD.txt")
    install(FILES LICENSE-INDIE-RD.txt DESTINATION share/${PROJECT_NAME})
  endif()
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE-EVALUATION.txt")
    install(FILES LICENSE-EVALUATION.txt DESTINATION share/${PROJECT_NAME})
  endif()

  # 4. Optional native nav2_core::Controller plugin (thin adapter over autotunempc_core).
  set(BUILD_NAV2 FALSE)
  set(HAS_NAV2_SRC FALSE)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/mpc_nav2_controller.cpp")
    set(HAS_NAV2_SRC TRUE)
  endif()
  if(HAS_NAV2_SRC AND NOT AUTOTUNEMPC_BUILD_NAV2_PLUGIN STREQUAL "OFF")
    if(AUTOTUNEMPC_BUILD_NAV2_PLUGIN STREQUAL "ON")
      find_package(nav2_core REQUIRED)
      find_package(nav2_costmap_2d REQUIRED)
      find_package(pluginlib REQUIRED)
      find_package(tf2_geometry_msgs REQUIRED)
      set(BUILD_NAV2 TRUE)
    else()
      find_package(nav2_core QUIET)
      find_package(nav2_costmap_2d QUIET)
      find_package(pluginlib QUIET)
      find_package(tf2_geometry_msgs QUIET)
      if(nav2_core_FOUND AND nav2_costmap_2d_FOUND AND pluginlib_FOUND AND tf2_geometry_msgs_FOUND)
        set(BUILD_NAV2 TRUE)
      elseif(AUTOTUNEMPC_BUILD_NAV2_PLUGIN STREQUAL "AUTO")
        message(WARNING "autotunempc_cpp_controller: HAS_NAV2_SRC is true but AUTOTUNEMPC_BUILD_NAV2_PLUGIN=AUTO skipped the Nav2 plugin because nav2_core and/or nav2_costmap_2d (or pluginlib / tf2_geometry_msgs) were not found. Install the matching ROS 2 nav2_core and nav2_costmap_2d packages (Humble on Ubuntu 22.04, Jazzy on Ubuntu 24.04), or pass -DAUTOTUNEMPC_BUILD_NAV2_PLUGIN=ON to fail loudly.")
      endif()
    endif()
  endif()

  if(BUILD_NAV2)
    find_package(Threads REQUIRED)
    message(STATUS "autotunempc_cpp_controller: building native nav2_core::Controller plugin")
    add_library(autotunempc_nav2_plugin SHARED src/mpc_nav2_controller.cpp)
    target_compile_options(autotunempc_nav2_plugin PRIVATE -O3 -Wall -Wextra -Werror)
    target_link_libraries(autotunempc_nav2_plugin autotunempc_core Threads::Threads)
    ament_target_dependencies(autotunempc_nav2_plugin
      rclcpp
      rclcpp_lifecycle
      geometry_msgs
      nav_msgs
      sensor_msgs
      std_msgs
      diagnostic_msgs
      tf2
      tf2_ros
      tf2_geometry_msgs
      nav2_core
      nav2_costmap_2d
      pluginlib
    )
    pluginlib_export_plugin_description_file(nav2_core autotunempc_nav2_plugin.xml)
    install(TARGETS autotunempc_nav2_plugin
      ARCHIVE DESTINATION lib
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION bin
    )
  endif()

  if(USE_ACADOS AND AUTOTUNEMPC_BUNDLE_ACADOS_LIBS)
    file(GLOB ACADOS_SHARED_LIBS
      "${ACADOS_LIB_DIR}/libacados.so*"
      "${ACADOS_LIB_DIR}/libhpipm.so*"
      "${ACADOS_LIB_DIR}/libblasfeo.so*"
      "${ACADOS_LIB_DIR}/libqpOASES_e.so*"
    )
    install(FILES ${ACADOS_SHARED_LIBS} DESTINATION lib)
  endif()

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest QUIET)
    if(NOT ament_cmake_gtest_FOUND)
      message(WARNING "autotunempc_cpp_controller: ament_cmake_gtest was not found (typical on bare ros-base). Skipping bundled GoogleTest targets. Install the matching ROS 2 ament_cmake_gtest package to run colcon test.")
    else()
      ament_add_gtest(test_core_guards test/test_core_guards.cpp)
      target_compile_options(test_core_guards PRIVATE -O3 -Wall -Wextra -Werror)
      target_link_libraries(test_core_guards autotunempc_core)

      ament_add_gtest(test_sil_wcet_noalloc test/test_sil_wcet_noalloc.cpp)
      target_compile_options(test_sil_wcet_noalloc PRIVATE -O3 -Wall -Wextra -Werror)
      target_link_libraries(test_sil_wcet_noalloc autotunempc_core)

      if(BUILD_NAV2 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_nav2_plugin.cpp")
        ament_add_gtest(test_nav2_plugin test/test_nav2_plugin.cpp)
        target_compile_options(test_nav2_plugin PRIVATE -O3 -Wall -Wextra -Werror)
        target_link_libraries(test_nav2_plugin autotunempc_nav2_plugin autotunempc_core)
        ament_target_dependencies(test_nav2_plugin
          rclcpp
          rclcpp_lifecycle
          geometry_msgs
          nav_msgs
          sensor_msgs
          diagnostic_msgs
          tf2_ros
          nav2_core
          nav2_costmap_2d
          pluginlib
        )
      endif()
    endif()
  endif()

  ament_package()
endif()
