cmake_minimum_required(VERSION 3.16)
project(experimental_tools CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# ---------------------------------------------------------------- flat_core (planner + FMPC of full_actuated_flatness_planning)
# Needs the sources of full_actuated_flatness_planning (default: next to this package) and the CasADi pip wheel
# (pip install casadi). Without them the package is built without the flatness experiments (sc1-sc4).
set(FLAT_PLANNING_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../full_actuated_flatness_planning" CACHE PATH "full_actuated_flatness_planning repository")
if(NOT USVQP_CASADI_DIR)
  execute_process(COMMAND python3 -c "import casadi, os; print(os.path.dirname(casadi.__file__))"
                  OUTPUT_VARIABLE USVQP_CASADI_DIR OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
endif()
if(EXISTS "${FLAT_PLANNING_DIR}/src/planner.cpp" AND USVQP_CASADI_DIR)
  find_package(casadi CONFIG PATHS "${USVQP_CASADI_DIR}/cmake" "${USVQP_CASADI_DIR}" NO_DEFAULT_PATH)
endif()
if(casadi_FOUND)
  message(STATUS "flat_core: ${FLAT_PLANNING_DIR} | CasADi ${USVQP_CASADI_DIR}")
  # the CasADi wheel uses the old C++ ABI: flat_core has a C interface and no ROS code (loaded from Python with ctypes)
  add_library(flat_core SHARED core/flat_core.cpp ${FLAT_PLANNING_DIR}/src/planner.cpp ${FLAT_PLANNING_DIR}/src/mpc.cpp)
  target_include_directories(flat_core PRIVATE ${FLAT_PLANNING_DIR}/src)
  target_link_libraries(flat_core PRIVATE casadi::casadi)
  # USV_PLADYPOS_POOL: model and thrust curve of the vehicle (pladypos/model_identification, f = k mu|mu|) instead of
  # the model of the simulations of full_actuated_flatness_planning
  target_compile_definitions(flat_core PRIVATE USVQP_CASADI_PLUGIN_DIR="${USVQP_CASADI_DIR}" USV_PLADYPOS_POOL)
  set_target_properties(flat_core PROPERTIES BUILD_RPATH "${USVQP_CASADI_DIR}" INSTALL_RPATH "${USVQP_CASADI_DIR}")
  install(TARGETS flat_core LIBRARY DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "flat_core NOT built (needs ${FLAT_PLANNING_DIR}/src and 'pip install casadi'): sc1-sc4 unavailable")
endif()

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  src/pool_boundary_publisher.py
  src/go_to_start.py
  src/openloop_8.py
  src/flat_experiment.py
  src/sta_experiment.py
  src/leader_experiment.py
  src/leader_plotter.py
  src/virtual_leader.py
  src/bluerov_viz.py
  src/live_plotter.py
  src/flat_paper_plotter.py
  src/usv_sim.py
  src/bag_to_csv.py
  src/odom_tf.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

ament_package()
