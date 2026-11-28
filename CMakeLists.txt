cmake_minimum_required(VERSION 3.8)
project(citysim)

# A world package for Gazebo Fortress: worlds, models, media and the worlds'
# systems. TrafficLights (pilsbot/pilsbot_simulation#8) is the Fortress port
# of Classic's TrafficLightsGUIPlugin. The Classic Bloom and LensFlare plugins
# in plugins/ are not built: Bloom's port is #9, LensFlare waits for Harmonic
# (#10).

find_package(ament_cmake REQUIRED)

# World systems, found through IGN_GAZEBO_SYSTEM_PLUGIN_PATH (hooks/citysim.dsv).
find_package(ignition-common4 REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-math6 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)
find_package(sdformat12 REQUIRED)
add_library(citysim-traffic-lights-system SHARED src/TrafficLights.cc)
target_compile_features(citysim-traffic-lights-system PRIVATE cxx_std_17)
target_compile_options(citysim-traffic-lights-system PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(citysim-traffic-lights-system
  ignition-common4::ignition-common4
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
  ignition-msgs8::ignition-msgs8
  ignition-plugin1::register
  ignition-transport11::ignition-transport11
  sdformat12::sdformat12)
install(TARGETS citysim-traffic-lights-system
  LIBRARY DESTINATION lib/${PROJECT_NAME})

# Source assets that nothing loads (Blender file, original terrain image).
install(DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
  PATTERN "*.blend" EXCLUDE
  PATTERN "* (original).*" EXCLUDE)
install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
  FILES_MATCHING PATTERN "*.sdf")

# city_terrain's visual: meshes of its heightmap (ogre2's heightmap renders
# black in sensor cameras), generated here rather than kept in git (7 MB).
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(terrain_dir ${CMAKE_CURRENT_BINARY_DIR}/city_terrain_meshes)
set(terrain_meshes ${terrain_dir}/terrain_sand.obj ${terrain_dir}/terrain_forest.obj)
set(heightmap ${CMAKE_CURRENT_SOURCE_DIR}/models/city_terrain/materials/textures/city_terrain.jpg)
add_custom_command(
  OUTPUT ${terrain_meshes}
  COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/tools/heightmap_to_mesh.py
    ${heightmap} ${terrain_dir}
  DEPENDS tools/heightmap_to_mesh.py ${heightmap}
  COMMENT "Generating city_terrain's meshes from its heightmap")
add_custom_target(city_terrain_meshes ALL DEPENDS ${terrain_meshes})
install(FILES ${terrain_meshes} DESTINATION share/${PROJECT_NAME}/models/city_terrain/meshes)

# model://city_terrain, model://ocean, model://actor and the wrapper models.
# Fortress reads IGN_GAZEBO_RESOURCE_PATH, Garden and later GZ_SIM_RESOURCE_PATH.
ament_environment_hooks(hooks/citysim.dsv)

if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  ament_flake8()

  find_package(ament_cmake_pytest REQUIRED)
  # The tests read the installed worlds and models.
  set(share "CITYSIM_SHARE=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}")
  ament_add_pytest_test(test_world_config test/test_world_config.py ENV ${share})
  # Headless Gazebo runs with cameras, minutes on integrated graphics (the
  # first run downloads the Fuel models). Label "gazebo":
  # `colcon test --ctest-args -LE gazebo` leaves them out. Each run stops its
  # Gazebo processes at its own timeout (cold cache: 2 x 900 s for the worlds,
  # 300 s terrain, 900 s models); ctest's limit is above their sum, so that
  # ctest never kills pytest with a Gazebo still running.
  ament_add_pytest_test(test_world_load test/test_world_load.py
    ENV ${share} TIMEOUT 3600)
  set_tests_properties(test_world_load PROPERTIES LABELS "gazebo")
  # Key presses switch the stop lights, seen by cameras (TrafficLights).
  ament_add_pytest_test(test_traffic_lights test/test_traffic_lights.py
    ENV ${share} TIMEOUT 900)
  set_tests_properties(test_traffic_lights PROPERTIES LABELS "gazebo")
  # Bloom on a sensor camera: a halo around a bright box, the rest as it was.
  ament_add_pytest_test(test_bloom test/test_bloom.py ENV ${share} TIMEOUT 1200)
  set_tests_properties(test_bloom PROPERTIES LABELS "gazebo")
endif()

ament_package()
