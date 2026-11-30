cmake_minimum_required(VERSION 3.8)
project(citysim)

# jsoncpp's config, found through ignition-gazebo6 -> ignition-fuel_tools7, asks
# for CMake < 3.5, which CMake 4 refuses (pilsbot/pilsbot_simulation#17).
# CMake < 4 ignores this variable.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

# A world package for Gazebo Fortress: worlds, models, media and the worlds'
# systems and GUI plugins. TrafficLights (pilsbot/pilsbot_simulation#8) is the
# Fortress port of Classic's TrafficLightsGUIPlugin, Bloom (#9) of its
# BloomVisualPlugin, WaypointMover (#11) replaces its car actors. The Classic
# LensFlare plugin in plugins/ is not built: it waits for Harmonic (#10).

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

# The moving cars (#11): a model system that sets a static model's pose
# along waypoints, as Classic's car actors drove.
add_library(citysim-waypoint-mover-system SHARED src/WaypointMover.cc)
target_compile_features(citysim-waypoint-mover-system PRIVATE cxx_std_17)
target_compile_options(citysim-waypoint-mover-system PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(citysim-waypoint-mover-system
  ignition-common4::ignition-common4
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
  ignition-plugin1::register
  sdformat12::sdformat12)
install(TARGETS citysim-waypoint-mover-system
  LIBRARY DESTINATION lib/${PROJECT_NAME})

# Bloom: an ogre2 render pass (src/BloomPass.cc), linked into the system for
# the sensor cameras and into the GUI plugin for the GUI's camera. The pass
# builds OGRE-Next compositor nodes, so it uses ign-rendering's ogre2 library
# and OGRE-Next's headers directly.
find_package(ignition-rendering6 REQUIRED COMPONENTS ogre2)
find_package(PkgConfig REQUIRED)
# ign-rendering's ogre2 headers include OGRE-Next's Hlms and Overlay headers.
pkg_check_modules(OGRE_NEXT REQUIRED IMPORTED_TARGET OGRE-Next OGRE-Next-Hlms OGRE-Next-Overlay)
add_library(citysim-bloom-pass STATIC src/BloomPass.cc)
set_target_properties(citysim-bloom-pass PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(citysim-bloom-pass PUBLIC cxx_std_17)
target_compile_options(citysim-bloom-pass PRIVATE -Wall -Wextra -Wpedantic)
# OGRE-Next's headers warn a lot; they are not ours.
get_target_property(ogre_next_includes PkgConfig::OGRE_NEXT INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(citysim-bloom-pass SYSTEM PRIVATE ${ogre_next_includes})
target_link_libraries(citysim-bloom-pass
  PUBLIC ignition-rendering6::ignition-rendering6 ignition-rendering6::ogre2
  PRIVATE ignition-common4::ignition-common4 PkgConfig::OGRE_NEXT)

add_library(citysim-bloom-system SHARED src/Bloom.cc)
target_compile_options(citysim-bloom-system PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(citysim-bloom-system
  citysim-bloom-pass
  ignition-common4::ignition-common4
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
  sdformat12::sdformat12
  ${CMAKE_DL_LIBS})

# GUI plugins, found through IGN_GUI_PLUGIN_PATH (hooks/citysim.dsv). ign-gui
# loads a plugin's QML from :/<library name>/<library name>.qml.
find_package(ignition-gui6 REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Qml Quick)
qt5_add_resources(bloom_gui_resources src/gui/CitysimBloom.qrc)
add_library(CitysimBloom SHARED src/BloomGui.cc ${bloom_gui_resources})
set_target_properties(CitysimBloom PROPERTIES AUTOMOC ON)
target_compile_options(CitysimBloom PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(CitysimBloom
  citysim-bloom-pass
  ignition-gui6::ignition-gui6
  ignition-plugin1::register)

# ign-rendering loads its ogre2 engine from its engine plugin directory: a
# second file of libignition-rendering6-ogre2.so.6, next to the one in the
# library path. A process that loads both has two copies of the library, with
# two Ogre2RenderEngine singletons and two sets of render pass factories, and
# the bloom pass (an Ogre2RenderPass) would bind to the copy whose engine never
# starts. The run path makes the plugins load the engine's file, which
# ign-rendering then finds loaded already.
get_target_property(ign_rendering_includes ignition-rendering6::ignition-rendering6
  INTERFACE_INCLUDE_DIRECTORIES)
find_file(ign_rendering_config gz/rendering/config.hh
  PATHS ${ign_rendering_includes} NO_DEFAULT_PATH REQUIRED)
file(STRINGS ${ign_rendering_config} engine_dir_define
  REGEX "^#define IGNITION_RENDERING_ENGINE_INSTALL_DIR ")
string(REGEX REPLACE "^[^\"]*\"([^\"]*)\".*" "\\1" ign_rendering_engine_dir
  "${engine_dir_define}")
if(NOT IS_DIRECTORY "${ign_rendering_engine_dir}")
  message(FATAL_ERROR "ign-rendering's engine plugin directory not found: "
    "[${ign_rendering_engine_dir}] from ${ign_rendering_config}")
endif()
set_target_properties(citysim-bloom-system CitysimBloom PROPERTIES
  BUILD_RPATH ${ign_rendering_engine_dir}
  INSTALL_RPATH ${ign_rendering_engine_dir})

install(TARGETS citysim-bloom-system CitysimBloom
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
  # The moving cars' system: a static model follows its waypoints, and loops.
  ament_add_pytest_test(test_waypoint_mover test/test_waypoint_mover.py
    ENV ${share} TIMEOUT 600)
  set_tests_properties(test_waypoint_mover PROPERTIES LABELS "gazebo")
endif()

ament_package()
