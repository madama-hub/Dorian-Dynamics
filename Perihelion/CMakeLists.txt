cmake_minimum_required(VERSION 3.24)
project(Perihelion VERSION 0.45.0 LANGUAGES CXX)
include(CTest)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(perihelion engine/src/binary.cpp engine/src/tracer.cpp)
target_include_directories(perihelion PUBLIC engine/include)
target_compile_features(perihelion PUBLIC cxx_std_20)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  target_compile_options(perihelion PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

set(study "${CMAKE_CURRENT_SOURCE_DIR}/experiments/01-solar-system")
add_library(orbital_scene app/scene.cpp app/snapshot.cpp)
target_include_directories(orbital_scene PUBLIC app "${study}")
target_link_libraries(orbital_scene PUBLIC perihelion)
add_executable(orbit01 "${study}/main.cpp")
target_link_libraries(orbit01 PRIVATE perihelion)
target_compile_definitions(orbit01 PRIVATE
  COMPILER_ID="${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)

# Validate the archived responses during an offline build. Reference checks
# stay outside this target, so the app receives only the single starting epoch.
set(world "${CMAKE_CURRENT_SOURCE_DIR}/worlds/solar-system")
set(epoch_include "${CMAKE_CURRENT_BINARY_DIR}/jd2451545.inc")
set(lunar_include "${CMAKE_CURRENT_BINARY_DIR}/lunar.inc")
file(GLOB epoch_sources CONFIGURE_DEPENDS "${world}/jd2451545-v1/*.json" "${world}/earth-moon-v1/*.json")
add_custom_command(OUTPUT "${epoch_include}" "${lunar_include}"
  COMMAND "${Python3_EXECUTABLE}" "${world}/import_epoch.py" "${epoch_include}" "${lunar_include}"
  DEPENDS "${world}/import_epoch.py" "${world}/sources.py" ${epoch_sources}
  COMMENT "Checking JPL metadata and compiling geometric ICRF vectors in SI"
  VERBATIM)
add_library(solar_catalogue "${world}/catalogue.cpp" "${epoch_include}" "${lunar_include}")
target_include_directories(solar_catalogue PUBLIC "${world}" PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(solar_catalogue PUBLIC perihelion)
add_executable(epoch01 "${study}/epoch.cpp")
target_link_libraries(epoch01 PRIVATE solar_catalogue)
add_library(solar_session simulation/solar.cpp simulation/rendezvous.cpp simulation/flight.cpp simulation/ground.cpp
            simulation/stability.cpp simulation/part_health.cpp simulation/debris.cpp simulation/booster.cpp
            simulation/ascent.cpp simulation/entry.cpp simulation/rocket.cpp simulation/flight_state.cpp simulation/aircraft.cpp)
target_include_directories(solar_session PUBLIC simulation)
target_link_libraries(solar_session PUBLIC solar_catalogue)
add_library(solar_snapshot app/solar_snapshot.cpp)
target_link_libraries(solar_snapshot PUBLIC solar_session orbital_scene)
add_executable(solar01 "${study}/solar_run.cpp")
target_link_libraries(solar01 PRIVATE solar_session)

if(BUILD_TESTING)
  foreach(check IN ITEMS atmosphere smooth rendezvous assembly manifold stability debris flex actuators aircraft_motion stack booster part_health)
    add_executable(${check}_tests simulation/tests/${check}.cpp)
    target_link_libraries(${check}_tests PRIVATE solar_session)
    add_test(NAME ${check} COMMAND ${check}_tests)
  endforeach()
  foreach(check IN ITEMS contact resources damage docking)
    add_executable(${check}_tests simulation/tests/${check}.cpp)
    target_link_libraries(${check}_tests PRIVATE solar_snapshot)
    add_test(NAME ${check} COMMAND ${check}_tests)
  endforeach()
  add_executable(aero_polar_tests simulation/tests/aero_polar.cpp)
  target_link_libraries(aero_polar_tests PRIVATE solar_session)
  add_test(NAME aero_flight_data COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/aero_polar.py"
           $<TARGET_FILE:aero_polar_tests>)
  add_executable(aircraft_tests simulation/tests/aircraft.cpp)
  add_executable(earth_tests simulation/tests/earth.cpp)
  target_link_libraries(earth_tests PRIVATE solar_snapshot)
  add_test(NAME earth COMMAND earth_tests)
  add_executable(orbit_impulse_tests simulation/tests/orbit_impulse.cpp)
  target_link_libraries(orbit_impulse_tests PRIVATE solar_snapshot)
  add_test(NAME orbit_impulse COMMAND orbit_impulse_tests)
  target_link_libraries(aircraft_tests PRIVATE solar_session)
  add_test(NAME aircraft_dynamics COMMAND aircraft_tests)
  foreach(vehicle IN ITEMS rocket aircraft)
    add_executable(${vehicle}_forces_tests simulation/tests/${vehicle}_forces.cpp)
    target_link_libraries(${vehicle}_forces_tests PRIVATE solar_session)
    add_test(NAME ${vehicle}_forces COMMAND ${vehicle}_forces_tests)
  endforeach()
  foreach(vehicle IN ITEMS rocket aircraft)
    add_executable(${vehicle}_controls_tests simulation/tests/${vehicle}_controls.cpp)
    target_link_libraries(${vehicle}_controls_tests PRIVATE solar_session)
    add_test(NAME ${vehicle}_controls COMMAND ${vehicle}_controls_tests)
  endforeach()
  add_executable(spacecraft_tests "${study}/tests/spacecraft.cpp")
  target_link_libraries(spacecraft_tests PRIVATE solar_snapshot)
  add_test(NAME spacecraft_day COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/spacecraft.py"
           $<TARGET_FILE:spacecraft_tests> $<TARGET_FILE:epoch01>)
  add_test(NAME spacecraft_dynamics COMMAND spacecraft_tests)
  add_executable(solar_snapshot_tests app/tests/solar_snapshot.cpp)
  target_link_libraries(solar_snapshot_tests PRIVATE solar_snapshot)
  add_test(NAME solar_snapshot_validation COMMAND solar_snapshot_tests)
  add_test(NAME solar_snapshot_save COMMAND solar_snapshot_tests record)
  set_tests_properties(solar_snapshot_save PROPERTIES FIXTURES_SETUP solar_recording)
  add_test(NAME solar_snapshot_reopen COMMAND solar_snapshot_tests reopen)
  set_tests_properties(solar_snapshot_reopen PROPERTIES FIXTURES_REQUIRED solar_recording)
  add_test(NAME lunar_epoch COMMAND "${Python3_EXECUTABLE}" "${study}/tests/epoch.py"
           $<TARGET_FILE:epoch01>)
  add_test(NAME solar_epoch COMMAND "${Python3_EXECUTABLE}" "${study}/tests/epoch.py"
           $<TARGET_FILE:epoch01> --baseline)
  add_test(NAME solar_input_rejection COMMAND "${Python3_EXECUTABLE}" "${study}/tests/reject_epoch.py")
  add_executable(solar_time_tests "${study}/tests/solar_time.cpp")
  target_link_libraries(solar_time_tests PRIVATE solar_session)
  add_test(NAME solar_playback COMMAND solar_time_tests)
  add_test(NAME lunar_year COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/solar.py"
           $<TARGET_FILE:solar01> $<TARGET_FILE:epoch01>)
  add_test(NAME solar_year COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/solar.py"
           $<TARGET_FILE:solar01> $<TARGET_FILE:epoch01> --baseline)
  add_executable(ellipse_tests "${study}/tests/ellipse.cpp")
  target_include_directories(ellipse_tests PRIVATE "${study}")
  target_link_libraries(ellipse_tests PRIVATE perihelion)
  add_test(NAME eccentric_kepler COMMAND ellipse_tests)
  add_executable(scene_tests app/tests/scene_tests.cpp)
  target_link_libraries(scene_tests PRIVATE orbital_scene)
  add_test(NAME playback_clock COMMAND scene_tests clock)
  add_test(NAME timeline_replay COMMAND scene_tests timeline)
  add_test(NAME hundred_orbit_replay COMMAND scene_tests long)
  add_test(NAME orbit_setting_replay COMMAND scene_tests elements)
  add_test(NAME multibody_replay COMMAND scene_tests many)
  add_test(NAME snapshot_roundtrip COMMAND scene_tests snapshot)
  add_test(NAME camera_projection COMMAND scene_tests camera)
  add_executable(nbody_tests engine/tests/nbody.cpp)
  target_link_libraries(nbody_tests PRIVATE perihelion)
  add_test(NAME mutual_gravity COMMAND nbody_tests)
  add_executable(engine_tests engine/tests/binary_tests.cpp)
  target_link_libraries(engine_tests PRIVATE perihelion)
  add_test(NAME binary_forces COMMAND engine_tests forces)
  add_test(NAME verlet_step COMMAND engine_tests integration)
  add_test(NAME isolated_simulations COMMAND engine_tests independence)
  add_executable(initial_tests "${study}/tests/initial.cpp")
  target_link_libraries(initial_tests PRIVATE perihelion)
  add_test(NAME circular_start COMMAND initial_tests)
  add_test(NAME output_cadence COMMAND "${Python3_EXECUTABLE}"
    "${study}/tests/recording.py" $<TARGET_FILE:orbit01>)
  add_test(NAME circular_accuracy COMMAND "${Python3_EXECUTABLE}"
    "${study}/tests/accuracy.py" $<TARGET_FILE:orbit01>)
endif()

add_custom_target(solar_report
  COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/solar.py"
          $<TARGET_FILE:solar01> $<TARGET_FILE:epoch01> --baseline --output "${study}/outputs/solar"
  COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/solar.py"
          $<TARGET_FILE:solar01> $<TARGET_FILE:epoch01> --output "${study}/outputs/lunar"
  DEPENDS solar01 epoch01
  VERBATIM)

add_custom_target(demo01
  COMMAND $<TARGET_FILE:orbit01> "${study}/outputs"
  COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/measure.py"
  COMMAND "${Python3_EXECUTABLE}" "${study}/analysis/plot.py"
  DEPENDS orbit01
  VERBATIM)

if(APPLE)
  enable_language(OBJCXX)
  set(CMAKE_OBJCXX_STANDARD 20)
  set(CMAKE_OBJCXX_STANDARD_REQUIRED YES)
  add_library(mac_map app/display.mm app/atlas.mm app/station.mm app/fleet.mm app/mission_control.mm app/lunar.mm app/spacecraft.mm app/maneuver.mm
              app/ground.mm app/mission.mm app/spheres.cpp app/snapshot_file.mm app/checkpoint.mm
              app/history.mm app/transport.mm app/pause_menu.mm
              app/builder.mm app/aviation.mm app/cockpit.mm app/aircraft_models.cpp app/attached.cpp app/placement.mm app/clearance.cpp app/tracking.mm app/map_models.mm app/lab.mm
              app/spaceport.mm app/flight_map.mm app/mesh.cpp app/models.cpp app/landscape.mm app/raster.cpp app/world.cpp app/gpu.mm
              app/effects.cpp app/weather.cpp app/lighting.cpp app/orbital_flight.mm)
  target_link_libraries(mac_map PUBLIC solar_snapshot "-framework AppKit" "-framework UniformTypeIdentifiers" "-framework CoreGraphics" "-framework Metal")
  target_compile_options(mac_map PUBLIC -Wall -Wextra "$<$<COMPILE_LANGUAGE:OBJCXX>:-fobjc-arc>")
  if(BUILD_TESTING)
    add_executable(flight_film EXCLUDE_FROM_ALL app/tests/flight_film.mm)
    target_link_libraries(flight_film PRIVATE mac_map "-framework AVFoundation" "-framework CoreVideo" "-framework CoreMedia")
    add_executable(graphics_tests app/tests/graphics.mm)
    target_link_libraries(graphics_tests PRIVATE mac_map)
    add_test(NAME graphics_pipeline COMMAND graphics_tests)
    add_executable(render_tests app/tests/render.mm)
    add_executable(center_tests app/tests/center.mm)
    target_link_libraries(center_tests PRIVATE mac_map)
    add_test(NAME space_center COMMAND center_tests)
    add_executable(tracking_tests app/tests/tracking.mm)
    target_link_libraries(tracking_tests PRIVATE mac_map)
    add_test(NAME continuous_tracking COMMAND tracking_tests)
    add_executable(clearance_tests app/tests/clearance.cpp)
    target_link_libraries(clearance_tests PRIVATE mac_map)
    add_test(NAME part_clearance COMMAND clearance_tests)
    foreach(check IN ITEMS articulation lab orbit_control recovery station fleet construction outpost pause_menu flight_keys)
      add_executable(${check}_tests app/tests/${check}.mm)
      target_link_libraries(${check}_tests PRIVATE mac_map)
      add_test(NAME ${check} COMMAND ${check}_tests)
    endforeach()
    add_executable(resume_tests app/tests/resume.mm)
    target_link_libraries(resume_tests PRIVATE mac_map)
    add_test(NAME resume_write COMMAND resume_tests write)
    add_test(NAME resume_reopen COMMAND resume_tests read)
    set_tests_properties(resume_write PROPERTIES FIXTURES_SETUP flight_archive)
    set_tests_properties(resume_reopen PROPERTIES FIXTURES_REQUIRED flight_archive)
    target_link_libraries(render_tests PRIVATE mac_map)
    add_test(NAME map_render COMMAND render_tests)
    add_test(NAME orbit_editor COMMAND render_tests edit)
    add_test(NAME body_editor COMMAND render_tests add)
    add_test(NAME lunar_geometry COMMAND render_tests geometry)
    add_test(NAME solar_files COMMAND render_tests solar-files)
    add_test(NAME lunar_map COMMAND render_tests lunar)
    add_test(NAME solar_map COMMAND render_tests atlas)
    add_test(NAME spacecraft_map COMMAND render_tests craft)
    add_test(NAME flight_controls COMMAND render_tests flight)
    add_test(NAME continuous_flight COMMAND render_tests continuous)
    add_test(NAME snapshot_file COMMAND render_tests file)
  endif()
  add_executable(PerihelionApp MACOSX_BUNDLE app/main.mm app/Perihelion.icns)
  set_source_files_properties(app/Perihelion.icns PROPERTIES MACOSX_PACKAGE_LOCATION Resources)
  set_target_properties(PerihelionApp PROPERTIES
    OUTPUT_NAME "Perihelion"
    MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/app/Info.plist.in"
    MACOSX_BUNDLE_BUNDLE_NAME "Perihelion"
    MACOSX_BUNDLE_ICON_FILE "Perihelion.icns"
    MACOSX_BUNDLE_GUI_IDENTIFIER "com.doriandynamics.perihelion"
    MACOSX_BUNDLE_BUNDLE_VERSION "${PROJECT_VERSION}"
    MACOSX_BUNDLE_SHORT_VERSION_STRING "${PROJECT_VERSION}")
  target_link_libraries(PerihelionApp PRIVATE mac_map)
  add_custom_command(TARGET PerihelionApp POST_BUILD
    COMMAND /usr/bin/codesign --force --sign - "$<TARGET_BUNDLE_DIR:PerihelionApp>"
    VERBATIM)
  install(TARGETS PerihelionApp BUNDLE DESTINATION .)
endif()
