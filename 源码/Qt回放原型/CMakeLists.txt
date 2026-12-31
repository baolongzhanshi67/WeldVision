cmake_minimum_required(VERSION 3.21)
project(WeldReplay LANGUAGES CXX)

find_package(Qt6 REQUIRED COMPONENTS Widgets Concurrent Network)
set(OPENCV_SDK "D:/opencv/opencv/build" CACHE PATH "OpenCV Windows SDK build directory")
set(WELD_REPLAY_EXECUTABLE "WeldVision" CACHE STRING "Built executable name")
set(GALAXY_DEVELOPMENT_DEFAULT "$ENV{GALAXY_SDK_DEVELOPMENT}")
if(NOT GALAXY_DEVELOPMENT_DEFAULT)
    set(GALAXY_DEVELOPMENT_DEFAULT "D:/GalaxySDK/Development")
endif()
set(GALAXY_DEVELOPMENT "${GALAXY_DEVELOPMENT_DEFAULT}" CACHE PATH "Galaxy SDK Development directory")
file(TO_CMAKE_PATH "${GALAXY_DEVELOPMENT}" GALAXY_DEVELOPMENT)
set(GALAXY_SHARED "${CMAKE_CURRENT_SOURCE_DIR}/../C++练习/大恒SDK共用")

add_executable(WeldReplay WIN32
    main.cpp
    trace_view.cpp
    replay_data.cpp
    weld_start.cpp
    laser_regions.cpp
    run_log.cpp
    robot_reader.cpp
    robot_panel.cpp
    transfer_panel.cpp
    trajectory_link.cpp
    live_experiment.cpp
    live_panel.cpp
    path_panel.cpp
    trajectory_plan.cpp
    plan_panel.cpp
    cloud_panel.cpp
    groove.cpp
    groove_panel.cpp
    vertical_cloud.cpp
    profiles.cpp
    camera_calibration.cpp
    calibration_parts.cpp
    intrinsic_fit.cpp
    intrinsic_dialog.cpp
    split_dialog.cpp
    split_plane.cpp
    plane_fit.cpp
    hand_eye.cpp
    base_sync.cpp
    seam_end.cpp
    corner_end.cpp
    seam_line.cpp
    corner_panel.cpp
    sync_panel.cpp
    eye_dialog.cpp
    tracking_report.cpp
    "${GALAXY_SHARED}/GalaxyCapture.cpp"
)
set_target_properties(WeldReplay PROPERTIES OUTPUT_NAME "${WELD_REPLAY_EXECUTABLE}")
target_compile_features(WeldReplay PRIVATE cxx_std_17)
target_compile_definitions(WeldReplay PRIVATE NOMINMAX WELD_CAPTURE_TIMING)
target_compile_options(WeldReplay PRIVATE /utf-8 /Zc:__cplusplus /permissive-)
target_include_directories(WeldReplay PRIVATE "${GALAXY_SHARED}" "${GALAXY_DEVELOPMENT}/C++ SDK/inc" "${OPENCV_SDK}/include")
target_link_options(WeldReplay PRIVATE /DELAYLOAD:GxIAPICPPEx.dll)
target_link_libraries(WeldReplay PRIVATE Qt6::Widgets Qt6::Concurrent Qt6::Network delayimp
    "${GALAXY_DEVELOPMENT}/C++ SDK/lib/x64/GxIAPICPPEx.lib"
    "${OPENCV_SDK}/x64/vc15/lib/opencv_world450.lib"
)

option(WELD_BUILD_CHECKS "Build offline entry checks" OFF)
if(WELD_BUILD_CHECKS)
    add_executable(EntryChecks entry_checks.cpp replay_data.cpp weld_start.cpp laser_regions.cpp plane_fit.cpp camera_calibration.cpp hand_eye.cpp base_sync.cpp seam_end.cpp tracking_report.cpp trajectory_link.cpp)
    target_compile_features(EntryChecks PRIVATE cxx_std_17)
    target_sources(EntryChecks PRIVATE groove.cpp groove_checks.cpp)
    target_sources(EntryChecks PRIVATE corner_end.cpp seam_line.cpp corner_checks.cpp trajectory_plan.cpp plan_checks.cpp calibration_parts.cpp vertical_cloud.cpp vertical_checks.cpp intrinsic_fit.cpp split_plane.cpp)
    target_compile_options(EntryChecks PRIVATE /utf-8 /Zc:__cplusplus /permissive-)
    target_include_directories(EntryChecks PRIVATE "${OPENCV_SDK}/include")
    target_link_libraries(EntryChecks PRIVATE Qt6::Core Qt6::Network "${OPENCV_SDK}/x64/vc15/lib/opencv_world450.lib")
endif()
