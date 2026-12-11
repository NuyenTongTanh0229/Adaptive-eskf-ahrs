cmake_minimum_required(VERSION 3.10)
project(FUSIONC VERSION 0.1.0 LANGUAGES C)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
option(FUSION_BUILD_APP "Build PC experiment applications" ON)
option(FUSION_BUILD_EMBEDDED_EXAMPLE "Build embedded callback integration" ON)

# Portable filter: no dataset, filesystem, HAL or report dependency.
add_library(fusion STATIC
    src/core/Eskf.c
    src/core/adaptive_noise.c
    src/config/fusion_options.c
    src/math/utils_math.c
    src/pipeline/fusion_pipeline.c
    src/pipeline/fusion_calibration.c
)
target_compile_features(fusion PUBLIC c_std_11)
set_target_properties(fusion PROPERTIES C_EXTENSIONS OFF)
target_include_directories(fusion PUBLIC
    src src/core src/math src/config src/pipeline
)
if(UNIX)
    target_link_libraries(fusion PUBLIC m)
endif()

if(FUSION_BUILD_APP)
    set(EXPERIMENT_COMMON app/run_experiment/common)
    add_library(experiment_io STATIC
        ${EXPERIMENT_COMMON}/options_file.c
        ${EXPERIMENT_COMMON}/calibration_file.c
        ${EXPERIMENT_COMMON}/dataset_csv.c
    )
    target_include_directories(experiment_io PUBLIC ${EXPERIMENT_COMMON})
    target_link_libraries(experiment_io PUBLIC fusion)
    add_executable(fusion_replay ${EXPERIMENT_COMMON}/replay.c)
    add_executable(fusion_cli ${EXPERIMENT_COMMON}/check_config.c)
    foreach(app_target fusion_replay fusion_cli)
        target_link_libraries(${app_target} PRIVATE experiment_io)
        set_target_properties(${app_target} PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    endforeach()
endif()

if(FUSION_BUILD_EMBEDDED_EXAMPLE)
    add_library(fusion_embedded STATIC app/embed/fusion_task.c)
    target_include_directories(fusion_embedded PUBLIC app/embed)
    target_link_libraries(fusion_embedded PUBLIC fusion)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(test_heading_weight tests/test_heading_weight.c
        src/core/adaptive_noise.c src/config/fusion_options.c src/math/utils_math.c)
    target_include_directories(test_heading_weight PRIVATE src/core src/config src/math)
    target_link_libraries(test_heading_weight PRIVATE m)
    add_test(NAME heading_weight COMMAND test_heading_weight)
    add_executable(test_noise_window tests/test_noise_window.c
        src/core/Eskf.c src/config/fusion_options.c src/math/utils_math.c)
    target_include_directories(test_noise_window PRIVATE src/core src/config src/math)
    target_link_libraries(test_noise_window PRIVATE m)
    add_test(NAME noise_window COMMAND test_noise_window)
    foreach(check motion_bias filter_contract)
        add_executable(test_${check} tests/test_${check}.c)
        target_link_libraries(test_${check} PRIVATE fusion)
        add_test(NAME ${check} COMMAND test_${check})
    endforeach()
    add_executable(test_parameter_policy tests/test_parameter_policy.c
        app/run_experiment/common/options_file.c)
    target_include_directories(test_parameter_policy PRIVATE app/run_experiment/common)
    target_link_libraries(test_parameter_policy PRIVATE fusion)
    add_test(NAME parameter_policy COMMAND test_parameter_policy)
    add_executable(test_chi_square tests/test_chi_square.c)
    target_link_libraries(test_chi_square PRIVATE fusion)
    add_test(NAME chi_square COMMAND test_chi_square)
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME dof COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/app/run_experiment/common/test_dof.py)
    add_test(NAME broad_experiment_report COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/app/run_experiment/app_broad/test_experiment_report.py)
    add_test(NAME application_reports COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/app/test_app.py)
    add_test(NAME oxiod_reference COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/app/run_experiment/app_oxiod/test_reference_alignment.py)
    foreach(check parameter_config learning frames eskf_geometry comparison_data)
        if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_${check}.py")
            add_test(NAME ${check} COMMAND ${Python3_EXECUTABLE} -B
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_${check}.py)
        endif()
    endforeach()
    if(FUSION_BUILD_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_experiment_apps.py")
        add_test(NAME experiment_apps COMMAND ${Python3_EXECUTABLE} -B
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_experiment_apps.py
            $<TARGET_FILE:fusion_replay>)
    endif()
endif()
