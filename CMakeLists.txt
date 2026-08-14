cmake_minimum_required(VERSION 3.16)
project(rotor_dynamics VERSION 0.1.0 LANGUAGES C)

option(RD_BUILD_TESTS "Build rotorDynamics tests" ON)
option(RD_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

add_library(rotor_dynamics STATIC
    src/cfd_observation.c
    src/rotor_model.c
    src/system_identification.c
)
add_library(rotorDynamics::rotor_dynamics ALIAS rotor_dynamics)

target_include_directories(rotor_dynamics
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_compile_features(rotor_dynamics PUBLIC c_std_11)
target_compile_options(rotor_dynamics PRIVATE
    $<$<C_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic;-Werror>
)
target_link_libraries(rotor_dynamics PUBLIC m)

if(RD_ENABLE_SANITIZERS AND CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(rotor_dynamics PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(rotor_dynamics PUBLIC -fsanitize=address,undefined)
endif()

if(RD_BUILD_TESTS)
    enable_testing()
    add_executable(rotor_dynamics_tests tests/test_rotor_dynamics.c)
    target_link_libraries(rotor_dynamics_tests PRIVATE rotorDynamics::rotor_dynamics)
    target_compile_options(rotor_dynamics_tests PRIVATE
        $<$<C_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic;-Werror>
    )
    add_test(NAME rotor_dynamics_tests COMMAND rotor_dynamics_tests)
endif()
