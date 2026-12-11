cmake_minimum_required(VERSION 3.16)
project(nogravity_physics VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Threads REQUIRED)

set(NOGRAVITY_SOURCES
    src/core/thread_pool.cpp
    src/dynamics/collision.cpp
    src/dynamics/joints.cpp
    src/dynamics/world.cpp
    src/fluids/lbm.cpp
    src/fluids/navier_stokes.cpp
    src/fluids/aerodynamics.cpp
    src/thermo/gas.cpp
    src/thermo/engine_sim.cpp
    src/c_api/nogravity_c.cpp
)

add_library(nogravity STATIC ${NOGRAVITY_SOURCES})
target_include_directories(nogravity PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(nogravity PUBLIC Threads::Threads)

add_library(nogravity_shared SHARED ${NOGRAVITY_SOURCES})
set_target_properties(nogravity_shared PROPERTIES OUTPUT_NAME nogravity)
target_include_directories(nogravity_shared PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(nogravity_shared PUBLIC Threads::Threads)

option(NOGRAVITY_BUILD_TESTS "Build NoGravity tests" ON)
option(NOGRAVITY_BUILD_EXAMPLES "Build NoGravity examples" ON)

if(NOGRAVITY_BUILD_TESTS)
    enable_testing()
    foreach(t test_math_dynamics test_fluids test_thermo_engine)
        add_executable(${t} tests/${t}.cpp)
        target_link_libraries(${t} PRIVATE nogravity)
        add_test(NAME ${t} COMMAND ${t})
    endforeach()
endif()

if(NOGRAVITY_BUILD_EXAMPLES)
    add_executable(car_wind_tunnel examples/car_wind_tunnel.cpp)
    target_link_libraries(car_wind_tunnel PRIVATE nogravity)
    add_executable(inline4_engine examples/inline4_engine.cpp)
    target_link_libraries(inline4_engine PRIVATE nogravity)
endif()
