cmake_minimum_required(VERSION 3.16)
project(aether_physics VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Threads REQUIRED)

set(AETHER_SOURCES
    src/core/thread_pool.cpp
    src/dynamics/collision.cpp
    src/dynamics/joints.cpp
    src/dynamics/world.cpp
    src/fluids/lbm.cpp
    src/fluids/navier_stokes.cpp
    src/fluids/aerodynamics.cpp
    src/thermo/gas.cpp
    src/thermo/engine_sim.cpp
    src/c_api/aether_c.cpp
)

add_library(aether STATIC ${AETHER_SOURCES})
target_include_directories(aether PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(aether PUBLIC Threads::Threads)

add_library(aether_shared SHARED ${AETHER_SOURCES})
set_target_properties(aether_shared PROPERTIES OUTPUT_NAME aether)
target_include_directories(aether_shared PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(aether_shared PUBLIC Threads::Threads)

option(AETHER_BUILD_TESTS "Build Aether tests" ON)
option(AETHER_BUILD_EXAMPLES "Build Aether examples" ON)

if(AETHER_BUILD_TESTS)
    enable_testing()
    foreach(t test_math_dynamics test_fluids test_thermo_engine)
        add_executable(${t} tests/${t}.cpp)
        target_link_libraries(${t} PRIVATE aether)
        add_test(NAME ${t} COMMAND ${t})
    endforeach()
endif()

if(AETHER_BUILD_EXAMPLES)
    add_executable(car_wind_tunnel examples/car_wind_tunnel.cpp)
    target_link_libraries(car_wind_tunnel PRIVATE aether)
    add_executable(inline4_engine examples/inline4_engine.cpp)
    target_link_libraries(inline4_engine PRIVATE aether)
endif()
