# --- This was made by Claude --- #

cmake_minimum_required(VERSION 3.10.0)
project(aero_sim VERSION 1.0.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(dependencies OpenGL::GL glfw GLEW::GLEW)

find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)
find_package(GLEW REQUIRED)

add_executable(
    aero_sim
    src/main.cpp 
    src/engine/engine.cpp 
    src/engine/shader.cpp 
    src/engine/mesh.cpp
    src/engine/objloader.cpp
    src/engine/body.cpp
    src/engine/object.cpp
    src/engine/grid.cpp
    src/engine/camera.cpp
    src/engine/particles.cpp
    src/engine/trianglegrid.cpp
    src/engine/trails.cpp
    src/engine/flowview.cpp
    src/engine/simulation.cpp
    src/engine/config.cpp
    )
target_include_directories(aero_sim PRIVATE src)
target_compile_definitions(aero_sim PRIVATE ROOT_DIR="${CMAKE_SOURCE_DIR}/")
target_link_libraries(aero_sim PRIVATE ${dependencies})

add_custom_target(run COMMAND aero_sim DEPENDS aero_sim)
