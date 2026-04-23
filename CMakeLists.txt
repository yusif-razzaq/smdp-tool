cmake_minimum_required(VERSION 3.10)

project(smdp_tool LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

file(GLOB SMDP_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/smdp/*.cpp")

add_library(smdp STATIC ${SMDP_SOURCES})
target_include_directories(smdp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(synthesis ${CMAKE_CURRENT_SOURCE_DIR}/synthesis.cpp)
target_link_libraries(synthesis PRIVATE smdp)
target_include_directories(synthesis PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(modelChecking ${CMAKE_CURRENT_SOURCE_DIR}/modelChecking.cpp)
target_link_libraries(modelChecking PRIVATE smdp)
target_include_directories(modelChecking PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
