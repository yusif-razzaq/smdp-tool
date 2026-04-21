file(GLOB_RECURSE SMDP_SOURCE_CODE *.cpp)
add_library(smdp SHARED ${SMDP_SOURCE_CODE})
target_link_libraries(smdp ${SUPERLU_LIBRARIES} ${OMPL_LIBRARY})
