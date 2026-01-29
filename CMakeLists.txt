cmake_minimum_required(VERSION 3.10)
project(grasp_opti CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Eigen3
find_package (Eigen3 3.3 REQUIRED NO_MODULE)
include_directories(${EIGEN_INCLUDE_DIR} include)


# yaml-cpp
find_package(yaml-cpp REQUIRED)
include_directories(${YAML_CPP_INCLUDE_DIRS})

# Grasp class is divided into 3 diferent .cpp files
set(GRASP_SRC
    src/grasp_class/grasp_io.cpp
    src/grasp_class/grasp_math.cpp
    src/grasp_class/grasp_optimization.cpp
)

# Find OpenMP
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    message(STATUS "Found OpenMP")

    # add_executable(example_grasp src/example_grasp.cpp ${GRASP_SRC})
    # target_link_libraries (example_grasp Eigen3::Eigen yaml-cpp OpenMP::OpenMP_CXX)
    
    add_executable(simple_example src/simple_example.cpp ${GRASP_SRC})
    target_link_libraries (simple_example Eigen3::Eigen yaml-cpp OpenMP::OpenMP_CXX)
    
else()
    message(WARNING "OpenMP not found. The project will be built without parallel OpenMP support.")

    # add_executable(example_grasp src/example_grasp.cpp ${GRASP_SRC})
    # target_link_libraries (example_grasp Eigen3::Eigen yaml-cpp)
    
    add_executable(simple_example src/simple_example.cpp ${GRASP_SRC})
    target_link_libraries (simple_example Eigen3::Eigen yaml-cpp)
    

endif()
