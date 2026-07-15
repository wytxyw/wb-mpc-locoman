# cmake_minimum_required(VERSION 3.10)
# project(CompiledSolver)

# # Set C and C++ standards
# set(CMAKE_C_STANDARD 99)
# set(CMAKE_CXX_STANDARD 17)

# # Find required packages
# find_library(FATROP_LIB fatrop REQUIRED)
# find_library(BLASFEO_LIB blasfeo REQUIRED)

# # Add blasfeo include directory (adjust path as necessary)
# include_directories(/opt/blasfeo/include)

# # Add the source file
# set(SOURCE_FILE solver_function.c)

# # Create the shared library
# add_library(solver_function SHARED ${SOURCE_FILE})

# # Link the libraries
# target_link_libraries(solver_function PRIVATE ${FATROP_LIB} ${BLASFEO_LIB})

# # Compilation flags
# target_compile_options(solver_function PRIVATE -O3 -fPIC)

# # Install the shared library
# install(TARGETS solver_function LIBRARY DESTINATION lib)

cmake_minimum_required(VERSION 3.18)

project(CompiledSolver LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 必须先激活 Conda 环境
if(NOT DEFINED ENV{CONDA_PREFIX})
    message(FATAL_ERROR
        "CONDA_PREFIX is not defined. Activate the Conda environment first."
    )
endif()

set(CONDA_PREFIX "$ENV{CONDA_PREFIX}")

message(STATUS "Using Conda prefix: ${CONDA_PREFIX}")

# 只在当前 Conda 环境中查找，避免错误地混入 /usr/local 下的其他版本
find_library(
    FATROP_LIB
    NAMES fatrop
    PATHS "${CONDA_PREFIX}/lib"
    NO_DEFAULT_PATH
    REQUIRED
)

find_library(
    BLASFEO_LIB
    NAMES blasfeo
    PATHS "${CONDA_PREFIX}/lib"
    NO_DEFAULT_PATH
    REQUIRED
)

find_path(
    FATROP_INCLUDE_DIR
    NAMES
        fatrop/ocp/OCPCInterface.h
        fatrop/fatrop.hpp
    PATHS "${CONDA_PREFIX}/include"
    NO_DEFAULT_PATH
    REQUIRED
)

find_path(
    BLASFEO_INCLUDE_DIR
    NAMES blasfeo.h
    PATHS "${CONDA_PREFIX}/include"
    NO_DEFAULT_PATH
    REQUIRED
)

message(STATUS "Fatrop library: ${FATROP_LIB}")
message(STATUS "BLASFEO library: ${BLASFEO_LIB}")
message(STATUS "Fatrop include: ${FATROP_INCLUDE_DIR}")
message(STATUS "BLASFEO include: ${BLASFEO_INCLUDE_DIR}")

set(SOURCE_FILE solver_function.c)

if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${SOURCE_FILE}")
    message(FATAL_ERROR
        "${SOURCE_FILE} not found in ${CMAKE_CURRENT_SOURCE_DIR}"
    )
endif()

add_library(solver_function SHARED "${SOURCE_FILE}")

target_include_directories(
    solver_function
    PRIVATE
        "${FATROP_INCLUDE_DIR}"
        "${BLASFEO_INCLUDE_DIR}"
)

target_link_libraries(
    solver_function
    PRIVATE
        "${FATROP_LIB}"
        "${BLASFEO_LIB}"
)

target_compile_options(
    solver_function
    PRIVATE
        -O3
)

# 使复制后的 libsolver_function.so 仍能找到 Conda 中的依赖库
set_target_properties(
    solver_function
    PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        LINKER_LANGUAGE CXX
        BUILD_RPATH "${CONDA_PREFIX}/lib"
        INSTALL_RPATH "${CONDA_PREFIX}/lib"
)

install(
    TARGETS solver_function
    LIBRARY DESTINATION lib
)