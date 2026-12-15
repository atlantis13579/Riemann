cmake_minimum_required(VERSION 3.20)
project(Riemann)

option(RIEMANN_ENABLE_CUDA "Build the optional CUDA solver backends" ON)
option(RIEMANN_ENABLE_COMPUTE_SHADER "Build the DirectCompute solver backends" ON)
option(RIEMANN_ENABLE_METAL "Build the Metal solver backends" ON)

set(RIEMANN_CUDA_AVAILABLE OFF)
set(RIEMANN_CUDA_TOOLKIT_ONLY OFF)
if(RIEMANN_ENABLE_CUDA)
    include(CheckLanguage)
    check_language(CUDA)
    if(CMAKE_CUDA_COMPILER)
        enable_language(CUDA)
        set(RIEMANN_CUDA_AVAILABLE ON)
        if(NOT CMAKE_CUDA_ARCHITECTURES)
            # CUDA 13 no longer emits device code for older GPUs by default.
            # Include native binaries for the supported Turing-through-Ada
            # generations so execution does not depend on driver-side PTX JIT.
            if(CMAKE_CUDA_COMPILER_VERSION VERSION_GREATER_EQUAL 13.0)
                set(CMAKE_CUDA_ARCHITECTURES "75;80;86;89")
            endif()
        endif()
        message(STATUS "CUDA solver backends enabled")
    else()
        find_package(CUDAToolkit QUIET)
        if(CUDAToolkit_FOUND AND CUDAToolkit_NVCC_EXECUTABLE)
            set(RIEMANN_CUDA_AVAILABLE ON)
            set(RIEMANN_CUDA_TOOLKIT_ONLY ON)
            message(STATUS "CUDA standalone toolkit backends enabled")
        else()
            message(STATUS "CUDA compiler not found; building without CUDA solver backends")
        endif()
    endif()
endif()

if(NOT MSVC)
    set(CMAKE_CXX_STANDARD 14)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_CONFIGURATION_TYPES Debug Release CACHE STRING "Supported configurations" FORCE)
endif()

get_filename_component(RIEMANN_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${RIEMANN_ROOT_DIR}/Binaries/$<CONFIG>")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${RIEMANN_ROOT_DIR}/Binaries/$<CONFIG>")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${RIEMANN_ROOT_DIR}/Binaries/$<CONFIG>")

if(MSVC)
    add_compile_options("$<$<NOT:$<COMPILE_LANGUAGE:CUDA>>:/W3>")
    add_compile_options("$<$<NOT:$<COMPILE_LANGUAGE:CUDA>>:/MP>")
else()
    add_compile_options(
        "$<$<NOT:$<COMPILE_LANGUAGE:CUDA>>:-Wall>"
        "$<$<NOT:$<COMPILE_LANGUAGE:CUDA>>:-Wextra>"
        "$<$<NOT:$<COMPILE_LANGUAGE:CUDA>>:-Wpedantic>"
    )
endif()

file(GLOB_RECURSE RIEMANN_SOURCES CONFIGURE_DEPENDS
    "${RIEMANN_ROOT_DIR}/Src/*.cpp"
    "${RIEMANN_ROOT_DIR}/Src/*.cc"
    "${RIEMANN_ROOT_DIR}/Src/*.c"
)
if(MSVC)
    # Debug instantiations of the world checkpoint records exceed the standard COFF section limit.
    set_property(SOURCE "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/PhysicsWorld.cpp" APPEND PROPERTY COMPILE_OPTIONS /bigobj)
endif()
# These methods are implemented in PhysicsWorld.cpp, as in the native projects.
list(REMOVE_ITEM RIEMANN_SOURCES
    "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/AerodynamicsWorld.cpp")
set(RIEMANN_ROBOTICS_DIR "${RIEMANN_ROOT_DIR}/Src/Modules/Robotics")
list(REMOVE_ITEM RIEMANN_SOURCES
    "${RIEMANN_ROBOTICS_DIR}/RobotDemo.cpp"
    "${RIEMANN_ROBOTICS_DIR}/RoboticsTraining.cpp"
    "${RIEMANN_ROBOTICS_DIR}/RoboticsTrainingController.cpp")

if(RIEMANN_CUDA_AVAILABLE AND NOT RIEMANN_CUDA_TOOLKIT_ONLY)
    list(APPEND RIEMANN_SOURCES
        "${RIEMANN_ROOT_DIR}/Src/Solver/LCPSolverCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Fluid/FluidBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Fluid/AerodynamicsBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Solver/PBDBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/SnowBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/SandBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/PhaseChangeBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/RigidSweepCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/RigidBatchCUDA.cu"
    )
    # Keep contact projection arithmetic consistent with the scalar/SIMD paths.
    set_source_files_properties("${RIEMANN_ROOT_DIR}/Src/Solver/PBDBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/SnowBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/SandBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/PhaseChangeBackendCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/RigidSweepCUDA.cu"
        "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/RigidBatchCUDA.cu"
        PROPERTIES COMPILE_OPTIONS "--fmad=false")
endif()

file(GLOB_RECURSE RIEMANN_HEADERS CONFIGURE_DEPENDS
    "${RIEMANN_ROOT_DIR}/Src/*.h"
    "${RIEMANN_ROOT_DIR}/Src/*.hpp"
    "${RIEMANN_ROOT_DIR}/Src/*.cuh"
    "${RIEMANN_ROOT_DIR}/Src/*.inl"
)
list(REMOVE_ITEM RIEMANN_HEADERS
    "${RIEMANN_ROBOTICS_DIR}/RoboticsTraining.h"
    "${RIEMANN_ROBOTICS_DIR}/RoboticsTrainingController.h")

file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS
    "${RIEMANN_ROOT_DIR}/Test/*.cpp"
    "${RIEMANN_ROOT_DIR}/Test/*.cc"
    "${RIEMANN_ROOT_DIR}/Test/*.c"
)
add_library(Riemann STATIC ${RIEMANN_SOURCES} ${RIEMANN_HEADERS})
if(WIN32 AND RIEMANN_ENABLE_COMPUTE_SHADER)
    target_compile_definitions(Riemann PUBLIC RIEMANN_ENABLE_COMPUTE_SHADER=1)
    target_link_libraries(Riemann PRIVATE d3d11 d3dcompiler dxgi dxguid)
endif()
if(APPLE AND RIEMANN_ENABLE_METAL)
    enable_language(OBJCXX)
    set(RIEMANN_METAL_SOURCES
        "${RIEMANN_ROOT_DIR}/Src/Solver/LCPSolverMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/Solver/PBDBackendMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/Fluid/FluidBackendMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/Fluid/AerodynamicsMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/SnowBackendMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/SandBackendMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/Continuum/PhaseChangeBackendMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/RigidSweepMetal.mm"
        "${RIEMANN_ROOT_DIR}/Src/RigidBodyDynamics/RigidBatchMetal.mm")
    target_sources(Riemann PRIVATE ${RIEMANN_METAL_SOURCES})
    set_source_files_properties(${RIEMANN_METAL_SOURCES} PROPERTIES COMPILE_FLAGS "-fobjc-arc")
    set_property(TARGET Riemann PROPERTY OBJCXX_STANDARD 14)
    target_compile_definitions(Riemann PUBLIC RIEMANN_ENABLE_METAL=1)
    find_library(RIEMANN_METAL_FRAMEWORK Metal REQUIRED)
    find_library(RIEMANN_FOUNDATION_FRAMEWORK Foundation REQUIRED)
    target_link_libraries(Riemann PRIVATE ${RIEMANN_METAL_FRAMEWORK} ${RIEMANN_FOUNDATION_FRAMEWORK})
endif()
if(RIEMANN_CUDA_AVAILABLE)
    # CUDA is part of the public solver API when the backend is compiled in.
    # Propagate the feature macro so callers and tests cannot reference CUDA
    # declarations in a non-CUDA build.
    target_compile_definitions(Riemann PUBLIC RIEMANN_ENABLE_CUDA=1)
    target_compile_definitions(Riemann PRIVATE RIEMANN_SNOW_CUDA=1)
    set_target_properties(Riemann PROPERTIES
        CUDA_STANDARD 14
        CUDA_STANDARD_REQUIRED ON
    )
    if(RIEMANN_CUDA_TOOLKIT_ONLY)
        set(RIEMANN_CUDA_ARCHITECTURES "75;86" CACHE STRING "CUDA real and virtual architectures")
        set(cuda_architecture_flags)
        foreach(architecture IN LISTS RIEMANN_CUDA_ARCHITECTURES)
            list(APPEND cuda_architecture_flags "--generate-code=arch=compute_${architecture},code=[sm_${architecture},compute_${architecture}]")
        endforeach()
        set(cuda_host_flags)
        if(MSVC)
            list(APPEND cuda_host_flags "-Xcompiler=$<IF:$<CONFIG:Debug>,/MDd,/MD>" "-Xcompiler=/EHsc")
        else()
            list(APPEND cuda_host_flags "-Xcompiler=-fPIC")
        endif()
        foreach(cuda_path Solver/LCPSolverCUDA Fluid/FluidBackendCUDA Fluid/AerodynamicsBackendCUDA Solver/PBDBackendCUDA Continuum/SnowBackendCUDA Continuum/SandBackendCUDA Continuum/PhaseChangeBackendCUDA RigidBodyDynamics/RigidSweepCUDA RigidBodyDynamics/RigidBatchCUDA)
            get_filename_component(cuda_name "${cuda_path}" NAME)
            set(cuda_object "${CMAKE_CURRENT_BINARY_DIR}/Cuda/$<CONFIG>/${cuda_name}${CMAKE_CXX_OUTPUT_EXTENSION}")
            add_custom_command(OUTPUT "${cuda_object}"
                COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/Cuda/$<CONFIG>"
                COMMAND "${CUDAToolkit_NVCC_EXECUTABLE}" --std=c++14 -O3 --fmad=false
                    ${cuda_architecture_flags} ${cuda_host_flags} -ccbin "${CMAKE_CXX_COMPILER}"
                    -DRIEMANN_ENABLE_CUDA=1 -DRIEMANN_SNOW_CUDA=1
                    "-I${RIEMANN_ROOT_DIR}/Src" -c "${RIEMANN_ROOT_DIR}/Src/${cuda_path}.cu" -o "${cuda_object}"
                DEPENDS "${RIEMANN_ROOT_DIR}/Src/${cuda_path}.cu" ${RIEMANN_HEADERS}
                VERBATIM)
            set_source_files_properties("${cuda_object}" PROPERTIES GENERATED TRUE EXTERNAL_OBJECT TRUE)
            target_sources(Riemann PRIVATE "${cuda_object}")
        endforeach()
        target_link_libraries(Riemann PRIVATE CUDA::cudart_static)
    endif()
endif()
if(MSVC)
    target_compile_definitions(Riemann PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

target_include_directories(Riemann PUBLIC 
    $<BUILD_INTERFACE:${RIEMANN_ROOT_DIR}/Src>
    $<INSTALL_INTERFACE:include>
)

set(RIEMANN_RENDERER_SOURCES
    "${RIEMANN_ROOT_DIR}/Renderer/RiemannRenderer.cpp"
    "${RIEMANN_ROOT_DIR}/Renderer/imgui.cpp"
)

set(RIEMANN_RENDERER_HEADERS
    "${RIEMANN_ROOT_DIR}/Renderer/ImguiInputQueue.h"
    "${RIEMANN_ROOT_DIR}/Renderer/RiemannRenderer.h"
    "${RIEMANN_ROOT_DIR}/Renderer/DensityVolume.h"
    "${RIEMANN_ROOT_DIR}/Renderer/DX11VolumeRenderer.h"
    "${RIEMANN_ROOT_DIR}/Renderer/DX11Renderer.h"
    "${RIEMANN_ROOT_DIR}/Renderer/MetalRenderer.h"
    "${RIEMANN_ROOT_DIR}/Renderer/imgui.h"
)

set(RIEMANN_RENDERER_SHADERS
    "${RIEMANN_ROOT_DIR}/Renderer/dx11_shader.hlsl"
    "${RIEMANN_ROOT_DIR}/Renderer/metal_shader.metal"
)
set_source_files_properties(${RIEMANN_RENDERER_SHADERS} PROPERTIES HEADER_FILE_ONLY TRUE)

if(WIN32)
    list(APPEND RIEMANN_RENDERER_SOURCES
        "${RIEMANN_ROOT_DIR}/Renderer/DX11Renderer.cpp"
        "${RIEMANN_ROOT_DIR}/Renderer/ImguiRenderDX11.cpp"
    )
    list(APPEND RIEMANN_RENDERER_HEADERS "${RIEMANN_ROOT_DIR}/Renderer/ImguiRenderDX11.h")
elseif(APPLE)
    enable_language(OBJCXX)
    list(APPEND RIEMANN_RENDERER_SOURCES "${RIEMANN_ROOT_DIR}/Renderer/MetalRenderer.cpp")
    set_source_files_properties("${RIEMANN_ROOT_DIR}/Renderer/MetalRenderer.cpp" PROPERTIES LANGUAGE OBJCXX)
endif()

if(WIN32)
    set(RIEMANN_RENDERER_LIBRARY_TYPE SHARED)
else()
    set(RIEMANN_RENDERER_LIBRARY_TYPE STATIC)
endif()

add_library(Renderer ${RIEMANN_RENDERER_LIBRARY_TYPE} ${RIEMANN_RENDERER_SOURCES} ${RIEMANN_RENDERER_HEADERS} ${RIEMANN_RENDERER_SHADERS})
if(WIN32)
    target_compile_definitions(Renderer PRIVATE RIEMANN_RENDERER_EXPORT IMGUI_EXPORT _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_definitions(Renderer PUBLIC RIEMANN_RENDERER_STATIC IMGUI_STATIC)
endif()
target_include_directories(Renderer PUBLIC
    ${RIEMANN_ROOT_DIR}
    ${RIEMANN_ROOT_DIR}/Src
)

if(WIN32)
    target_link_libraries(Renderer PRIVATE d3d11 d3dcompiler dxguid winmm comctl32 gdi32)
elseif(APPLE)
    find_library(METAL_FRAMEWORK Metal REQUIRED)
    find_library(QUARTZCORE_FRAMEWORK QuartzCore REQUIRED)
    find_library(COCOA_FRAMEWORK Cocoa REQUIRED)
    find_library(COREGRAPHICS_FRAMEWORK CoreGraphics REQUIRED)
    target_link_libraries(Renderer PRIVATE ${METAL_FRAMEWORK} ${QUARTZCORE_FRAMEWORK} ${COCOA_FRAMEWORK} ${COREGRAPHICS_FRAMEWORK})
endif()

set(RIEMANN_VIEWER_CORE_SOURCES
    "${RIEMANN_ROBOTICS_DIR}/RobotDemo.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/SnowDemo.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/SnowSurfaceBuilder.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/SolverPanel.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/MeshRenderer.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/MeshCuttingPanel.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/MeshSimplificationPanel.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/RenderThread.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/SceneWorld.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/BunnyPressDemo.cpp"
    "${RIEMANN_ROOT_DIR}/Viewer/Viewer.cpp"
)

set(RIEMANN_VIEWER_CORE_HEADERS
    "${RIEMANN_ROOT_DIR}/Viewer/SnowSurfaceBuilder.h"
    "${RIEMANN_ROOT_DIR}/Viewer/SolverPanel.h"
    "${RIEMANN_ROOT_DIR}/Viewer/MeshRenderer.h"
    "${RIEMANN_ROOT_DIR}/Viewer/MeshCuttingPanel.h"
    "${RIEMANN_ROOT_DIR}/Viewer/MeshSimplificationPanel.h"
    "${RIEMANN_ROOT_DIR}/Viewer/RenderThread.h"
    "${RIEMANN_ROOT_DIR}/Viewer/SceneWorld.h"
    "${RIEMANN_ROOT_DIR}/Viewer/Viewer.h"
)

add_executable(Test ${TEST_SOURCES})
if(MSVC)
    target_compile_definitions(Test PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_compile_options(Test PRIVATE $<$<CONFIG:Release>:/openmp>)
endif()

target_link_libraries(Test PRIVATE Riemann)

enable_testing()
set(RIEMANN_TEST_GROUPS
    Core
    ConstraintGraph
    ConstraintRegression
    FrictionPatches
    JointDrives
    Featherstone
    ReducedRagdollQueries
    ClothModel
    SurfaceCollision
    SurfaceContact
    TetrahedralMaterial
    TetrahedralAsset
    ProjectiveDynamics
    Stress
    Strands
    RigidAttachment
    SparseJointSpaceDynamics
    ContactPersistence
    ContactOffsets
    MeshContacts
    CollisionFiltering
    RuntimeDistanceField
    DistanceFieldCollision
    DistanceFieldMesh
    DistanceFieldSweeps
    FluidOptimization
    AerodynamicsIncompressible
    XPBD
    VoxelMesh
    GEMM
    Maths
    Collision
    CollisionPrimitive
    Geometry
    Destruction
    SIMD
    Matrix
    Optimization
)
foreach(TEST_GROUP IN LISTS RIEMANN_TEST_GROUPS)
    add_test(NAME ${TEST_GROUP} COMMAND Test ${TEST_GROUP})
    set_tests_properties(${TEST_GROUP} PROPERTIES WORKING_DIRECTORY "${RIEMANN_ROOT_DIR}")
endforeach()

target_include_directories(Test PRIVATE
    ${RIEMANN_ROOT_DIR}/Src
    ${RIEMANN_ROOT_DIR}/Test
)

if(WIN32)
    # Windows
    set_property(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT Test)

    add_executable(Viewer WIN32
        ${RIEMANN_VIEWER_CORE_SOURCES}
        ${RIEMANN_VIEWER_CORE_HEADERS}
        "${RIEMANN_ROOT_DIR}/Viewer/WinApplication.cpp"
    )
    set_target_properties(Viewer PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    target_compile_definitions(Viewer PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_include_directories(Viewer PRIVATE
        ${RIEMANN_ROOT_DIR}
        ${RIEMANN_ROOT_DIR}/Src
    )
    target_link_libraries(Viewer PRIVATE
        d3d11
        d3dcompiler
        dxguid
        winmm
        comctl32
        shell32
        ws2_32
        Renderer
        Riemann
    )
    target_sources(Viewer PRIVATE
        "${RIEMANN_ROBOTICS_DIR}/RoboticsTraining.cpp"
        "${RIEMANN_ROBOTICS_DIR}/RoboticsTrainingController.cpp")
    target_compile_definitions(Viewer PRIVATE RIEMANN_ROBOTICS_TRAINING=1)
    
    # Visual Studio
    set_property(TARGET Test PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:Test>")

elseif(APPLE)
    # macOS
    set_target_properties(Riemann PROPERTIES
        XCODE_ATTRIBUTE_CLANG_CXX_LANGUAGE_STANDARD "c++17"
        XCODE_ATTRIBUTE_CLANG_CXX_LIBRARY "libc++"
    )

    # Cocoa/CAMetalLayer shell around WorldViewer and the Metal renderer.
    add_executable(Viewer MACOSX_BUNDLE
        ${RIEMANN_VIEWER_CORE_SOURCES}
        ${RIEMANN_VIEWER_CORE_HEADERS}
        "${RIEMANN_ROOT_DIR}/Viewer/MacApplication.mm"
    )
    set_target_properties(Viewer PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        OBJCXX_STANDARD 17
        MACOSX_BUNDLE_BUNDLE_NAME "Riemann Viewer"
        MACOSX_BUNDLE_GUI_IDENTIFIER "com.riemann.viewer"
        MACOSX_BUNDLE_BUNDLE_VERSION "1.0"
        MACOSX_BUNDLE_SHORT_VERSION_STRING "1.0"
        MACOSX_BUNDLE_INFO_STRING "Riemann physics viewer"
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/Mac/MacBundleInfo.plist.in"
    )
    target_include_directories(Viewer PRIVATE
        ${RIEMANN_ROOT_DIR}
        ${RIEMANN_ROOT_DIR}/Src
    )
    target_link_libraries(Viewer PRIVATE
        Renderer
        Riemann
        ${METAL_FRAMEWORK}
        ${QUARTZCORE_FRAMEWORK}
        ${COCOA_FRAMEWORK}
        ${COREGRAPHICS_FRAMEWORK}
    )

elseif(UNIX)
    # Linux
    target_compile_options(Riemann PRIVATE -fPIC)
endif()

source_group(TREE "${RIEMANN_ROOT_DIR}/Src" PREFIX "Source Files" FILES ${RIEMANN_SOURCES} ${RIEMANN_HEADERS})
source_group(TREE "${RIEMANN_ROOT_DIR}/Test" PREFIX "Test Files" FILES ${TEST_SOURCES})
source_group(TREE "${RIEMANN_ROOT_DIR}/Renderer" PREFIX "Renderer" FILES ${RIEMANN_RENDERER_SOURCES} ${RIEMANN_RENDERER_HEADERS} ${RIEMANN_RENDERER_SHADERS})
source_group(TREE "${RIEMANN_ROOT_DIR}" PREFIX "Viewer" FILES ${RIEMANN_VIEWER_CORE_SOURCES} ${RIEMANN_VIEWER_CORE_HEADERS})
