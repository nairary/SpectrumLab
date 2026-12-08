cmake_minimum_required(VERSION 3.20)
project(SpectrumLab LANGUAGES CXX)

include(CTest)
option(SPECTRUMLAB_BUILD_APP "Build the SpectrumLab desktop application" ON)

if(SPECTRUMLAB_BUILD_APP)
    find_package(Threads REQUIRED)
    find_path(FFTW3_INCLUDE_DIR fftw3.h REQUIRED)
    find_library(FFTW3F_LIBRARY NAMES fftw3f libfftw3f-3 libfftw3f.so.3 REQUIRED)
    find_path(UHD_INCLUDE_DIR uhd/usrp/multi_usrp.hpp REQUIRED)
    find_library(UHD_LIBRARY NAMES uhd REQUIRED)
    find_path(GLFW_INCLUDE_DIR GLFW/glfw3.h REQUIRED)
    find_library(GLFW_LIBRARY NAMES glfw glfw3 REQUIRED)
    find_package(OpenGL REQUIRED)

    add_executable(SpectrumLab
        Source/main.cpp
        Source/Application.cpp
        Source/IqRecording.cpp
        Source/PlotFunctions.cpp
        Source/ReaTimeFFT.cpp
        Source/SignalMeasurement.cpp
        Source/USRPDevice.cpp
        Source/ext/imgui/imgui.cpp
        Source/ext/imgui/imgui_draw.cpp
        Source/ext/imgui/imgui_impl_glfw.cpp
        Source/ext/imgui/imgui_impl_opengl3.cpp
        Source/ext/imgui/imgui_tables.cpp
        Source/ext/imgui/imgui_widgets.cpp
        Source/ext/imgui/implot.cpp
        Source/ext/imgui/implot_items.cpp)
    target_compile_features(SpectrumLab PRIVATE cxx_std_20)
    target_include_directories(SpectrumLab PRIVATE Source/ext "${FFTW3_INCLUDE_DIR}" "${UHD_INCLUDE_DIR}" "${GLFW_INCLUDE_DIR}")
    target_link_libraries(SpectrumLab PRIVATE "${UHD_LIBRARY}" "${FFTW3F_LIBRARY}" "${GLFW_LIBRARY}"
        OpenGL::GL Threads::Threads "${CMAKE_DL_LIBS}")
    if(WIN32)
        find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgproc)
        find_package(GSL REQUIRED)
        target_sources(SpectrumLab PRIVATE Source/Core.cpp Source/EspSdrReceiver.cpp Source/RealTimeViewer.cpp)
        target_include_directories(SpectrumLab PRIVATE "${OpenCV_INCLUDE_DIRS}")
        target_compile_definitions(SpectrumLab PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN
            _ITERATOR_DEBUG_LEVEL=0 _SILENCE_NONFLOATING_COMPLEX_DEPRECATION_WARNING)
        set_property(TARGET SpectrumLab PROPERTY MSVC_RUNTIME_LIBRARY MultiThreadedDLL)
        target_link_libraries(SpectrumLab PRIVATE GSL::gsl ${OpenCV_LIBS})
        if(MSVC)
            target_compile_options(SpectrumLab PRIVATE /utf-8)
        endif()
    endif()
endif()

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
