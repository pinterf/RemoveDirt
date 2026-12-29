set(PluginName "RemoveDirt")

if(NOT WIN32)
  string(TOLOWER "${PluginName}" PluginName)
endif()

include("Files.cmake")

# Each instruction set has its own files
if(ENABLE_INTEL_SIMD)
  file(GLOB SRCS_AVX2 "*_avx2.cpp")
  set_source_files_properties(${SRCS_AVX2} PROPERTIES COMPILE_FLAGS " -mavx2 -mfma ")
endif()

add_library(${PluginName} SHARED ${RemoveDirt_Sources})

set_target_properties(${PluginName} PROPERTIES "OUTPUT_NAME" "${PluginName}")
if(MINGW)
  set_target_properties(${PluginName} PROPERTIES PREFIX "")
  set_target_properties(${PluginName} PROPERTIES IMPORT_PREFIX "")
endif()

# Export the plugin entry points only, as on Windows. Without it Linux could also share the static data of
# avisynth_c_loader.hpp between plugins which use the loader. A few weak std:: template functions remain visible, harmless
set_target_properties(${PluginName} PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

# version resource
if(WIN32)
  enable_language(RC)
  target_sources(${PluginName} PRIVATE "RemoveDirt.rc")
endif()

target_include_directories(${PluginName} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# dedicated include dir for avisynth_c.h, VapourSynth4.h
target_include_directories(${PluginName} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
# avisynth_c_loader.hpp: dlopen. Neither AviSynth nor VapourSynth is linked
target_link_libraries(${PluginName} PRIVATE ${CMAKE_DL_LIBS})

# Test programs, without the AviSynth and VapourSynth front ends. plugin_test loads the hosts and the plugin at run time
if(RD_BUILD_TESTS)
  add_executable(rd_core_test "${CMAKE_CURRENT_SOURCE_DIR}/../tests/core_test.cpp" "rd_core.cpp" "rd_cpu.cpp"
    "rd_kernels_sse2.cpp" "rd_kernels_avx2.cpp" "rd_kernels_neon.cpp")
  target_include_directories(rd_core_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_executable(rd_plugin_test "${CMAKE_CURRENT_SOURCE_DIR}/../tests/plugin_test.cpp" "rd_core.cpp" "rd_cpu.cpp"
    "rd_kernels_sse2.cpp" "rd_kernels_avx2.cpp" "rd_kernels_neon.cpp")
  target_include_directories(rd_plugin_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(rd_plugin_test PRIVATE ${CMAKE_DL_LIBS})
endif()

install(TARGETS ${PluginName}
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/avisynth")
