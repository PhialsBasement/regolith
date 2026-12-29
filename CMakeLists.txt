cmake_minimum_required(VERSION 3.20)
project(regolith LANGUAGES CXX)

option(REGOLITH_BUILD_GDEXTENSION "Build the Godot extension" ON)
option(REGOLITH_BUILD_TESTS "Build the core unit tests" ON)
# Where the built addon lands: a game holding Regolith as a
# submodule (../addons/regolith beside it) gets it there; a
# standalone checkout gets dist/addons/regolith inside itself.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../addons/regolith")
	set(regolith_default_addon "${CMAKE_CURRENT_SOURCE_DIR}/../addons/regolith")
else()
	set(regolith_default_addon "${CMAKE_CURRENT_SOURCE_DIR}/dist/addons/regolith")
endif()
set(REGOLITH_ADDON_DIR "${regolith_default_addon}" CACHE PATH "Where the extension and its .gdextension land")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Same bits on every platform: no FMA contraction, no fast-math.
if(MSVC)
	set(REGOLITH_FP_FLAGS /fp:precise)
else()
	set(REGOLITH_FP_FLAGS -ffp-contract=off -fno-fast-math)
endif()

# The submodules: zstd is compiled in on every platform, so the build
# needs no system zstd or pkg-config.
foreach(sub godot-cpp zstd meshoptimizer)
	if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/${sub}/README.md")
		message(FATAL_ERROR "thirdparty/${sub} is empty: run git submodule update --init")
	endif()
endforeach()
set(REGOLITH_ZSTD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/zstd/lib")
enable_language(C)
file(GLOB REGOLITH_ZSTD_SRC
	"${REGOLITH_ZSTD_DIR}/common/*.c"
	"${REGOLITH_ZSTD_DIR}/compress/*.c"
	"${REGOLITH_ZSTD_DIR}/decompress/*.c")
# zstd's assembly decoder where it is supported (x86-64, not Windows):
# as fast as a system zstd built with it
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64" AND NOT WIN32)
	enable_language(ASM)
	list(APPEND REGOLITH_ZSTD_SRC "${REGOLITH_ZSTD_DIR}/decompress/huf_decompress_amd64.S")
	set(REGOLITH_ZSTD_ASM ON)
endif()
add_library(regolith_zstd STATIC ${REGOLITH_ZSTD_SRC})
target_include_directories(regolith_zstd PUBLIC "${REGOLITH_ZSTD_DIR}")
if(NOT REGOLITH_ZSTD_ASM)
	target_compile_definitions(regolith_zstd PRIVATE ZSTD_DISABLE_ASM)
endif()
set_target_properties(regolith_zstd PROPERTIES POSITION_INDEPENDENT_CODE ON)
set(REGOLITH_ZSTD regolith_zstd)

# meshoptimizer: clusters and simplification for Talus
file(GLOB REGOLITH_MESHOPT_SRC "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/meshoptimizer/src/*.cpp")
add_library(regolith_meshopt STATIC ${REGOLITH_MESHOPT_SRC})
target_include_directories(regolith_meshopt PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/meshoptimizer/src")
set_target_properties(regolith_meshopt PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(regolith_core STATIC
	core/src/codec.cpp
	core/src/cube.cpp
	core/src/climate.cpp
	core/src/climate_presets.cpp
	core/src/ground_wetness.cpp
	core/src/air.cpp
	core/src/body_presets.cpp
	core/src/ephemeris.cpp
	core/src/erosion_filter.cpp
	core/src/height_tile.cpp
	core/src/horizon.cpp
	core/src/kepler.cpp
	core/src/orbit.cpp
	core/src/pack.cpp
	core/src/patch.cpp
	core/src/select.cpp
	core/src/eroded_detail.cpp
	core/src/synth.cpp
	core/src/talus_build.cpp
	core/src/talus_file.cpp
	core/src/talus_hierarchy.cpp
	core/src/talus_join.cpp
	core/src/talus_raytrace.cpp
	core/src/talus_voxel.cpp
	core/src/tile_loader.cpp
	core/src/volume_edits.cpp
)
target_include_directories(regolith_core PRIVATE thirdparty/fastnoiselite)
find_package(Threads REQUIRED)
target_link_libraries(regolith_core PUBLIC Threads::Threads)
target_include_directories(regolith_core PUBLIC core/include)
target_link_libraries(regolith_core PUBLIC ${REGOLITH_ZSTD} regolith_meshopt)
target_compile_options(regolith_core PRIVATE ${REGOLITH_FP_FLAGS})

option(REGOLITH_BUILD_BAKER "Build the regolith_bake tool" ON)
if(REGOLITH_BUILD_BAKER)
	add_executable(regolith_bake
		bake/areoid.cpp
		bake/catalog.cpp
		bake/cube_faces.cpp
		bake/main.cpp
		bake/raster_dem.cpp
		bake/phobos_icq.cpp
		bake/samplers.cpp
		bake/tile_bake.cpp
	)
	target_link_libraries(regolith_bake PRIVATE regolith_core)
	target_compile_options(regolith_bake PRIVATE ${REGOLITH_FP_FLAGS})
	add_executable(talus_bake bake/talus_bake.cpp)
	target_include_directories(talus_bake PRIVATE thirdparty/cgltf)
	target_link_libraries(talus_bake PRIVATE regolith_core)
endif()

if(REGOLITH_BUILD_TESTS)
	enable_testing()
	add_executable(regolith_core_tests
		tests/test_main.cpp
		tests/test_codec.cpp
		tests/test_cube.cpp
		tests/test_air.cpp
		tests/test_climate.cpp
		tests/test_climate_presets.cpp
		tests/test_ground_wetness.cpp
		tests/test_ephemeris.cpp
		tests/test_exact_math.cpp
		tests/test_pack.cpp
		tests/test_eroded.cpp
		tests/test_fold.cpp
		tests/test_gravity.cpp
		tests/test_horizon.cpp
		tests/test_kepler.cpp
		tests/test_patch.cpp
		tests/test_select.cpp
		tests/test_synth.cpp
		tests/test_talus.cpp
		tests/test_tiles.cpp
		tests/test_volume_edits.cpp
	)
	target_link_libraries(regolith_core_tests PRIVATE regolith_core)
	target_compile_options(regolith_core_tests PRIVATE ${REGOLITH_FP_FLAGS})
	add_test(NAME core COMMAND regolith_core_tests)
endif()

if(REGOLITH_BUILD_GDEXTENSION)
	set(GODOTCPP_DEFAULT_API_VERSION "4.7")
	# A double build needs the API dumped from a double Godot.
	if(GODOTCPP_PRECISION STREQUAL "double")
		set(GODOTCPP_CUSTOM_API_FILE "${CMAKE_CURRENT_SOURCE_DIR}/api/extension_api-4-7-double.json"
			CACHE FILEPATH "" FORCE)
	endif()
	add_subdirectory(thirdparty/godot-cpp)
	add_library(regolith SHARED
		gdext/register_types.cpp
		gdext/regolith_atmosphere.cpp
		gdext/regolith_body.cpp
		gdext/regolith_collider.cpp
		gdext/regolith_system.cpp
		gdext/regolith_vessel.cpp
		gdext/regolith_weather.cpp
		gdext/climate_model_config.cpp
		gdext/camera_effect.cpp
		gdext/fixed_carrier.cpp
		gdext/rd_util.cpp
		gdext/regolith_clouds.cpp
		gdext/regolith_talus.cpp
		gdext/talus_materials.cpp
		gdext/talus_material_passes.cpp
		gdext/talus_baker.cpp
		gdext/talus_renderer.cpp
		gdext/talus_shadows.cpp
		gdext/regolith_editor.cpp
		gdext/regolith_engine.cpp
		gdext/regolith_export.cpp
		gdext/regolith_volume.cpp
		gdext/regolith_precipitation.cpp
		gdext/surface_domains.cpp
	)
	target_link_libraries(regolith PRIVATE godot::cpp regolith_core)
	if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
		target_link_options(regolith PRIVATE "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/exports.map")
		set_target_properties(regolith PROPERTIES LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/exports.map")
	endif()
	target_compile_options(regolith PRIVATE ${REGOLITH_FP_FLAGS})
	get_target_property(GODOTCPP_SUFFIX godot-cpp GODOTCPP_SUFFIX)
	set_target_properties(regolith PROPERTIES
		CXX_VISIBILITY_PRESET hidden
		PREFIX "lib"
		OUTPUT_NAME "regolith${GODOTCPP_SUFFIX}"
		LIBRARY_OUTPUT_DIRECTORY "$<1:${REGOLITH_ADDON_DIR}/bin>"
		RUNTIME_OUTPUT_DIRECTORY "$<1:${REGOLITH_ADDON_DIR}/bin>"
	)
	configure_file(addon/regolith.gdextension
		"${REGOLITH_ADDON_DIR}/regolith.gdextension" COPYONLY)
	configure_file(LICENSE "${REGOLITH_ADDON_DIR}/LICENSE" COPYONLY)
	configure_file(addon/regolith_terrain.gdshader
		"${REGOLITH_ADDON_DIR}/regolith_terrain.gdshader" COPYONLY)
	foreach(f regolith_clipmap_core.gdshaderinc regolith_volume_core.gdshaderinc regolith_ground_common.gdshaderinc
			regolith_surface_default.gdshaderinc regolith_cloud_common.glsli
			regolith_cloud_noise.glsl regolith_cloud_light.glsl regolith_cloud_march.glsl regolith_cloud_composite.glsl
			regolith_cloud_mip.glsl regolith_cloud_resolve.glsl
			regolith_air_common.glsli regolith_air_transmittance.glsl regolith_air_multiscatter.glsl
			regolith_air_skyview.glsl regolith_air_aerial.glsl regolith_air_composite.glsl
			regolith_air_ambient.glsl regolith_air_irradiance.glsl regolith_sky_objects.glsli
			regolith_talus_common.glsli regolith_talus_clear.glsl regolith_talus_pyramid.glsl regolith_talus_walk_args.glsl regolith_talus_cull.glsl
			regolith_talus_raster.glsl regolith_talus_hardware.glsl regolith_talus_resolve.glsl regolith_talus_finish.glsl
			regolith_talus_offset.glsli regolith_talus_post.glsl regolith_talus_raster_args.glsl regolith_talus_raster_kind.glsli
			regolith_talus_shadow.glsli regolith_talus_shadow_clear.glsl regolith_talus_shadow_mark.glsl
			regolith_talus_shadow_allocate.glsl regolith_talus_shadow_page_mips.glsl
			regolith_talus_shadow_project.glsl regolith_talus_shadow_hzb.glsl regolith_talus_shadow_receivers.glsl
			regolith_talus_instances.glsl
			regolith_talus_depth.glsl
			regolith_stars.res regolith_milkyway.res)
		configure_file(addon/${f} "${REGOLITH_ADDON_DIR}/${f}" COPYONLY)
	endforeach()
	# the example scene, its scripts and its small packs
	file(GLOB_RECURSE example_files RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/example" "${CMAKE_CURRENT_SOURCE_DIR}/example/*")
	foreach(f ${example_files})
		configure_file("example/${f}" "${REGOLITH_ADDON_DIR}/example/${f}" COPYONLY)
	endforeach()
	# Stock Godot variants of the terrain shaders, without the
	# patched engine's features: slower, but they compile.
	# (the clipmap terrain is fitted at runtime, with its surface)
	foreach(f regolith_terrain)
		set(src "${CMAKE_CURRENT_SOURCE_DIR}/addon/${f}.gdshader")
		set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${src}")
		file(READ "${src}" code)
		string(REGEX REPLACE ",[ ]*motion_vectors_rigid" "" code "${code}")
		string(REGEX REPLACE "profile_clock\\([0-9]+\\)" "0u" code "${code}")
		string(REGEX REPLACE "profile_add\\([0-9]+, [a-z_]+\\);" ";" code "${code}")
		string(REPLACE "IN_DEPTH_PREPASS" "false" code "${code}")
		file(WRITE "${REGOLITH_ADDON_DIR}/${f}_stock.gdshader" "${code}")
	endforeach()
endif()
