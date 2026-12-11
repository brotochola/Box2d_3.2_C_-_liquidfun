cmake_minimum_required(VERSION 3.22)
project(box2d_wasm C)

set(BOX2D_BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_BUILD_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_VALIDATE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

# OFF = lab demo (physics_post.js). ON = WeedJS (weed_post.js → importScripts weedjsPost.js).
option(BOX2D_WEED_INTEGRATION "Build post-js for WeedJS multithreadad-game-engine" OFF)

# Emscripten prewarm only. Solver ceiling is B2_MAX_WORKERS (32), set at runtime.
# Weed's build_for_weed.bat passes 0 so helpers spawn on pthread_create.
set(BOX2D_PTHREAD_POOL_SIZE "4" CACHE STRING "Emscripten pthread prewarm (0 = spawn on demand; Weed uses 0)")
# OFF | ON (-flto) | FULL (-flto=full). Default FULL = shipped Weed build.
set(BOX2D_LTO_MODE "FULL" CACHE STRING "LTO mode: OFF, ON (-flto), FULL (-flto=full)")
set_property(CACHE BOX2D_LTO_MODE PROPERTY STRINGS OFF ON FULL)

# SIMD or no SIMD: the same sources build two ways (NO_SIMD_BUILD.md).
#   BOX2D_WASM_NO_SIMD=OFF (default): wasm SIMD (-msimd128 -msse2). The faster build, the one WeedJS ships.
#   BOX2D_WASM_NO_SIMD=ON: not a single SIMD instruction, for engines without wasm SIMD
#     (Firefox/GeckoView on 32-bit ARM cannot even compile a module that holds one).
# Everything that differs between the two is set in this block. In C, the no-SIMD build defines
# BOX2D_DISABLE_SIMD in every target: Box2D's core.h then selects its scalar path, liquidfun-c takes
# lf_sse2_scalar.h instead of <emmintrin.h>, and wasm_wrapper.c skips its SSE2 loop. Every change to
# the C code must keep both builds working: weedjs/build_for_weed.bat builds both each time.
option(BOX2D_WASM_NO_SIMD "Build without wasm SIMD, for engines that have none (slower; OFF = SIMD)" OFF)
if(BOX2D_WASM_NO_SIMD)
	message(STATUS "Box2D WASM: no SIMD (scalar build)")
	set(BOX2D_WASM_SIMD_FLAGS "")
	set(BOX2D_WASM_SIMD_DEFINITIONS BOX2D_DISABLE_SIMD)
	set(BOX2D_WASM_WEED_OUT_DIR "${CMAKE_SOURCE_DIR}/../weedjs/nosimd")
else()
	set(BOX2D_WASM_SIMD_FLAGS -msimd128 -msse2)
	set(BOX2D_WASM_SIMD_DEFINITIONS "")
	set(BOX2D_WASM_WEED_OUT_DIR "${CMAKE_SOURCE_DIR}/../weedjs")
endif()
# Box2D's own option follows ours both ways, so a reused build dir never keeps a stale value.
set(BOX2D_DISABLE_SIMD ${BOX2D_WASM_NO_SIMD} CACHE BOOL "Disable SIMD math (slower)" FORCE)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../box2d ${CMAKE_BINARY_DIR}/box2d)

target_compile_options(box2d PRIVATE -pthread)
target_link_options(box2d PRIVATE -pthread)
if(BOX2D_WEED_INTEGRATION)
	# Weed reads five profile times (wasm_wrapper.c g_profile); skip the per-stage solver timers.
	target_compile_definitions(box2d PRIVATE B2_WEED_NO_STAGE_TIMERS)
endif()

add_executable(box2d_wasm
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d/src/wasm_wrapper.c
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d/src/pose_publish.c
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d+liquidfun/src/lf_cells.c
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d+liquidfun/src/lf_contact_search.c
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d+liquidfun/src/lf_particle_system.c
)
target_include_directories(box2d_wasm PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d+liquidfun/include
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d/src
)
target_link_libraries(box2d_wasm PRIVATE box2d)

if(BOX2D_WEED_INTEGRATION)
	set(BOX2D_POST_JS "${CMAKE_CURRENT_SOURCE_DIR}/../weedjs/weed_post.js")
else()
	set(BOX2D_POST_JS "${CMAKE_CURRENT_SOURCE_DIR}/../demo/physics_post.js")
endif()

# Weed: the scene chooses the size (physics.wasmMemoryMB, 16 MB..2 GB) and it never grows.
# weedjs/weed_pre.js creates the memory from the physics worker's name ('physics pages=N')
# with initial == maximum: the HEAP SAB is captured once at WEEDJS_READY and bound into every
# Weed worker, and growth would put new allocations in pages those views do not cover.
# ALLOW_MEMORY_GROWTH is on only so the module's import accepts that range (without it emcc
# pins the import to INITIAL_MEMORY); IMPORTED_MEMORY makes the glue take Module.wasmMemory;
# ABORTING_MALLOC turns the failed grow into abort("OOM") instead of a NULL that Box2D and
# LiquidFun do not check. Above 2 GB the glue switches to unsigned pointers, which Weed's
# `>> 2` pointer math does not expect.
# Lab stays lean at 128MB fixed.
if(BOX2D_WEED_INTEGRATION)
	set(WASM_MEM_FLAGS
		"-sIMPORTED_MEMORY=1"
		"-sALLOW_MEMORY_GROWTH=1"
		"-sINITIAL_MEMORY=16MB"
		"-sMAXIMUM_MEMORY=2GB"
		"-sABORTING_MALLOC=1"
		"-Wno-pthreads-mem-growth"
	)
	# Scene physics.numberOfPhysicsWorkers spawns helpers. A prewarmed pool stays parked.
	set(BOX2D_EM_PTHREAD_POOL_SIZE 0)
else()
	set(WASM_MEM_FLAGS
		"-sALLOW_MEMORY_GROWTH=0"
		"-sINITIAL_MEMORY=128MB"
	)
	set(BOX2D_EM_PTHREAD_POOL_SIZE ${BOX2D_PTHREAD_POOL_SIZE})
endif()

set(WASM_LINK_FLAGS
	"-O3"
	"--minify=0"
	"-pthread"
	"-sSHARED_MEMORY=1"
	${WASM_MEM_FLAGS}
	"-sPTHREAD_POOL_SIZE=${BOX2D_EM_PTHREAD_POOL_SIZE}"
	"-sENVIRONMENT=web,worker"
	"-sEXPORTED_FUNCTIONS=['_malloc','_free','_weedjs_heap_bytes_used']"
	"-sEXPORTED_RUNTIME_METHODS=['ccall','cwrap','HEAPF32','HEAP32']"
	"--post-js=${BOX2D_POST_JS}"
)
set(BOX2D_LINK_DEPENDS "${BOX2D_POST_JS}")
if(BOX2D_WEED_INTEGRATION)
	set(BOX2D_PRE_JS "${CMAKE_CURRENT_SOURCE_DIR}/../weedjs/weed_pre.js")
	list(APPEND WASM_LINK_FLAGS "--pre-js=${BOX2D_PRE_JS}")
	list(APPEND BOX2D_LINK_DEPENDS "${BOX2D_PRE_JS}")
	# WeedJS E-235: library entries WeedJS replaces (the clock reads performance.timeOrigin once, not per call).
	set(BOX2D_WEED_LIB "${CMAKE_CURRENT_SOURCE_DIR}/weed_lib.js")
	list(APPEND WASM_LINK_FLAGS "--js-library=${BOX2D_WEED_LIB}")
	list(APPEND BOX2D_LINK_DEPENDS "${BOX2D_WEED_LIB}")
endif()

target_compile_options(box2d PRIVATE -pthread ${BOX2D_WASM_SIMD_FLAGS} -ffast-math -fno-trapping-math)
if(BOX2D_WEED_INTEGRATION)
	# WeedJS E-235: no clock read for the profile fields WeedJS does not read (box2d/src/core.h).
	target_compile_definitions(box2d PRIVATE B2_COARSE_PROFILE=1)
endif()
target_compile_options(box2d_wasm PRIVATE -pthread ${BOX2D_WASM_SIMD_FLAGS} -ffast-math -fno-trapping-math)
# These two count on the order of their arithmetic and on NaN being NaN (their first lines say why). A source's options come
# after its target's. A pragma cannot do it: clang ignores float_control for wasm.
set_source_files_properties(
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d+liquidfun/src/lf_cells.c
	${CMAKE_CURRENT_SOURCE_DIR}/../box2d+liquidfun/src/lf_contact_search.c
	PROPERTIES COMPILE_OPTIONS "-fno-fast-math;-fno-math-errno;-fno-trapping-math"
)
# Box2D's own CMake already gives the box2d library BOX2D_DISABLE_SIMD; this hands the same switch
# to the wrapper and liquidfun-c.
target_compile_definitions(box2d_wasm PRIVATE ${BOX2D_WASM_SIMD_DEFINITIONS})

string(TOUPPER "${BOX2D_LTO_MODE}" _BOX2D_LTO_MODE_UPPER)
if(_BOX2D_LTO_MODE_UPPER STREQUAL "FULL")
	message(STATUS "Box2D WASM LTO enabled (-flto=full)")
	target_compile_options(box2d PRIVATE -flto=full)
	target_compile_options(box2d_wasm PRIVATE -flto=full)
	list(APPEND WASM_LINK_FLAGS "-flto=full")
elseif(_BOX2D_LTO_MODE_UPPER STREQUAL "ON" OR _BOX2D_LTO_MODE_UPPER STREQUAL "1" OR _BOX2D_LTO_MODE_UPPER STREQUAL "TRUE")
	message(STATUS "Box2D WASM LTO enabled (-flto)")
	target_compile_options(box2d PRIVATE -flto)
	target_compile_options(box2d_wasm PRIVATE -flto)
	list(APPEND WASM_LINK_FLAGS "-flto")
elseif(_BOX2D_LTO_MODE_UPPER STREQUAL "OFF" OR _BOX2D_LTO_MODE_UPPER STREQUAL "0" OR _BOX2D_LTO_MODE_UPPER STREQUAL "FALSE")
	message(STATUS "Box2D WASM LTO disabled")
else()
	message(FATAL_ERROR "BOX2D_LTO_MODE must be OFF, ON, or FULL (got '${BOX2D_LTO_MODE}')")
endif()

target_link_options(box2d_wasm PRIVATE ${WASM_LINK_FLAGS})

# Lab demo → demo/. Weed build → weedjs/ (gitignored; build_for_weed.bat copies from there), or
# weedjs/nosimd/ for the no-SIMD build, so it never replaces the SIMD module WeedJS ships.
if(BOX2D_WEED_INTEGRATION)
	set(BOX2D_WASM_OUT_DIR "${BOX2D_WASM_WEED_OUT_DIR}")
else()
	set(BOX2D_WASM_OUT_DIR "${CMAKE_SOURCE_DIR}/../demo")
endif()

if(BOX2D_WEED_INTEGRATION)
	set(BOX2D_WASM_OUTPUT_NAME "box2dWasm")
else()
	set(BOX2D_WASM_OUTPUT_NAME "box2d_wasm")
endif()

set_target_properties(box2d_wasm PROPERTIES
	OUTPUT_NAME "${BOX2D_WASM_OUTPUT_NAME}"
	SUFFIX ".js"
	RUNTIME_OUTPUT_DIRECTORY "${BOX2D_WASM_OUT_DIR}"
	# Relink when the pre/post-js change (emcc embeds them in the glue).
	LINK_DEPENDS "${BOX2D_LINK_DEPENDS}"
)
