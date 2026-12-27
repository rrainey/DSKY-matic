cmake_minimum_required(VERSION 3.16)
project(DSKYmatic VERSION 1.1.11 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(WIN32)
    add_compile_definitions(WIN32 _USE_MATH_DEFINES WIN32_LEAN_AND_MEAN NOMINMAX)
endif()

# ---------------------------------------------------------------------------
# Apollo-Saturn-IB sim engine (plant + LVDC + IMU physics; submodule).
# Provides: saturnib (no yaAGC), saturnib_cmc (yaAGC bridge).
# Together these replace what used to live in Apollo-Saturn-IB/src/{sim,cmc}.
# ---------------------------------------------------------------------------
add_subdirectory(Apollo-Saturn-IB EXCLUDE_FROM_ALL)

# Runtime data (AGC ROM, PAD loads, downlink TSVs, panel scene, Earth
# map binaries) lives in this project's data/ subtree.  Packaged releases
# locate data/ and audio/ relative to the executable; these compile-time
# paths serve as fallbacks for in-tree developer builds.
set(DSKYMATIC_AUDIO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/audio
    CACHE PATH "DSKY-matic audio assets (relay clicks, etc.)")
set(DSKYMATIC_SATURN_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/data/saturn_ib"
    CACHE PATH "Saturn IB OBJ/MTL model directory for the launch vehicle inset")
set(DSKYMATIC_LC34_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/data/lc_34"
    CACHE PATH "LC-34 launch pedestal OBJ/MTL model directory for the vehicle inset")

# ---------------------------------------------------------------------------
# dskymatic_audio: OpenAL sound wrapper (built-in PCM WAV loader; no alut).
# Used by any mode that plays audio; currently relay clicks fired by the
# DSKY ch010 dispatch.
# ---------------------------------------------------------------------------
option(DSKYMATIC_AUDIO "Build audio library (needs OpenAL)" ON)

if(DSKYMATIC_AUDIO)
    find_package(OpenAL REQUIRED)
    add_library(dskymatic_audio STATIC
        src/audio/Sound.cpp
        src/audio/SoundSource.cpp
        src/audio/SoundManager.cpp
        src/audio/CabinAudio.cpp
    )
    target_include_directories(dskymatic_audio PUBLIC src/audio ${OPENAL_INCLUDE_DIR})
    target_link_libraries(dskymatic_audio PUBLIC ${OPENAL_LIBRARY})
endif()

# ---------------------------------------------------------------------------
# dskymatic_core: shared panel/scene/pick/render + texture loader.
# Independent of the AGC bridge; usable by any mode that opens a GL window.
# ---------------------------------------------------------------------------
add_library(dskymatic_core STATIC
    src/core/panel_pick.cpp
    src/core/panel_render.cpp
    src/core/panel_scene.cpp
    src/core/panel_texture.cpp
    src/core/stb_image_impl.cpp
    src/core/dsky_click.cpp
    src/core/dsky_dispatch.cpp
    src/core/flasher.cpp
    src/core/map_view.cpp
    src/core/sib_plume.cpp
    src/core/vehicle_inset.cpp
    src/core/audio_mixer_ui.cpp
)
target_compile_definitions(dskymatic_core PUBLIC
    DSKYMATIC_VERSION="${PROJECT_VERSION}"
    DSKYMATIC_SATURN_MODEL_DIR="${DSKYMATIC_SATURN_MODEL_DIR}"
    DSKYMATIC_LC34_MODEL_DIR="${DSKYMATIC_LC34_MODEL_DIR}")
target_include_directories(dskymatic_core PUBLIC
    src/core
    Apollo-Saturn-IB/third_party
    Apollo-Saturn-IB/third_party/stb
)
target_link_libraries(dskymatic_core PUBLIC saturnib saturnib_cmc)
if(DSKYMATIC_AUDIO)
    target_link_libraries(dskymatic_core PUBLIC dskymatic_audio)
    target_compile_definitions(dskymatic_core PUBLIC DSKYMATIC_AUDIO=1)
    target_compile_definitions(dskymatic_core PRIVATE
        DSKYMATIC_AUDIO_DIR="${DSKYMATIC_AUDIO_DIR}")
endif()

find_package(OpenGL REQUIRED)
find_package(FreeGLUT QUIET)
if(TARGET FreeGLUT::freeglut)
    set(DSKYMATIC_GLUT_TARGET FreeGLUT::freeglut)
else()
    find_package(GLUT REQUIRED)
    set(DSKYMATIC_GLUT_TARGET GLUT::GLUT)
endif()
target_link_libraries(dskymatic_core PUBLIC OpenGL::GL OpenGL::GLU ${DSKYMATIC_GLUT_TARGET})
if(WIN32)
    target_link_libraries(dskymatic_core PUBLIC ws2_32)
endif()

# ---------------------------------------------------------------------------
# dskymatic_hardware: DSKY-matic hardware driver abstraction.
# ---------------------------------------------------------------------------
add_library(dskymatic_hardware STATIC
    src/hardware/StderrDskyHardware.cpp
)
target_include_directories(dskymatic_hardware PUBLIC src/hardware)
target_link_libraries(dskymatic_hardware PUBLIC dskymatic_core)

# ---------------------------------------------------------------------------
# Mode binaries.
# ---------------------------------------------------------------------------
add_executable(dskymatic-studio src/modes/studio_main.cpp)
target_link_libraries(dskymatic-studio PRIVATE dskymatic_core)

if(UNIX AND NOT APPLE)
    set_target_properties(dskymatic-studio PROPERTIES
        INSTALL_RPATH "$ORIGIN/lib"
        BUILD_WITH_INSTALL_RPATH FALSE
    )
    # Use legacy DT_RPATH (not DT_RUNPATH) so $ORIGIN/lib also resolves
    # transitive deps of bundled shared libraries (e.g. libopenal -> libsndio).
    target_link_options(dskymatic-studio PRIVATE -Wl,--disable-new-dtags)
elseif(MINGW)
    # Statically link GCC/C++/pthreads runtimes so Windows users need no
    # extra runtime DLLs beyond the bundled freeglut.dll and OpenAL32.dll.
    target_link_options(dskymatic-studio PRIVATE
        -static-libgcc
        -static-libstdc++
        -Wl,-Bstatic -lwinpthread -Wl,-Bdynamic
    )
endif()

add_executable(dskymatic-headless src/modes/headless_main.cpp)
target_link_libraries(dskymatic-headless PRIVATE
    dskymatic_hardware
    saturnib
    saturnib_cmc
)
if(DSKYMATIC_AUDIO)
    target_link_libraries(dskymatic-headless PRIVATE dskymatic_audio)
endif()

# ---------------------------------------------------------------------------
# Minimal portable install layout for dskymatic-studio release archives.
# Use `cmake --install build --prefix <stage_dir>` (then bundle runtime
# shared libs into <stage_dir>/lib on Linux or <stage_dir>/ on Windows).
# ---------------------------------------------------------------------------
install(TARGETS dskymatic-studio RUNTIME DESTINATION .)

install(FILES
    audio/one-relay-click.wav
    DESTINATION audio
)

file(GLOB DSKYMATIC_DDD_TSVS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/data/ddd-*-Colossus249.tsv")
install(FILES
    data/Colossus249.bin
    data/TM-X-62831_PAD_LOAD.txt
    data/ddd-version-aliases.tsv
    data/saved-state
    ${DSKYMATIC_DDD_TSVS}
    DESTINATION data
)
install(FILES
    data/earth/gshhs_i_land.bin
    data/earth/gshhs_i_lakes.bin
    data/earth/gshhs_i_coastline.bin
    data/earth/README.md
    DESTINATION data/earth
)
install(DIRECTORY data/panel     DESTINATION data)
install(DIRECTORY data/textures  DESTINATION data)
install(DIRECTORY data/saturn_ib DESTINATION data)
install(DIRECTORY data/lc_34     DESTINATION data)

install(FILES packaging/THIRD_PARTY_NOTICES.txt DESTINATION .)
install(FILES
    LICENSE.md
    src/SOFTWARE-LICENSE.txt
    packaging/LICENSES/LGPL-2.0.txt
    DESTINATION LICENSES
)
install(FILES Apollo-Saturn-IB/LICENSE
    DESTINATION LICENSES
    RENAME APOLLO-SATURN-IB-LICENSE
)
