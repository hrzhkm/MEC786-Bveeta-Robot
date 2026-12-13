# Loaded for every colcon/CMake build via CMAKE_TOOLCHAIN_FILE (set in pixi.toml).
# shortcut: CMake 4.2 FindPython rejects the pixi interpreter unless pinned; drop when RoboStack fixes it.
set(Python_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python3" CACHE FILEPATH "pixi env python")
# shortcut: vendored gtest clashes with pixi headers (sound_play); turn on when you add C++ tests.
set(BUILD_TESTING OFF CACHE BOOL "skip C++ test targets")
