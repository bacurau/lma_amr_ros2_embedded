#!/bin/bash

# STM32CubeIDE Flatpak Build Script
# This script launches STM32CubeIDE installed via Flatpak for a headless build
# of STM32CubeIDE projects in the current directory.
#
# ---------------------------------------------
# OVERVIEW
# ---------------------------------------------
# - This script imports all STM32CubeIDE projects found in the current directory
#   (recursively) and builds them using the specified configuration.
#
# - A temporary Eclipse workspace is created in /tmp (`/tmp/temp_workspace`).
#   This ensures the host system is not modified, but has implications:
#     - The workspace is **ephemeral** — it is **deleted on reboot**.
#     - Build indexes, metadata, or settings are **not persistent**.
#     - Multiple builds may conflict if run concurrently on the same system.

# ---------------------------------------------
# CONFIGURATION
# ---------------------------------------------

usage() {
    echo "Usage: $0 [build|cleanBuild] [Debug|Release|all]"
    exit 1
}

# User input: Set the build type from the command line argument, or use default
# Usage: ./build.sh [build|cleanBuild]
BUILD_TYPE="${1:-cleanBuild}"

# Validate build type
if [[ "$BUILD_TYPE" != "build" && "$BUILD_TYPE" != "cleanBuild" ]]; then
    echo "Invalid build type: '$BUILD_TYPE'"
    usage
fi

# Set your desired build profile:
# Options:
#   Debug       - Builds only Debug configurations
#   Release     - Builds only Release configurations
#   all        - Builds all Debug and Release
BUILD_MODE="${2:-Debug}"

# Validate build mode
case "$BUILD_MODE" in
Debug | Release | all) ;;
*)
    # Catch all case
    echo "Invalid build mode: '$BUILD_MODE'"
    usage
    ;;
esac

# ---------------------------------------------
# FLATPAK LAUNCH SETUP
# ---------------------------------------------

# Retrieve Flatpak installation folder for STM32CubeIDE.
# This is necessary due to Flatpak sandboxing, which can cause issues with
# tools like `bear` that need direct exec access.
flatpak_ide_folder=$(flatpak info com.st.STM32CubeIDE -l)
CubeIDE_command="${flatpak_ide_folder}/files/stm32cubeide/stm32cubeide"

# Uncomment if you prefer to rely on flatpak run (less fragile, but may not
# work with bear which is only required if you want to generate the
# compile_commands.json file).
#  CubeIDE_command="flatpak run --filesystem=host com.st.STM32CubeIDE"

# ---------------------------------------------
# BUILD SETTINGS
# ---------------------------------------------

# Path to the folder containing the STM32CubeIDE projects.
project_path="${PWD}"

# Temporary Eclipse workspace directory in /tmp (usually non-persistent)
workspace_path="/tmp/temp_workspace"

# Set the build profile regex based on selected build mode
case "$BUILD_MODE" in
Debug)
    build_profile=".*/Debug"
    ;;
Release)
    build_profile=".*/Release"
    ;;
all)
    build_profile=".*/.*"
    ;;
*)
    echo "Invalid BUILD_MODE specified. Use 'Debug', 'Release', or 'all'."
    exit 1
    ;;
esac

# ---------------------------------------------
# EXECUTE HEADLESS BUILD
# ---------------------------------------------

exec "${CubeIDE_command}" \
    -importAll "${project_path}" \
    --launcher.suppressErrors \
    -nosplash \
    -application org.eclipse.cdt.managedbuilder.core.headlessbuild \
    -data "${workspace_path}" \
    -"${BUILD_TYPE}" "${build_profile}"
