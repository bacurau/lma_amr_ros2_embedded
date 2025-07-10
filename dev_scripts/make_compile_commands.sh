#!/bin/bash

# This script generates a `compile_commands.json` file from STM32CubeIDE (that
# was installed via Flatpak) projects. It uses `bear` to trace a full build
# process, modifies the output to include additional system headers, and
# removes incompatible flags.
#
# ---------------------------------------------
# OVERVIEW
# ---------------------------------------------
# This script:
#  - Executes a full build of all STM32CubeIDE projects using the
#    `build.sh` script (expected to be on the same folder as this one).
#  - Uses `bear` to trace the build process and generate a `compile_commands.json`
#    file for use with tools like clangd, CMake, VS Code, etc.
#  - Patches the resulting JSON to:
#      - Inject system-level include paths (e.g., STM32 toolchain includes).
#      - Remove unsupported or non-portable flags like `-fcyclomatic-complexity`.
#
# This is especially useful for enabling external tooling such as:
#  - Language servers (clangd)
#  - Static analyzers
#  - Code navigation and completion engines

# ---------------------------------------------
# PREREQUISITES
# ---------------------------------------------
# - STM32CubeIDE must be installed via Flatpak
# - `bear` must be installed and accessible from PATH
# - `build.sh` must exist in the same directory

# ---------------------------------------------
# BUILD & TRACE
# ---------------------------------------------

SCRIPT_DIR="$(dirname "$(realpath "$0")")"

# Run the build script with bear to generate compile_commands.json
bear -- bash "${SCRIPT_DIR}/build.sh" cleanBuild Debug

compile_commands_path="compile_commands.json"

# ---------------------------------------------
# TOOLCHAIN DETECTION
# ---------------------------------------------

# Locate the Flatpak installation directory of STM32CubeIDE
flatpak_ide_folder=$(flatpak info com.st.STM32CubeIDE -l)

# Find the STM32 GNU toolchain path (used for system includes)
tool_chain_path=$(find "${flatpak_ide_folder}/files/stm32cubeide/plugins" -type d -name "*gnu-tools-for-stm32*" -print -quit)

if [[ -z "$tool_chain_path" ]]; then
    echo "Error: STM32 toolchain path not found."
    exit 1
fi

# Construct the include path to inject into the JSON
include_path="\"-I${tool_chain_path}/tools/arm-none-eabi/include\","

# ---------------------------------------------
# PATCHING compile_commands.json
# ---------------------------------------------

# Modify compile_commands.json:
# 1. Inject the system include path just after an existing local include
#    (arbitrary placeholder used), this is required so the tooling finds the
#    libraries for embedded use instead of the system ones.

# This local include path may need to be adjusted depending on the project layout
old="\"-I../Core/Inc\","
new="$old\n$include_path"

# Inject toolchain include path
sed --in-place "s@${old}@${new}@g" "${compile_commands_path}"

# 2. Remove flags that are unsupported by tooling like clang (e.g., -fcyclomatic-complexity)

# Remove STM32-GCC-specific flags not recognized by clang or other tools.
sed --in-place "s@\"-fcyclomatic-complexity\",@@g" "${compile_commands_path}"
