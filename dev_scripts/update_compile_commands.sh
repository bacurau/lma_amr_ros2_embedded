#!/bin/bash

# This script is used to add the include for the toolchain that the
# STM32CubeIDE uses into the compile_commands.json for the clangd

# Check if the file name is provided as an argument
if [ $# -eq 0 ]; then
    echo "Usage: $0 filename"
    exit 1
fi

# The file name is expected as the first argument
filename=$1


# This direct call to find_tool_chain is kind of scuffed
include_path="\"-I$(./dev_scripts/find_tool_chain.sh)/arm-none-eabi/include\","
old="\"-I../Core/Inc\"",
new="$old\n$include_path"

# Change to the toolchain path as seen by the host OS not the env from stm
sed --in-place "s@${old}@${new}@g" "${filename}"
# clang does not support the flag cyclomatic-complexity
sed --in-place "s@\"-fcyclomatic-complexity\",@@g" "${filename}"
