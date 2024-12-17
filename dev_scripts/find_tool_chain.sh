#!/usr/bin/env bash

dir=$(find /var/lib/flatpak/app/com.st.STM32CubeIDE/current/active/files/stm32cubeide/plugins -type d -name "*gnu-tools-for-stm32*")
echo "${dir}/tools"
