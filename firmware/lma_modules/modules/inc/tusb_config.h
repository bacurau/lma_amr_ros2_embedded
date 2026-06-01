/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 Ha Thach (tinyusb.org)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#pragma once

// #define CFG_TUSB_DEBUG_PRINTF

//--------------------------------------------------------------------
// Common Configuration
//--------------------------------------------------------------------

#define CFG_TUSB_MCU OPT_MCU_STM32H7
#define CFG_TUSB_OS  OPT_OS_FREERTOS

// Set this to a bigger number for debugging. See `tusb_debug.h` for the possible values.
#define CFG_TUSB_DEBUG 0

//--------------------------------------------------------------------
// Host Configuration
//--------------------------------------------------------------------

// Enable Host stack
#define CFG_TUH_ENABLED 1

// No need for anything higher than Full speed, and is the maximum that the IP
// allows.
#define CFG_TUH_MAX_SPEED OPT_MODE_FULL_SPEED

// Avoiding unaligned access.
#define CFG_TUH_MEM_ALIGN __attribute__((aligned(4)))
// There is no need to add a specific section, the TUSB Stack handles cache
// invalidation for DMA, but if we want we can move it to another section where
// cache is already disabled.
#define CFG_TUH_MEM_SECTION

// This a bit weird, we need to configure the IP of our board, TUSB does not
// abstract this.
// The DMA is from the USB IP, its not from the DMA engine from STM32, so no
// other config is needed.
#define CFG_TUH_DWC2_DMA_ENABLE 1
// There is no need to configure CFG_TUH_MEM_DCACHE_ENABLE, since its
// configured with the same value as CFG_TUH_DWC2_DMA_ENABLE for the STM32H7,
// it already handles alining and invalidating the data cache.
// !!!!!! This also means that you need to be careful with buffer sizes, they
// must be multiple of the cache line (32 bytes for the STM32H7), otherwise
// unrelated data can be lost (because I think that this cache isn't coherent
// with the DMA).

//--------------------------------------------------------------------
// Driver Configuration
//--------------------------------------------------------------------

// Size of buffer to hold descriptors and other data used for enumeration
#define CFG_TUH_ENUMERATION_BUFSIZE 256

#define CFG_TUH_HUB 1  // Probably won't be used, but just in case.
#define CFG_TUH_CDC 0
#define CFG_TUH_HID (3 * CFG_TUH_DEVICE_MAX)  // typical keyboard + mouse device can have 3-4 HID interfaces
#define CFG_TUH_MSC 0
#define CFG_TUH_VENDOR 0

// max device support (excluding hub device): 1 hub typically has 4 ports
#define CFG_TUH_DEVICE_MAX UINT8_C(3 * CFG_TUH_HUB + 1)

//------------- HID -------------//

#define CFG_TUH_HID_EP_BUFSIZE 64
