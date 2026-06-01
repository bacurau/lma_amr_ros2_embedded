/**
 * @file usb_driver.h
 * @brief A header for a device driver for the usb stack.
 * @author Leonardo Kenji Kobaicy
 * @date 2026-05-30
 *
 * @details Note that all the functions called from the USB stack, aka your
 * driver will be run from a normal context and not from an ISR.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Function used by the usb stack to verify if its driver is compatible
 *        with the connected USB device by matching its vid and pid. This is
 *        part of a driver struct.
 * @param[in] vid VID of the device to be tested.
 * @param[in] pid PID of the device to be tested.
 * @return true if the driver is compatible with the device.
 * @return false if the driver is NOT compatible with the device.
 */
typedef bool (*usb_device_driver_check_vid_pid_func)(uint16_t vid, uint16_t pid);

/**
 * @brief Function called when a compatible device is mounted, here you can
 *        handle the description report to see what the device does. This is
 *        part of a driver struct.
 * @param[in] dev_addr The internal device address used by the usb stack. It
 *                     can be used to distinguish two instances of the same
 *                     device.
 * @param[in] instance The instance of the device, a USB device can have
 *                     multiple "interfaces" or instances, this is it.
 * @param[in] desc_report Pointer to the binary value from the description
 *                        report.
 * @param[in] desc_len Length of the description report.
 * @param[in] vid VID value of the device.
 * @param[in] pid PID value of the device.
 */
typedef void (*usb_device_driver_on_mount_cb)(uint8_t dev_addr, uint8_t instance, uint8_t const* desc_report,
                                              uint16_t desc_len, uint16_t vid, uint16_t pid);

/**
 * @brief Function called when the device sends a report. This is part of a
 *        driver struct.
 * @param[in] dev_addr The internal device address used by the usb stack. It
 *                     can be used to distinguish two instances of the same
 *                     device.
 * @param[in] instance The instance of the device, a USB device can have
 *                     multiple "interfaces" or instances, this is it.
 * @param[in] report Pointer to the binary value from the report.
 * @param[in] len Length of the report.
 * @param[in] vid VID value of the device.
 * @param[in] pid PID value of the device.
 */
typedef void (*usb_device_driver_on_received_report_cb)(uint8_t dev_addr, uint8_t instance,
                                                        uint8_t const* report, uint16_t len, uint16_t vid,
                                                        uint16_t pid);

/**
 * @brief Function called when a compatible device is mounted, here you can
 *        handle the description report to see what the device does. This is
 *        part of a driver struct.
 * @param[in] dev_addr The internal device address used by the usb stack. It
 *                     can be used to distinguish two instances of the same
 *                     device.
 * @param[in] instance The instance of the device, a USB device can have
 *                     multiple "interfaces" or instances, this is it.
 * @param[in] desc_report Pointer to the binary value from the description
 *                        report.
 * @param[in] desc_len Length of the description report.
 * @param[in] vid VID value of the device.
 * @param[in] pid PID value of the device.
 */
typedef void (*usb_device_driver_on_unmount_cb)(uint8_t dev_addr, uint8_t instance, uint16_t vid,
                                                uint16_t pid);

/**
 * @brief A struct that defines a USB device driver. Check the documentation of
 *        each of the members typedefs to understand how they behave, and note
 *        that each driver is shared with all compatible devices.
 */
struct usb_device_driver {
  const char* name;  ///< Name of the driver. Required, can't be NULL.
  usb_device_driver_check_vid_pid_func
      check_vid_pid_func_ptr;  ///< Function used to match a device with this driver. Required, can't be NULL.
  usb_device_driver_on_mount_cb
      on_mount_cb_ptr;  ///< Function called on mount of a device compatible with this driver.
  usb_device_driver_on_received_report_cb
      on_received_report_cb_ptr; /**< @brief Function called when a device associated with this driver sends a
                                  report. Required, can't be NULL.*/
  usb_device_driver_on_unmount_cb
      on_unmount_cb_ptr;  ///< Function called on unmount of a device compatible with this driver.
};

/**
 * @brief Initialize the USB device driver, it must be called after the
 *        registration of the desired device drivers.
 *
 */
void usb_driver_init();

/**
 * @brief Register a device driver into the USB device driver, can only be
 *        called before the driver is initialized.
 *
 * @param[in] device_driver Pointer to the driver being registered, the
 *              contents will be copied internally, so the pointer does not
 *              need to remain valid afterwards.
 * @return true if the registration succeeded.
 * @return false if the registration failed.
 */
bool usb_driver_register_device_driver(const struct usb_device_driver* device_driver);