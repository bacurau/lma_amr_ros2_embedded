#include "usb_driver.h"

// C standard library
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

// Third Party code, the "backed" driver
#include "tusb.h"
#include "tusb_config.h"

// LMA code
#include "log/log.h"

static const char TAG[] = "tusb";

// TODO change all asserts to contracts.

// TODO possible changes for the future:
// * The usb driver might can keep and pass around a context pointer to
//   alleviate the device driver from having to distinguish devices based on
//   address. This will move the complexity of bookkeeping from the device
//   driver to the USB driver.
// * Add a dummy driver that doesn't do anything, it will allow a more
//   homogenous treatment of unknown USB devices.

// Document:
// dev address -> address from the USB root
// instance or idx -> HID descriptor number?

// *****************************************************************************
//
// *****************************************************************************

#define kUSBDriverMaxDevices CFG_TUH_DEVICE_MAX
// TODO move this from here
#define USB_MAX_REPORT UINT8_C(4)

#define COMMON_LOG_STRING(thing)                                                                       \
  thing "(address: %" PRIu8 " instance: %" PRIu8 " VID: %04" PRIx16 " PID = %04" PRIx16 ")", dev_addr, \
      instance, vid, pid

// *****************************************************************************
// Invariants
// *****************************************************************************

// Invariants:
// [required driver data] The function for matching a driver to a device, and report callback, as well as the
// device driver name are required and can't be NULL.
//
// [N drivers for N devices] This stack is implemented under the assumption
// that up to N devices will ever be used, where N is the configured amount of
// simultaneous USB devices allowed. So at most there will be N different
// drivers.

// *****************************************************************************
// Private structures
// *****************************************************************************

// A structure that keeps which driver is associated to which device address.
struct device_driver_bind_record {
  uint8_t address;
  uint8_t driver_idx;
};

// *****************************************************************************
// Private variables.
// *****************************************************************************

// This is a array to keep record of all the drivers that can be used.
// This could be dynamically allocated to allow hot swapping of any amount of
// devices, but since this is a robot, this is unlikely to become a
// requirement.
static struct usb_device_driver registered_device_drivers[kUSBDriverMaxDevices] = {0};

// Keep track the amount of drivers registered. Since this is expected to be changed only during the config
// phase, it isn't atomic.
static uint8_t n_of_registered_device_drivers = 0;

// An array for bookkeeping which driver is bound to the devices enumerated.
// 0 is a special address in the USB standard and can't be used for actual
// devices, so this make it a great sentinel value.
static struct device_driver_bind_record bound_device_driver_records[kUSBDriverMaxDevices] = {0};

// *****************************************************************************
// Public functions.
// *****************************************************************************

void usb_driver_init() {
  // Configure the "backend" of the driver:
  tusb_rhport_init_t host_init = {
      .role = TUSB_ROLE_HOST,
      .speed = TUSB_SPEED_FULL,
  };

  // The STM32H7 only has one root port.
  tusb_init(0, &host_init);
}

bool usb_driver_register_device_driver(const struct usb_device_driver* device_driver) {
  // Disallowing the registration of callbacks after the stack has been
  // initialized, removes the possibility of race conditions for the array of
  // callbacks (Assuming that no callback will be registered in a interrupt,
  // which is reasonable, who would do this?), and simplifies the driver.
  if (tusb_inited()) {
    LOG_ERROR(
        TAG,
        "Can't register callbacks after the stack has been initialized. Refusing to register this driver.",
        0);
    return false;
  }

  // This forces the invariant [required driver data].
  if (device_driver->check_vid_pid_func_ptr == NULL || device_driver->on_received_report_cb_ptr == NULL ||
      device_driver->name == NULL) {
    LOG_ERROR(TAG,
              "Driver does not contain all the required callbacks or does not have a name. Refusing to "
              "register this driver.",
              0);
    return false;
  }

  // This does not need to be too generic, so we can expect that at most, the
  // amount of expected USB devices will be the amount maximum amount of
  // drivers needed.
  if (n_of_registered_device_drivers >= kUSBDriverMaxDevices) {
    LOG_ERROR(TAG,
              "Trying to register more callbacks than the expected USB devices (max configured: %" PRIu8 ").",
              kUSBDriverMaxDevices);
    return false;
  }
  registered_device_drivers[n_of_registered_device_drivers] = *device_driver;
  n_of_registered_device_drivers++;
  return true;
}

// *****************************************************************************
// Private functions.
// *****************************************************************************

/**
 * @brief This function tries to match all of the registered device drivers
 *        with the device with the given address. If it matches one, it will
 *        save this association into a internal array.
 *
 * @param address Address of the device being tested.
 * @return true If it found a matching driver and it saved internally.
 * @return false If no matching driver was found, or there was no space for it.
 */
static bool usb_driver_bind_device_driver(uint8_t address) {
  uint16_t vid, pid;
  tuh_vid_pid_get(address, &vid, &pid);

  // Iterate over all registered device drivers.
  for (uint8_t driver_idx = 0; driver_idx < n_of_registered_device_drivers; driver_idx++) {
    // This is a static array, it can't be NULL.
    struct usb_device_driver* driver = &registered_device_drivers[driver_idx];

    // Enforcing the invariant [required driver data].
    assert(driver->check_vid_pid_func_ptr != NULL && driver->on_received_report_cb_ptr != NULL &&
           driver->name != NULL);

    if (driver->check_vid_pid_func_ptr(vid, pid)) {
      LOG_INFO(TAG, "Found matching driver for device with name %s.", driver->name);

      // Try to add the driver to the bound drivers array.
      for (uint8_t i = 0; i < kUSBDriverMaxDevices; i++) {
        // 0 is used as a sentinel value since it can be used for any device as
        // per the USB standard.
        if (bound_device_driver_records[i].address == 0) {
          // Found empty slot.
          bound_device_driver_records[i].address = address;
          bound_device_driver_records[i].driver_idx = driver_idx;
          return true;  // Early return, don't look for any other callback.
        }
      }
      // From INVARIANT [N drivers for N devices], we can infer that this
      // should be impossible.
      LOG_ERROR(TAG, "No free space to associate the driver with the address, this is a bug.", 0);
      return false;
    }
  }

  LOG_INFO(TAG, "No driver matched the device.", 0);
  return false;
}

/**
 * @brief Clears a device driver from our internal tracking array.
 *
 * @param address Address of the device being unbind.
 * @return true
 * @return false
 */
static bool usb_driver_unbind_device_driver(uint8_t address) {
  uint16_t vid, pid;
  tuh_vid_pid_get(address, &vid, &pid);

  for (uint8_t i = 0; i < kUSBDriverMaxDevices; i++) {
    // 0 is used as a sentinel value since it can be used for any device as
    // per the USB standard.
    if (bound_device_driver_records[i].address == address) {
      bound_device_driver_records[i].address = 0;
      bound_device_driver_records[i].driver_idx = 0;
      return true;  // Early return, there should be no other driver bound to this address.
    }
  }

  // If there was no driver bound in the first place, this is ok, otherwise this is a bug.
  LOG_WARNING(TAG, "Could not unbind the driver for the device %" PRIu8 ", this might be ok.", address);
  return false;
}

/**
 * @brief Get the device driver bound to the device.
 *
 * @param address Address of the device being "probed".
 * @return struct usb_device_driver* Pointer to the driver, or NULL if no
 *           driver was found.
 */
static struct usb_device_driver* usb_driver_get_bound_device_driver(uint8_t address) {
  // The address 0 is special for USB, and is only used during enumeration, it
  // should never appear here.
  assert(address != 0);

  // Linear search, kUSBDriverMaxDevices will probably be small.
  for (uint8_t i = 0; i < kUSBDriverMaxDevices; i++) {
    if (bound_device_driver_records[i].address == address) {
      return &registered_device_drivers[bound_device_driver_records[i].driver_idx];
    }
  }

  return NULL;
}

static void handle_receive_report_failure() {
  // TODO this needs to be better handled, perhaps with a USB reset? Since otherwise the MCU will never
  // request data to the device again.
  LOG_ERROR(TAG, "Error: cannot request to receive report", 0);
}

// *****************************************************************************
// These functions are not part of our api, so they don't appear in our .h, but they must
// have external linkage since the tiny usb stack requires them to be
// implemented.
// *****************************************************************************

void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* desc_report, uint16_t desc_len) {
  (void)TAG;
  (void)desc_report;
  (void)desc_len;
  uint16_t vid, pid;
  tuh_vid_pid_get(dev_addr, &vid, &pid);

  LOG_INFO(TAG, "HID device address = %d, instance = %d is mounted", dev_addr, instance);
  LOG_INFO(TAG, "VID = %04x, PID = %04x", vid, pid);

  LOG_INFO(TAG, COMMON_LOG_STRING("HID device mounted "), 0);

  // This debug block is not very useful without the USB spec in hands to see
  // what these numbers mean. The source of tuh_hid_parse_report_descriptor
  // contains references to the relevant sections of the USB spec.
#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)
  // Note: if report descriptor length > CFG_TUH_ENUMERATION_BUFSIZE, it will
  // be skipped therefore desc_report = NULL, desc_len = 0

  // tuh_hid_parse_report_descriptor does not guard against NULL.
  if (desc_report != NULL) {
    static tuh_hid_report_info_t report_info_arr[USB_MAX_REPORT];
    uint8_t report_number =
        tuh_hid_parse_report_descriptor(report_info_arr, USB_MAX_REPORT, desc_report, desc_len);
    for (uint8_t i = 0; i < report_number; i++) {
      LOG_VERBOSE(TAG, "%" PRIu8 ": id = %" PRIu8 ",usage_page = %" PRIu8 ", usage = %" PRIu16, i,
                  report_info_arr[i].report_id, report_info_arr[i].usage, report_info_arr[i].usage_page);
    }
  } else {
    LOG_VERBOSE(TAG, "descriptor length > CFG_TUH_ENUMERATION_BUFSIZE, skipping its print.", 0);
  }
#endif  // (CURRENT_LOG_LEVEL >= LOG_LEVEL_INFO)

  if (!usb_driver_bind_device_driver(dev_addr)) {
    // Failed to associate the device with a driver.
    LOG_WARNING(TAG, "No matching driver for device.", 0);
    return;  // Early return, can't do much else.
  }

  struct usb_device_driver* device_driver = usb_driver_get_bound_device_driver(dev_addr);

  // We literally just attached the driver, if it is NULL, then we found a bug.
  assert(device_driver != NULL);

  if (device_driver->on_mount_cb_ptr == NULL) {
    // This isn't disallowed.
    LOG_INFO(TAG, "NULL on_mount callback.", 0);
  } else {
    device_driver->on_mount_cb_ptr(dev_addr, instance, desc_report, desc_len, vid, pid);
  }

  // request to receive report
  // tuh_hid_report_received_cb() will be invoked when report is available
  if (!tuh_hid_receive_report(dev_addr, instance)) {
    handle_receive_report_failure();
  }
}

// Invoked when device with hid interface is un-mounted
void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t instance) {
  uint16_t vid, pid;
  tuh_vid_pid_get(dev_addr, &vid, &pid);
  // LOG_INFO(TAG, "Unmounted HID device address = %d, instance = %d is unmounted", dev_addr, instance);
  LOG_INFO(TAG, COMMON_LOG_STRING("HID device unmounted "), 0);

  struct usb_device_driver* device_driver = usb_driver_get_bound_device_driver(dev_addr);

  // The device might not have a driver bound to it.
  if (device_driver != NULL) {
    if (device_driver->on_unmount_cb_ptr) {
      device_driver->on_unmount_cb_ptr(dev_addr, instance, vid, pid);
    } else {
      // This isn't disallowed.
      LOG_INFO(TAG, "NULL on_unmount callback.", 0);
    }
  }

  usb_driver_unbind_device_driver(dev_addr);
}

// Invoked when received report from device via interrupt endpoint
void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* report, uint16_t len) {
  uint16_t vid, pid;
  tuh_vid_pid_get(dev_addr, &vid, &pid);
  LOG_VERBOSE(TAG, COMMON_LOG_STRING("Received HID a report "), 0);

  struct usb_device_driver* driver = usb_driver_get_bound_device_driver(dev_addr);

  // The USB host should've never asked for a report from a device that did not
  // had a driver for it.
  assert(driver != NULL);

  // Just enforcing the Invariant [required driver data].
  assert(driver->on_received_report_cb_ptr != NULL);

  driver->on_received_report_cb_ptr(dev_addr, instance, report, len, vid, pid);

  if (!tuh_hid_receive_report(dev_addr, instance)) {
    handle_receive_report_failure();
  }
}
