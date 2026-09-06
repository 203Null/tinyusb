/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2024 Mitsumine Suzu (verylowfreq)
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
 * This file is part of the TinyUSB stack.
 */

#include "tusb_option.h"

#if CFG_TUH_ENABLED && defined(TUP_USBIP_WCH_USBFS) && defined(CFG_TUH_WCH_USBIP_USBFS) && CFG_TUH_WCH_USBIP_USBFS

#include <stdlib.h>

#include "host/hcd.h"
#include "host/usbh.h"
#include "host/usbh_pvt.h"
#include "ch32_usbfs_reg.h"

#define USBFS_RX_BUF_LEN 64
#define USBFS_TX_BUF_LEN 64
TU_ATTR_ALIGNED(4) static uint8_t USBFS_RX_Buf[USBFS_RX_BUF_LEN];
TU_ATTR_ALIGNED(4) static uint8_t USBFS_TX_Buf[USBFS_TX_BUF_LEN];

#define USB_XFER_TIMEOUT_MILLIS 100
// #define USB_INTERRUPT_XFER_TIMEOUT_MILLIS 1

#define USBFS_WAIT_USB_TRANSFER_CNT   1000U
#define USBFS_CTRL_STAGE_DELAY_US      100U
#define USBFS_DETACH_CONFIRM_US       2000U
#define USBFS_TRANS_RESULT_DISCONNECT  0xFEU
#define USBFS_TRANS_RESULT_TIMEOUT     0xFFU

#define PANIC(...)                            \
  do {                                        \
    printf("%s() L%d: ", __func__, __LINE__); \
    printf("\r\n[PANIC] " __VA_ARGS__);       \
    while (true) {}                           \
  } while (false)

#define LOG_CH32_USBFSH(...) TU_LOG3(__VA_ARGS__)

#ifndef CH32_USBFS_HCD_DEBUG
#define CH32_USBFS_HCD_DEBUG 0
#endif

#ifndef CH32_USBFS_HOST_CTRL_INIT
#define CH32_USBFS_HOST_CTRL_INIT 0U
#endif

#ifndef CH32_USBFS_CORE_CLOCK_HZ
#define CH32_USBFS_CORE_CLOCK_HZ 48000000UL
#endif

#if CH32_USBFS_HCD_DEBUG
#define HLOG(...) do { printf("[HCD] "); printf(__VA_ARGS__); } while (0)
#else
#define HLOG(...) do {} while (0)
#endif

// Busywait for delay microseconds/nanoseconds
TU_ATTR_ALWAYS_INLINE static inline void loopdelay(uint32_t count) {
  volatile uint32_t c = count / 3;
  if (c == 0) { return; }
  // while (c-- != 0);
  asm volatile(
    "1:                     \n" // loop label
    "    addi  %0, %0, -1   \n" // c--
    "    bne   %0, zero, 1b \n" // if (c != 0) goto loop
    : "+r"(c) // c is input/output operand
  );
}

// Endpoint status
typedef struct usb_edpt {
  // Is this a valid struct
  bool configured;

  uint8_t dev_addr;
  uint8_t ep_addr;
  uint8_t max_packet_size;

  uint8_t xfer_type;

  // Data toggle (0 or not 0) for DATA0/1
  uint8_t data_toggle;

  bool is_nak_pending;
  uint16_t buflen;
  uint16_t xferred_len;
  uint8_t* buf;
} usb_edpt_t;

static usb_edpt_t usb_edpt_list[CFG_TUH_DEVICE_MAX * 6] = {};

typedef struct usb_current_xfer_st {
  bool is_busy;
  uint8_t dev_addr;
  uint8_t ep_addr;
  uint8_t retry_count;
  // Xfer started time in millis for timeout
  uint32_t start_ms;
  uint8_t *buffer;
  uint16_t bufferlen;
  uint16_t xferred_len;
} usb_current_xfer_t;

static volatile usb_current_xfer_t usb_current_xfer_info = {};

static usb_edpt_t *get_edpt_record(uint8_t dev_addr, uint8_t ep_addr) {
  for (size_t i = 0; i < TU_ARRAY_SIZE(usb_edpt_list); i++) {
    usb_edpt_t *cur = &usb_edpt_list[i];
    if (cur->configured && cur->dev_addr == dev_addr && cur->ep_addr == ep_addr) {
      return cur;
    }
  }
  return NULL;
}

static usb_edpt_t *get_empty_record_slot(void) {
  for (size_t i = 0; i < TU_ARRAY_SIZE(usb_edpt_list); i++) {
    if (!usb_edpt_list[i].configured) {
      return &usb_edpt_list[i];
    }
  }
  return NULL;
}

static usb_edpt_t *add_edpt_record(uint8_t dev_addr, uint8_t ep_addr, uint16_t max_packet_size, uint8_t xfer_type) {
  usb_edpt_t *slot = get_empty_record_slot();
  TU_ASSERT(slot != NULL, NULL);

  slot->dev_addr = dev_addr;
  slot->ep_addr = ep_addr;
  slot->max_packet_size = max_packet_size;
  slot->xfer_type = xfer_type;
  slot->data_toggle = 0;
  slot->is_nak_pending = false;
  slot->buflen = 0;
  slot->buf = NULL;

  slot->configured = true;

  return slot;
}

static usb_edpt_t *get_or_add_edpt_record(uint8_t dev_addr, uint8_t ep_addr, uint16_t max_packet_size, uint8_t xfer_type) {
  usb_edpt_t *ret = get_edpt_record(dev_addr, ep_addr);
  if (ret != NULL) {
    return ret;
  } else {
    return add_edpt_record(dev_addr, ep_addr, max_packet_size, xfer_type);
  }
}

static void remove_edpt_record_for_device(uint8_t dev_addr) {
  for (size_t i = 0; i < TU_ARRAY_SIZE(usb_edpt_list); i++) {
    if (usb_edpt_list[i].configured && usb_edpt_list[i].dev_addr == dev_addr) {
      usb_edpt_list[i].configured = false;
    }
  }
}

static void remove_all_edpt_records(void) {
  for (size_t i = 0; i < TU_ARRAY_SIZE(usb_edpt_list); i++) {
    usb_edpt_list[i].configured = false;
    usb_edpt_list[i].is_nak_pending = false;
    usb_edpt_list[i].buflen = 0;
    usb_edpt_list[i].buf = NULL;
    usb_edpt_list[i].data_toggle = 0;
  }
}

// static void dump_edpt_record_list() {
//     for (size_t i = 0; i < TU_ARRAY_SIZE(usb_edpt_list); i++) {
//         usb_edpt_t* cur = &usb_edpt_list[i];
//         if (cur->configured) {
//             printf("[%2d] Device 0x%02x Endpoint 0x%02x\r\n", i, cur->dev_addr, cur->ep_addr);
//         } else {
//             printf("[%2d] not configured\r\n", i);
//         }
//     }
// }

static bool interrupt_enabled = false;
static uint32_t ignore_detach_until_ms = 0;
static bool port_reset_in_progress = false;
static bool port_attached_latched = false;

static void hardware_update_port_speed(tusb_speed_t speed);
static bool hardware_device_attached(void);
static void hardware_set_port_address_speed(uint8_t dev_addr);
tusb_speed_t hcd_port_speed_get(uint8_t rhport);

static inline bool hardware_attached_from_mis_st(uint8_t mis_st) {
  return (mis_st & USBFS_UMS_DEV_ATTACH) != 0;
}

static inline void hardware_delay_us(uint32_t us) {
  loopdelay(CH32_USBFS_CORE_CLOCK_HZ / 1000000U * us);
}

static void reset_current_xfer_state(void) {
  tu_memclr((void*) &usb_current_xfer_info, sizeof(usb_current_xfer_info));
}

static void hardware_abort_pending_transfer(void) {
  USBOTG_H_FS->HOST_EP_PID = 0x00;
  USBOTG_H_FS->HOST_TX_LEN = 0;
  USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER | USBFS_UIF_HST_SOF | USBFS_UIF_DETECT;
}

static void cleanup_device_runtime_state(uint8_t dev_addr) {
  for (size_t i = 0; i < TU_ARRAY_SIZE(usb_edpt_list); i++) {
    usb_edpt_t* edpt = &usb_edpt_list[i];
    if (edpt->configured && edpt->dev_addr == dev_addr) {
      edpt->is_nak_pending = false;
      edpt->buflen = 0;
      edpt->buf = NULL;
      edpt->data_toggle = 0;
    }
  }

  if (usb_current_xfer_info.dev_addr == dev_addr) {
    hardware_abort_pending_transfer();
    reset_current_xfer_state();
  }
}

static void abort_host_runtime_state(void) {
  hardware_abort_pending_transfer();
  reset_current_xfer_state();
  USBOTG_H_FS->DEV_ADDR = 0;
}

static void cleanup_host_runtime_state(void) {
  abort_host_runtime_state();
  remove_all_edpt_records();
}

static void hardware_disable_root_port(void) {
  USBOTG_H_FS->HOST_SETUP &= ~(USBFS_UH_SOF_EN | USBFS_UH_PRE_PID_EN);
  USBOTG_H_FS->HOST_CTRL &= ~(USBFS_UH_PORT_EN | USBFS_UH_LOW_SPEED | USBFS_UH_BUS_RESET);
  hardware_update_port_speed(TUSB_SPEED_FULL);
}

static bool hardware_wait_for_attach_stable(uint32_t timeout_ms, uint8_t stable_samples) {
  uint8_t stable_count = 0;

  while (timeout_ms--) {
    if (hardware_device_attached()) {
      if (++stable_count >= stable_samples) {
        return true;
      }
    } else {
      stable_count = 0;
    }

    tusb_time_delay_ms_api(1);
  }

  return false;
}

static bool hardware_wait_for_detach_stable(uint32_t confirm_us) {
  const uint32_t sample_us = 250U;
  uint32_t waited_us = 0;

  while (waited_us < confirm_us) {
    if (hardware_device_attached()) {
      return false;
    }

    hardware_delay_us(sample_us);
    waited_us += sample_us;
  }

  return !hardware_device_attached();
}

static bool hardware_enable_root_port(void) {
  if (!hardware_wait_for_attach_stable(8, 2)) {
    hardware_disable_root_port();
    return false;
  }

  if ((USBOTG_H_FS->HOST_CTRL & USBFS_UH_PORT_EN) == 0) {
    hardware_update_port_speed(hcd_port_speed_get(0));
  }

  USBOTG_H_FS->HOST_CTRL |= USBFS_UH_PORT_EN;
  USBOTG_H_FS->HOST_SETUP |= USBFS_UH_SOF_EN;
  return true;
}

static uint8_t hardware_transact_blocking(uint8_t pid_edpt, uint8_t endp_tog, uint16_t *rx_len_out) {
  uint8_t retry_count = 0;
  const uint32_t start_ms = tusb_time_millis_api();

  USBOTG_H_FS->HOST_TX_CTRL = endp_tog;
  USBOTG_H_FS->HOST_RX_CTRL = endp_tog;

  // NAK is not an error, but an unresponsive control endpoint must not hang the task.
  while (retry_count < 10 && (uint32_t)(tusb_time_millis_api() - start_ms) < 500U) {
    uint32_t wait_count = USBFS_WAIT_USB_TRANSFER_CNT;
    bool count_retry = true;

    USBOTG_H_FS->HOST_EP_PID = pid_edpt;
    USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER;

    while (wait_count-- && ((USBOTG_H_FS->INT_FG & USBFS_UIF_TRANSFER) == 0)) {
      hardware_delay_us(1);
    }

    USBOTG_H_FS->HOST_EP_PID = 0x00;

    if ((USBOTG_H_FS->INT_FG & USBFS_UIF_TRANSFER) == 0) {
      retry_count++;
      continue;
    }

    if (rx_len_out) {
      *rx_len_out = USBOTG_H_FS->RX_LEN;
    }

    uint8_t status = USBOTG_H_FS->INT_ST;
    uint8_t response_pid = status & USBFS_UIS_H_RES_MASK;
    HLOG("BLK XFER: pid_edpt=%02x status=%02x resp=%02x rx_len=%u\r\n",
         pid_edpt, status, response_pid, rx_len_out ? *rx_len_out : 0);

    if (status & USBFS_UIS_TOG_OK) {
      return 0;
    }

    if (response_pid == USB_PID_STALL) {
      return response_pid;
    }

    if (response_pid == USB_PID_NAK) {
      count_retry = false;
    } else {
      switch (pid_edpt >> 4) {
        case USB_PID_SETUP:
        case USB_PID_OUT:
          if (response_pid != 0) {
            return response_pid;
          }
          break;

        case USB_PID_IN:
          if ((response_pid == USB_PID_DATA0) || (response_pid == USB_PID_DATA1)) {
            return 0;
          }
          if (response_pid != 0) {
            return response_pid;
          }
          break;

        default:
          return 0xFF;
      }
    }

    hardware_delay_us(20);

    if (USBOTG_H_FS->INT_FG & USBFS_UIF_DETECT) {
      hardware_delay_us(200);
      if ((USBOTG_H_FS->HOST_CTRL & USBFS_UH_PORT_EN) == 0) {
        return USBFS_TRANS_RESULT_DISCONNECT;
      }
      USBOTG_H_FS->INT_FG = USBFS_UIF_DETECT;
    }

    if (count_retry) {
      retry_count++;
    }
  }

  return USBFS_TRANS_RESULT_TIMEOUT;
}

static bool ep0_transfer_blocking(uint8_t dev_addr, uint8_t ep_addr, uint8_t *buffer, uint16_t buflen) {
  usb_edpt_t *edpt_info = get_edpt_record(dev_addr, ep_addr);
  uint16_t total_xferred = 0;
  uint8_t ep_num = tu_edpt_number(ep_addr);
  uint8_t prev_int_en;
  bool prev_int_state;
  bool success = true;

  TU_ASSERT(edpt_info != NULL, false);
  TU_ASSERT(ep_num == 0, false);

  while (usb_current_xfer_info.is_busy) {}
  usb_current_xfer_info.is_busy = true;
  usb_current_xfer_info.dev_addr = dev_addr;
  usb_current_xfer_info.ep_addr = ep_addr;
  usb_current_xfer_info.retry_count = 0;
  usb_current_xfer_info.start_ms = tusb_time_millis_api();
  usb_current_xfer_info.buffer = buffer;
  usb_current_xfer_info.bufferlen = buflen;
  usb_current_xfer_info.xferred_len = 0;

  prev_int_state = interrupt_enabled;
  prev_int_en = USBOTG_H_FS->INT_EN;
  hcd_int_disable(0);
  USBOTG_H_FS->INT_EN &= (uint8_t)~USBFS_UIE_TRANSFER;
  USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER | USBFS_UIF_HST_SOF;
  hardware_set_port_address_speed(dev_addr);

  if (tu_edpt_dir(ep_addr) == TUSB_DIR_IN) {
    if (buflen == 0) {
      hardware_delay_us(USBFS_CTRL_STAGE_DELAY_US);
      uint16_t rx_len = 0;
      uint8_t result = hardware_transact_blocking((USB_PID_IN << 4) | 0x00,
                                                  edpt_info->data_toggle ? USBFS_UH_R_TOG : 0,
                                                  &rx_len);
      if (result != 0) {
        success = false;
      } else {
        edpt_info->data_toggle ^= 0x01;
      }
    } else {
      while (total_xferred < buflen) {
      hardware_delay_us(USBFS_CTRL_STAGE_DELAY_US);
      uint16_t rx_len = 0;
      uint8_t result = hardware_transact_blocking((USB_PID_IN << 4) | 0x00,
                                                  edpt_info->data_toggle ? USBFS_UH_R_TOG : 0,
                                                  &rx_len);
      if (result != 0) {
        success = false;
        break;
      }

      uint16_t copy_len = TU_MIN((uint16_t)rx_len, (uint16_t)(buflen - total_xferred));
      memcpy(buffer + total_xferred, USBFS_RX_Buf, copy_len);
      total_xferred += copy_len;
      edpt_info->data_toggle ^= 0x01;

      if ((rx_len < edpt_info->max_packet_size) || (total_xferred == buflen)) {
        break;
      }
    }
    }
  } else {
    do {
      hardware_delay_us(USBFS_CTRL_STAGE_DELAY_US);
      uint16_t tx_len = TU_MIN(edpt_info->max_packet_size, (uint16_t)(buflen - total_xferred));
      USBOTG_H_FS->HOST_TX_LEN = tx_len;
      if (tx_len) {
        memcpy(USBFS_TX_Buf, buffer + total_xferred, tx_len);
      }

      uint8_t result = hardware_transact_blocking((USB_PID_OUT << 4) | 0x00,
                                                  edpt_info->data_toggle ? USBFS_UH_T_TOG : 0,
                                                  NULL);
      if (result != 0) {
        success = false;
        break;
      }

      total_xferred += tx_len;
      edpt_info->data_toggle ^= 0x01;
    } while (total_xferred < buflen);
  }

  USBOTG_H_FS->HOST_EP_PID = 0x00;
  USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER | USBFS_UIF_HST_SOF;
  USBOTG_H_FS->INT_EN = prev_int_en;
  if (prev_int_state) {
    hcd_int_enable(0);
  }

  usb_current_xfer_info.is_busy = false;
  if (success) {
    hcd_event_xfer_complete(dev_addr, ep_addr, total_xferred, XFER_RESULT_SUCCESS, false);
  } else {
    hcd_event_xfer_complete(dev_addr, ep_addr, total_xferred, XFER_RESULT_FAILED, false);
  }

  return true;
}

/** Enable or disable USBFS Host function */
static void hardware_init_host(bool enabled) {
  // Reset USBOTG module
  USBOTG_H_FS->BASE_CTRL = USBFS_UC_RESET_SIE | USBFS_UC_CLR_ALL;

  tusb_time_delay_ms_api(1);
  USBOTG_H_FS->BASE_CTRL = 0;

  if (!enabled) {
    // Disable all feature
    cleanup_host_runtime_state();
    USBOTG_H_FS->BASE_CTRL = 0;
  } else {
    hcd_int_disable(0);
    USBOTG_H_FS->BASE_CTRL = USBFS_UC_HOST_MODE;
    USBOTG_H_FS->HOST_CTRL = CH32_USBFS_HOST_CTRL_INIT;
    USBOTG_H_FS->DEV_ADDR = 0;
    USBOTG_H_FS->HOST_EP_MOD = USBFS_UH_EP_TX_EN | USBFS_UH_EP_RX_EN;
    USBOTG_H_FS->HOST_RX_DMA = (uint32_t) USBFS_RX_Buf;
    USBOTG_H_FS->HOST_TX_DMA = (uint32_t) USBFS_TX_Buf;
    USBOTG_H_FS->HOST_RX_CTRL = 0;
    USBOTG_H_FS->HOST_TX_CTRL = 0;
    USBOTG_H_FS->HOST_SETUP = 0;
    USBOTG_H_FS->BASE_CTRL = USBFS_UC_HOST_MODE | USBFS_UC_INT_BUSY | USBFS_UC_DMA_EN;
    USBOTG_H_FS->INT_FG = 0xFF;
    USBOTG_H_FS->INT_EN = USBFS_UIE_TRANSFER | USBFS_UIE_DETECT;
    ignore_detach_until_ms = 0;
    port_reset_in_progress = false;
    port_attached_latched = false;
    cleanup_host_runtime_state();
  }
}

static bool hardware_start_xfer(uint8_t pid, uint8_t ep_addr, uint8_t data_toggle) {
  LOG_CH32_USBFSH("hardware_start_xfer(pid=%s(0x%02x), ep_addr=0x%02x, toggle=%d)\r\n",
                  pid == USB_PID_IN ? "IN" : pid == USB_PID_OUT ? "OUT"
                                         : pid == USB_PID_SETUP ? "SETUP"
                                                                : "(other)",
                  pid, ep_addr, data_toggle);

  //WORKAROUND: For LowSpeed device, insert small delay
  bool is_lowspeed_device = tuh_speed_get(usb_current_xfer_info.dev_addr) == TUSB_SPEED_LOW;
  if (is_lowspeed_device) {
    //NOTE: worked -> core_clock / 1000000 * 50, 25
    //      NOT worked -> 20 and less
    loopdelay(CH32_USBFS_CORE_CLOCK_HZ / 1000000 * 40);
  }

  uint8_t pid_edpt = (pid << 4) | (tu_edpt_number(ep_addr) & 0x0f);
  USBOTG_H_FS->HOST_TX_CTRL = (data_toggle != 0) ? USBFS_UH_T_TOG : 0;
  USBOTG_H_FS->HOST_RX_CTRL = (data_toggle != 0) ? USBFS_UH_R_TOG : 0;
  USBOTG_H_FS->HOST_EP_PID = pid_edpt;
  USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER;
  return true;
}


/** Set device address to communicate */
static void hardware_update_device_address(uint8_t dev_addr) {
  // Keep the bit of GP_BIT. Other 7bits are actual device address.
  USBOTG_H_FS->DEV_ADDR = (USBOTG_H_FS->DEV_ADDR & USBFS_UDA_GP_BIT) | (dev_addr & USBFS_USB_ADDR_MASK);
}

/** Set port speed */
static void hardware_update_port_speed(tusb_speed_t speed) {
  LOG_CH32_USBFSH("hardware_update_port_speed(%s)\r\n", speed == TUSB_SPEED_FULL ? "Full" : speed == TUSB_SPEED_LOW ? "Low"
                                                                                                                    : "(invalid)");
  switch (speed) {
    case TUSB_SPEED_LOW:
      USBOTG_H_FS->BASE_CTRL |= USBFS_UC_LOW_SPEED;
      USBOTG_H_FS->HOST_CTRL |= USBFS_UH_LOW_SPEED;
      USBOTG_H_FS->HOST_SETUP |= USBFS_UH_PRE_PID_EN;
      return;
    case TUSB_SPEED_FULL:
      USBOTG_H_FS->BASE_CTRL &= ~USBFS_UC_LOW_SPEED;
      USBOTG_H_FS->HOST_CTRL &= ~USBFS_UH_LOW_SPEED;
      USBOTG_H_FS->HOST_SETUP &= ~USBFS_UH_PRE_PID_EN;
      return;
    default:
      PANIC("hardware_update_port_speed(%d)\r\n", speed);
  }
}

static void hardware_set_port_address_speed(uint8_t dev_addr) {
  hardware_update_device_address(dev_addr);
  tusb_speed_t rhport_speed = hcd_port_speed_get(0);
  tusb_speed_t dev_speed = tuh_speed_get(dev_addr);
  hardware_update_port_speed(dev_speed);
  if (rhport_speed == TUSB_SPEED_FULL && dev_speed == TUSB_SPEED_LOW) {
    USBOTG_H_FS->HOST_CTRL &= ~USBFS_UH_LOW_SPEED;
  }
}

static bool hardware_device_attached(void) {
  return hardware_attached_from_mis_st(USBOTG_H_FS->MIS_ST);
}

//--------------------------------------------------------------------+
// HCD API
//--------------------------------------------------------------------+
bool hcd_init(uint8_t rhport, const tusb_rhport_init_t *rh_init) {
  (void) rhport;
  (void) rh_init;
  hardware_init_host(true);

  return true;
}

bool hcd_deinit(uint8_t rhport) {
  (void) rhport;
  hardware_init_host(false);

  return true;
}

static bool int_state_for_portreset = false;

void hcd_port_reset(uint8_t rhport) {
  (void) rhport;
  LOG_CH32_USBFSH("hcd_port_reset()\r\n");
  int_state_for_portreset = interrupt_enabled;
  port_reset_in_progress = true;
  hcd_int_disable(rhport);
  hardware_update_device_address(0x00);
  hardware_disable_root_port();
  hardware_update_port_speed(TUSB_SPEED_FULL);
  USBOTG_H_FS->HOST_CTRL |= USBFS_UH_BUS_RESET;
  HLOG("port reset start: HOST_CTRL=%02x MIS_ST=%02x\r\n", USBOTG_H_FS->HOST_CTRL, USBOTG_H_FS->MIS_ST);

  return;
}

void hcd_port_reset_end(uint8_t rhport) {
  (void) rhport;
  LOG_CH32_USBFSH("hcd_port_reset_end()\r\n");

  USBOTG_H_FS->HOST_CTRL &= ~USBFS_UH_BUS_RESET;
  tusb_time_delay_ms_api(2);
  port_reset_in_progress = false;

  bool attached = hardware_enable_root_port();
  port_attached_latched = attached;
  if (attached) {
    ignore_detach_until_ms = tusb_time_millis_api() + 25;
  } else {
    ignore_detach_until_ms = 0;
  }
  HLOG("port reset end: HOST_CTRL=%02x HOST_SETUP=%04x MIS_ST=%02x attached=%u\r\n",
       USBOTG_H_FS->HOST_CTRL, USBOTG_H_FS->HOST_SETUP, USBOTG_H_FS->MIS_ST, attached ? 1 : 0);

  // Suppress stale DETECT edge after reset end.
  USBOTG_H_FS->INT_FG = USBFS_UIF_DETECT;

  if (int_state_for_portreset) {
    hcd_int_enable(rhport);
  }
}

bool hcd_port_connect_status(uint8_t rhport) {
  (void) rhport;

  // Report debounced software-latched attach state.
  return port_attached_latched;
}

tusb_speed_t hcd_port_speed_get(uint8_t rhport) {
  (void) rhport;
  if (USBOTG_H_FS->MIS_ST & USBFS_UMS_DM_LEVEL) {
    return TUSB_SPEED_LOW;
  } else {
    return TUSB_SPEED_FULL;
  }
}

// Close all opened endpoint belong to this device
void hcd_device_close(uint8_t rhport, uint8_t dev_addr) {
  (void) rhport;
  LOG_CH32_USBFSH("hcd_device_close(%d, 0x%02x)\r\n", rhport, dev_addr);
  cleanup_device_runtime_state(dev_addr);
  remove_edpt_record_for_device(dev_addr);
}

uint32_t hcd_frame_number(uint8_t rhport) {
  (void) rhport;

  return tusb_time_millis_api();
}

void hcd_int_enable(uint8_t rhport) {
  (void) rhport;
  NVIC_EnableIRQ(USBFS_IRQn);
  interrupt_enabled = true;
}

void hcd_int_disable(uint8_t rhport) {
  (void) rhport;
  NVIC_DisableIRQ(USBFS_IRQn);
  interrupt_enabled = false;
}


static void xfer_retry(void* _params) {
  LOG_CH32_USBFSH("xfer_retry()\r\n");
  usb_edpt_t* edpt_info = (usb_edpt_t*)_params;
  if (edpt_info->is_nak_pending) {

    uint8_t dev_addr = edpt_info->dev_addr;
    uint8_t ep_addr = edpt_info->ep_addr;
    uint16_t buflen = edpt_info->buflen;
    uint8_t* buf = edpt_info->buf;

    // Check connectivity
    usb_edpt_t* edpt_info_current = get_edpt_record(dev_addr, ep_addr);
    if (edpt_info_current) {
        hcd_edpt_xfer(0, dev_addr, ep_addr, buf, buflen);
    }
  }
}


void hcd_int_handler(uint8_t rhport, bool in_isr) {
  (void) rhport;
  (void) in_isr;
  bool detect_seen = false;

  if ((USBOTG_H_FS->INT_FG & USBFS_UIF_HST_SOF) && !(USBOTG_H_FS->INT_FG & USBFS_UIF_TRANSFER)) {
    USBOTG_H_FS->INT_FG = USBFS_UIF_HST_SOF;
    return;
  }

  if (USBOTG_H_FS->INT_FG & USBFS_UIF_DETECT) {
    detect_seen = true;
    // Clear the flag.
    USBOTG_H_FS->INT_FG = USBFS_UIF_DETECT;
    if (port_reset_in_progress || (USBOTG_H_FS->HOST_CTRL & USBFS_UH_BUS_RESET)) {
      HLOG("INT DETECT ignored during BUS_RESET: MIS_ST=%02x HOST_CTRL=%02x\r\n",
           USBOTG_H_FS->MIS_ST, USBOTG_H_FS->HOST_CTRL);
    } else {
      uint8_t mis_st = USBOTG_H_FS->MIS_ST;
      bool attached = hardware_attached_from_mis_st(mis_st);
      HLOG("INT DETECT: attached=%u port_en=%u MIS_ST=%02x INT_FG=%02x INT_ST=%02x HOST_CTRL=%02x\r\n",
           attached ? 1 : 0,
           (USBOTG_H_FS->HOST_CTRL & USBFS_UH_PORT_EN) ? 1 : 0,
           mis_st, USBOTG_H_FS->INT_FG, USBOTG_H_FS->INT_ST, USBOTG_H_FS->HOST_CTRL);

      if (attached) {
        if (!port_attached_latched) {
          port_attached_latched = true;
          HLOG("DEVICE INSERTED (physical attach)\r\n");
          hcd_event_device_attach(rhport, true);
        } else {
          HLOG("attach level kept high, skip duplicate attach event\r\n");
        }
      } else {
        if (tusb_time_millis_api() < ignore_detach_until_ms) {
          HLOG("detach ignored in reset settle window\r\n");
          return;
        }
        if (!port_attached_latched) {
          HLOG("detach while already detached, ignore\r\n");
        } else if (!hardware_wait_for_detach_stable(USBFS_DETACH_CONFIRM_US)) {
          HLOG("detach glitch ignored\r\n");
        } else {
          port_attached_latched = false;
          abort_host_runtime_state();
          hardware_disable_root_port();
          HLOG("DEVICE REMOVED (physical detach)\r\n");
          hcd_event_device_remove(rhport, true);
        }
      }
    }
  }

  if (USBOTG_H_FS->INT_FG & USBFS_UIF_TRANSFER) {
    uint8_t status = USBOTG_H_FS->INT_ST;
    USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER;
    uint8_t pid_edpt = USBOTG_H_FS->HOST_EP_PID;
    uint8_t dev_addr = USBOTG_H_FS->DEV_ADDR & USBFS_USB_ADDR_MASK;
    USBOTG_H_FS->HOST_EP_PID = 0x00;

    uint8_t request_pid = pid_edpt >> 4;
    uint8_t response_pid = status & USBFS_UIS_H_RES_MASK;
    uint8_t ep_addr = pid_edpt & 0x0f;
    if (request_pid == USB_PID_IN) {
      ep_addr |= 0x80;
    }

    if (!usb_current_xfer_info.is_busy) {
      return;
    }

    usb_edpt_t *edpt_info = get_edpt_record(dev_addr, ep_addr);
    if (edpt_info == NULL) {
      usb_current_xfer_info.is_busy = false;
      hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, in_isr);
      return;
    }

    if (status & USBFS_UIS_TOG_OK) {
      edpt_info->data_toggle ^= 0x01;

      switch (request_pid) {
        case USB_PID_SETUP:
        case USB_PID_OUT: {
          uint16_t tx_len = USBOTG_H_FS->HOST_TX_LEN;
          usb_current_xfer_info.bufferlen -= tx_len;
          usb_current_xfer_info.xferred_len += tx_len;
          if (usb_current_xfer_info.bufferlen == 0) {
            LOG_CH32_USBFSH("USB_PID_%s completed %d bytes\r\n", request_pid == USB_PID_OUT ? "OUT" : "SETUP", usb_current_xfer_info.xferred_len);
            usb_current_xfer_info.is_busy = false;
            hcd_event_xfer_complete(dev_addr, ep_addr, usb_current_xfer_info.xferred_len, XFER_RESULT_SUCCESS, in_isr);
            return;
          } else {
            LOG_CH32_USBFSH("USB_PID_OUT continue...\r\n");
            usb_current_xfer_info.buffer += tx_len;
            uint16_t copylen = TU_MIN(edpt_info->max_packet_size, usb_current_xfer_info.bufferlen);
            USBOTG_H_FS->HOST_TX_LEN = copylen;
            memcpy(USBFS_TX_Buf, usb_current_xfer_info.buffer, copylen);
            hardware_start_xfer(USB_PID_OUT, ep_addr, edpt_info->data_toggle);
            return;
          }
        }
        case USB_PID_IN: {
          uint16_t received_len = USBOTG_H_FS->RX_LEN;
          if (received_len > usb_current_xfer_info.bufferlen) {
            usb_current_xfer_info.is_busy = false;
            hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, in_isr);
            return;
          }
          usb_current_xfer_info.bufferlen -= received_len;
          usb_current_xfer_info.xferred_len += received_len;
          uint16_t xferred_len = usb_current_xfer_info.xferred_len;
          LOG_CH32_USBFSH("Read %d bytes\r\n", received_len);
          // if (received_len > 0 && (usb_current_xfer_info.buffer == NULL || usb_current_xfer_info.bufferlen == 0)) {
          //     PANIC("Data received but buffer not set\r\n");
          // }
          memcpy(usb_current_xfer_info.buffer, USBFS_RX_Buf, received_len);
          usb_current_xfer_info.buffer += received_len;
          if ((received_len < edpt_info->max_packet_size) || (usb_current_xfer_info.bufferlen == 0)) {
            // USB device sent all data.
            LOG_CH32_USBFSH("USB_PID_IN completed\r\n");
            usb_current_xfer_info.is_busy = false;
            hcd_event_xfer_complete(dev_addr, ep_addr, xferred_len, XFER_RESULT_SUCCESS, in_isr);
            return;
          } else {
            // USB device may send more data.
            LOG_CH32_USBFSH("Read more data\r\n");
            hardware_start_xfer(USB_PID_IN, ep_addr, edpt_info->data_toggle);
            return;
          }
        }
        default: {
          LOG_CH32_USBFSH("hcd_int_handler() L%d: unexpected response PID: 0x%02x\r\n", __LINE__, response_pid);
          usb_current_xfer_info.is_busy = false;
          hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, in_isr);
          return;
        }
      }
    } else {
      if (response_pid == USB_PID_STALL) {
        LOG_CH32_USBFSH("STALL response\r\n");
        hcd_edpt_clear_stall(0, dev_addr, ep_addr);
        edpt_info->data_toggle = 0;
        hardware_start_xfer(request_pid, ep_addr, 0);
        return;
      } else if (response_pid == 0x00) {
        if (++usb_current_xfer_info.retry_count < 10 && port_attached_latched) {
          loopdelay(CH32_USBFS_CORE_CLOCK_HZ / 1000000 * 20);
          hardware_start_xfer(request_pid, ep_addr, edpt_info->data_toggle);
          return;
        }
        HLOG("XFER timeout/no-response: pid=%02x ep=%02x retries=%u\r\n",
             request_pid, ep_addr, usb_current_xfer_info.retry_count);
        usb_current_xfer_info.is_busy = false;
        hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, in_isr);
        return;
      } else if (response_pid == USB_PID_NAK) {
        LOG_CH32_USBFSH("NAK reposense\r\n");
        uint32_t elapsed_time = tusb_time_millis_api() - usb_current_xfer_info.start_ms;
        (void)elapsed_time;
        if (edpt_info->xfer_type == TUSB_XFER_INTERRUPT) {
          usb_current_xfer_info.is_busy = false;
          hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_SUCCESS, in_isr);

        } else {
          usb_current_xfer_info.is_busy = false;
          edpt_info->is_nak_pending = true;
          edpt_info->buflen = usb_current_xfer_info.bufferlen;
          edpt_info->xferred_len = usb_current_xfer_info.xferred_len;
          edpt_info->buf = usb_current_xfer_info.buffer;

          hcd_event_t event = {
            .rhport = rhport,
            .dev_addr = dev_addr,
            .event_id = USBH_EVENT_FUNC_CALL,
            .func_call = {
                .func = xfer_retry,
                .param = edpt_info
            }
          };
          hcd_event_handler(&event, in_isr);
        }
        return;
      } else if (response_pid == USB_PID_DATA0 || response_pid == USB_PID_DATA1) {
        LOG_CH32_USBFSH("Data toggle mismatched and DATA0/1 (not STALL). RX_LEN=%d\r\n", USBOTG_H_FS->RX_LEN);
        usb_current_xfer_info.is_busy = false;
        hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, in_isr);
        return;
      } else {
        LOG_CH32_USBFSH("hcd_int_handler() L%d: unexpected response PID: 0x%02x\r\n", __LINE__, response_pid);
        usb_current_xfer_info.is_busy = false;
        hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, in_isr);
        return;
      }
    }
  } else if (detect_seen) {
    return;
  }
}

//--------------------------------------------------------------------+
// Endpoint API
//--------------------------------------------------------------------+

bool hcd_edpt_open(uint8_t rhport, uint8_t dev_addr, tusb_desc_endpoint_t const *ep_desc) {
  (void) rhport;
  uint8_t ep_addr = ep_desc->bEndpointAddress;
  uint8_t ep_num = tu_edpt_number(ep_addr);
  uint16_t max_packet_size = ep_desc->wMaxPacketSize;
  uint8_t xfer_type = ep_desc->bmAttributes.xfer;
  LOG_CH32_USBFSH("hcd_edpt_open(rhport=%d, dev_addr=0x%02x, %p) EndpointAdderss=0x%02x,maxPacketSize=%d,xfer_type=%d\r\n", rhport, dev_addr, ep_desc, ep_addr, max_packet_size, xfer_type);

  while (usb_current_xfer_info.is_busy) { }

  if (ep_num == 0x00) {
    TU_ASSERT(get_or_add_edpt_record(dev_addr, 0x00, max_packet_size, xfer_type) != NULL, false);
    TU_ASSERT(get_or_add_edpt_record(dev_addr, 0x80, max_packet_size, xfer_type) != NULL, false);
  } else {
    TU_ASSERT(get_or_add_edpt_record(dev_addr, ep_addr, max_packet_size, xfer_type) != NULL, false);
  }

  USBOTG_H_FS->HOST_CTRL |= USBFS_UH_PORT_EN;
  USBOTG_H_FS->HOST_SETUP |= USBFS_UH_SOF_EN;

  hardware_set_port_address_speed(dev_addr);

  return true;
}

bool hcd_edpt_xfer(uint8_t rhport, uint8_t dev_addr, uint8_t ep_addr, uint8_t *buffer, uint16_t buflen) {
  (void) rhport;

  LOG_CH32_USBFSH("hcd_edpt_xfer(%d, 0x%02x, 0x%02x, ...)\r\n", rhport, dev_addr, ep_addr);
  usb_edpt_t *edpt_info = get_edpt_record(dev_addr, ep_addr);

  if (!port_attached_latched || edpt_info == NULL) {
    hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, false);
    return true;
  }

  if (tu_edpt_number(ep_addr) == 0) {
    HLOG("EP0 XFER dev=%u ep=%02x len=%u dir=%s\r\n",
         dev_addr, ep_addr, buflen, tu_edpt_dir(ep_addr) == TUSB_DIR_IN ? "IN" : "OUT");
    return ep0_transfer_blocking(dev_addr, ep_addr, buffer, buflen);
  }

  while (usb_current_xfer_info.is_busy) {}
  usb_current_xfer_info.is_busy = true;

  hardware_set_port_address_speed(dev_addr);

  usb_current_xfer_info.dev_addr = dev_addr;
  usb_current_xfer_info.ep_addr = ep_addr;
  usb_current_xfer_info.retry_count = 0;
  usb_current_xfer_info.buffer = buffer;
  usb_current_xfer_info.bufferlen = buflen;
  usb_current_xfer_info.start_ms = tusb_time_millis_api();
  // A NAK retries the remaining bytes, but completion reports the entire transfer.
  usb_current_xfer_info.xferred_len = edpt_info->is_nak_pending ? edpt_info->xferred_len : 0;
  edpt_info->is_nak_pending = false;

  if (tu_edpt_dir(ep_addr) == TUSB_DIR_IN) {
    LOG_CH32_USBFSH("hcd_edpt_xfer(): READ, dev_addr=0x%02x, ep_addr=0x%02x, len=%d\r\n", dev_addr, ep_addr, buflen);
    return hardware_start_xfer(USB_PID_IN, ep_addr, edpt_info->data_toggle);
  } else {
    LOG_CH32_USBFSH("hcd_edpt_xfer(): WRITE, dev_addr=0x%02x, ep_addr=0x%02x, len=%d\r\n", dev_addr, ep_addr, buflen);
    uint16_t copylen = TU_MIN(edpt_info->max_packet_size, buflen);
    USBOTG_H_FS->HOST_TX_LEN = copylen;
    memcpy(USBFS_TX_Buf, buffer, copylen);
    return hardware_start_xfer(USB_PID_OUT, ep_addr, edpt_info->data_toggle);
  }
}

bool hcd_edpt_abort_xfer(uint8_t rhport, uint8_t dev_addr, uint8_t ep_addr) {
  (void) rhport;
  (void) dev_addr;
  (void) ep_addr;

  return false;
}

bool hcd_setup_send(uint8_t rhport, uint8_t dev_addr, uint8_t const setup_packet[8]) {
  (void) rhport;

  LOG_CH32_USBFSH("hcd_setup_send(rhport=%d, dev_addr=0x%02x, %p)\r\n", rhport, dev_addr, setup_packet);
  HLOG("SETUP dev=%u bmReq=%02x bReq=%02x wValue=%02x%02x wIndex=%02x%02x wLen=%02x%02x\r\n",
       dev_addr, setup_packet[0], setup_packet[1], setup_packet[3], setup_packet[2],
       setup_packet[5], setup_packet[4], setup_packet[7], setup_packet[6]);

  usb_edpt_t *edpt_info_tx = get_edpt_record(dev_addr, 0x00);
  usb_edpt_t *edpt_info_rx = get_edpt_record(dev_addr, 0x80);
  if (!port_attached_latched || edpt_info_tx == NULL || edpt_info_rx == NULL) {
    uint8_t ep_addr = (setup_packet[0] & 0x80) ? 0x80 : 0x00;
    hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, false);
    return true;
  }

  // Initialize data toggle (SETUP always starts with DATA0)
  edpt_info_tx->data_toggle = 0;
  edpt_info_rx->data_toggle = 0;
  const uint16_t setup_packet_datalen = 8;
  memcpy(USBFS_TX_Buf, setup_packet, setup_packet_datalen);
  USBOTG_H_FS->HOST_TX_LEN = setup_packet_datalen;
  uint8_t ep_addr = (setup_packet[0] & 0x80) ? 0x80 : 0x00;
  bool prev_int_state = interrupt_enabled;
  uint8_t prev_int_en = USBOTG_H_FS->INT_EN;
  uint8_t result;

  while (usb_current_xfer_info.is_busy) {}
  usb_current_xfer_info.is_busy = true;
  usb_current_xfer_info.dev_addr = dev_addr;
  usb_current_xfer_info.ep_addr = ep_addr;
  usb_current_xfer_info.retry_count = 0;
  usb_current_xfer_info.start_ms = tusb_time_millis_api();
  usb_current_xfer_info.buffer = USBFS_TX_Buf;
  usb_current_xfer_info.bufferlen = setup_packet_datalen;
  usb_current_xfer_info.xferred_len = 0;

  hcd_int_disable(0);
  USBOTG_H_FS->INT_EN &= (uint8_t)~USBFS_UIE_TRANSFER;
  USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER | USBFS_UIF_HST_SOF;
  hardware_set_port_address_speed(dev_addr);
  hardware_delay_us(USBFS_CTRL_STAGE_DELAY_US);
  result = hardware_transact_blocking((USB_PID_SETUP << 4) | 0x00, 0x00, NULL);
  USBOTG_H_FS->HOST_EP_PID = 0x00;
  USBOTG_H_FS->INT_FG = USBFS_UIF_TRANSFER | USBFS_UIF_HST_SOF;
  USBOTG_H_FS->INT_EN = prev_int_en;
  if (prev_int_state) {
    hcd_int_enable(0);
  }

  usb_current_xfer_info.is_busy = false;
  if (result == 0) {
    // Control DATA/STATUS stages start from DATA1 after a successful SETUP.
    edpt_info_tx->data_toggle = 1;
    edpt_info_rx->data_toggle = 1;
    hcd_event_xfer_complete(dev_addr, ep_addr, setup_packet_datalen, XFER_RESULT_SUCCESS, false);
  } else {
    hcd_event_xfer_complete(dev_addr, ep_addr, 0, XFER_RESULT_FAILED, false);
  }

  return true;
}

bool hcd_edpt_clear_stall(uint8_t rhport, uint8_t dev_addr, uint8_t ep_addr) {
  (void) rhport;
  (void) dev_addr;
  LOG_CH32_USBFSH("hcd_edpt_clear_stall(rhport=%d, dev_addr=0x%02x, ep_addr=0x%02x)\r\n", rhport, dev_addr, ep_addr);
  uint8_t edpt_num = tu_edpt_number(ep_addr);
  uint8_t setup_request_clear_stall[8] = {
      0x02, 0x01, 0x00, 0x00, edpt_num, 0x00, 0x00, 0x00
  };
  memcpy(USBFS_TX_Buf, setup_request_clear_stall, 8);
  USBOTG_H_FS->HOST_TX_LEN = 8;

  bool prev_int_state = interrupt_enabled;
  hcd_int_disable(0);

  USBOTG_H_FS->HOST_EP_PID = (USB_PID_SETUP << 4) | 0x00;
  USBOTG_H_FS->INT_FG |= USBFS_UIF_TRANSFER;
  while ((USBOTG_H_FS->INT_FG & USBFS_UIF_TRANSFER) == 0) {}
  USBOTG_H_FS->HOST_EP_PID = 0;
  uint8_t response_pid = USBOTG_H_FS->INT_ST & USBFS_UIS_H_RES_MASK;
  (void) response_pid;
  LOG_CH32_USBFSH("hcd_edpt_clear_stall() response pid=0x%02x\r\n", response_pid);

  if (prev_int_state) {
    hcd_int_enable(0);
  }

  return true;
}

#endif
