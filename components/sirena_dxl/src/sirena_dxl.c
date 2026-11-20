/*
 * Dynamixel Protocol 1.0 over a U2D2 on the USB host port.
 * An FTDI U2D2 (0403:6014) is programmed with the FTDI baud command.
 * A ROBOTIS CDC U2D2 (16d0:06a7) gets SET_LINE_CODING, and its notify
 * endpoint stays polled so the stick does not reset when the first
 * ping goes out. The USB tasks own every transfer. Callers only queue a pose.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"

#include "sirena_dxl.h"

#ifndef USB_CLASS_COMM
#define USB_CLASS_COMM 0x02
#endif
#ifndef USB_CLASS_CDC_DATA
#define USB_CLASS_CDC_DATA 0x0A
#endif
#ifndef USB_CLASS_HUB
#define USB_CLASS_HUB 0x09
#endif

#define USB_HOST_TASK_STACK     4096
#define USB_CLIENT_TASK_STACK   8192
#define USB_TASK_PRIORITY       20

#define FTDI_VID                0x0403
#define U2D2_PID_FT232          0x6014
#define U2D2_CDC_VID            0x16d0
#define U2D2_CDC_PID            0x06a7
#define FTDI_DEFAULT_INDEX      0x0001
#define FTDI_RX_HEADER_SIZE     2
#define FTDI_BAUD_BASE          3000000UL

#define FTDI_SIO_RESET                  0x00
#define FTDI_SIO_MODEM_CTRL             0x01
#define FTDI_SIO_SET_FLOW_CTRL          0x02
#define FTDI_SIO_SET_BAUD_RATE          0x03
#define FTDI_SIO_SET_DATA               0x04
#define FTDI_SIO_SET_LATENCY_TIMER      0x09

#define FTDI_SIO_RESET_SIO              0x0000
#define FTDI_SIO_MODEM_DTR              0x0001
#define FTDI_SIO_MODEM_RTS              0x0002
#define FTDI_SIO_MODEM_DTR_ENABLE       0x0100
#define FTDI_SIO_MODEM_RTS_ENABLE       0x0200
#define FTDI_SIO_SET_DATA_8N1           0x0008

#define CDC_ACM_SET_LINE_CODING         0x20
#define CDC_ACM_SET_CONTROL_LINE_STATE  0x22
#define CDC_ACM_CONTROL_LINE_DTR        0x0001
#define CDC_ACM_CONTROL_LINE_RTS        0x0002

#define DXL_HEADER_0            0xFF
#define DXL_HEADER_1            0xFF
#define DXL_INST_PING           0x01
#define DXL_INST_READ           0x02
#define DXL_INST_WRITE          0x03
#define DXL_INST_SYNC_WRITE     0x83
#define DXL_BROADCAST_ID        0xFE

#define DXL_CW_ANGLE_LIMIT_ADDR 6
#define DXL_CCW_ANGLE_LIMIT_ADDR 8
#define DXL_TORQUE_ENABLE_ADDR  24
#define DXL_GOAL_POSITION_ADDR  30
#define DXL_MOVING_SPEED_ADDR   32
#define DXL_PRESENT_POSITION_ADDR 36
#define DXL_TORQUE_ON           1
#define DXL_TORQUE_OFF          0
#define DXL_NEUTRAL_SPEED       SIRENA_DXL_NEUTRAL_SPEED
#define DXL_MX_CCW_LIMIT        4095
#define DXL_AX_CCW_LIMIT        1023
#define DXL_PING_WAIT_MS        80
#define DXL_WRITE_GAP_MS        8
#define DXL_SETTLE_MS           2000

#define DXL_MAX_PARAMS          16
#define DXL_MAX_PACKET_SIZE     32
#define DXL_RX_ACCUM_SIZE       256

#define DEVICE_ACTION_OPEN      (1u << 0)
#define DEVICE_ACTION_CLOSE     (1u << 1)

typedef struct {
    volatile bool done;
    esp_err_t result;
} transfer_wait_t;

typedef struct {
    uint8_t id;
    uint8_t error;
    uint16_t param_len;
    uint8_t params[DXL_MAX_PARAMS];
} dynamixel_status_packet_t;

typedef struct {
    usb_host_client_handle_t client_hdl;
    usb_device_handle_t dev_hdl;
    uint8_t dev_addr;
    uint16_t vid;
    uint16_t pid;
    bool is_ftdi;

    uint8_t interface_number;
    uint8_t interface_alt;
    uint8_t ep_in;
    uint8_t ep_out;
    uint8_t ep_notif;
    uint16_t ep_mps_in;
    uint16_t ep_mps_out;
    uint16_t ep_mps_notif;
    uint8_t interface_class;
    uint8_t control_interface_number;

    bool device_ready;
    bool device_gone;

    usb_transfer_t *ctrl_xfer;
    usb_transfer_t *bulk_in_xfer;
    usb_transfer_t *bulk_out_xfer;
    usb_transfer_t *notif_xfer;

    uint8_t rx_accum[DXL_RX_ACCUM_SIZE];
    size_t rx_accum_len;

    volatile uint32_t actions;
} ftdi_device_t;

typedef struct {
    const sirena_dxl_goal_t *goals;
    size_t count;
    uint32_t timeout_ms;
    bool goals_only;
    bool speed_only;
    bool sync_write;
    bool read_positions;
    bool partial;      /* read: a servo that does not answer gets SIRENA_DXL_NO_ANSWER */
    bool torque_write; /* speed holds 1 (on) or 0 (off) */
    bool torque_read;  /* position gets 1, 0 or SIRENA_DXL_NO_ANSWER */
    uint16_t speed;
} dxl_job_t;

static const char *TAG = "dxl";
static ftdi_device_t s_ftdi;
static QueueHandle_t s_jobs;
static SemaphoreHandle_t s_done;
/* One caller at a time: s_done and s_result belong to the job in flight. */
static SemaphoreHandle_t s_submit;
static TaskHandle_t s_client_task;
static esp_err_t s_result;
static bool s_started;
static volatile bool s_client_ready;
static volatile uint8_t s_expect_id;
static volatile uint8_t s_status_error;
static volatile bool s_status_hit;
static volatile bool s_read_capture;
static volatile uint16_t s_read_value;

static void usb_host_lib_task(void *arg);
static void usb_client_task(void *arg);
static void client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg);
static void ctrl_transfer_cb(usb_transfer_t *transfer);
static void bulk_out_transfer_cb(usb_transfer_t *transfer);
static void bulk_in_transfer_cb(usb_transfer_t *transfer);
static void notif_transfer_cb(usb_transfer_t *transfer);

static uint8_t dynamixel_v1_checksum(const uint8_t *data, size_t len)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint8_t)(~sum & 0xFF);
}

static uint16_t ftdi_encode_baudrate(uint32_t baudrate)
{
    static const uint16_t frac_code[8] = {0, 3, 2, 4, 1, 5, 6, 7};

    if (baudrate == 0) {
        baudrate = SIRENA_DXL_BAUD;
    }

    uint32_t divisor_x8 = (uint32_t)(((uint64_t)FTDI_BAUD_BASE * 8ULL + (baudrate / 2ULL)) / baudrate);
    if (divisor_x8 == 0) {
        divisor_x8 = 1;
    }
    return (uint16_t)((divisor_x8 >> 3) | (frac_code[divisor_x8 & 0x7] << 14));
}

static bool servo_bus_ready(void)
{
    return s_ftdi.device_ready && !s_ftdi.device_gone && s_ftdi.dev_hdl != NULL;
}

static uint16_t joint_limit(uint8_t id)
{
    /* 1-12 MX-28, 13-20 AX-18. Same control table, different position range. */
    return id <= 12 ? DXL_MX_CCW_LIMIT : DXL_AX_CCW_LIMIT;
}

static esp_err_t wait_for_transfer(ftdi_device_t *dev, transfer_wait_t *waiter, TickType_t timeout_ticks)
{
    TickType_t start = xTaskGetTickCount();

    while (!waiter->done) {
        if ((xTaskGetTickCount() - start) >= timeout_ticks) {
            return ESP_ERR_TIMEOUT;
        }
        /* 1 ms, not 20: a goal stream at 100 Hz cannot wait out a long poll. */
        esp_err_t err = usb_host_client_handle_events(dev->client_hdl, pdMS_TO_TICKS(1));
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            return err;
        }
        if (dev->device_gone) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    return waiter->result;
}

static esp_err_t ftdi_control_transfer(ftdi_device_t *dev,
                                       uint8_t bm_request_type,
                                       uint8_t b_request,
                                       uint16_t w_value,
                                       uint16_t w_index,
                                       const void *payload,
                                       uint16_t payload_len)
{
    if (dev->ctrl_xfer == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    usb_setup_packet_t *setup = (usb_setup_packet_t *)dev->ctrl_xfer->data_buffer;
    memset(dev->ctrl_xfer->data_buffer, 0, dev->ctrl_xfer->data_buffer_size);

    setup->bmRequestType = bm_request_type;
    setup->bRequest = b_request;
    setup->wValue = w_value;
    setup->wIndex = w_index;
    setup->wLength = payload_len;

    if (payload_len > 0 && payload != NULL) {
        if ((USB_SETUP_PACKET_SIZE + payload_len) > dev->ctrl_xfer->data_buffer_size) {
            return ESP_ERR_INVALID_SIZE;
        }
        memcpy(dev->ctrl_xfer->data_buffer + USB_SETUP_PACKET_SIZE, payload, payload_len);
    }

    transfer_wait_t waiter = {
        .done = false,
        .result = ESP_FAIL,
    };

    dev->ctrl_xfer->device_handle = dev->dev_hdl;
    dev->ctrl_xfer->bEndpointAddress = 0;
    dev->ctrl_xfer->num_bytes = USB_SETUP_PACKET_SIZE + payload_len;
    dev->ctrl_xfer->callback = ctrl_transfer_cb;
    dev->ctrl_xfer->context = &waiter;
    dev->ctrl_xfer->timeout_ms = 1000;

    ESP_RETURN_ON_ERROR(usb_host_transfer_submit_control(dev->client_hdl, dev->ctrl_xfer), TAG, "control submit failed");
    return wait_for_transfer(dev, &waiter, pdMS_TO_TICKS(1000));
}

static esp_err_t ftdi_configure_device(ftdi_device_t *dev, uint32_t baudrate)
{
    const uint8_t request_type = USB_BM_REQUEST_TYPE_DIR_OUT |
                                 USB_BM_REQUEST_TYPE_TYPE_VENDOR |
                                 USB_BM_REQUEST_TYPE_RECIP_DEVICE;

    ESP_RETURN_ON_ERROR(ftdi_control_transfer(dev, request_type, FTDI_SIO_RESET, FTDI_SIO_RESET_SIO, FTDI_DEFAULT_INDEX, NULL, 0), TAG, "FTDI reset failed");
    ESP_RETURN_ON_ERROR(ftdi_control_transfer(dev, request_type, FTDI_SIO_SET_LATENCY_TIMER, 1, FTDI_DEFAULT_INDEX, NULL, 0), TAG, "FTDI latency failed");
    ESP_RETURN_ON_ERROR(ftdi_control_transfer(dev, request_type, FTDI_SIO_SET_DATA, FTDI_SIO_SET_DATA_8N1, FTDI_DEFAULT_INDEX, NULL, 0), TAG, "FTDI line setup failed");
    ESP_RETURN_ON_ERROR(ftdi_control_transfer(dev, request_type, FTDI_SIO_MODEM_CTRL,
                                              FTDI_SIO_MODEM_DTR | FTDI_SIO_MODEM_RTS |
                                              FTDI_SIO_MODEM_DTR_ENABLE | FTDI_SIO_MODEM_RTS_ENABLE,
                                              FTDI_DEFAULT_INDEX, NULL, 0), TAG, "FTDI modem ctrl failed");
    ESP_RETURN_ON_ERROR(ftdi_control_transfer(dev, request_type, FTDI_SIO_SET_FLOW_CTRL, 0, FTDI_DEFAULT_INDEX, NULL, 0), TAG, "FTDI flow ctrl failed");
    ESP_RETURN_ON_ERROR(ftdi_control_transfer(dev, request_type, FTDI_SIO_SET_BAUD_RATE, ftdi_encode_baudrate(baudrate), FTDI_DEFAULT_INDEX, NULL, 0), TAG, "FTDI baudrate failed");

    ESP_LOGI(TAG, "FTDI adapter at %lu baud", (unsigned long)baudrate);
    return ESP_OK;
}

static esp_err_t cdc_set_line_state(ftdi_device_t *dev, uint16_t state)
{
    const uint8_t request_type = USB_BM_REQUEST_TYPE_DIR_OUT |
                                 USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                 USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    return ftdi_control_transfer(dev,
                                 request_type,
                                 CDC_ACM_SET_CONTROL_LINE_STATE,
                                 state,
                                 dev->control_interface_number,
                                 NULL,
                                 0);
}

static esp_err_t cdc_acm_configure_device(ftdi_device_t *dev, uint32_t baudrate)
{
    struct {
        uint32_t dw_dte_rate;
        uint8_t b_char_format;
        uint8_t b_parity_type;
        uint8_t b_data_bits;
    } line_coding = {
        .dw_dte_rate = baudrate,
        .b_char_format = 0,
        .b_parity_type = 0,
        .b_data_bits = 8,
    };

    const uint8_t request_type = USB_BM_REQUEST_TYPE_DIR_OUT |
                                 USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                 USB_BM_REQUEST_TYPE_RECIP_INTERFACE;

    /* A stick that just reset stalls the first baud request. Try again once
       the host has cleared the previous EP0 stall. */
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 3 && !dev->device_gone; attempt++) {
        if (attempt > 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        err = ftdi_control_transfer(dev,
                                    request_type,
                                    CDC_ACM_SET_LINE_CODING,
                                    0,
                                    dev->control_interface_number,
                                    &line_coding,
                                    sizeof(line_coding));
        if (err == ESP_OK) {
            break;
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CDC SET_LINE_CODING failed");
        return err;
    }

    err = cdc_set_line_state(dev, CDC_ACM_CONTROL_LINE_DTR | CDC_ACM_CONTROL_LINE_RTS);
    if (err != ESP_OK && !dev->device_gone) {
        /* This U2D2 often stalls when RTS is set. DTR alone is enough to arm TX. */
        vTaskDelay(pdMS_TO_TICKS(20));
        err = cdc_set_line_state(dev, CDC_ACM_CONTROL_LINE_DTR);
    }
    if (err != ESP_OK && !dev->device_gone &&
        dev->interface_number != dev->control_interface_number) {
        vTaskDelay(pdMS_TO_TICKS(20));
        err = ftdi_control_transfer(dev,
                                    request_type,
                                    CDC_ACM_SET_CONTROL_LINE_STATE,
                                    CDC_ACM_CONTROL_LINE_DTR,
                                    dev->interface_number,
                                    NULL,
                                    0);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "CDC line state was rejected (%s)", esp_err_to_name(err));
    }

    if (dev->ep_notif != 0) {
        ESP_LOGI(TAG, "CDC adapter at %lu baud, notify ep 0x%02x",
                 (unsigned long)baudrate, dev->ep_notif);
    } else {
        ESP_LOGI(TAG, "CDC adapter at %lu baud", (unsigned long)baudrate);
    }
    return ESP_OK;
}

static bool ftdi_find_bulk_interface(ftdi_device_t *dev, const usb_config_desc_t *config_desc)
{
    dev->control_interface_number = 0xFF;
    dev->ep_notif = 0;
    dev->ep_mps_notif = 0;
    bool found_bulk = false;

    for (uint8_t intf_num = 0; intf_num < config_desc->bNumInterfaces; intf_num++) {
        int intf_offset = 0;
        const usb_intf_desc_t *intf_desc = usb_parse_interface_descriptor(config_desc, intf_num, 0, &intf_offset);
        if (intf_desc == NULL) {
            continue;
        }

        if (intf_desc->bInterfaceClass == USB_CLASS_COMM && dev->control_interface_number == 0xFF) {
            dev->control_interface_number = intf_desc->bInterfaceNumber;
        }

        uint8_t ep_in = 0;
        uint8_t ep_out = 0;
        uint16_t ep_mps_in = 0;
        uint16_t ep_mps_out = 0;

        for (int ep_index = 0; ep_index < intf_desc->bNumEndpoints; ep_index++) {
            int ep_offset = intf_offset;
            const usb_ep_desc_t *ep_desc = usb_parse_endpoint_descriptor_by_index(intf_desc, ep_index, config_desc->wTotalLength, &ep_offset);
            if (ep_desc == NULL) {
                continue;
            }
            const uint8_t xfer = ep_desc->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK;
            if (xfer == USB_BM_ATTRIBUTES_XFER_INT && USB_EP_DESC_GET_EP_DIR(ep_desc) && dev->ep_notif == 0) {
                dev->ep_notif = ep_desc->bEndpointAddress;
                dev->ep_mps_notif = USB_EP_DESC_GET_MPS(ep_desc);
                continue;
            }
            if (xfer != USB_BM_ATTRIBUTES_XFER_BULK) {
                continue;
            }
            if (USB_EP_DESC_GET_EP_DIR(ep_desc)) {
                ep_in = ep_desc->bEndpointAddress;
                ep_mps_in = USB_EP_DESC_GET_MPS(ep_desc);
            } else {
                ep_out = ep_desc->bEndpointAddress;
                ep_mps_out = USB_EP_DESC_GET_MPS(ep_desc);
            }
        }

        if (!found_bulk && ep_in != 0 && ep_out != 0) {
            dev->interface_number = intf_desc->bInterfaceNumber;
            dev->interface_alt = intf_desc->bAlternateSetting;
            dev->ep_in = ep_in;
            dev->ep_out = ep_out;
            dev->ep_mps_in = ep_mps_in;
            dev->ep_mps_out = ep_mps_out;
            dev->interface_class = intf_desc->bInterfaceClass;
            found_bulk = true;
        }
    }
    return found_bulk;
}

static void ftdi_close_device(ftdi_device_t *dev);

static esp_err_t cdc_start_notify(ftdi_device_t *dev)
{
    if (dev->is_ftdi || dev->ep_notif == 0 || dev->ep_mps_notif == 0) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(usb_host_transfer_alloc(dev->ep_mps_notif, 0, &dev->notif_xfer), TAG, "notify alloc failed");
    dev->notif_xfer->device_handle = dev->dev_hdl;
    dev->notif_xfer->bEndpointAddress = dev->ep_notif;
    dev->notif_xfer->callback = notif_transfer_cb;
    dev->notif_xfer->context = dev;
    dev->notif_xfer->num_bytes = usb_round_up_to_mps(dev->ep_mps_notif, dev->ep_mps_notif);
    dev->notif_xfer->timeout_ms = 0;
    esp_err_t err = usb_host_transfer_submit(dev->notif_xfer);
    if (err != ESP_OK) {
        usb_host_transfer_free(dev->notif_xfer);
        dev->notif_xfer = NULL;
        ESP_LOGW(TAG, "CDC notify submit failed: %s", esp_err_to_name(err));
    }
    return ESP_OK;
}

static esp_err_t ftdi_open_device(ftdi_device_t *dev)
{
    const usb_device_desc_t *dev_desc = NULL;
    const usb_config_desc_t *config_desc = NULL;

    ESP_RETURN_ON_ERROR(usb_host_device_open(dev->client_hdl, dev->dev_addr, &dev->dev_hdl), TAG, "device open failed");
    ESP_RETURN_ON_ERROR(usb_host_get_device_descriptor(dev->dev_hdl, &dev_desc), TAG, "descriptor read failed");

    dev->vid = dev_desc->idVendor;
    dev->pid = dev_desc->idProduct;
    dev->is_ftdi = (dev->vid == FTDI_VID);

    if (dev_desc->bDeviceClass == USB_CLASS_HUB) {
        ESP_LOGW(TAG, "Skipping USB hub %04x:%04x", dev->vid, dev->pid);
        usb_host_device_close(dev->client_hdl, dev->dev_hdl);
        dev->dev_hdl = NULL;
        dev->dev_addr = 0;
        return ESP_ERR_NOT_SUPPORTED;
    }

    ESP_RETURN_ON_ERROR(usb_host_get_active_config_descriptor(dev->dev_hdl, &config_desc), TAG, "config descriptor read failed");
    if (!ftdi_find_bulk_interface(dev, config_desc)) {
        ESP_LOGW(TAG, "Device %04x:%04x has no bulk endpoints", dev->vid, dev->pid);
        usb_host_device_close(dev->client_hdl, dev->dev_hdl);
        dev->dev_hdl = NULL;
        dev->dev_addr = 0;
        return ESP_ERR_NOT_FOUND;
    }

    if (dev->interface_class == USB_CLASS_CDC_DATA && dev->control_interface_number != 0xFF) {
        ESP_RETURN_ON_ERROR(usb_host_interface_claim(dev->client_hdl, dev->dev_hdl, dev->control_interface_number, 0), TAG, "CDC control claim failed");
    }
    ESP_RETURN_ON_ERROR(usb_host_interface_claim(dev->client_hdl, dev->dev_hdl, dev->interface_number, dev->interface_alt), TAG, "interface claim failed");
    ESP_RETURN_ON_ERROR(usb_host_transfer_alloc(64, 0, &dev->ctrl_xfer), TAG, "control alloc failed");
    ESP_RETURN_ON_ERROR(usb_host_transfer_alloc(dev->ep_mps_in, 0, &dev->bulk_in_xfer), TAG, "bulk IN alloc failed");
    ESP_RETURN_ON_ERROR(usb_host_transfer_alloc(dev->ep_mps_out, 0, &dev->bulk_out_xfer), TAG, "bulk OUT alloc failed");

    dev->bulk_in_xfer->device_handle = dev->dev_hdl;
    dev->bulk_in_xfer->bEndpointAddress = dev->ep_in;
    dev->bulk_in_xfer->callback = bulk_in_transfer_cb;
    dev->bulk_in_xfer->context = dev;

    dev->bulk_out_xfer->device_handle = dev->dev_hdl;
    dev->bulk_out_xfer->bEndpointAddress = dev->ep_out;

    /* The previous stick's disconnect flag must not abort this bring-up.
       wait_for_transfer treats device_gone as an immediate failure. */
    dev->device_gone = false;

    esp_err_t cfg_err = ESP_OK;
    if (dev->is_ftdi) {
        cfg_err = ftdi_configure_device(dev, SIRENA_DXL_BAUD);
    } else if (dev->interface_class == USB_CLASS_CDC_DATA && dev->control_interface_number != 0xFF) {
        cfg_err = cdc_acm_configure_device(dev, SIRENA_DXL_BAUD);
    } else {
        ESP_LOGW(TAG, "Device %04x:%04x is not FTDI; using raw bulk", dev->vid, dev->pid);
    }
    if (cfg_err != ESP_OK) {
        ftdi_close_device(dev);
        return cfg_err;
    }
    if (!dev->is_ftdi) {
        cdc_start_notify(dev);
    }

    dev->device_ready = true;
    dev->device_gone = false;
    dev->rx_accum_len = 0;
    if (dev->vid == U2D2_CDC_VID && dev->pid == U2D2_CDC_PID) {
        ESP_LOGI(TAG, "ROBOTIS CDC U2D2 ready vid=%04x pid=%04x", dev->vid, dev->pid);
    } else {
        ESP_LOGI(TAG, "Servo adapter ready vid=%04x pid=%04x", dev->vid, dev->pid);
    }
    return ESP_OK;
}

static void ftdi_close_device(ftdi_device_t *dev)
{
    dev->device_ready = false;
    dev->device_gone = true;

    if (dev->bulk_in_xfer != NULL) {
        usb_host_transfer_free(dev->bulk_in_xfer);
        dev->bulk_in_xfer = NULL;
    }
    if (dev->bulk_out_xfer != NULL) {
        usb_host_transfer_free(dev->bulk_out_xfer);
        dev->bulk_out_xfer = NULL;
    }
    if (dev->notif_xfer != NULL) {
        usb_host_transfer_free(dev->notif_xfer);
        dev->notif_xfer = NULL;
    }
    if (dev->ctrl_xfer != NULL) {
        usb_host_transfer_free(dev->ctrl_xfer);
        dev->ctrl_xfer = NULL;
    }
    if (dev->dev_hdl != NULL) {
        if (dev->control_interface_number != 0xFF) {
            usb_host_interface_release(dev->client_hdl, dev->dev_hdl, dev->control_interface_number);
        }
        usb_host_interface_release(dev->client_hdl, dev->dev_hdl, dev->interface_number);
        usb_host_device_close(dev->client_hdl, dev->dev_hdl);
        dev->dev_hdl = NULL;
    }

    dev->dev_addr = 0;
    dev->vid = 0;
    dev->pid = 0;
    dev->is_ftdi = false;
    dev->interface_number = 0;
    dev->interface_alt = 0;
    dev->ep_in = 0;
    dev->ep_out = 0;
    dev->ep_notif = 0;
    dev->ep_mps_in = 0;
    dev->ep_mps_out = 0;
    dev->ep_mps_notif = 0;
    dev->interface_class = 0;
    dev->control_interface_number = 0xFF;
    dev->rx_accum_len = 0;
    ESP_LOGI(TAG, "Servo adapter closed");
}

static esp_err_t ftdi_start_rx(ftdi_device_t *dev)
{
    if (!dev->device_ready || dev->bulk_in_xfer == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->bulk_in_xfer->num_bytes = usb_round_up_to_mps(dev->ep_mps_in, dev->ep_mps_in);
    dev->bulk_in_xfer->timeout_ms = 0;
    dev->bulk_in_xfer->callback = bulk_in_transfer_cb;
    dev->bulk_in_xfer->context = dev;
    ESP_RETURN_ON_ERROR(usb_host_transfer_submit(dev->bulk_in_xfer), TAG, "bulk IN submit failed");
    return ESP_OK;
}

static esp_err_t ftdi_uart_write(ftdi_device_t *dev, const uint8_t *data, size_t len)
{
    if (!dev->device_ready || dev->bulk_out_xfer == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (dev->bulk_out_xfer->data_buffer_size <= 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    /* A 20-servo sync write is longer than a full-speed bulk packet, so send it in pieces. */
    size_t sent = 0;
    while (sent < len) {
        size_t chunk = len - sent;
        if (chunk > (size_t)dev->bulk_out_xfer->data_buffer_size) {
            chunk = (size_t)dev->bulk_out_xfer->data_buffer_size;
        }

        memcpy(dev->bulk_out_xfer->data_buffer, data + sent, chunk);

        transfer_wait_t waiter = {
            .done = false,
            .result = ESP_FAIL,
        };

        dev->bulk_out_xfer->num_bytes = (int)chunk;
        dev->bulk_out_xfer->actual_num_bytes = 0;
        dev->bulk_out_xfer->flags = 0;
        dev->bulk_out_xfer->timeout_ms = 1000;
        dev->bulk_out_xfer->callback = bulk_out_transfer_cb;
        dev->bulk_out_xfer->context = &waiter;

        ESP_RETURN_ON_ERROR(usb_host_transfer_submit(dev->bulk_out_xfer), TAG, "bulk OUT submit failed");
        esp_err_t err = wait_for_transfer(dev, &waiter, pdMS_TO_TICKS(1000));
        if (err != ESP_OK) {
            return err;
        }
        sent += chunk;
    }
    return ESP_OK;
}

static size_t dynamixel_build_instruction_packet(uint8_t id,
                                                 uint8_t instruction,
                                                 const uint8_t *params,
                                                 size_t params_len,
                                                 uint8_t *packet,
                                                 size_t packet_size)
{
    const size_t total_len = 6 + params_len;
    if (packet_size < total_len || params_len > DXL_MAX_PARAMS) {
        return 0;
    }

    packet[0] = DXL_HEADER_0;
    packet[1] = DXL_HEADER_1;
    packet[2] = id;
    packet[3] = (uint8_t)(params_len + 2);
    packet[4] = instruction;
    if (params_len > 0 && params != NULL) {
        memcpy(&packet[5], params, params_len);
    }
    packet[5 + params_len] = dynamixel_v1_checksum(&packet[2], 3 + params_len);
    return total_len;
}

static esp_err_t dynamixel_send(ftdi_device_t *dev, uint8_t id, uint8_t instruction, const uint8_t *params, size_t params_len)
{
    uint8_t packet[DXL_MAX_PACKET_SIZE];
    size_t packet_len = dynamixel_build_instruction_packet(id, instruction, params, params_len, packet, sizeof(packet));
    if (packet_len == 0) {
        return ESP_ERR_INVALID_SIZE;
    }
    return ftdi_uart_write(dev, packet, packet_len);
}

static void dynamixel_handle_status_packet(const dynamixel_status_packet_t *packet)
{
    if (packet->id == s_expect_id) {
        if (s_read_capture && packet->param_len >= 2) {
            s_read_value = (uint16_t)packet->params[0] | ((uint16_t)packet->params[1] << 8);
        }
        s_status_hit = true;
        s_status_error = packet->error;
    }
    if (packet->error != 0) {
        ESP_LOGW(TAG, "id %u status error 0x%02x", packet->id, packet->error);
    }
}

static bool dynamixel_try_parse_packet(ftdi_device_t *dev)
{
    uint8_t *buf = dev->rx_accum;
    size_t len = dev->rx_accum_len;

    while (len >= 2) {
        if (buf[0] == DXL_HEADER_0 && buf[1] == DXL_HEADER_1) {
            break;
        }
        memmove(buf, buf + 1, len - 1);
        len--;
    }

    dev->rx_accum_len = len;
    if (len < 6) {
        return false;
    }

    uint8_t declared_len = buf[3];
    if (declared_len < 2) {
        memmove(buf, buf + 1, len - 1);
        dev->rx_accum_len = len - 1;
        return true;
    }

    size_t total_packet_len = (size_t)declared_len + 4;
    if (total_packet_len > len) {
        return false;
    }

    uint8_t rx_checksum = buf[total_packet_len - 1];
    uint8_t calc_checksum = dynamixel_v1_checksum(&buf[2], total_packet_len - 3);
    if (rx_checksum != calc_checksum) {
        memmove(buf, buf + 1, len - 1);
        dev->rx_accum_len = len - 1;
        return true;
    }

    dynamixel_status_packet_t status = {
        .id = buf[2],
        .error = buf[4],
        .param_len = (uint16_t)(declared_len - 2),
    };
    if (status.param_len > DXL_MAX_PARAMS) {
        status.param_len = DXL_MAX_PARAMS;
    }
    if (status.param_len > 0) {
        memcpy(status.params, &buf[5], status.param_len);
    }
    dynamixel_handle_status_packet(&status);

    memmove(buf, buf + total_packet_len, len - total_packet_len);
    dev->rx_accum_len = len - total_packet_len;
    return true;
}

static void dynamixel_rx_consume(ftdi_device_t *dev, const uint8_t *data, size_t len)
{
    if (len == 0) {
        return;
    }
    if ((dev->rx_accum_len + len) > sizeof(dev->rx_accum)) {
        dev->rx_accum_len = 0;
    }
    memcpy(&dev->rx_accum[dev->rx_accum_len], data, len);
    dev->rx_accum_len += len;
    while (dynamixel_try_parse_packet(dev)) {
    }
}

static void ctrl_transfer_cb(usb_transfer_t *transfer)
{
    transfer_wait_t *waiter = (transfer_wait_t *)transfer->context;
    waiter->result = (transfer->status == USB_TRANSFER_STATUS_COMPLETED) ? ESP_OK : ESP_FAIL;
    waiter->done = true;
}

static void bulk_out_transfer_cb(usb_transfer_t *transfer)
{
    transfer_wait_t *waiter = (transfer_wait_t *)transfer->context;
    waiter->result = (transfer->status == USB_TRANSFER_STATUS_COMPLETED) ? ESP_OK : ESP_FAIL;
    waiter->done = true;
}

static void notif_transfer_cb(usb_transfer_t *transfer)
{
    ftdi_device_t *dev = (ftdi_device_t *)transfer->context;

    if (transfer->status != USB_TRANSFER_STATUS_COMPLETED) {
        if (transfer->status == USB_TRANSFER_STATUS_NO_DEVICE) {
            dev->device_gone = true;
        } else if (transfer->status != USB_TRANSFER_STATUS_CANCELED) {
            ESP_LOGW(TAG, "CDC notify status %d", (int)transfer->status);
        }
        return;
    }
    if (dev->device_ready && !dev->device_gone) {
        transfer->num_bytes = usb_round_up_to_mps(dev->ep_mps_notif, dev->ep_mps_notif);
        transfer->actual_num_bytes = 0;
        esp_err_t err = usb_host_transfer_submit(transfer);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "CDC notify resubmit failed: %s", esp_err_to_name(err));
        }
    }
}

static void bulk_in_transfer_cb(usb_transfer_t *transfer)
{
    ftdi_device_t *dev = (ftdi_device_t *)transfer->context;

    if (transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        size_t payload_offset = dev->is_ftdi ? FTDI_RX_HEADER_SIZE : 0;
        if ((size_t)transfer->actual_num_bytes > payload_offset) {
            dynamixel_rx_consume(dev,
                                 transfer->data_buffer + payload_offset,
                                 (size_t)transfer->actual_num_bytes - payload_offset);
        }
    } else if (transfer->status == USB_TRANSFER_STATUS_NO_DEVICE) {
        dev->device_gone = true;
        return;
    }

    if (dev->device_ready && !dev->device_gone) {
        transfer->num_bytes = usb_round_up_to_mps(dev->ep_mps_in, dev->ep_mps_in);
        transfer->actual_num_bytes = 0;
        esp_err_t err = usb_host_transfer_submit(transfer);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "bulk IN resubmit failed: %s", esp_err_to_name(err));
        }
    }
}

static void client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    ftdi_device_t *dev = (ftdi_device_t *)arg;

    switch (event_msg->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        dev->dev_addr = event_msg->new_dev.address;
        dev->actions |= DEVICE_ACTION_OPEN;
        ESP_LOGI(TAG, "USB device at address %u", dev->dev_addr);
        break;
    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        dev->device_gone = true;
        dev->actions |= DEVICE_ACTION_CLOSE;
        ESP_LOGW(TAG, "USB device removed");
        break;
    default:
        break;
    }
}

static void service_usb(ftdi_device_t *dev)
{
    /* Close first. A reset sets both flags, and opening before the close
       would shut the stick that just came back. */
    if (dev->actions & DEVICE_ACTION_CLOSE) {
        dev->actions &= ~DEVICE_ACTION_CLOSE;
        if (dev->dev_hdl != NULL) {
            ftdi_close_device(dev);
        }
    }

    if (dev->actions & DEVICE_ACTION_OPEN) {
        dev->actions &= ~DEVICE_ACTION_OPEN;
        if (dev->dev_hdl == NULL) {
            esp_err_t err = ftdi_open_device(dev);
            if (err == ESP_OK) {
                if (ftdi_start_rx(dev) != ESP_OK) {
                    ftdi_close_device(dev);
                }
            } else if (err == ESP_ERR_NOT_SUPPORTED || err == ESP_ERR_NOT_FOUND) {
                dev->dev_addr = 0;
            }
        }
    }

    esp_err_t err = usb_host_client_handle_events(dev->client_hdl, pdMS_TO_TICKS(1));
    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "usb events: %s", esp_err_to_name(err));
    }
}

static bool wait_until_ready(ftdi_device_t *dev, uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    while (!servo_bus_ready()) {
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) {
            return false;
        }
        service_usb(dev);
    }
    return true;
}

static void expect_status(uint8_t id)
{
    s_expect_id = id;
    s_status_hit = false;
    s_status_error = 0;
}

static bool wait_status(ftdi_device_t *dev, uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    while (!s_status_hit) {
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms) || dev->device_gone) {
            return false;
        }
        esp_err_t err = usb_host_client_handle_events(dev->client_hdl, pdMS_TO_TICKS(10));
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            return false;
        }
    }
    return s_status_error == 0;
}

static bool send_and_wait(ftdi_device_t *dev, uint8_t id, uint8_t instruction, const uint8_t *params, size_t params_len, uint32_t wait_ms)
{
    expect_status(id);
    if (dynamixel_send(dev, id, instruction, params, params_len) != ESP_OK) {
        return false;
    }
    return wait_status(dev, wait_ms);
}

static bool send_write(ftdi_device_t *dev, uint8_t id, const uint8_t *params, size_t params_len)
{
    expect_status(id);
    if (dynamixel_send(dev, id, DXL_INST_WRITE, params, params_len) != ESP_OK) {
        return false;
    }

    /* Ping always replies. A write replies only when Status Return Level is 2.
       Silence is a normal write. An error byte is not. */
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(DXL_WRITE_GAP_MS)) {
        if (s_status_hit) {
            return s_status_error == 0;
        }
        if (dev->device_gone) {
            return false;
        }
        esp_err_t err = usb_host_client_handle_events(dev->client_hdl, pdMS_TO_TICKS(DXL_WRITE_GAP_MS));
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            return false;
        }
    }
    return true;
}

static bool read16(ftdi_device_t *dev, uint8_t id, uint8_t addr, uint16_t *value)
{
    uint8_t params[2] = {addr, 2};
    s_read_capture = true;
    bool answered = send_and_wait(dev, id, DXL_INST_READ, params, sizeof(params), DXL_PING_WAIT_MS);
    s_read_capture = false;
    if (!answered) {
        return false;
    }
    *value = s_read_value;
    return true;
}

static bool write8_wait(ftdi_device_t *dev, uint8_t id, uint8_t addr, uint8_t value)
{
    uint8_t params[2] = {addr, value};
    return send_write(dev, id, params, sizeof(params));
}

static bool write16_wait(ftdi_device_t *dev, uint8_t id, uint8_t addr, uint16_t value)
{
    uint8_t params[3] = {
        addr,
        (uint8_t)(value & 0xFF),
        (uint8_t)((value >> 8) & 0xFF),
    };
    return send_write(dev, id, params, sizeof(params));
}

/* Ping, then one present-position read, before any goal is written. */
static bool ping_and_read(ftdi_device_t *dev, uint8_t id, uint16_t *position)
{
    bool answered = send_and_wait(dev, id, DXL_INST_PING, NULL, 0, DXL_PING_WAIT_MS);
    if (!answered) {
        answered = send_and_wait(dev, id, DXL_INST_PING, NULL, 0, DXL_PING_WAIT_MS);
    }
    if (!answered) {
        ESP_LOGW(TAG, "ping id %u: no reply", id);
        return false;
    }
    if (!read16(dev, id, DXL_PRESENT_POSITION_ADDR, position)) {
        ESP_LOGW(TAG, "id %u position was not read", id);
        return false;
    }
    return true;
}

static bool apply_neutral(ftdi_device_t *dev, uint8_t id, uint16_t position)
{
    uint16_t limit = joint_limit(id);
    if (position > limit) {
        ESP_LOGW(TAG, "id %u position %u is past the %u limit", id, position, limit);
        return false;
    }

    if (!write8_wait(dev, id, DXL_TORQUE_ENABLE_ADDR, DXL_TORQUE_OFF) ||
        !write16_wait(dev, id, DXL_CW_ANGLE_LIMIT_ADDR, 0) ||
        !write16_wait(dev, id, DXL_CCW_ANGLE_LIMIT_ADDR, limit) ||
        !write8_wait(dev, id, DXL_TORQUE_ENABLE_ADDR, DXL_TORQUE_ON) ||
        !write16_wait(dev, id, DXL_MOVING_SPEED_ADDR, DXL_NEUTRAL_SPEED) ||
        !write16_wait(dev, id, DXL_GOAL_POSITION_ADDR, position)) {
        ESP_LOGW(TAG, "id %u did not take position %u", id, position);
        return false;
    }

    ESP_LOGI(TAG, "id %u neutral %u", id, position);
    return true;
}

static void settle(ftdi_device_t *dev, uint32_t ms)
{
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(ms)) {
        service_usb(dev);
    }
}

static bool move_one(ftdi_device_t *dev, uint8_t id, uint16_t position, uint16_t speed, bool speed_only)
{
    /* A plain move leaves the speed alone. A speed-only job writes the value, and 0 means maximum. */
    if ((speed_only || speed != 0) && !write16_wait(dev, id, DXL_MOVING_SPEED_ADDR, speed)) {
        ESP_LOGW(TAG, "id %u did not take speed %u", id, speed);
        return false;
    }
    if (speed_only) {
        return true;
    }
    uint16_t limit = joint_limit(id);
    if (position > limit) {
        ESP_LOGW(TAG, "id %u position %u is past the %u limit", id, position, limit);
        return false;
    }
    if (!write16_wait(dev, id, DXL_GOAL_POSITION_ADDR, position)) {
        ESP_LOGW(TAG, "id %u did not take position %u", id, position);
        return false;
    }
    return true;
}

/* Protocol 1 sync write: FF FF FE LEN 83 1E 02 then id, low, high for every servo. */
static esp_err_t run_sync(const dxl_job_t *job)
{
    if (!wait_until_ready(&s_ftdi, job->timeout_ms)) {
        ESP_LOGW(TAG, "U2D2 did not enumerate");
        return ESP_ERR_TIMEOUT;
    }
    if (job->count == 0 || job->count > 20) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t packet[8 + 20 * 3];
    const size_t params = 2 + job->count * 3;
    packet[0] = DXL_HEADER_0;
    packet[1] = DXL_HEADER_1;
    packet[2] = DXL_BROADCAST_ID;
    packet[3] = (uint8_t)(params + 2);
    packet[4] = DXL_INST_SYNC_WRITE;
    packet[5] = DXL_GOAL_POSITION_ADDR;
    packet[6] = 2;
    for (size_t i = 0; i < job->count; i++) {
        packet[7 + 3 * i] = job->goals[i].id;
        packet[8 + 3 * i] = (uint8_t)(job->goals[i].position & 0xFF);
        packet[9 + 3 * i] = (uint8_t)((job->goals[i].position >> 8) & 0xFF);
    }
    const size_t checksum_at = 7 + 3 * job->count;
    packet[checksum_at] = dynamixel_v1_checksum(&packet[2], checksum_at - 2);

    /* Broadcast does not answer. The next row is the pacing, not a status wait. */
    esp_err_t err = ftdi_uart_write(&s_ftdi, packet, checksum_at + 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "sync write of %u servos was not sent", (unsigned)job->count);
    }
    return err;
}

static esp_err_t run_read(const dxl_job_t *job)
{
    if (!wait_until_ready(&s_ftdi, job->timeout_ms)) {
        ESP_LOGW(TAG, "U2D2 did not enumerate");
        return ESP_ERR_TIMEOUT;
    }

    sirena_dxl_goal_t *goals = (sirena_dxl_goal_t *)job->goals;
    if (job->partial || job->torque_read) {
        size_t answered = 0;
        const uint8_t addr = job->torque_read ? DXL_TORQUE_ENABLE_ADDR : DXL_PRESENT_POSITION_ADDR;
        for (size_t i = 0; i < job->count; i++) {
            uint16_t value = 0;
            if (servo_bus_ready() && read16(&s_ftdi, goals[i].id, addr, &value) &&
                (job->torque_read || value <= joint_limit(goals[i].id))) {
                /* Torque Enable is one byte; the second is the LED. */
                goals[i].position = job->torque_read ? (value & 0xFF ? 1 : 0) : value;
                answered++;
            } else {
                goals[i].position = SIRENA_DXL_NO_ANSWER;
            }
        }
        return answered > 0 ? ESP_OK : ESP_FAIL;
    }
    for (size_t i = 0; i < job->count; i++) {
        uint16_t position = 0;
        if (!servo_bus_ready() || !read16(&s_ftdi, goals[i].id, DXL_PRESENT_POSITION_ADDR, &position)) {
            ESP_LOGW(TAG, "id %u position was not read", goals[i].id);
            return ESP_FAIL;
        }
        if (position > joint_limit(goals[i].id)) {
            ESP_LOGW(TAG, "id %u position %u is past its limit", goals[i].id, position);
            return ESP_FAIL;
        }
        goals[i].position = position;
    }
    return ESP_OK;
}

static esp_err_t run_goals(const dxl_job_t *job)
{
    if (!wait_until_ready(&s_ftdi, job->timeout_ms)) {
        ESP_LOGW(TAG, "U2D2 did not enumerate");
        return ESP_ERR_TIMEOUT;
    }

    size_t sent = 0;
    for (size_t i = 0; i < job->count; i++) {
        if (!servo_bus_ready()) {
            break;
        }
        if (job->torque_write) {
            if (write8_wait(&s_ftdi, job->goals[i].id, DXL_TORQUE_ENABLE_ADDR,
                            job->speed ? DXL_TORQUE_ON : DXL_TORQUE_OFF)) {
                sent++;
            } else {
                ESP_LOGW(TAG, "id %u did not take torque %s", job->goals[i].id, job->speed ? "on" : "off");
            }
            continue;
        }
        if (move_one(&s_ftdi, job->goals[i].id, job->goals[i].position, job->speed, job->speed_only)) {
            sent++;
        }
    }
    if (sent != job->count) {
        ESP_LOGW(TAG, "goal write incomplete: %u of %u", (unsigned)sent, (unsigned)job->count);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t run_pose(const dxl_job_t *job)
{
    if (!wait_until_ready(&s_ftdi, job->timeout_ms)) {
        ESP_LOGW(TAG, "U2D2 did not enumerate");
        return ESP_ERR_TIMEOUT;
    }

    /* One visit per servo: ping and read. Neutral is a second pass, so the
       positions on the CLI are the pose the robot woke up in. */
    bool answered[24];
    if (job->count > 24) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGI(TAG, "positions before neutral");
    for (size_t i = 0; i < job->count; i++) {
        answered[i] = false;
        if (!servo_bus_ready()) {
            break;
        }
        uint16_t position = 0;
        if (!ping_and_read(&s_ftdi, job->goals[i].id, &position)) {
            continue;
        }
        answered[i] = true;
        ESP_LOGI(TAG, "id %u position %u", job->goals[i].id, position);
    }

    size_t posed = 0;
    for (size_t i = 0; i < job->count; i++) {
        if (!answered[i] || !servo_bus_ready()) {
            continue;
        }
        if (apply_neutral(&s_ftdi, job->goals[i].id, job->goals[i].position)) {
            posed++;
        }
    }

    if (posed != job->count) {
        ESP_LOGW(TAG, "neutral pose incomplete: %u of %u", (unsigned)posed, (unsigned)job->count);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "neutral pose sent to %u servos", (unsigned)posed);
    settle(&s_ftdi, DXL_SETTLE_MS);
    return ESP_OK;
}

static void usb_host_lib_task(void *arg)
{
    (void)arg;
    while (true) {
        uint32_t event_flags = 0;
        esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            ESP_LOGE(TAG, "usb host events: %s", esp_err_to_name(err));
        }
    }
}

static void usb_client_task(void *arg)
{
    (void)arg;

    usb_host_client_config_t client_config = {
        .is_synchronous = false,
        .max_num_event_msg = 8,
        .async = {
            .client_event_callback = client_event_cb,
            .callback_arg = &s_ftdi,
        },
    };

    esp_err_t err = usb_host_client_register(&client_config, &s_ftdi.client_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB client was not registered: %s", esp_err_to_name(err));
        vTaskSuspend(NULL);
    }
    s_client_ready = true;
    ESP_LOGI(TAG, "USB client waiting for the U2D2");

    while (true) {
        dxl_job_t job;
        if (xQueueReceive(s_jobs, &job, 0) == pdTRUE) {
            if (job.read_positions || job.torque_read) {
                s_result = run_read(&job);
            } else if (job.sync_write) {
                s_result = run_sync(&job);
            } else if (job.goals_only) {
                s_result = run_goals(&job);
            } else {
                s_result = run_pose(&job);
            }
            xSemaphoreGive(s_done);
        }
        service_usb(&s_ftdi);
    }
}

esp_err_t sirena_dxl_start(void)
{
    if (s_started) {
        return ESP_OK;
    }

    s_ftdi.control_interface_number = 0xFF;
    s_jobs = xQueueCreate(1, sizeof(dxl_job_t));
    s_done = xSemaphoreCreateBinary();
    s_submit = xSemaphoreCreateMutex();
    if (s_jobs == NULL || s_done == NULL || s_submit == NULL) {
        if (s_jobs != NULL) {
            vQueueDelete(s_jobs);
            s_jobs = NULL;
        }
        if (s_done != NULL) {
            vSemaphoreDelete(s_done);
            s_done = NULL;
        }
        return ESP_ERR_NO_MEM;
    }

#ifndef CONFIG_USB_HOST_HUBS_SUPPORTED
    ESP_LOGW(TAG, "USB hubs are off; a U2D2 behind a hub will not enumerate");
#endif

    /* peripheral_map 0 keeps the default port. On the P4 that is the High-Speed host. */
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .root_port_unpowered = false,
        .intr_flags = ESP_INTR_FLAG_LOWMED,
        .peripheral_map = 0,
    };
    ESP_RETURN_ON_ERROR(usb_host_install(&host_config), TAG, "USB host install failed");

    if (xTaskCreatePinnedToCore(usb_host_lib_task, "usb_host_lib", USB_HOST_TASK_STACK,
                                NULL, USB_TASK_PRIORITY, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(usb_client_task, "usb_client", USB_CLIENT_TASK_STACK,
                                NULL, USB_TASK_PRIORITY - 1, &s_client_task, 1) != pdPASS) {
        ESP_LOGE(TAG, "USB tasks were not created");
        return ESP_FAIL;
    }

    s_started = true;
    ESP_LOGI(TAG, "Dynamixel bus starting at %u baud", SIRENA_DXL_BAUD);
    return ESP_OK;
}

static esp_err_t submit(const dxl_job_t *job)
{
    if (!s_started || s_jobs == NULL || s_done == NULL || s_submit == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (job->goals == NULL || job->count == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xTaskGetCurrentTaskHandle() == s_client_task) {
        return ESP_ERR_INVALID_STATE;
    }

    TickType_t wait_start = xTaskGetTickCount();
    while (!s_client_ready) {
        if ((xTaskGetTickCount() - wait_start) >= pdMS_TO_TICKS(1000)) {
            return ESP_ERR_INVALID_STATE;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    /* A slow job (the boot pose) can hold the bus for seconds. */
    if (xSemaphoreTake(s_submit, pdMS_TO_TICKS(job->timeout_ms + 1000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t result = ESP_ERR_TIMEOUT;
    if (xQueueSend(s_jobs, job, pdMS_TO_TICKS(1000)) == pdTRUE) {
        /* The client task always gives this semaphore when the job returns. */
        xSemaphoreTake(s_done, portMAX_DELAY);
        result = s_result;
    }
    xSemaphoreGive(s_submit);
    return result;
}

static esp_err_t submit_job(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms,
                            bool goals_only, bool speed_only, bool sync_write, bool read_positions,
                            uint16_t speed)
{
    dxl_job_t job = {
        .goals = goals,
        .count = count,
        .timeout_ms = timeout_ms,
        .goals_only = goals_only,
        .speed_only = speed_only,
        .sync_write = sync_write,
        .read_positions = read_positions,
        .speed = speed,
    };
    return submit(&job);
}

esp_err_t sirena_dxl_ping_and_pose(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms)
{
    return submit_job(goals, count, timeout_ms, false, false, false, false, 0);
}

esp_err_t sirena_dxl_move(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms)
{
    return submit_job(goals, count, timeout_ms, true, false, false, false, 0);
}

esp_err_t sirena_dxl_move_at(const sirena_dxl_goal_t *goals, size_t count, uint16_t speed, uint32_t timeout_ms)
{
    return submit_job(goals, count, timeout_ms, true, false, false, false, speed);
}

esp_err_t sirena_dxl_set_speed(const sirena_dxl_goal_t *goals, size_t count, uint16_t speed, uint32_t timeout_ms)
{
    return submit_job(goals, count, timeout_ms, true, true, false, false, speed);
}

esp_err_t sirena_dxl_sync_move(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms)
{
    return submit_job(goals, count, timeout_ms, true, false, true, false, 0);
}

esp_err_t sirena_dxl_read_positions(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms)
{
    return submit_job(goals, count, timeout_ms, true, false, false, true, 0);
}

esp_err_t sirena_dxl_read_some(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms)
{
    dxl_job_t job = {
        .goals = goals, .count = count, .timeout_ms = timeout_ms,
        .goals_only = true, .read_positions = true, .partial = true,
    };
    return submit(&job);
}

esp_err_t sirena_dxl_torque(const sirena_dxl_goal_t *goals, size_t count, bool on, uint32_t timeout_ms)
{
    dxl_job_t job = {
        .goals = goals, .count = count, .timeout_ms = timeout_ms,
        .goals_only = true, .torque_write = true, .speed = on ? 1 : 0,
    };
    return submit(&job);
}

esp_err_t sirena_dxl_read_torque(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms)
{
    dxl_job_t job = {
        .goals = goals, .count = count, .timeout_ms = timeout_ms,
        .goals_only = true, .torque_read = true,
    };
    return submit(&job);
}
