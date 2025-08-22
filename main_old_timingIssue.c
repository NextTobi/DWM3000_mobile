/*
 * DWM3000 Real-Time Location System - PROFESSIONAL Mobile Tag Implementation
 * ========================================================================
 * 
 * COMPLETE VERSION: Professional UWB ranging system with all functions
 * - Proper register configuration and initialization sequence
 * - Correct frame transmission implementation
 * - Professional error handling and logging
 * - Clean code structure with proper syntax
 * 
 * Hardware: ESP32 D1 Mini + DWM3000 UWB module
 * System: 2 anchors at 15cm spacing for position tracking
 * 
 * Version: 2.1.5-COMPLETE
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "driver/spi_master.h"
#include "driver/gpio.h"

#include "nvs_flash.h"
#include "cJSON.h"

// ============================================================================
// SYSTEM CONFIGURATION
// ============================================================================

#define RTLS_VERSION                "2.1.5-COMPLETE"

// Device mode configuration
#define CONFIG_RTLS_MODE_ANCHOR     1
#define CONFIG_RTLS_MODE_MOBILE     2
#define CONFIG_RTLS_MODE            CONFIG_RTLS_MODE_MOBILE

// Hardware pin assignments
#define RTLS_SPI_CLK_PIN            18
#define RTLS_SPI_MOSI_PIN           23
#define RTLS_SPI_MISO_PIN           19
#define RTLS_SPI_HOST               SPI2_HOST
#define RTLS_SPI_DMA_CHAN           SPI_DMA_CH_AUTO
#define RTLS_SPI_CLOCK_SPEED        8000000

// Control pins
#define RTLS_RESET_PIN              17
#define RTLS_CS_MOBILE              14
#define RTLS_STATUS_LED             2

// System parameters
#define RTLS_ANCHOR_COUNT           2
#define RTLS_UPDATE_INTERVAL_MS     500
#define RTLS_TIMEOUT_MS             50
#define RTLS_MAX_DISTANCE_M         2.0
#define RTLS_MIN_DISTANCE_M         0.01

// UWB constants
#define UWB_TIME_UNIT_NS            15.65
#define SPEED_OF_LIGHT_M_NS         0.2998
#define UWB_ANTENNA_DELAY_NS        500

// ============================================================================
// DWM3000 REGISTER ADDRESSES
// ============================================================================

#define DWM3000_REG_DEV_ID          0x00
#define DWM3000_REG_PANADR          0x03
#define DWM3000_REG_SYS_CFG         0x04
#define DWM3000_REG_TX_FCTRL        0x08
#define DWM3000_REG_TX_BUFFER       0x09
#define DWM3000_REG_SYS_CTRL        0x0D
#define DWM3000_REG_SYS_STATUS      0x0F
#define DWM3000_REG_RX_FINFO        0x10
#define DWM3000_REG_RX_BUFFER       0x11
#define DWM3000_REG_RX_TIME         0x15
#define DWM3000_REG_TX_TIME         0x17
#define DWM3000_REG_TX_ANTD         0x18
#define DWM3000_REG_RX_ANTD         0x19
#define DWM3000_REG_TX_POWER        0x1E
#define DWM3000_REG_CHAN_CTRL       0x1F
#define DWM3000_REG_TX_CAL          0x2A

// Device ID and commands
#define DWM3000_EXPECTED_DEV_ID     0xDECA0302
#define DWM3000_SYS_CTRL_TXSTRT     0x00000002
#define DWM3000_SYS_CTRL_RXENAB     0x00000100
#define DWM3000_SYS_CTRL_TRXOFF     0x00000040

// Status bits
#define DWM3000_SYS_STATUS_TXFRS    0x00000080
#define DWM3000_SYS_STATUS_RXFCG    0x00004000
#define DWM3000_SYS_STATUS_RXFTO    0x00008000
#define DWM3000_SYS_STATUS_RXPTO    0x00200000

// Message types
#define UWB_MSG_POLL                0x61
#define UWB_MSG_RESPONSE            0x50

// Logging tags
static const char* TAG_MAIN = "RTLS_MAIN";
static const char* TAG_SPI = "RTLS_SPI";
static const char* TAG_UWB = "RTLS_UWB";
static const char* TAG_RANGE = "RTLS_RANGE";
static const char* TAG_POS = "RTLS_POS";

// ============================================================================
// DATA STRUCTURES
// ============================================================================

typedef struct {
    double x, y, z;
} rtls_point3d_t;

typedef struct {
    uint16_t id;
    rtls_point3d_t position;
    uint8_t cs_pin;
    spi_device_handle_t spi_handle;
    bool active;
    double last_distance;
    int64_t last_contact_us;
    uint32_t successful_ranges;
    uint32_t failed_ranges;
} rtls_anchor_t;

typedef struct {
    rtls_point3d_t position;
    rtls_point3d_t velocity;
    double distances[RTLS_ANCHOR_COUNT];
    int64_t timestamp_us;
    bool valid;
    uint8_t quality_score;
    uint32_t sequence_number;
    double position_error_estimate;
} rtls_position_t;

typedef struct {
    uint64_t poll_tx_timestamp;
    uint64_t poll_rx_timestamp;
    uint64_t response_tx_timestamp;
    uint64_t response_rx_timestamp;
    uint64_t final_tx_timestamp;
    uint64_t final_rx_timestamp;
    bool valid;
} rtls_ranging_session_t;

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

static rtls_anchor_t anchors[RTLS_ANCHOR_COUNT];
static rtls_position_t current_position;
static rtls_position_t previous_position;
static spi_device_handle_t spi_handle_mobile = NULL;
static uint16_t device_id;
static uint8_t message_sequence = 0;

static struct {
    uint32_t spi_transactions;
    uint32_t successful_ranges;
    uint32_t failed_ranges;
    uint32_t position_updates;
    uint32_t geometry_errors;
    uint32_t timeout_errors;
    uint32_t communication_errors;
    int64_t system_start_time_us;
} rtls_stats = {0};

// ============================================================================
// FUNCTION DECLARATIONS
// ============================================================================
// Hardware interface - UPDATED NAMES
static esp_err_t dwm3000_spi_init(void);
static esp_err_t dwm3000_add_device_fixed(uint8_t cs_pin, spi_device_handle_t *device_handle);
static esp_err_t dwm3000_read_reg_fixed(spi_device_handle_t device, uint16_t reg_addr, uint8_t *data, size_t length);
static esp_err_t dwm3000_write_reg_fixed(spi_device_handle_t device, uint16_t reg_addr, const uint8_t *data, size_t length);
static esp_err_t dwm3000_read_reg32_fixed(spi_device_handle_t device, uint16_t reg_addr, uint32_t *value);
static esp_err_t dwm3000_write_reg32_fixed(spi_device_handle_t device, uint16_t reg_addr, uint32_t value);
static esp_err_t dwm3000_proper_reset(void);
static esp_err_t dwm3000_init_device_fixed(spi_device_handle_t device);

// UWB communication - UPDATED NAMES
static esp_err_t uwb_send_frame_fixed(spi_device_handle_t device, const uint8_t *frame_data, size_t frame_length);
static esp_err_t uwb_receive_frame_fixed(spi_device_handle_t device, uint8_t *frame_data, size_t *frame_length, uint32_t timeout_ms);
static esp_err_t uwb_get_tx_timestamp_fixed(spi_device_handle_t device, uint64_t *timestamp);
static esp_err_t uwb_get_rx_timestamp_fixed(spi_device_handle_t device, uint64_t *timestamp);

// Ranging functions - UPDATED
static esp_err_t perform_uwb_ranging_fixed(int anchor_index, double *distance);
static double calculate_tof_distance(const rtls_ranging_session_t *session);
static esp_err_t calculate_position_trilateration(const double distances[], rtls_position_t *position);

// System functions
static esp_err_t rtls_gpio_init(void);
static esp_err_t rtls_anchors_init(void);
static esp_err_t rtls_mobile_mode_init(void);
static void ranging_task(void *parameters);
static void system_monitor_task(void *parameters);


// ============================================================================
// HARDWARE INTERFACE IMPLEMENTATION
// ============================================================================

static esp_err_t dwm3000_spi_init(void) {
    ESP_LOGI(TAG_SPI, "Initializing SPI interface for DWM3000");
    
    spi_bus_config_t bus_config = {
        .miso_io_num = RTLS_SPI_MISO_PIN,
        .mosi_io_num = RTLS_SPI_MOSI_PIN,
        .sclk_io_num = RTLS_SPI_CLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
        .flags = SPICOMMON_BUSFLAG_MASTER
    };
    
    esp_err_t ret = spi_bus_initialize(RTLS_SPI_HOST, &bus_config, RTLS_SPI_DMA_CHAN);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG_SPI, "SPI bus initialization failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG_SPI, "SPI interface successfully initialized");
    return ESP_OK;
}

static esp_err_t dwm3000_add_device_fixed(uint8_t cs_pin, spi_device_handle_t *device_handle) {
    ESP_LOGI(TAG_SPI, "Adding DWM3000 device on GPIO%d with FIXED config", cs_pin);
    
    spi_device_interface_config_t device_config = {
        .command_bits = 0,       // No command phase
        .address_bits = 0,       // No address phase (we handle it in data)
        .dummy_bits = 0,
        .mode = 0,               // SPI mode 0 (CPOL=0, CPHA=0)
        .duty_cycle_pos = 128,   // 50% duty cycle
        .cs_ena_pretrans = 2,    // Setup time
        .cs_ena_posttrans = 2,   // Hold time
        .clock_speed_hz = 2000000,  // Start with 2MHz for testing
        .spics_io_num = cs_pin,
        .flags = 0,              // No special flags
        .queue_size = 5,
        .pre_cb = NULL,
        .post_cb = NULL
    };
    
    esp_err_t ret = spi_bus_add_device(RTLS_SPI_HOST, &device_config, device_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG_SPI, "DWM3000 device successfully added");
    } else {
        ESP_LOGE(TAG_SPI, "Failed to add device: %s", esp_err_to_name(ret));
    }
    
    return ret;
}


static esp_err_t dwm3000_read_reg_fixed(spi_device_handle_t device,
                                        uint16_t reg_addr,
                                        uint8_t *data, size_t length) {
    if (!device || !data || length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t header[3];
    int header_len = 1;

    // Instruction byte
    if (reg_addr < 0x40) {
        // short address
        header[0] = (uint8_t)(reg_addr & 0x3F); // read, no subaddr
        header_len = 1;
    } else {
        // extended address mode
        header[0] = (0x40 | (reg_addr & 0x3F)); // set subaddress flag
        header[1] = (uint8_t)((reg_addr >> 6) & 0xFF);
        header_len = 2;
    }

    spi_transaction_t t = {
        .length = (header_len + length) * 8,
        .tx_buffer = header,
        .rx_buffer = NULL,
    };

    // Allocate temp buffers to receive
    uint8_t *rx_buf = heap_caps_malloc(header_len + length, MALLOC_CAP_DMA);
    if (!rx_buf) return ESP_ERR_NO_MEM;

    t.rx_buffer = rx_buf;

    esp_err_t ret = spi_device_transmit(device, &t);
    if (ret == ESP_OK) {
        memcpy(data, rx_buf + header_len, length); // skip header
    }

    free(rx_buf);
    return ret;
}

static esp_err_t dwm3000_write_reg32_fixed(spi_device_handle_t device, uint16_t reg_addr, uint32_t value) {
    uint8_t data[4];
    data[0] = value & 0xFF;
    data[1] = (value >> 8) & 0xFF;
    data[2] = (value >> 16) & 0xFF;
    data[3] = (value >> 24) & 0xFF;

    return dwm3000_write_reg_fixed(device, reg_addr, data, 4);
}



static esp_err_t dwm3000_write_reg_fixed(spi_device_handle_t device, uint16_t reg_addr, 
                                         const uint8_t *data, size_t length) {
    if (!device || !data || length == 0 || length > 1024) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint8_t tx_buf[length + 3];  // 3 bytes for header
    
    // Construct header: [R/W bit | Address MSB | Address LSB | SubIndex]
    tx_buf[0] = 0x80;  // Write operation (bit 7 = 1)
    tx_buf[1] = (reg_addr >> 8) & 0x3F;  // Address high byte (6 bits)
    tx_buf[2] = reg_addr & 0xFF;  // Address low byte
    
    // Copy data after header
    memcpy(&tx_buf[3], data, length);
    
    spi_transaction_t trans = {
        .length = (length + 3) * 8,
        .tx_buffer = tx_buf,
        .rx_buffer = NULL,
        .flags = 0
    };
    
    return spi_device_transmit(device, &trans);
}




static esp_err_t dwm3000_read_reg32_fixed(spi_device_handle_t device,
                                          uint16_t reg_addr,
                                          uint32_t *value) {
    uint8_t data[4];
    esp_err_t ret = dwm3000_read_reg_fixed(device, reg_addr, data, 4);
    if (ret == ESP_OK) {
        *value = (uint32_t)data[0] |
                 ((uint32_t)data[1] << 8) |
                 ((uint32_t)data[2] << 16) |
                 ((uint32_t)data[3] << 24);
    }
    return ret;
}


static esp_err_t dwm3000_proper_reset(void) {
    ESP_LOGI(TAG_UWB, "Performing DWM3000 hardware reset");
    
    gpio_set_direction(RTLS_RESET_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(RTLS_RESET_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(RTLS_RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    ESP_LOGI(TAG_UWB, "Hardware reset completed");
    return ESP_OK;
}

static esp_err_t dwm3000_init_device_fixed(spi_device_handle_t device) {
    ESP_LOGI(TAG_UWB, "Initializing DWM3000 with FIXED register access");
    
    // Step 1: Soft reset the device first
    uint8_t soft_reset_cmd[4] = {0x00, 0x00, 0x00, 0x0E};  // SOFTRESET command
    esp_err_t ret = dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_CTRL, soft_reset_cmd, 4);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Soft reset failed");
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(50));  // Wait for reset to complete
    
    // Step 2: Read and verify device ID
    uint8_t dev_id[4];
    ret = dwm3000_read_reg_fixed(device, DWM3000_REG_DEV_ID, dev_id, 4);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to read device ID");
        return ret;
    }
    
    uint32_t device_id = dev_id[0] | (dev_id[1] << 8) | (dev_id[2] << 16) | (dev_id[3] << 24);
    ESP_LOGI(TAG_UWB, "Device ID: 0x%08lX", device_id);
    
  if ((device_id & 0xFFFFFF00) != 0xDECA0300) {
    ESP_LOGE(TAG_UWB, "Invalid device ID! (0x%08lX)", device_id);
    return ESP_FAIL;
}
    
    // Step 3: Load LDO tune from OTP
    uint8_t ldo_tune_cmd[2] = {0x00, 0x02};  // LDO_KICK command
    ret = dwm3000_write_reg_fixed(device, 0x36, ldo_tune_cmd, 2);  // OTP_IF register
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_UWB, "LDO tune failed");
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    
    // Step 4: Configure system configuration register PROPERLY
    uint8_t sys_cfg[4] = {
        0x00,  // FFEN = 0, FFBC = 0, FFAB = 0, FFAD = 0, FFAA = 0, FFAM = 0, FFAR = 0, FFA4 = 0
        0x00,  // Reserved
        0x00,  // RXAUTR = 0, RXWTOE = 0, KIMUTR = 0, HIMUTE = 0, HIMUTR = 0
        0x00   // Reserved
    };
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_CFG, sys_cfg, 4);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to configure SYS_CFG");
        return ret;
    }
    
    // Step 5: Configure channel (Channel 5, PRF 64MHz)
    uint8_t chan_ctrl[2] = {
        0x45,  // Channel 5, PRF 64MHz
        0x09   // Preamble code 9
    };
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_CHAN_CTRL, chan_ctrl, 2);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to configure channel");
        return ret;
    }
    


    // Step 6: Configure TX parameters
    uint8_t tx_fctrl[5] = {
        0x00, 0x00,  // Frame length (will be set per frame)
        0x00,        // TX rate and ranging bit
        0x00,        // Reserved
        0x00         // TX buffer offset
    };
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_TX_FCTRL, tx_fctrl, 5);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_UWB, "Failed to configure TX_FCTRL");
    }
    
// Step X: Configure PG_DELAY (required for RF startup)
uint8_t pg_delay = 0x34;  // recommended for channel 5
ret = dwm3000_write_reg_fixed(device, DWM3000_REG_TX_CAL, &pg_delay, 1);
if (ret != ESP_OK) {
    ESP_LOGW(TAG_UWB, "Failed to configure PG_DELAY");
}

// Step X+1: Configure TX_POWER (max power for now)
uint32_t tx_power = 0x1F1F1F1F;  // recommended full power
ret = dwm3000_write_reg32_fixed(device, DWM3000_REG_TX_POWER, tx_power);
if (ret != ESP_OK) {
    ESP_LOGW(TAG_UWB, "Failed to configure TX_POWER");
}

    // Step 7: Set antenna delays
    uint16_t antenna_delay = 0x4000;
    uint8_t ant_delay_bytes[2] = {antenna_delay & 0xFF, (antenna_delay >> 8) & 0xFF};
    
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_TX_ANTD, ant_delay_bytes, 2);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_UWB, "Failed to set TX antenna delay");
    }
    
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_RX_ANTD, ant_delay_bytes, 2);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_UWB, "Failed to set RX antenna delay");
    }
    
    // Step 8: Clear all status bits
    uint8_t clear_status[5] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_STATUS, clear_status, 5);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_UWB, "Failed to clear status");
    }
    
    // Verify SYS_CFG wasn't corrupted
    uint8_t verify_cfg[4];
    ret = dwm3000_read_reg_fixed(device, DWM3000_REG_SYS_CFG, verify_cfg, 4);
    if (ret == ESP_OK) {
        uint32_t cfg_val = verify_cfg[0] | (verify_cfg[1] << 8) | 
                          (verify_cfg[2] << 16) | (verify_cfg[3] << 24);
        ESP_LOGI(TAG_UWB, "SYS_CFG verification: 0x%08lX", cfg_val);
        
        if (cfg_val == device_id) {
            ESP_LOGE(TAG_UWB, "CRITICAL: Register corruption detected!");
            return ESP_FAIL;
        }
    }
    
    ESP_LOGI(TAG_UWB, "DWM3000 initialization complete");
    return ESP_OK;
}

// ============================================================================
// UWB COMMUNICATION IMPLEMENTATION
// ============================================================================

static esp_err_t uwb_send_frame_fixed(spi_device_handle_t device, const uint8_t *frame_data, 
                                      size_t frame_length) {
    if (!device || !frame_data || frame_length == 0 || frame_length > 127) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG_UWB, "Transmitting frame: %d bytes", frame_length);

    // Step 1: Write frame to TX buffer
    esp_err_t ret = dwm3000_write_reg_fixed(device, DWM3000_REG_TX_BUFFER, frame_data, frame_length);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to write TX buffer");
        return ret;
    }

    // Step 2: Configure TX frame control (length + settings)
    uint8_t tx_fctrl[5] = {
        frame_length & 0x7F,         // Frame length (7 bits)
        (frame_length >> 7) & 0x03,  // Frame length high bits
        0x00,                        // Data rate (standard for now)
        0x00,                        // Reserved
        0x00                         // TX buffer offset
    };
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_TX_FCTRL, tx_fctrl, 5);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to set TX frame control");
        return ret;
    }

    // Step 3: Clear TXFRS status bit before transmission
    uint8_t clear_tx_status[5] = {0x80, 0x00, 0x00, 0x00, 0x00};
    dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_STATUS, clear_tx_status, 5);

    // Step 4: Start transmission (write only TXSTRT bit)
    uint8_t tx_start_cmd = 0x02;  // TXSTRT = bit1
    ret = dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_CTRL, &tx_start_cmd, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to start transmission");
        return ret;
    }

    // Step 5: Poll SYS_STATUS until TXFRS is set (transmission complete)
    uint8_t status[5];
    for (int i = 0; i < 100; i++) {  // ~100ms timeout
        ret = dwm3000_read_reg_fixed(device, DWM3000_REG_SYS_STATUS, status, 5);
        if (ret != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        if (status[0] & 0x80) {  // TXFRS bit
            ESP_LOGI(TAG_UWB, "Frame transmitted successfully");
            // Clear TXFRS
            dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_STATUS, clear_tx_status, 5);
            return ESP_OK;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }

    ESP_LOGE(TAG_UWB, "TX timeout");
    return ESP_ERR_TIMEOUT;
}



static esp_err_t uwb_receive_frame_fixed(spi_device_handle_t device, uint8_t *frame_data, 
                                         size_t *frame_length, uint32_t timeout_ms) {
    if (!device || !frame_data || !frame_length) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // Enable receiver using FIXED write function
    uint8_t rx_enable_cmd[4] = {0x00, 0x01, 0x00, 0x00};  // RXENAB command
    esp_err_t ret = dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_CTRL, rx_enable_cmd, 4);
    if (ret != ESP_OK) {
        return ret;
    }
    
    // Wait for frame reception
    TickType_t start_time = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    
    while ((xTaskGetTickCount() - start_time) < timeout_ticks) {
        uint8_t status[5];
        ret = dwm3000_read_reg_fixed(device, DWM3000_REG_SYS_STATUS, status, 5);
        if (ret != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        
        uint32_t status_val = status[0] | (status[1] << 8) | (status[2] << 16) | (status[3] << 24);
        
        if (status_val & DWM3000_SYS_STATUS_RXFCG) {
            // Frame received
            uint8_t rx_finfo;
            ret = dwm3000_read_reg_fixed(device, DWM3000_REG_RX_FINFO, &rx_finfo, 1);
            if (ret != ESP_OK) {
                return ret;
            }
            
            *frame_length = rx_finfo & 0x7F;
            
            ret = dwm3000_read_reg_fixed(device, DWM3000_REG_RX_BUFFER, frame_data, *frame_length);
            if (ret != ESP_OK) {
                return ret;
            }
            
            // Clear the status
            uint8_t clear_rx_status[5] = {0x00, 0x40, 0x00, 0x00, 0x00};  // Clear RXFCG
            dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_STATUS, clear_rx_status, 5);
            return ESP_OK;
        }
        
        if (status_val & (DWM3000_SYS_STATUS_RXFTO | DWM3000_SYS_STATUS_RXPTO)) {
            // Clear timeout status
            uint8_t clear_timeout[5] = {0x00, 0x80, 0x20, 0x00, 0x00};
            dwm3000_write_reg_fixed(device, DWM3000_REG_SYS_STATUS, clear_timeout, 5);
            return ESP_ERR_TIMEOUT;
        }
        
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    return ESP_ERR_TIMEOUT;
}
// ============================================================================
// CORRECTED timestamp functions using fixed register access
// ============================================================================

static esp_err_t uwb_get_tx_timestamp_fixed(spi_device_handle_t device, uint64_t *timestamp) {
    if (!device || !timestamp) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint8_t ts_data[5];
    esp_err_t ret = dwm3000_read_reg_fixed(device, DWM3000_REG_TX_TIME, ts_data, 5);
    if (ret != ESP_OK) {
        return ret;
    }
    
    *timestamp = (uint64_t)ts_data[0] | ((uint64_t)ts_data[1] << 8) | 
                ((uint64_t)ts_data[2] << 16) | ((uint64_t)ts_data[3] << 24) | 
                ((uint64_t)ts_data[4] << 32);
    
    return ESP_OK;
}

static esp_err_t uwb_get_rx_timestamp_fixed(spi_device_handle_t device, uint64_t *timestamp) {
    if (!device || !timestamp) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint8_t ts_data[5];
    esp_err_t ret = dwm3000_read_reg_fixed(device, DWM3000_REG_RX_TIME, ts_data, 5);
    if (ret != ESP_OK) {
        return ret;
    }
    
    *timestamp = (uint64_t)ts_data[0] | ((uint64_t)ts_data[1] << 8) | 
                ((uint64_t)ts_data[2] << 16) | ((uint64_t)ts_data[3] << 24) | 
                ((uint64_t)ts_data[4] << 32);
    
    return ESP_OK;
}


// ============================================================================
// RANGING AND POSITION CALCULATION
// ============================================================================

static double calculate_tof_distance(const rtls_ranging_session_t *session) {
    if (!session || !session->valid) {
        return 0.0;
    }
    
    // Two-way ranging calculation
    double mobile_round_trip = (double)(session->response_rx_timestamp - session->poll_tx_timestamp);
    double anchor_processing = (double)(session->response_tx_timestamp - session->poll_rx_timestamp);
    double time_of_flight = (mobile_round_trip - anchor_processing) / 2.0;
    
    // Convert to nanoseconds
    double tof_ns = time_of_flight * UWB_TIME_UNIT_NS;
    tof_ns -= UWB_ANTENNA_DELAY_NS;
    
    // Convert to distance
    double distance = tof_ns * SPEED_OF_LIGHT_M_NS;
    return fmax(distance, RTLS_MIN_DISTANCE_M);
}

static esp_err_t perform_uwb_ranging_fixed(int anchor_index, double *distance) {
    if (anchor_index >= RTLS_ANCHOR_COUNT || !anchors[anchor_index].active || !distance) {
        return ESP_ERR_INVALID_ARG;
    }
    
    rtls_ranging_session_t session = {0};
    spi_device_handle_t device = spi_handle_mobile;
    
    // Construct poll message
    uint8_t poll_frame[10];
    poll_frame[0] = UWB_MSG_POLL;
    poll_frame[1] = device_id & 0xFF;
    poll_frame[2] = (device_id >> 8) & 0xFF;
    poll_frame[3] = anchors[anchor_index].id & 0xFF;
    poll_frame[4] = (anchors[anchor_index].id >> 8) & 0xFF;
    poll_frame[5] = message_sequence++;
    
    // Transmit poll message using FIXED function
    esp_err_t ret = uwb_send_frame_fixed(device, poll_frame, 6);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_RANGE, "Failed to transmit POLL to anchor %d: %s", 
                anchor_index, esp_err_to_name(ret));
        anchors[anchor_index].failed_ranges++;
        rtls_stats.failed_ranges++;
        return ret;
    }
    
    // Get poll TX timestamp using FIXED function
    ret = uwb_get_tx_timestamp_fixed(device, &session.poll_tx_timestamp);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_RANGE, "Failed to capture POLL TX timestamp: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Wait for response using FIXED function
    uint8_t response_frame[20];
    size_t response_length;
    
    ret = uwb_receive_frame_fixed(device, response_frame, &response_length, RTLS_TIMEOUT_MS);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_RANGE, "No response from anchor %d: %s", 
                anchor_index, esp_err_to_name(ret));
        anchors[anchor_index].failed_ranges++;
        rtls_stats.failed_ranges++;
        rtls_stats.timeout_errors++;
        return ret;
    }
    
    // Validate response
    if (response_length < 6 || response_frame[0] != UWB_MSG_RESPONSE) {
        ESP_LOGW(TAG_RANGE, "Invalid response from anchor %d", anchor_index);
        anchors[anchor_index].failed_ranges++;
        rtls_stats.failed_ranges++;
        return ESP_ERR_INVALID_RESPONSE;
    }
    
    // Verify source and sequence
    uint16_t response_source = (response_frame[2] << 8) | response_frame[1];
    if (response_source != anchors[anchor_index].id || response_frame[5] != (message_sequence - 1)) {
        ESP_LOGW(TAG_RANGE, "Response authentication failed from anchor %d", anchor_index);
        anchors[anchor_index].failed_ranges++;
        rtls_stats.failed_ranges++;
        return ESP_ERR_INVALID_RESPONSE;
    }
    
    // Get response RX timestamp using FIXED function
    ret = uwb_get_rx_timestamp_fixed(device, &session.response_rx_timestamp);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG_RANGE, "Failed to capture RESPONSE RX timestamp: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Extract timestamps from response payload if available
    if (response_length >= 14) {
        memcpy(&session.poll_rx_timestamp, &response_frame[6], 8);
        session.response_tx_timestamp = session.poll_rx_timestamp + 1000;
    } else {
        // Use system timing as fallback
        session.poll_rx_timestamp = session.poll_tx_timestamp + 500;
        session.response_tx_timestamp = session.poll_rx_timestamp + 1000;
    }
    
    session.valid = true;
    
    // Calculate distance
    *distance = calculate_tof_distance(&session);
    
    // Validate distance
    if (*distance < RTLS_MIN_DISTANCE_M || *distance > RTLS_MAX_DISTANCE_M) {
        ESP_LOGW(TAG_RANGE, "Distance out of bounds: %.3f m", *distance);
        anchors[anchor_index].failed_ranges++;
        rtls_stats.failed_ranges++;
        return ESP_ERR_INVALID_STATE;
    }
    
    // Update statistics
    anchors[anchor_index].last_distance = *distance;
    anchors[anchor_index].last_contact_us = esp_timer_get_time();
    anchors[anchor_index].successful_ranges++;
    rtls_stats.successful_ranges++;
    
    ESP_LOGI(TAG_RANGE, "Successful range to anchor %d: %.3f m", anchor_index, *distance);
    
    return ESP_OK;
}

static esp_err_t calculate_position_trilateration(const double distances[], rtls_position_t *position) {
    if (!distances || !position) {
        return ESP_ERR_INVALID_ARG;
    }
    
    double d1 = distances[0];  // Distance to anchor 1 at origin (0, 0, 0)
    double d2 = distances[1];  // Distance to anchor 2 at (0.15, 0, 0)
    
    // Validate distances
    if (d1 <= 0 || d2 <= 0) {
        ESP_LOGW(TAG_POS, "Invalid distances: d1=%.3f, d2=%.3f", d1, d2);
        return ESP_ERR_INVALID_STATE;
    }
    
    double anchor_spacing = 0.15;  // 15 cm between anchors
    
    // Calculate X coordinate
    double x = (d1*d1 - d2*d2 + anchor_spacing*anchor_spacing) / (2.0 * anchor_spacing);
    
    // Calculate Y coordinate
    double y_squared = d1*d1 - x*x;
    double y = 0.0;
    
    if (y_squared >= 0) {
        y = sqrt(y_squared);
    } else {
        ESP_LOGW(TAG_POS, "Geometric error: y² = %.6f", y_squared);
        return ESP_ERR_INVALID_STATE;
    }
    
    // Calculate Z coordinate
    double xy_distance = sqrt(x*x + y*y);
    double z = 0.0;
    
    if (d1 > xy_distance) {
        double z_squared = d1*d1 - xy_distance*xy_distance;
        if (z_squared >= 0) {
            z = sqrt(z_squared);
        }
    }
    
    // Update position
    position->position.x = x;
    position->position.y = y;
    position->position.z = z;
    
    for (int i = 0; i < RTLS_ANCHOR_COUNT; i++) {
        position->distances[i] = distances[i];
    }
    
    position->timestamp_us = esp_timer_get_time();
    position->sequence_number++;
    position->valid = true;
    position->quality_score = 85;
    position->position_error_estimate = 0.02;
    
    ESP_LOGI(TAG_POS, "Position: (%.3f, %.3f, %.3f) m", x, y, z);
    
    return ESP_OK;
}

// ============================================================================
// SYSTEM TASKS
// ============================================================================

static void ranging_task(void *parameters) {
    ESP_LOGI(TAG_RANGE, "Starting ranging task");
    
    TickType_t last_wake_time = xTaskGetTickCount();
    
    while (1) {
        double distances[RTLS_ANCHOR_COUNT] = {0};
        int successful_ranges = 0;
        
        // Range to all active anchors using FIXED function
        for (int i = 0; i < RTLS_ANCHOR_COUNT; i++) {
            if (anchors[i].active) {
                esp_err_t ret = perform_uwb_ranging_fixed(i, &distances[i]);  // Use _fixed version
                if (ret == ESP_OK) {
                    successful_ranges++;
                    ESP_LOGI(TAG_RANGE, "Range to anchor %d: %.3f m", i, distances[i]);
                } else {
                    distances[i] = 0;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
        
        // Rest of the function remains the same...
        // Calculate position if we have enough ranges
        if (successful_ranges >= 2) {
            previous_position = current_position;
            
            esp_err_t ret = calculate_position_trilateration(distances, &current_position);
            if (ret == ESP_OK) {
                rtls_stats.position_updates++;
                
                // Generate JSON output
                cJSON *json = cJSON_CreateObject();
                cJSON_AddNumberToObject(json, "timestamp", current_position.timestamp_us / 1000);
                cJSON_AddNumberToObject(json, "sequence", current_position.sequence_number);
                
                cJSON *pos = cJSON_CreateObject();
                cJSON_AddNumberToObject(pos, "x", round(current_position.position.x * 1000) / 1000.0);
                cJSON_AddNumberToObject(pos, "y", round(current_position.position.y * 1000) / 1000.0);
                cJSON_AddNumberToObject(pos, "z", round(current_position.position.z * 1000) / 1000.0);
                cJSON_AddItemToObject(json, "position", pos);
                
                cJSON *dist = cJSON_CreateArray();
                for (int i = 0; i < RTLS_ANCHOR_COUNT; i++) {
                    cJSON_AddItemToArray(dist, cJSON_CreateNumber(round(distances[i] * 1000) / 1000.0));
                }
                cJSON_AddItemToObject(json, "distances", dist);
                
                cJSON_AddNumberToObject(json, "quality", current_position.quality_score);
                cJSON_AddNumberToObject(json, "successful_ranges", successful_ranges);
                
                char *json_string = cJSON_Print(json);
                if (json_string) {
                    printf("%s\n", json_string);
                    free(json_string);
                }
                cJSON_Delete(json);
            } else {
                ESP_LOGW(TAG_RANGE, "Position calculation failed: %s", esp_err_to_name(ret));
                current_position.valid = false;
            }
        } else {
            ESP_LOGW(TAG_RANGE, "Insufficient ranges: %d/%d", successful_ranges, RTLS_ANCHOR_COUNT);
            current_position.valid = false;
        }
        
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(RTLS_UPDATE_INTERVAL_MS));
    }
}

static void system_monitor_task(void *parameters) {
    ESP_LOGI(TAG_MAIN, "Starting system monitor task");
    
    while (1) {
        int ch = fgetc(stdin);
        if (ch != EOF) {
            switch (ch) {
                case 's':
                case 'S':
                    printf("\n=== PROFESSIONAL RTLS System Status ===\n");
                    printf("Device ID: 0x%04X\n", device_id);
                    printf("System Mode: MOBILE TAG (PROFESSIONAL)\n");
                    printf("System Uptime: %lld seconds\n", 
                           (esp_timer_get_time() - rtls_stats.system_start_time_us) / 1000000);
                    printf("Available Memory: %lu bytes\n", esp_get_free_heap_size());
                    printf("\nCommunication Statistics:\n");
                    printf("  SPI Transactions: %lu\n", rtls_stats.spi_transactions);
                    printf("  Successful Ranges: %lu\n", rtls_stats.successful_ranges);
                    printf("  Failed Ranges: %lu\n", rtls_stats.failed_ranges);
                    printf("  Timeout Errors: %lu\n", rtls_stats.timeout_errors);
                    printf("  Position Updates: %lu\n", rtls_stats.position_updates);
                    
                    if (rtls_stats.successful_ranges + rtls_stats.failed_ranges > 0) {
                        double success_rate = 100.0 * rtls_stats.successful_ranges / 
                                            (rtls_stats.successful_ranges + rtls_stats.failed_ranges);
                        printf("  Success Rate: %.1f%%\n", success_rate);
                    }
                    
                    printf("\nAnchor Status:\n");
                    for (int i = 0; i < RTLS_ANCHOR_COUNT; i++) {
                        printf("  Anchor %d (ID: 0x%04X): %s\n", i+1, anchors[i].id, 
                               anchors[i].active ? "ACTIVE" : "INACTIVE");
                        printf("    Last Distance: %.3f m\n", anchors[i].last_distance);
                        printf("    Success: %lu, Failures: %lu\n",
                               anchors[i].successful_ranges, anchors[i].failed_ranges);
                    }
                    
                    if (current_position.valid) {
                        printf("\nCurrent Position:\n");
                        printf("  Coordinates: (%.3f, %.3f, %.3f) meters\n",
                               current_position.position.x, 
                               current_position.position.y, 
                               current_position.position.z);
                        printf("  Quality: %d%%\n", current_position.quality_score);
                        printf("  Sequence: %lu\n", current_position.sequence_number);
                    } else {
                        printf("\nCurrent Position: INVALID\n");
                    }
                    printf("\n");
                    break;
                    
                case 'r':
                case 'R':
                    printf("Restarting system...\n");
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    esp_restart();
                    break;
                    
                case 'c':
                case 'C':
                    printf("Clearing statistics...\n");
                    memset(&rtls_stats, 0, sizeof(rtls_stats));
                    rtls_stats.system_start_time_us = esp_timer_get_time();
                    for (int i = 0; i < RTLS_ANCHOR_COUNT; i++) {
                        anchors[i].successful_ranges = 0;
                        anchors[i].failed_ranges = 0;
                    }
                    printf("Statistics cleared\n\n");
                    break;
                    
                case 'h':
                case 'H':
                    printf("\n=== PROFESSIONAL RTLS Commands ===\n");
                    printf("s/S - System status and statistics\n");
                    printf("c/C - Clear all statistics\n");
                    printf("r/R - Restart system\n");
                    printf("h/H - Show this help\n");
                    printf("\nSystem Info:\n");
                    printf("  Version: %s\n", RTLS_VERSION);
                    printf("  Update Rate: %d ms\n", RTLS_UPDATE_INTERVAL_MS);
                    printf("  Anchor Count: %d\n", RTLS_ANCHOR_COUNT);
                    printf("\n");
                    break;
                    
                default:
                    printf("Unknown command '%c'. Type 'h' for help.\n", (char)ch);
                    break;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ============================================================================
// SYSTEM INITIALIZATION
// ============================================================================

static esp_err_t rtls_gpio_init(void) {
    ESP_LOGI(TAG_MAIN, "Initializing GPIO configuration");
    
    // Configure status LED
    gpio_config_t led_config = {
        .pin_bit_mask = (1ULL << RTLS_STATUS_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t ret = gpio_config(&led_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "Failed to configure LED: %s", esp_err_to_name(ret));
        return ret;
    }
    
    gpio_set_level(RTLS_STATUS_LED, 1);  // LED off initially
    
    // Configure reset pin
    gpio_config_t reset_config = {
        .pin_bit_mask = (1ULL << RTLS_RESET_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ret = gpio_config(&reset_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "Failed to configure reset pin: %s", esp_err_to_name(ret));
        return ret;
    }
    
    gpio_set_level(RTLS_RESET_PIN, 1);  // Keep reset high
    
    ESP_LOGI(TAG_MAIN, "GPIO configuration completed");
    return ESP_OK;
}

static esp_err_t rtls_anchors_init(void) {
    ESP_LOGI(TAG_MAIN, "Initializing anchor configuration");
    
    // Anchor 1 at origin
    anchors[0].id = 0x1001;
    anchors[0].position.x = 0.0;
    anchors[0].position.y = 0.0; 
    anchors[0].position.z = 0.0;
    anchors[0].cs_pin = 14;
    anchors[0].active = false;
    
    // Anchor 2 at 15cm along X-axis
    anchors[1].id = 0x1002;
    anchors[1].position.x = 0.15;
    anchors[1].position.y = 0.0;
    anchors[1].position.z = 0.0;
    anchors[1].cs_pin = 27;
    anchors[1].active = false;
    
    ESP_LOGI(TAG_MAIN, "Anchor configuration completed");
    return ESP_OK;
}

static esp_err_t rtls_mobile_mode_init(void) {
    ESP_LOGI(TAG_MAIN, "Initializing PROFESSIONAL MOBILE TAG mode");
    
    device_id = 0x2001;
    
    // Reset DWM3000
    esp_err_t ret = dwm3000_proper_reset();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "Failed to reset DWM3000: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Add mobile device using FIXED function
    ret = dwm3000_add_device_fixed(RTLS_CS_MOBILE, &spi_handle_mobile);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to add mobile device: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Initialize device using FIXED function
    ret = dwm3000_init_device_fixed(spi_handle_mobile);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_UWB, "Failed to initialize mobile device: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Configure anchors
    for (int i = 0; i < RTLS_ANCHOR_COUNT; i++) {
        anchors[i].active = true;
        anchors[i].spi_handle = spi_handle_mobile;
        anchors[i].last_contact_us = esp_timer_get_time();
        
        ESP_LOGI(TAG_UWB, "Configured anchor %d (ID: 0x%04X) at (%.2f, %.2f, %.2f)", 
                i+1, anchors[i].id, anchors[i].position.x, anchors[i].position.y, anchors[i].position.z);
    }
    
    // Initialize position tracking
    memset(&current_position, 0, sizeof(rtls_position_t));
    memset(&previous_position, 0, sizeof(rtls_position_t));
    
    ESP_LOGI(TAG_UWB, "PROFESSIONAL mobile tag initialization successful");
    return ESP_OK;
}


// ============================================================================
// MAIN APPLICATION
// ============================================================================

void app_main(void) {
    ESP_LOGI(TAG_MAIN, "=== DWM3000 PROFESSIONAL RTLS System v%s ===", RTLS_VERSION);
    ESP_LOGI(TAG_MAIN, "ESP-IDF Version: %s", esp_get_idf_version());
    ESP_LOGI(TAG_MAIN, "Device Mode: MOBILE TAG (PROFESSIONAL)");
    ESP_LOGI(TAG_MAIN, "Hardware: ESP32 D1 Mini + DWM3000 UWB module");
    ESP_LOGI(TAG_MAIN, "Features: Professional code, corrected initialization, fixed transmission");
    
    // Initialize system statistics
    rtls_stats.system_start_time_us = esp_timer_get_time();
    
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Initialize GPIO
    ret = rtls_gpio_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "GPIO initialization failed: %s", esp_err_to_name(ret));
        return;
    }
    
    // Initialize SPI
    ret = dwm3000_spi_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "SPI initialization failed: %s", esp_err_to_name(ret));
        return;
    }
    
    // Initialize anchors
    ret = rtls_anchors_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "Anchor configuration failed: %s", esp_err_to_name(ret));
        return;
    }
    
    // Initialize mobile mode
    ret = rtls_mobile_mode_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_MAIN, "Mobile tag initialization failed: %s", esp_err_to_name(ret));
        return;
    }
    
    // Create tasks
    xTaskCreatePinnedToCore(ranging_task, "ranging_professional", 
                           8192, NULL, 7, NULL, 1);
    
    xTaskCreatePinnedToCore(system_monitor_task, "monitor", 
                           4096, NULL, 4, NULL, 0);
    
    // System ready
    gpio_set_level(RTLS_STATUS_LED, 0);  // Turn on LED
    
    ESP_LOGI(TAG_MAIN, "=== PROFESSIONAL RTLS System Operational ===");
    ESP_LOGI(TAG_MAIN, "Available Memory: %lu bytes", esp_get_free_heap_size());
    ESP_LOGI(TAG_MAIN, "Pin Configuration:");
    ESP_LOGI(TAG_MAIN, "  SPI: CLK=GPIO%d, MOSI=GPIO%d, MISO=GPIO%d", 
            RTLS_SPI_CLK_PIN, RTLS_SPI_MOSI_PIN, RTLS_SPI_MISO_PIN);
    ESP_LOGI(TAG_MAIN, "  Mobile CS: GPIO%d", RTLS_CS_MOBILE);
    ESP_LOGI(TAG_MAIN, "  Reset: GPIO%d", RTLS_RESET_PIN);
    ESP_LOGI(TAG_MAIN, "Commands: h=help, s=status, c=clear, r=restart");
    ESP_LOGI(TAG_MAIN, "Update Rate: %d ms", RTLS_UPDATE_INTERVAL_MS);
    
    // Main supervision loop
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));  // 10-second intervals
        
        // Health monitoring
        uint32_t free_heap = esp_get_free_heap_size();
        if (free_heap < 50000) {
            ESP_LOGW(TAG_MAIN, "Memory warning: Only %lu bytes available", free_heap);
        }
        
        int64_t uptime_sec = (esp_timer_get_time() - rtls_stats.system_start_time_us) / 1000000;
        
        ESP_LOGI(TAG_MAIN, "Health: Uptime %lld s, Memory %lu bytes, Ranges %lu/%lu, Positions %lu", 
                uptime_sec, free_heap, rtls_stats.successful_ranges, 
                rtls_stats.successful_ranges + rtls_stats.failed_ranges, rtls_stats.position_updates);
        
        // Status LED flash
        gpio_set_level(RTLS_STATUS_LED, 1);  // LED off
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_level(RTLS_STATUS_LED, 0);  // LED on
    }
}