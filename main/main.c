/*
 * DWM3000 Deep Hardware Diagnostic
 * ===============================
 * 
 * Advanced diagnostics to pinpoint TX timeout root cause:
 * 1. Clock and crystal testing
 * 2. Power consumption analysis
 * 3. Register deep dive
 * 4. Alternative transmission methods
 * 5. Hardware state analysis
 * 6. Current measurement hints
 * 
 * Version: DEEP-DIAGNOSTIC-2.0-CRYSTAL-FIX
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "nvs_flash.h"

// ============================================================================
// CONFIGURATION
// ============================================================================

#define DIAG_VERSION                "DEEP-DIAGNOSTIC-2.0-CRYSTAL-FIX"

// Pin definitions
#define SPI_CLK_PIN                 18
#define SPI_MOSI_PIN                23
#define SPI_MISO_PIN                19
#define SPI_HOST                    SPI2_HOST
#define SPI_DMA_CHAN                SPI_DMA_CH_AUTO
#define RESET_PIN                   17
#define CS_PIN                      14
#define STATUS_LED                  2

// DWM3000 Registers (extended set)
#define REG_DEV_ID                  0x00
#define REG_EUID                    0x01
#define REG_PANADR                  0x03
#define REG_SYS_CFG                 0x04
#define REG_SYS_TIME                0x06
#define REG_TX_FCTRL                0x08
#define REG_TX_BUFFER               0x09
#define REG_DX_TIME                 0x0A
#define REG_RX_FWTO                 0x0C
#define REG_SYS_CTRL                0x0D
#define REG_SYS_MASK                0x0E
#define REG_SYS_STATUS              0x0F
#define REG_RX_FINFO                0x10
#define REG_RX_BUFFER               0x11
#define REG_RX_FQUAL                0x12
#define REG_RX_TTCKI                0x13
#define REG_RX_TTCKO                0x14
#define REG_RX_TIME                 0x15
#define REG_TX_TIME                 0x17
#define REG_TX_ANTD                 0x18
#define REG_SYS_STATE               0x19
#define REG_ACK_RESP_T              0x1A
#define REG_RX_SNIFF                0x1D
#define REG_TX_POWER                0x1E
#define REG_CHAN_CTRL               0x1F
#define REG_SFD_LENGTH              0x20
#define REG_AGC_CTRL                0x23
#define REG_EXT_SYNC                0x24
#define REG_ACC_MEM                 0x25
#define REG_GPIO_CTRL               0x26
#define REG_DRX_CONF                0x27
#define REG_RF_CONF                 0x28
#define REG_TX_CAL                  0x2A
#define REG_FS_CTRL                 0x2B
#define REG_AON                     0x2C
#define REG_OTP_IF                  0x2D
#define REG_CIA_CONF                0x2E
#define REG_DGC_CFG                 0x2F
#define REG_EC_CTRL                 0x31

// Commands and status bits
#define CMD_TXSTRT                  0x00000002
#define CMD_TRXOFF                  0x00000040
#define CMD_SOFTRST                 0x00000001

#define STATUS_TXFRS                0x00000080
#define STATUS_TXPHS                0x00000040
#define STATUS_TXPRS                0x00000020
#define STATUS_TXFRB                0x00000010
#define STATUS_TXBERR               0x00000008
#define STATUS_CPLOCK               0x00000002  // PLL lock bit

// Logging tag
static const char* TAG = "DWM3000_DEEP";

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

static spi_device_handle_t spi_device = NULL;

typedef struct {
    uint32_t spi_transactions;
    uint32_t spi_errors;
    uint32_t register_reads;
    uint32_t successful_inits;
    uint32_t tx_attempts;
    uint32_t status_changes;
    bool crystal_working;
    bool pll_locked;
    bool radio_ready;
    uint32_t last_sys_state;
    uint32_t voltage_mv;
    uint32_t device_id;
    bool device_verified;
} deep_diag_t;

static deep_diag_t diag = {0};

// ============================================================================
// ENHANCED SPI INTERFACE
// ============================================================================

static esp_err_t spi_init(void) {
    ESP_LOGI(TAG, "=== INITIALIZING ENHANCED SPI ===");
    
    spi_bus_config_t bus_config = {
        .miso_io_num = SPI_MISO_PIN,
        .mosi_io_num = SPI_MOSI_PIN,
        .sclk_io_num = SPI_CLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 1024,
        .flags = SPICOMMON_BUSFLAG_MASTER
    };
    
    esp_err_t ret = spi_bus_initialize(SPI_HOST, &bus_config, SPI_DMA_CHAN);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    spi_device_interface_config_t dev_config = {
        .command_bits = 0,
        .address_bits = 8,
        .dummy_bits = 0,
        .mode = 0,
        .duty_cycle_pos = 128,
        .cs_ena_pretrans = 3,
        .cs_ena_posttrans = 3,
        .clock_speed_hz = 2000000,      // 2MHz for better performance
        .spics_io_num = CS_PIN,
        .flags = SPI_DEVICE_HALFDUPLEX,
        .queue_size = 3,
        .pre_cb = NULL,
        .post_cb = NULL
    };
    
    ret = spi_bus_add_device(SPI_HOST, &dev_config, &spi_device);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI device add failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG, "Enhanced SPI initialized: 2MHz, optimized timing");
    return ESP_OK;
}

static esp_err_t read_register(uint8_t reg_addr, uint8_t *data, size_t len) {
    diag.spi_transactions++;
    diag.register_reads++;
    
    spi_transaction_t trans = {
        .addr = reg_addr,
        .length = len * 8,
        .rxlength = len * 8,
        .rx_buffer = data,
        .tx_buffer = NULL
    };
    
    esp_err_t ret = spi_device_transmit(spi_device, &trans);
    if (ret != ESP_OK) {
        diag.spi_errors++;
    }
    return ret;
}

static esp_err_t write_register(uint8_t reg_addr, const uint8_t *data, size_t len) {
    diag.spi_transactions++;
    
    uint8_t tx_buf[len + 1];
    tx_buf[0] = reg_addr | 0x80;
    memcpy(&tx_buf[1], data, len);
    
    spi_transaction_t trans = {
        .length = (len + 1) * 8,
        .tx_buffer = tx_buf,
        .rx_buffer = NULL
    };
    
    esp_err_t ret = spi_device_transmit(spi_device, &trans);
    if (ret != ESP_OK) {
        diag.spi_errors++;
    }
    return ret;
}

static esp_err_t read_reg32(uint8_t reg_addr, uint32_t *value) {
    uint8_t data[4];
    esp_err_t ret = read_register(reg_addr, data, 4);
    if (ret == ESP_OK) {
        *value = (uint32_t)data[0] | ((uint32_t)data[1] << 8) | 
                ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    }
    return ret;
}

static esp_err_t write_reg32(uint8_t reg_addr, uint32_t value) {
    uint8_t data[4];
    data[0] = value & 0xFF;
    data[1] = (value >> 8) & 0xFF;
    data[2] = (value >> 16) & 0xFF;
    data[3] = (value >> 24) & 0xFF;
    return write_register(reg_addr, data, 4);
}

// ============================================================================
// CRYSTAL AND HARDWARE INITIALIZATION FIXES
// ============================================================================

// 1. Proper hardware reset sequence
static void proper_hardware_reset(void) {
    ESP_LOGI(TAG, "=== PROPER HARDWARE RESET SEQUENCE ===");
    
    // Configure as push-pull output for proper reset control
    gpio_config_t reset_config = {
        .pin_bit_mask = (1ULL << RESET_PIN),
        .mode = GPIO_MODE_OUTPUT,  // Push-pull, not open-drain
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&reset_config);
    
    // Ensure pin is high first
    gpio_set_level(RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Pull low for reset (minimum 10ns, we'll use 2ms to be safe)
    gpio_set_level(RESET_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    
    // Release high
    gpio_set_level(RESET_PIN, 1);
    
    // CRITICAL: Wait longer for crystal to stabilize
    // DWM3000 needs up to 5ms for crystal startup
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ESP_LOGI(TAG, "Reset complete, waiting for crystal stabilization...");
}
// Find and REPLACE the existing force_crystal_startup() function with this:

// 2. Force crystal startup sequence - AGGRESSIVE VERSION
static esp_err_t force_crystal_startup(void) {
    ESP_LOGI(TAG, "=== AGGRESSIVE CRYSTAL STARTUP ATTEMPT ===");
    
    // Method 1: Direct PMSC control
    ESP_LOGI(TAG, "Method 1: Direct PMSC control...");
    
    // Write to PMSC_CTRL0 (0x36:00) to force crystal on
    uint8_t pmsc_ctrl0[4] = {0x01, 0x00, 0x00, 0x00};  // Force system clock to XTI
    write_register(0x36, pmsc_ctrl0, 4);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Method 2: AON configuration with multiple attempts
    ESP_LOGI(TAG, "Method 2: AON control with retries...");
    for (int attempt = 0; attempt < 3; attempt++) {
        ESP_LOGI(TAG, "  Attempt %d/3", attempt + 1);
        
        // Force crystal enable via AON
        uint8_t aon_cfg[4] = {0x00, 0x02, 0x00, 0x00};  // Force crystal on
        write_register(REG_AON, aon_cfg, 4);
        vTaskDelay(pdMS_TO_TICKS(5));
        
        // Toggle to trigger
        aon_cfg[1] = 0x00;
        write_register(REG_AON, aon_cfg, 4);
        vTaskDelay(pdMS_TO_TICKS(5));
        
        aon_cfg[1] = 0x02;
        write_register(REG_AON, aon_cfg, 4);
        vTaskDelay(pdMS_TO_TICKS(10));
        
        // Check if crystal started
        uint32_t sys_time1, sys_time2;
        read_reg32(REG_SYS_TIME, &sys_time1);
        vTaskDelay(pdMS_TO_TICKS(5));
        read_reg32(REG_SYS_TIME, &sys_time2);
        
        if (sys_time2 != sys_time1) {
            ESP_LOGI(TAG, "✅ Crystal started! (0x%08lX -> 0x%08lX)", sys_time1, sys_time2);
            return ESP_OK;
        }
    }
    
    // Method 3: Load LDO and force PLL
    ESP_LOGI(TAG, "Method 3: LDO tune and PLL force...");
    
    // Load LDO tune value from OTP
    uint8_t otp_cmd[2] = {0x00, 0x80};  // OTPREAD + LDOTUNE
    write_register(REG_OTP_IF, otp_cmd, 2);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Enable and force PLL
    uint32_t fs_ctrl = 0x00000007;  // Enable PLL, force clock
    write_reg32(REG_FS_CTRL, fs_ctrl);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Method 4: Complete power cycle via AON
    ESP_LOGI(TAG, "Method 4: Power cycle via AON...");
    
    // Disable everything first
    uint8_t aon_off[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    write_register(REG_AON, aon_off, 4);
    vTaskDelay(pdMS_TO_TICKS(50));
    
    // Re-enable with crystal forced on
    uint8_t aon_on[4] = {0x00, 0x02, 0x00, 0x00};
    write_register(REG_AON, aon_on, 4);
    vTaskDelay(pdMS_TO_TICKS(50));
    
    // Final check
    uint32_t final_time1, final_time2;
    read_reg32(REG_SYS_TIME, &final_time1);
    vTaskDelay(pdMS_TO_TICKS(10));
    read_reg32(REG_SYS_TIME, &final_time2);
    
    if (final_time2 != final_time1) {
        ESP_LOGI(TAG, "✅ Crystal finally started! (0x%08lX -> 0x%08lX)", 
                 final_time1, final_time2);
        return ESP_OK;
    }
    
    ESP_LOGE(TAG, "❌ All crystal startup methods failed!");
    ESP_LOGE(TAG, "This indicates a hardware problem with the DWM3000 module");
    
    // Read and display some diagnostic registers
    uint32_t pmsc_ctrl0_val, aon_val, fs_ctrl_val;
    read_reg32(0x36, &pmsc_ctrl0_val);
    read_reg32(REG_AON, &aon_val);
    read_reg32(REG_FS_CTRL, &fs_ctrl_val);
    
    ESP_LOGI(TAG, "Diagnostic registers:");
    ESP_LOGI(TAG, "  PMSC_CTRL0: 0x%08lX", pmsc_ctrl0_val);
    ESP_LOGI(TAG, "  AON: 0x%08lX", aon_val);
    ESP_LOGI(TAG, "  FS_CTRL: 0x%08lX", fs_ctrl_val);
    
    return ESP_FAIL;
}

static void check_power_requirements(void) {
    ESP_LOGI(TAG, "=== POWER SUPPLY REQUIREMENTS CHECK ===");
    ESP_LOGI(TAG, "Please verify with a multimeter or oscilloscope:");
    ESP_LOGI(TAG, "1. VDD (3.3V) is stable between 2.8V and 3.6V");
    ESP_LOGI(TAG, "2. Current capability is at least 200mA");
    ESP_LOGI(TAG, "3. Add a 100µF + 0.1µF capacitor close to DWM3000 power pins");
    ESP_LOGI(TAG, "4. Check for voltage drops during initialization");
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "Crystal startup requires clean, stable power!");
    ESP_LOGI(TAG, "Even small voltage dips can prevent crystal oscillation.");
}

// 3. Wait for PLL lock
static esp_err_t wait_for_pll_lock(void) {
    ESP_LOGI(TAG, "Waiting for CLKPLL lock...");
    
    for (int i = 0; i < 50; i++) {  // 500ms timeout
        uint32_t sys_status;
        esp_err_t ret = read_reg32(REG_SYS_STATUS, &sys_status);
        if (ret != ESP_OK) continue;
        
        // Check CPLOCK bit (bit 1)
        if (sys_status & STATUS_CPLOCK) {
            ESP_LOGI(TAG, "✅ CLKPLL locked after %d ms", i * 10);
            diag.pll_locked = true;
            return ESP_OK;
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    
    ESP_LOGE(TAG, "❌ CLKPLL failed to lock");
    diag.pll_locked = false;
    return ESP_FAIL;
}

// 4. Verify DWM3000 presence
static esp_err_t verify_dwm3000_presence(void) {
    ESP_LOGI(TAG, "=== VERIFYING DWM3000 PRESENCE ===");
    
    uint32_t dev_id;
    esp_err_t ret = read_reg32(REG_DEV_ID, &dev_id);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read DEV_ID - SPI communication failed");
        return ret;
    }
    
    diag.device_id = dev_id;
    ESP_LOGI(TAG, "DEV_ID: 0x%08lX", dev_id);
    
    // DWM3000 should return 0xDECA0130 or similar
    if ((dev_id & 0xFFFF0000) == 0xDECA0000) {
        ESP_LOGI(TAG, "✅ DWM3000 detected (DECA device)");
        diag.device_verified = true;
        return ESP_OK;
    } else if (dev_id == 0x00000000 || dev_id == 0xFFFFFFFF) {
        ESP_LOGE(TAG, "❌ No device detected (check wiring)");
        diag.device_verified = false;
        return ESP_FAIL;
    } else {
        ESP_LOGW(TAG, "⚠️ Unknown device ID: 0x%08lX", dev_id);
        diag.device_verified = false;
        return ESP_FAIL;
    }
}

static esp_err_t verify_power_supplies(void) {
    ESP_LOGI(TAG, "=== VERIFYING POWER SUPPLY SEQUENCE ===");
    
    // The DWM3000 requires:
    // 1. VDD2a/b > 2.2V (analog supplies)
    // 2. VDD3 > 1.4V (digital core)
    // 3. Then crystal starts within 1ms
    
    // Read the power management status
    uint32_t pmsc_ctrl0;
    esp_err_t ret = read_reg32(0x36, &pmsc_ctrl0);  // PMSC_CTRL0
    ESP_LOGI(TAG, "PMSC_CTRL0: 0x%08lX", pmsc_ctrl0);
    
    // Check if we're stuck in INIT_RC state
    uint32_t sys_state;
    ret = read_reg32(REG_SYS_STATE, &sys_state);
    uint8_t pmsc_state = sys_state & 0xFF;
    
    ESP_LOGI(TAG, "PMSC State: 0x%02X", pmsc_state);
    
    if (pmsc_state == 0x00) {
        ESP_LOGE(TAG, "Device appears to be in reset - power supplies may not be ready");
        ESP_LOGE(TAG, "Check:");
        ESP_LOGE(TAG, "  1. VDD2a/b (pins 11,12) should be 2.7-3.6V");
        ESP_LOGE(TAG, "  2. VDD3 internal should be >1.4V");
        ESP_LOGE(TAG, "  3. All GND pins connected");
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

static esp_err_t proper_power_on_sequence(void) {
    ESP_LOGI(TAG, "=== PROPER POWER-ON SEQUENCE ===");
    
    // Step 1: Ensure device is fully powered down first
    ESP_LOGI(TAG, "Step 1: Power cycle via reset...");
    gpio_set_level(RESET_PIN, 0);  // Hold in reset
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Step 2: Release reset and wait for power supplies
    ESP_LOGI(TAG, "Step 2: Release reset, wait for supplies...");
    gpio_set_level(RESET_PIN, 1);
    
    // According to datasheet:
    // - FAST_RC comes on within 500µs
    // - Crystal comes on within 1ms
    // - Digital core held in reset until crystal stable
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait 5ms to be safe
    
    // Step 3: Check if we've exited INIT_RC state
    uint32_t sys_state;
    esp_err_t ret = read_reg32(REG_SYS_STATE, &sys_state);
    uint8_t pmsc_state = sys_state & 0xFF;
    
    ESP_LOGI(TAG, "After power-on wait - PMSC State: 0x%02X", pmsc_state);
    
    // Step 4: If in IDLE_RC, transition to IDLE_PLL
    if (pmsc_state == 0x01) {  // IDLE_RC state
        ESP_LOGI(TAG, "Device in IDLE_RC, enabling CLKPLL...");
        
        // FIX: Read SYS_CFG, modify AINIT2IDLE bit, write back
        uint32_t sys_cfg;
        ret = read_reg32(REG_SYS_CFG, &sys_cfg);
        if (ret == ESP_OK) {
            sys_cfg |= 0x00008000;  // Set AINIT2IDLE bit (bit 15)
            ret = write_reg32(REG_SYS_CFG, sys_cfg);
            ESP_LOGI(TAG, "Set AINIT2IDLE in SYS_CFG: 0x%08lX", sys_cfg);
        }
        
        // Wait for PLL lock
        vTaskDelay(pdMS_TO_TICKS(5));
        
        // Check if we reached IDLE_PLL
        ret = read_reg32(REG_SYS_STATE, &sys_state);
        pmsc_state = sys_state & 0xFF;
        ESP_LOGI(TAG, "After CLKPLL enable - PMSC State: 0x%02X", pmsc_state);
        
        if (pmsc_state == 0x02) {  // IDLE_PLL state
            ESP_LOGI(TAG, "✅ Successfully reached IDLE_PLL state!");
            return ESP_OK;
        }
    }
    
    // Step 5: Check if crystal is running
    uint32_t time1, time2;
    ret = read_reg32(REG_SYS_TIME, &time1);
    vTaskDelay(pdMS_TO_TICKS(1));
    ret = read_reg32(REG_SYS_TIME, &time2);
    
    if (time2 != time1) {
        ESP_LOGI(TAG, "✅ Crystal is running! (0x%08lX -> 0x%08lX)", time1, time2);
        return ESP_OK;
    } else {
        ESP_LOGE(TAG, "❌ Crystal still not running after proper sequence");
        ESP_LOGE(TAG, "Possible causes:");
        ESP_LOGE(TAG, "  1. Power supply sequencing issue");
        ESP_LOGE(TAG, "  2. VDD2a/b not reaching 2.2V threshold");
        ESP_LOGE(TAG, "  3. Hardware defect in crystal circuit");
        return ESP_FAIL;
    }
}



// 5. Enhanced initialization sequence

static esp_err_t enhanced_dwm3000_init(void) {
    ESP_LOGI(TAG, "=== ENHANCED DWM3000 INITIALIZATION (Power Sequence Aware) ===");
    
    // Step 0: Check power requirements FIRST
    check_power_requirements();  // Display power requirements
    
    // Step 1: Do a proper hardware reset FIRST
    proper_hardware_reset();  // This was defined but never called!
    
    // Step 2: Verify device presence after reset
    esp_err_t ret = verify_dwm3000_presence();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Device not detected!");
        return ret;
    }
    
    // Step 3: Check power supply state
    ret = verify_power_supplies();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Power supply verification shows issues");
    }
    
    // Step 4: Try proper power-on sequence
    ret = proper_power_on_sequence();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Power-on sequence failed");
        
        // Try the aggressive crystal startup as last resort
        ESP_LOGI(TAG, "Attempting aggressive crystal startup...");
        ret = force_crystal_startup();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "All initialization methods failed");
            return ret;
        }
    }
    
    // Step 5: Wait for PLL lock if not already locked
    if (!diag.pll_locked) {
        ret = wait_for_pll_lock();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "PLL lock failed");
            return ret;
        }
    }
    
    // Step 6: Load LDE microcode (required for proper operation)
    uint8_t lde_bytes[2] = {0x01, 0x03};  // Load LDE algorithm  
    ret = write_register(REG_OTP_IF, lde_bytes, 2);
    vTaskDelay(pdMS_TO_TICKS(5));
    
    // Step 7: Configure system
    uint32_t sys_cfg = 0x00001200;  // Auto-reenabled RX, no PHR
    ret = write_reg32(REG_SYS_CFG, sys_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "System config failed");
        return ret;
    }
    
    diag.successful_inits++;
    ESP_LOGI(TAG, "Enhanced initialization complete");
    return ESP_OK;
}



// ============================================================================
// DEEP DIAGNOSTIC TESTS
// ============================================================================

static esp_err_t test_crystal_and_clocks(void) {
    ESP_LOGI(TAG, "=== TESTING CRYSTAL AND CLOCKS ===");
    
    // Test 1: Read system time multiple times to see if crystal is running
    ESP_LOGI(TAG, "Testing crystal oscillator...");
    
    uint32_t sys_time1, sys_time2, sys_time3;
    esp_err_t ret;
    
    ret = read_reg32(REG_SYS_TIME, &sys_time1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read SYS_TIME: %s", esp_err_to_name(ret));
        return ret;
    }
    
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ret = read_reg32(REG_SYS_TIME, &sys_time2);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read SYS_TIME (2nd): %s", esp_err_to_name(ret));
        return ret;
    }
    
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ret = read_reg32(REG_SYS_TIME, &sys_time3);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read SYS_TIME (3rd): %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG, "SYS_TIME readings: 0x%08lX -> 0x%08lX -> 0x%08lX", 
             sys_time1, sys_time2, sys_time3);
    
    if (sys_time1 != sys_time2 && sys_time2 != sys_time3) {
        ESP_LOGI(TAG, "✅ CRYSTAL IS RUNNING (time is advancing)");
        diag.crystal_working = true;
    } else {
        ESP_LOGE(TAG, "❌ CRYSTAL NOT RUNNING (time frozen)");
        diag.crystal_working = false;
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

static esp_err_t test_system_state(void) {
    ESP_LOGI(TAG, "=== TESTING SYSTEM STATE ===");
    
    uint32_t sys_state;
    esp_err_t ret = read_reg32(REG_SYS_STATE, &sys_state);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read SYS_STATE: %s", esp_err_to_name(ret));
        return ret;
    }
    
    diag.last_sys_state = sys_state;
    ESP_LOGI(TAG, "SYS_STATE: 0x%08lX", sys_state);
    
    // Decode system state
    uint8_t tx_state = (sys_state >> 16) & 0xFF;
    uint8_t rx_state = (sys_state >> 8) & 0xFF;
    uint8_t pmsc_state = sys_state & 0xFF;
    
    ESP_LOGI(TAG, "  TX State: 0x%02X", tx_state);
    ESP_LOGI(TAG, "  RX State: 0x%02X", rx_state);
    ESP_LOGI(TAG, "  PMSC State: 0x%02X", pmsc_state);
    
    // Check if radio is ready
    if (pmsc_state == 0x01 || pmsc_state == 0x02) {
        ESP_LOGI(TAG, "✅ RADIO APPEARS READY");
        diag.radio_ready = true;
    } else {
        ESP_LOGW(TAG, "⚠️ RADIO STATE UNUSUAL");
        diag.radio_ready = false;
    }
    
    return ESP_OK;
}

static esp_err_t test_power_and_rf(void) {
    ESP_LOGI(TAG, "=== TESTING POWER AND RF CONFIGURATION ===");
    
    // Test 1: Check TX power configuration
    uint32_t tx_power;
    esp_err_t ret = read_reg32(REG_TX_POWER, &tx_power);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "TX_POWER register: 0x%08lX", tx_power);
        if (tx_power == 0x00000000) {
            ESP_LOGW(TAG, "⚠️ TX_POWER is zero - this could prevent transmission");
        } else {
            ESP_LOGI(TAG, "✅ TX_POWER configured");
        }
    }
    
    // Test 2: Check channel configuration
    uint32_t chan_ctrl;
    ret = read_reg32(REG_CHAN_CTRL, &chan_ctrl);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "CHAN_CTRL register: 0x%08lX", chan_ctrl);
        uint8_t channel = chan_ctrl & 0x0F;
        uint8_t prf = (chan_ctrl >> 4) & 0x03;
        ESP_LOGI(TAG, "  Channel: %d, PRF: %s", channel, (prf == 1) ? "16MHz" : "64MHz");
    }
    
    // Test 3: Check RF configuration
    uint32_t rf_conf;
    ret = read_reg32(REG_RF_CONF, &rf_conf);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "RF_CONF register: 0x%08lX", rf_conf);
    }
    
    return ESP_OK;
}

static esp_err_t test_comprehensive_initialization(void) {
    ESP_LOGI(TAG, "=== COMPREHENSIVE INITIALIZATION TEST ===");
    
    ESP_LOGI(TAG, "Step 1: Soft reset...");
    esp_err_t ret = write_reg32(REG_SYS_CTRL, CMD_SOFTRST);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Soft reset failed: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Configure PG_DELAY (required for RF startup)
    uint8_t pg_delay = 0x34;  // channel 5 recommended value
    ret = write_register(REG_TX_CAL, &pg_delay, 1);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to configure PG_DELAY");
    }

    ESP_LOGI(TAG, "Step 2: Configure TX power...");
    ret = write_reg32(REG_TX_POWER, 0x1F1F1F1F);  // Maximum power
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "TX power config failed: %s", esp_err_to_name(ret));
    }
    
    ESP_LOGI(TAG, "Step 3: Configure channel (5, 64MHz PRF)...");
    uint32_t chan_config = 0x00000945;  // Channel 5, PRF 64MHz, preamble code 9
    ret = write_reg32(REG_CHAN_CTRL, chan_config);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Channel config failed: %s", esp_err_to_name(ret));
    }
    
    ESP_LOGI(TAG, "Step 4: Configure antenna delays...");
    uint16_t ant_delay = 16436;
    uint8_t ant_delay_bytes[2] = {ant_delay & 0xFF, (ant_delay >> 8) & 0xFF};
    ret = write_register(REG_TX_ANTD, ant_delay_bytes, 2);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Antenna delay config failed: %s", esp_err_to_name(ret));
    }
    
    ESP_LOGI(TAG, "Step 5: Turn off transceiver...");
    ret = write_reg32(REG_SYS_CTRL, CMD_TRXOFF);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "TRXOFF failed: %s", esp_err_to_name(ret));
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ESP_LOGI(TAG, "Step 6: Clear all status...");
    ret = write_reg32(REG_SYS_STATUS, 0xFFFFFFFF);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Status clear failed: %s", esp_err_to_name(ret));
    }
    
    ESP_LOGI(TAG, "Comprehensive initialization completed");
    return ESP_OK;
}

static esp_err_t test_transmission_with_monitoring(void) {
    ESP_LOGI(TAG, "=== ENHANCED TRANSMISSION TEST WITH DEEP MONITORING ===");
    
    diag.tx_attempts++;
    
    // Pre-transmission state check
    uint32_t pre_status, pre_state;
    read_reg32(REG_SYS_STATUS, &pre_status);
    read_reg32(REG_SYS_STATE, &pre_state);
    ESP_LOGI(TAG, "Pre-TX: Status=0x%08lX, State=0x%08lX", pre_status, pre_state);
    
    // Write test frame
    uint8_t test_frame[8] = {0x61, 0x01, 0x20, 0x01, 0x10, 0x42, 0xAA, 0xBB};
    esp_err_t ret = write_register(REG_TX_BUFFER, test_frame, 8);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TX buffer write failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Set frame length
    uint32_t tx_fctrl = 8;  // 8-byte frame
    ret = write_reg32(REG_TX_FCTRL, tx_fctrl);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TX frame control failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Clear status before transmission
    write_reg32(REG_SYS_STATUS, 0xFFFFFFFF);
    
    // Start transmission
    ESP_LOGI(TAG, "🚀 STARTING TRANSMISSION...");
    ret = write_reg32(REG_SYS_CTRL, CMD_TXSTRT);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TX start failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Monitor with microsecond timing
    int64_t start_time = esp_timer_get_time();
    bool tx_success = false;
    uint32_t last_status = 0;
    
    for (int i = 0; i < 500; i++) {  // 500ms timeout
        uint32_t status, state;
        
        ret = read_reg32(REG_SYS_STATUS, &status);
        if (ret != ESP_OK) continue;
        
        ret = read_reg32(REG_SYS_STATE, &state);
        if (ret != ESP_OK) continue;
        
        // Log any status changes
        if (status != last_status) {
            int64_t elapsed = esp_timer_get_time() - start_time;
            ESP_LOGI(TAG, "  +%lld μs: Status=0x%08lX, State=0x%08lX", elapsed, status, state);
            last_status = status;
            diag.status_changes++;
        }
        
        // Check for transmission complete
        if (status & STATUS_TXFRS) {
            int64_t elapsed = esp_timer_get_time() - start_time;
            ESP_LOGI(TAG, "🎉 TRANSMISSION SUCCESS! Time: %lld μs", elapsed);
            tx_success = true;
            break;
        }
        
        // Check for transmission errors
        if (status & STATUS_TXBERR) {
            int64_t elapsed = esp_timer_get_time() - start_time;
            ESP_LOGE(TAG, "❌ TRANSMISSION ERROR at %lld μs: Status=0x%08lX", elapsed, status);
            break;
        }
        
        // Log every 50ms for first few iterations
        if (i < 10 || i % 50 == 0) {
            int64_t elapsed = esp_timer_get_time() - start_time;
            ESP_LOGI(TAG, "  +%lld μs: Monitoring... Status=0x%08lX", elapsed, status);
        }
        
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    if (!tx_success) {
        ESP_LOGE(TAG, "❌ TRANSMISSION TIMEOUT - No status changes detected");
        ESP_LOGE(TAG, "This suggests the radio is not responding to TX commands");
        ESP_LOGE(TAG, "Status changes during attempt: %lu", diag.status_changes);
    }
    
    return tx_success ? ESP_OK : ESP_ERR_TIMEOUT;
}

static void print_comprehensive_analysis(void) {
    ESP_LOGI(TAG, "\n" 
                  "============================================\n"
                  "    COMPREHENSIVE HARDWARE ANALYSIS\n"
                  "============================================");
    
    printf("=== HARDWARE STATUS ===\n");
    printf("Device ID: 0x%08lX %s\n", diag.device_id, 
           diag.device_verified ? "(Verified)" : "(Not Verified)");
    printf("Crystal Working: %s\n", diag.crystal_working ? "YES" : "NO");
    printf("PLL Locked: %s\n", diag.pll_locked ? "YES" : "NO");
    printf("Radio Ready: %s\n", diag.radio_ready ? "YES" : "NO");
    printf("Successful Inits: %lu\n", diag.successful_inits);
    printf("Last SYS_STATE: 0x%08lX\n", diag.last_sys_state);
    
    printf("\n=== COMMUNICATION STATS ===\n");
    printf("SPI Transactions: %lu\n", diag.spi_transactions);
    printf("SPI Errors: %lu\n", diag.spi_errors);
    printf("Register Reads: %lu\n", diag.register_reads);
    printf("TX Attempts: %lu\n", diag.tx_attempts);
    printf("Status Changes: %lu\n", diag.status_changes);
    
    printf("\n=== DIAGNOSTIC CONCLUSIONS ===\n");
    
    if (!diag.device_verified) {
        printf("🔴 CRITICAL: Device not detected\n");
        printf("   - Check SPI wiring (MISO, MOSI, CLK, CS)\n");
        printf("   - Verify 3.3V power supply\n");
        printf("   - Check CS pin is actually connected\n");
    } else if (!diag.crystal_working) {
        printf("🔴 CRITICAL: Crystal oscillator not working\n");
        printf("   - Check crystal connections on DWM3000\n");
        printf("   - Module may be defective\n");
        printf("   - Try another DWM3000 module\n");
    } else if (!diag.pll_locked) {
        printf("🔴 CRITICAL: PLL failed to lock\n");
        printf("   - Crystal may be unstable\n");
        printf("   - Power supply noise issue\n");
        printf("   - Module may be defective\n");
    } else if (diag.status_changes == 0) {
        printf("🔴 CRITICAL: Radio not responding to commands\n");
        printf("   - Power supply issue (check 3.3V during TX)\n");
        printf("   - Missing antenna (most common cause)\n");
        printf("   - Defective DWM3000 module\n");
    } else if (!diag.radio_ready) {
        printf("🟡 WARNING: Radio state unusual\n");
        printf("   - Initialization may be incomplete\n");
        printf("   - Check configuration registers\n");
    } else {
        printf("🟢 Hardware appears functional\n");
        printf("   - Issue may be software/protocol related\n");
    }
    
    printf("\n=== NEXT STEPS ===\n");
    if (!diag.device_verified) {
        printf("1. Double-check all SPI connections\n");
        printf("2. Verify power supply is stable 3.3V\n");
        printf("3. Test with oscilloscope on SPI lines\n");
    } else if (!diag.crystal_working) {
        printf("1. Try a different DWM3000 module\n");
        printf("2. Check module solder joints\n");
        printf("3. Add 100µF capacitor near power pins\n");
    } else if (diag.status_changes == 0) {
        printf("1. CHECK ANTENNA CONNECTION (most likely)\n");
        printf("2. Measure 3.3V supply with oscilloscope during TX\n");
        printf("3. Try different DWM3000 module\n");
    } else {
        printf("1. Review initialization sequence\n");
        printf("2. Check register configurations\n");
        printf("3. Verify antenna is properly connected\n");
    }
    
    printf("\n");
}

// ============================================================================
// MAIN DIAGNOSTIC TASK
// ============================================================================

static void deep_diagnostic_task(void *parameters) {
    ESP_LOGI(TAG, "Starting deep hardware diagnostic...");
    
    while (1) {
        ESP_LOGI(TAG, "\n" 
                      "========================================\n"
                      "    DEEP HARDWARE DIAGNOSTIC\n"
                      "========================================");
        
        // Use the enhanced initialization sequence
        ESP_LOGI(TAG, "Running enhanced initialization...");
        esp_err_t init_ret = enhanced_dwm3000_init();
        if (init_ret != ESP_OK) {
            ESP_LOGE(TAG, "Enhanced initialization failed!");
            ESP_LOGI(TAG, "Falling back to standard tests...");
        }
        
        // Deep diagnostic sequence
        printf("\n=== Running Diagnostic Tests ===\n");
        
        printf("1. Crystal/Clock Test: ");
        esp_err_t ret1 = test_crystal_and_clocks();
        printf("%s\n", (ret1 == ESP_OK) ? "PASS" : "FAIL");
        
        printf("2. System State Test: ");
        esp_err_t ret2 = test_system_state();
        printf("%s\n", (ret2 == ESP_OK) ? "PASS" : "FAIL");
        
        printf("3. Power/RF Test: ");
        esp_err_t ret3 = test_power_and_rf();
        printf("%s\n", (ret3 == ESP_OK) ? "PASS" : "FAIL");
        
        printf("4. Comprehensive Init: ");
        esp_err_t ret4 = test_comprehensive_initialization();
        printf("%s\n", (ret4 == ESP_OK) ? "PASS" : "FAIL");
        
        printf("5. Enhanced TX Test: ");
        esp_err_t ret5 = test_transmission_with_monitoring();
        printf("%s\n", (ret5 == ESP_OK) ? "PASS" : "FAIL");
        
        // Comprehensive analysis
        print_comprehensive_analysis();
        
        printf("Press 'r' + Enter to run again, or wait 45 seconds...\n\n");
        
        // Wait for input or timeout
        for (int i = 0; i < 450; i++) {  // 45 seconds
            int ch = fgetc(stdin);
            if (ch == 'r' || ch == 'R') {
                printf("Rerunning deep diagnostics...\n");
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

// ============================================================================
// MAIN APPLICATION
// ============================================================================

void app_main(void) {
    printf("\n\n");
    printf("=======================================================\n");
    printf("    DWM3000 DEEP HARDWARE DIAGNOSTIC TOOL\n");
    printf("    Version: %s\n", DIAG_VERSION);
    printf("    Purpose: Crystal fix and TX timeout analysis\n");
    printf("=======================================================\n");
    
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Initialize SPI
    ret = spi_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI initialization failed - cannot continue");
        return;
    }
    
    ESP_LOGI(TAG, "Deep diagnostic configuration:");
    ESP_LOGI(TAG, "  Enhanced SPI: 2MHz, optimized timing");
    ESP_LOGI(TAG, "  Crystal startup sequence included");
    ESP_LOGI(TAG, "  PLL lock verification");
    ESP_LOGI(TAG, "  Device presence check");
    ESP_LOGI(TAG, "  Extended register monitoring");
    ESP_LOGI(TAG, "  Microsecond-precision timing");
    
    // Create deep diagnostic task
    xTaskCreatePinnedToCore(deep_diagnostic_task, "deep_diagnostic", 
                           12288, NULL, 5, NULL, 1);
    
    ESP_LOGI(TAG, "Deep diagnostic tool started - Crystal Fix Edition");
    
    // Main loop does nothing - diagnostic task handles everything
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}