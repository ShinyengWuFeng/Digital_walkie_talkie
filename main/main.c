#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_https_ota.h"
#include "opus.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "secrets.h"

static const char *TAG = "WALKIE_OPUS_OTA";

// --- Wi-Fi & OTA Configuration (Triggered only when BOOT GPIO 0 is pressed) ---
//#define WIFI_SSID        "Wifi_username"
//#define WIFI_PASS        "Password"
//#define OTA_FIRMWARE_URL "http://192.168.0.xx:8080/build/Digital_walkie_talkie.bin" //use ip in ipconfig in cmd

// --- Pin Definitions ---
#define PIN_OTA_BTN      GPIO_NUM_0   // Onboard BOOT button (Toggles Wi-Fi OTA mode)
#define PIN_STATUS_LED   GPIO_NUM_2   // Single Onboard Blue LED (TX=Solid ON, RX=3s Blink, Idle=OFF, OTA=500ms Blink)
#define PIN_PTT_BTN      GPIO_NUM_13  // External Push-to-Talk switch (Board Pin 28)
#define PIN_AMP_SD       GPIO_NUM_16  // MAX98357A Shutdown (HIGH=ON, LOW=MUTE)

// Shared I2S Bus (DMM-4026 Mic + MAX98357A Speaker)
#define PIN_I2S_BCLK     GPIO_NUM_22
#define PIN_I2S_WS       GPIO_NUM_21
#define PIN_I2S_MIC_IN   GPIO_NUM_34
#define PIN_I2S_SPK_OUT  GPIO_NUM_17

// DX-LR30 (SX1262) SPI & Control Pins
#define PIN_SX_SCK       GPIO_NUM_18
#define PIN_SX_MISO      GPIO_NUM_19
#define PIN_SX_MOSI      GPIO_NUM_23
#define PIN_SX_NSS       GPIO_NUM_27
#define PIN_SX_RST       GPIO_NUM_26
#define PIN_SX_BUSY      GPIO_NUM_25
#define PIN_SX_DIO1      GPIO_NUM_14
#define PIN_SX_RXEN      GPIO_NUM_32
#define PIN_SX_TXEN      GPIO_NUM_33

// --- Opus SILK & Radio Parameters ---
#define SAMPLE_RATE      16000        // 16 kHz wideband (uses Opus SILK mode)
#define FRAME_SAMPLES    640          // 40 ms frame at 16 kHz (640 * 2 bytes = 1280 B PCM)
#define OPUS_BITRATE     12000        // 12 kbps CBR -> 60 bytes per 40 ms frame
#define RADIO_PKT_SIZE   70           // 1 byte length + up to 69 bytes Opus payload

static spi_device_handle_t sx_spi;
static i2s_chan_handle_t tx_chan;
static i2s_chan_handle_t rx_chan;
static TaskHandle_t walkie_task_handle = NULL;
static volatile bool ota_mode_active = false;

// --- 3-Channel Frequency Table (902-928 MHz ISM Band) ---
// Ch 1: 906.5 MHz (0x38A80000) | Ch 2: 915.0 MHz (0x39300000) | Ch 3: 923.5 MHz (0x39B80000)
static const uint8_t CHANNEL_FREQS[3][4] = {
    { 0x38, 0xA8, 0x00, 0x00 }, // Channel 1: 906.500 MHz
    { 0x39, 0x30, 0x00, 0x00 }, // Channel 2: 915.000 MHz
    { 0x39, 0xB8, 0x00, 0x00 }  // Channel 3: 923.500 MHz
};
static const char *CHANNEL_NAMES[3] = { "906.5 MHz", "915.0 MHz", "923.5 MHz" };
static volatile int current_channel = 0;         // Starts on Channel 1 (906.5 MHz)
static volatile bool channel_change_req = false; // Flag handled safely by walkie_opus_task



// ============================================================================
// 1. SX1262 LoRa Driver (915 MHz ISM, SF6, 500 kHz BW, 70-Byte Fixed Payload)
// ============================================================================


static void sx1262_wait_busy(void) {
    int wait_us = 60000;
    while (gpio_get_level(PIN_SX_BUSY) == 1 && wait_us > 0) {
        esp_rom_delay_us(10);
        wait_us -= 10;
    }
}

static uint16_t sx1262_get_irq_status(void) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);
    uint8_t tx[4] = { 0x12, 0x00, 0x00, 0x00 };
    uint8_t rx[4] = { 0 };
    spi_transaction_t t = { .length = 32, .tx_buffer = tx, .rx_buffer = rx };
    spi_device_polling_transmit(sx_spi, &t);
    gpio_set_level(PIN_SX_NSS, 1);
    return ((uint16_t)rx[2] << 8) | rx[3];
}


static void sx1262_write_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);
    spi_transaction_t t_cmd = { .length = 8, .tx_buffer = &cmd };
    spi_device_polling_transmit(sx_spi, &t_cmd);
    if (len > 0 && data != NULL) {
        spi_transaction_t t_data = { .length = len * 8, .tx_buffer = data };
        spi_device_polling_transmit(sx_spi, &t_data);
    }
    gpio_set_level(PIN_SX_NSS, 1);
}

static void sx1262_write_reg(uint16_t addr, const uint8_t *data, size_t len) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);
    uint8_t hdr[3] = { 0x0D, (addr >> 8) & 0xFF, addr & 0xFF };
    spi_transaction_t t_hdr = { .length = 24, .tx_buffer = hdr };
    spi_device_polling_transmit(sx_spi, &t_hdr);
    spi_transaction_t t_data = { .length = len * 8, .tx_buffer = data };
    spi_device_polling_transmit(sx_spi, &t_data);
    gpio_set_level(PIN_SX_NSS, 1);
}

static void sx1262_write_buffer(uint8_t offset, const uint8_t *data, size_t len) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);
    uint8_t hdr[2] = { 0x0E, offset };
    spi_transaction_t t_hdr = { .length = 16, .tx_buffer = hdr };
    spi_device_polling_transmit(sx_spi, &t_hdr);
    spi_transaction_t t_data = { .length = len * 8, .tx_buffer = data };
    spi_device_polling_transmit(sx_spi, &t_data);
    gpio_set_level(PIN_SX_NSS, 1);
}

static void sx1262_get_rx_buffer_status(uint8_t *payload_len, uint8_t *rx_start_ptr) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);
    uint8_t tx[4] = { 0x13, 0x00, 0x00, 0x00 };
    uint8_t rx[4] = { 0 };
    spi_transaction_t t = { .length = 32, .tx_buffer = tx, .rx_buffer = rx };
    spi_device_polling_transmit(sx_spi, &t);
    gpio_set_level(PIN_SX_NSS, 1);

    *payload_len = rx[2];
    *rx_start_ptr = rx[3];
}
static void sx1262_read_buffer(uint8_t offset, uint8_t *data, size_t len) {
    sx1262_wait_busy();
    uint8_t tx_buf[3 + RADIO_PKT_SIZE] = { 0x1E, offset, 0x00 };
    uint8_t rx_buf[3 + RADIO_PKT_SIZE] = { 0 };

    gpio_set_level(PIN_SX_NSS, 0);
    spi_transaction_t t = {
        .length = (3 + len) * 8,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };
    spi_device_polling_transmit(sx_spi, &t);
    gpio_set_level(PIN_SX_NSS, 1);

    memcpy(data, &rx_buf[3], len);
}

static void sx1262_sleep(void) {
    gpio_set_level(PIN_SX_RXEN, 0);
    gpio_set_level(PIN_SX_TXEN, 0);
    uint8_t sleep_cfg = 0x04; // Warm start sleep
    sx1262_write_cmd(0x84, &sleep_cfg, 1);
}

static void sx1262_init_gfsk_915_50k(void) {
    gpio_set_level(PIN_SX_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_SX_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    sx1262_wait_busy();

    // 1. SetStandby (STDBY_RC = 0x00)
    uint8_t stdby = 0x00;
    sx1262_write_cmd(0x80, &stdby, 1);

    // 2. Clear startup errors (Module uses passive XTAL, so DIO3 TCXO control is disabled)
    uint8_t clr_err[2] = { 0x00, 0x00 };
    sx1262_write_cmd(0x07, clr_err, 2);
   //uint8_t tcxo_cfg[4] = { 0x02, 0x00, 0x01, 0x40 };
    //sx1262_write_cmd(0x97, tcxo_cfg, 4);
    vTaskDelay(pdMS_TO_TICKS(10));
    sx1262_write_cmd(0x07, clr_err, 2);

    // 3. Use DC-DC regulator (reg_mode = 0x01)
    uint8_t reg_mode = 0x01;
    sx1262_write_cmd(0x96, &reg_mode, 1);
    
    // 4. SetPacketType = LoRa (0x01)
    uint8_t pkt_type = 0x01;
    sx1262_write_cmd(0x8A, &pkt_type, 1);

    // 5. Image Calibration for 902-928 MHz band BEFORE SetRFFrequency
    uint8_t img_cal[2] = { 0xE1, 0xE9 };
    sx1262_write_cmd(0x98, img_cal, 2);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 6. Perform calibration (cal = 0x7F)
    uint8_t cal = 0x7F;
    sx1262_write_cmd(0x89, &cal, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 7. Clear calibration flags & SetRFFrequency to active channel
    sx1262_write_cmd(0x07, clr_err, 2);
    sx1262_write_cmd(0x86, CHANNEL_FREQS[current_channel], 4);

    // 8. LoRa Modulation: SF6 (0x06), BW 500 kHz (0x06), CR 4/5 (0x01), LowDataRateOpt OFF (0x00)
    // ~21 ms airtime for 70-byte packet -> ~19 ms margin inside 40 ms frame window
    uint8_t mod_params[4] = { 0x06, 0x06, 0x01, 0x00 };
    sx1262_write_cmd(0x8B, mod_params, 4);

    // Optimize TxModulation register (0x0889) for 500 kHz LoRa bandwidth
    uint8_t tx_mod = 0x00;
    sx1262_write_reg(0x0889, &tx_mod, 1);

    // 9. LoRa Packet Params: 8-symbol preamble (0x0008), Explicit header (0x00), Payload=RADIO_PKT_SIZE, CRC ON (0x01), Standard IQ (0x00)
    uint8_t pkt_params[6] = { 0x00, 0x08, 0x00, RADIO_PKT_SIZE, 0x01, 0x00 };
    sx1262_write_cmd(0x8C, pkt_params, 6);

    // 10. Set LoRa Sync Word (Private network = 0x1424)
    uint8_t sync_word[2] = { 0x14, 0x24 };
    sx1262_write_reg(0x0740, sync_word, 2);
    
    // 11. Configure PA and TX power (+22 dBm)
    uint8_t pa_cfg[4] = { 0x04, 0x07, 0x00, 0x01 };
    sx1262_write_cmd(0x95, pa_cfg, 4);

    // Raise Over-Current Protection to 140 mA (0x38) right after SetPaConfig so +22 dBm isn't throttled
    uint8_t ocp_val = 0x38;
    sx1262_write_reg(0x08E7, &ocp_val, 1);

    uint8_t tx_params[2] = { 0x16, 0x04 }; // +22 dBm, 200 us ramp time
    sx1262_write_cmd(0x8E, tx_params, 2);

    // 12. Map TxDone & RxDone to DIO1
    uint8_t irq_params[8] = { 0x00, 0x03, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00 };
    sx1262_write_cmd(0x08, irq_params, 8);

    // 13. SetBufferBaseAddress (TX = 0x00, RX = 0x80)
    uint8_t base_addr[2] = { 0x00, 0x80 };
    sx1262_write_cmd(0x8F, base_addr, 2);

    // 14. Enable DIO2 as RF switch control (required on many DX-LR30 modules alongside RXEN/TXEN)
    //uint8_t dio2_rf = 0x01;
    //sx1262_write_cmd(0x9D, &dio2_rf, 1);

     // 15. Enable SX1262 Boosted RX Gain
    uint8_t rx_gain = 0x96;
    sx1262_write_reg(0x08AC, &rx_gain, 1);

}

static void sx1262_check_diagnostics(void) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);

    // Command 0x17 = GetDeviceErrors (returns Status + 2 error bytes)
    uint8_t tx[4] = { 0x17, 0x00, 0x00, 0x00 };
    uint8_t rx[4] = { 0 };
    spi_transaction_t t = {
        .length = 32,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(sx_spi, &t);
    gpio_set_level(PIN_SX_NSS, 1);

    uint8_t status = rx[1];
    uint16_t errors = ((uint16_t)rx[2] << 8) | rx[3];
    ESP_LOGI(TAG, "SX1262 Status: 0x%02X | DeviceErrors: 0x%04X", status, errors);

    if (status == 0x00 || status == 0xFF) {
        ESP_LOGE(TAG, "SPI communication failed! Check MISO/MOSI/SCK/NSS/3.3V.");
    }
    if (errors & (1 << 5)) {
        ESP_LOGE(TAG, "XOSC_START_ERR: Crystal/TCXO failed to start! Remove SetDIO3AsTCXOCtrl.");
    }
    if (errors & (1 << 6)) {
        ESP_LOGE(TAG, "PLL_LOCK_ERR: Frequency synthesizer failed to lock!");
    }
}

static void sx1262_set_rx_mode(void) {
    gpio_set_level(PIN_SX_TXEN, 0);
    gpio_set_level(PIN_SX_RXEN, 1);
    uint8_t clr_irq[2] = { 0xFF, 0xFF };
    sx1262_write_cmd(0x02, clr_irq, 2);
    uint8_t rx_timeout[3] = { 0xFF, 0xFF, 0xFF };
    sx1262_write_cmd(0x82, rx_timeout, 3);
}

static void sx1262_transmit_packet(const uint8_t *buf, size_t len) {
    gpio_set_level(PIN_SX_RXEN, 0);
    gpio_set_level(PIN_SX_TXEN, 1);
    uint8_t clr_irq[2] = { 0xFF, 0xFF };
    sx1262_write_cmd(0x02, clr_irq, 2);
    sx1262_write_buffer(0x00, buf, len);

    uint8_t tx_timeout[3] = { 0x00, 0x00, 0x00 };
    sx1262_write_cmd(0x83, tx_timeout, 3);

    // Poll DIO1 every 200 us instead of vTaskDelay(1) (which wastes 10 ms per tick)
    int wait_us = 60000;
    while (gpio_get_level(PIN_SX_DIO1) == 0 && wait_us > 0) {
        esp_rom_delay_us(200);
        wait_us -= 200;
    }

    if (wait_us <= 0) {
        ESP_LOGE(TAG, "SX1262 failed to transmit: DIO1 (GPIO 14) did not trigger!");

        // Flash the onboard blue LED twice to indicate TX failure
        for (int i = 0; i < 2; i++) {
            gpio_set_level(PIN_STATUS_LED, 0);
            vTaskDelay(pdMS_TO_TICKS(100));
            gpio_set_level(PIN_STATUS_LED, 1);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        gpio_set_level(PIN_STATUS_LED, 0);
    }
}

// Paste sx1262_get_rssi right here, between sx1262_transmit_packet and Section 2:
static int8_t sx1262_get_rssi(void) {
    sx1262_wait_busy();
    gpio_set_level(PIN_SX_NSS, 0);
    uint8_t tx[5] = { 0x14, 0x00, 0x00, 0x00, 0x00 };
    uint8_t rx[5] = { 0 };
    spi_transaction_t t = { .length = 40, .tx_buffer = tx, .rx_buffer = rx };
    spi_device_polling_transmit(sx_spi, &t);
    gpio_set_level(PIN_SX_NSS, 1);
    return -(int8_t)(rx[3] / 2); // Returns RSSI in dBm (e.g., -45 dBm)
}

// ============================================================================
// 2. Full-Duplex I2S Setup (16 kHz for Opus SILK)
// ============================================================================

static void i2s_audio_init(void) {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = FRAME_SAMPLES; // 640 samples (40 ms) per DMA buffer
    chan_cfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_chan, &rx_chan));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_I2S_BCLK,
            .ws   = PIN_I2S_WS,
            .dout = PIN_I2S_SPK_OUT,
            .din  = PIN_I2S_MIC_IN,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
}


// ============================================================================
// 3. Opus SILK Walkie-Talkie Task (Pinned to Core 1 with 32 KB Stack)
// ============================================================================

// Generates a clean 1000 Hz Roger Beep into a 640-sample (40 ms) 16 kHz PCM buffer
static void generate_roger_beep(opus_int16 *buf, int samples, int16_t amplitude) {
    // At 16,000 Hz, a 1000 Hz wave has a period of 16 samples
    static const int16_t sine16[16] = {
        0, 6270, 11585, 15137, 16384, 15137, 11585, 6270,
        0, -6270, -11585, -15137, -16384, -15137, -11585, -6270
    };
    for (int i = 0; i < samples; i++) {
        buf[i] = (opus_int16)(((int32_t)sine16[i & 0x0F] * amplitude) >> 14);
    }
}

static void walkie_opus_task(void *arg) {
    int opus_err = 0;
    int32_t agc_gain = 1024; // Dynamic gain in Q8 fixed-point (1024 = 4.0x max, 256 = 1.0x min)

    OpusEncoder *enc = opus_encoder_create(SAMPLE_RATE, 1, OPUS_APPLICATION_VOIP, &opus_err);
    if (opus_err != OPUS_OK || enc == NULL) {
        ESP_LOGE(TAG, "Opus encoder init failed: %d", opus_err);
        vTaskDelete(NULL);
    }
    opus_encoder_ctl(enc, OPUS_SET_BITRATE(OPUS_BITRATE));
    opus_encoder_ctl(enc, OPUS_SET_VBR(0));
    opus_encoder_ctl(enc, OPUS_SET_COMPLEXITY(2));
    opus_encoder_ctl(enc, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
    opus_encoder_ctl(enc, OPUS_SET_PACKET_LOSS_PERC(10)); // Helps Opus handle minor RF drops smoothly
    opus_encoder_ctl(enc, OPUS_SET_INBAND_FEC(1)); // <-- Enable In-Band Forward Error Correction (FEC) for robustness against packet loss
    OpusDecoder *dec = opus_decoder_create(SAMPLE_RATE, 1, &opus_err);
    if (opus_err != OPUS_OK || dec == NULL) {
        ESP_LOGE(TAG, "Opus decoder init failed: %d", opus_err);
        vTaskDelete(NULL);
    }

    int32_t *i2s_buf = heap_caps_malloc(FRAME_SAMPLES * 2 * sizeof(int32_t), MALLOC_CAP_DMA);
    opus_int16 *pcm_buf = malloc(FRAME_SAMPLES * sizeof(opus_int16));
    uint8_t opus_pkt[RADIO_PKT_SIZE];
    size_t bytes_io = 0;
    bool was_transmitting = false;

    // Filter & Noise Gate State
    int32_t dc_prev_in = 0;
    int32_t dc_prev_out = 0;
    int32_t lp_prev = 0;
    int gate_hold_frames = 0;
    const int32_t NOISE_GATE_THRESHOLD = 1200; // Raise if background noise still passes; lower if quiet words cut off
    
    // Active RX & Jitter Buffer State
    bool is_receiving = false;
    int rx_led_state = 0;
    TickType_t last_rx_tick = 0;
    TickType_t last_rx_blink_tick = 0;
    const TickType_t rx_hold_ticks = pdMS_TO_TICKS(280);
    const TickType_t rx_blink_period = pdMS_TO_TICKS(3000);

    sx1262_init_gfsk_915_50k();
    sx1262_check_diagnostics();
    sx1262_set_rx_mode();
    gpio_set_level(PIN_AMP_SD, 1);
    gpio_set_level(PIN_STATUS_LED, 0);
    ESP_LOGI(TAG, "Opus SILK Walkie-Talkie Active (915 MHz, 50 kbps). Hold GPIO13 to talk.");

    while (1) {
        if (ota_mode_active) {
            gpio_set_level(PIN_AMP_SD, 0);
            sx1262_sleep();
            was_transmitting = false;
            is_receiving = false;
            while (ota_mode_active) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            sx1262_init_gfsk_915_50k();
            sx1262_set_rx_mode();
            gpio_set_level(PIN_AMP_SD, 1);
            gpio_set_level(PIN_STATUS_LED, 0);
        }

        if (channel_change_req) {
            int target_ch = current_channel; // Snapshot channel safely
            channel_change_req = false;
            was_transmitting = false;
            is_receiving = false;

            // Put SX1262 in Standby, tune new channel frequency, re-apply Boosted RX Gain, and return to RX
            uint8_t stdby = 0x00;
            sx1262_write_cmd(0x80, &stdby, 1);
            sx1262_write_cmd(0x86, CHANNEL_FREQS[target_ch], 4);
            uint8_t rx_gain = 0x96;
            sx1262_write_reg(0x08AC, &rx_gain, 1);
            sx1262_set_rx_mode();

            // Blink onboard LED 1, 2, or 3 times to confirm active channel
            gpio_set_level(PIN_STATUS_LED, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
            for (int b = 0; b <= target_ch; b++) {
                gpio_set_level(PIN_STATUS_LED, 1);
                vTaskDelay(pdMS_TO_TICKS(150));
                gpio_set_level(PIN_STATUS_LED, 0);
                vTaskDelay(pdMS_TO_TICKS(150));
            }
            ESP_LOGI(TAG, "Switched to Channel %d (%s)", target_ch + 1, CHANNEL_NAMES[target_ch]);
        }

        bool ptt_pressed = (gpio_get_level(PIN_PTT_BTN) == 0);

        if (ptt_pressed) {
            if (!was_transmitting) {
                was_transmitting = true;
                agc_gain = 512; // Start at 2.0x instead of 4.0x so startup noise isn't blasted
                dc_prev_in = 0;
                dc_prev_out = 0;
                lp_prev = 0;
                gate_hold_frames = 8; // keep gate open for 320ms
                gpio_set_level(PIN_AMP_SD, 0);
                gpio_set_level(PIN_STATUS_LED, 1);

                // Flush stale DMA buffers from the microphone before reading live voice
                for (int f = 0; f < 6; f++) {
                    i2s_channel_read(rx_chan, i2s_buf, FRAME_SAMPLES * 2 * sizeof(int32_t), &bytes_io, 0);
                }

                // Zero pcm_buf so 3 warm-up packets (120 ms) transmit pure silence to prime receiver jitter buffer
                memset(pcm_buf, 0, FRAME_SAMPLES * sizeof(opus_int16));
                for (int w = 0; w < 3; w++) {
                    memset(opus_pkt, 0, RADIO_PKT_SIZE);
                    int enc_len = opus_encode(enc, pcm_buf, FRAME_SAMPLES, &opus_pkt[1], RADIO_PKT_SIZE - 1);
                    if (enc_len > 0) {
                        opus_pkt[0] = (uint8_t)enc_len;
                        sx1262_transmit_packet(opus_pkt, RADIO_PKT_SIZE);
                    }
                }
            }

            if (i2s_channel_read(rx_chan, i2s_buf, FRAME_SAMPLES * 2 * sizeof(int32_t), &bytes_io, pdMS_TO_TICKS(50)) == ESP_OK) {
                int64_t sum_abs = 0;
                int32_t peak_level = 0;

                for (int i = 0; i < FRAME_SAMPLES; i++) {
                    // Right-shift by 14 for +12 dB digital preamp boost on the DMM-4026 MEMS mic
                    int32_t raw = (i2s_buf[i * 2] >> 14);

                    // 1. High-pass filter (~150 Hz)
                    int32_t hp = raw - dc_prev_in + ((dc_prev_out * 242) >> 8);
                    dc_prev_in = raw;
                    dc_prev_out = hp;

                    // 2. Low-pass filter (~4 kHz)
                    int32_t lp = (hp + lp_prev) >> 1;
                    lp_prev = hp;

                    // 3. Apply dynamic AGC gain (Q8 fixed-point: 256 = 1.0x, 1024 = 4.0x)
                    int32_t s = (lp * agc_gain) >> 8;

                    // 4. Instant sample-level AGC ducking for loud shouts
                    int32_t abs_tmp = (s < 0) ? -s : s;
                    if (abs_tmp > 22000 && agc_gain > 128) {
                        agc_gain -= 8;
                        s = (lp * agc_gain) >> 8;
                    }

                    // 5. Soft-knee limiter capped at 29,000 (maximizes loudness without harsh clipping)
                    if (s > 22000) {
                        s = 22000 + ((s - 22000) >> 3);
                        if (s > 29000) s = 29000;
                    } else if (s < -22000) {
                        s = -22000 + ((s + 22000) >> 3);
                        if (s < -29000) s = -29000;
                    }
                    pcm_buf[i] = (opus_int16)s;

                    int32_t abs_s = (s < 0) ? -s : s;
                    sum_abs += abs_s;
                    if (abs_s > peak_level) peak_level = abs_s;
                }

                // 6. Recover AGC gain up to 4.0x (1024) during normal/quiet speech
                if (peak_level < 16000 && agc_gain < 1024) {
                    agc_gain += 24;
                    if (agc_gain > 1024) agc_gain = 1024;
                }

                // 6b. Noise Gate with 240 ms (6-frame) hold so trailing syllables don't cut off
                if (peak_level >= NOISE_GATE_THRESHOLD) {
                    gate_hold_frames = 6; // Reset hold timer whenever voice is detected
                } else if (gate_hold_frames > 0) {
                    gate_hold_frames--;   // Keep gate open briefly during natural pauses between words
                } else {
                    memset(pcm_buf, 0, FRAME_SAMPLES * sizeof(opus_int16)); // Mute background hiss
                }
                // 7. Encode & transmit over SX1262
                memset(opus_pkt, 0, RADIO_PKT_SIZE);
                int encoded_bytes = opus_encode(enc, pcm_buf, FRAME_SAMPLES, &opus_pkt[1], RADIO_PKT_SIZE - 1);
                if (encoded_bytes > 0) {
                    opus_pkt[0] = (uint8_t)encoded_bytes;
                    sx1262_transmit_packet(opus_pkt, RADIO_PKT_SIZE);
                }else {
                    ESP_LOGW(TAG,"Opus encode skipped/err: %d", encoded_bytes);
                }
            }

        } else {
            if (was_transmitting) {
                // 1. Send 3 frames (120 ms) of 1000 Hz Roger Beep over RF to the receiver
                generate_roger_beep(pcm_buf, FRAME_SAMPLES, 9000);
                for (int b = 0; b < 3; b++) {
                    memset(opus_pkt, 0, RADIO_PKT_SIZE);
                    int enc_len = opus_encode(enc, pcm_buf, FRAME_SAMPLES, &opus_pkt[1], RADIO_PKT_SIZE - 1);
                    if (enc_len > 0) {
                        opus_pkt[0] = (uint8_t)enc_len;
                        sx1262_transmit_packet(opus_pkt, RADIO_PKT_SIZE);
                    }
                }

                // 2. Send 1 trailing silent frame (40 ms) over RF for a clean cutoff
                memset(pcm_buf, 0, FRAME_SAMPLES * sizeof(opus_int16));
                memset(opus_pkt, 0, RADIO_PKT_SIZE);
                int sil_len = opus_encode(enc, pcm_buf, FRAME_SAMPLES, &opus_pkt[1], RADIO_PKT_SIZE - 1);
                if (sil_len > 0) {
                    opus_pkt[0] = (uint8_t)sil_len;
                    sx1262_transmit_packet(opus_pkt, RADIO_PKT_SIZE);
                }

                // 3. Switch SX1262 back to RX mode and unmute local speaker amp
                sx1262_set_rx_mode();
                gpio_set_level(PIN_AMP_SD, 1);
                gpio_set_level(PIN_STATUS_LED, 0);

                // 4. Play a crisp 40 ms local 2000 Hz confirmation chirp on your own speaker
                generate_roger_beep(pcm_buf, FRAME_SAMPLES, 6000);
                for (int i = 0; i < FRAME_SAMPLES; i++) {
                    // Use every 2nd sample index (i * 2) to double pitch from 1000 Hz to 2000 Hz
                    int32_t sample32 = ((int32_t)pcm_buf[(i * 2) % FRAME_SAMPLES]) << 16;
                    i2s_buf[i * 2]     = sample32;
                    i2s_buf[i * 2 + 1] = sample32;
                }
                i2s_channel_write(tx_chan, i2s_buf, FRAME_SAMPLES * 2 * sizeof(int32_t), &bytes_io, pdMS_TO_TICKS(50));

                // Flush 1 silent frame locally so the I2S DMA buffer settles cleanly
                memset(i2s_buf, 0, FRAME_SAMPLES * 2 * sizeof(int32_t));
                i2s_channel_write(tx_chan, i2s_buf, FRAME_SAMPLES * 2 * sizeof(int32_t), &bytes_io, pdMS_TO_TICKS(50));

                opus_decoder_ctl(dec, OPUS_RESET_STATE);
                was_transmitting = false;
                is_receiving = false;
                ESP_LOGI(TAG, "PTT OFF -> Roger Beep sent & local pop played.");
            }
            if (gpio_get_level(PIN_SX_DIO1) == 1) {
                uint16_t irq = sx1262_get_irq_status();
                uint8_t clr_irq[2] = { 0xFF, 0xFF };
                sx1262_write_cmd(0x02, clr_irq, 2);

                // Check RxDone (0x0002) and NO CrcErr (0x0040)
                if ((irq & 0x0002) && !(irq & 0x0040)) {
                    uint8_t rx_len = 0;
                    uint8_t rx_ptr = 0x80;
                    sx1262_get_rx_buffer_status(&rx_len, &rx_ptr);
                    sx1262_read_buffer(rx_ptr, opus_pkt, RADIO_PKT_SIZE);

                    uint8_t pkt_len = opus_pkt[0];
                    if (pkt_len > 0 && pkt_len <= (RADIO_PKT_SIZE - 1)) {
                        TickType_t now = xTaskGetTickCount();

                        int decoded_samples = opus_decode(dec, &opus_pkt[1], pkt_len, pcm_buf, FRAME_SAMPLES, 0);
                        if (decoded_samples > 0) {
                            last_rx_tick = now;

                            if (!is_receiving) {
                                is_receiving = true;
                                rx_led_state = 1;
                                gpio_set_level(PIN_STATUS_LED, rx_led_state);
                                last_rx_blink_tick = now;

                                // Pre-fill 3 silent frames (120 ms) to prevent I2S DMA underruns
                                memset(i2s_buf, 0, FRAME_SAMPLES * 2 * sizeof(int32_t));
                                for (int p = 0; p < 3; p++) {
                                i2s_channel_write(tx_chan, i2s_buf, FRAME_SAMPLES * 2 * sizeof(int32_t), &bytes_io, pdMS_TO_TICKS(50));
                                }
                            } else if ((now - last_rx_blink_tick) >= rx_blink_period) {
                                rx_led_state = !rx_led_state;
                                gpio_set_level(PIN_STATUS_LED, rx_led_state);
                                last_rx_blink_tick = now;
                            }

                            for (int i = 0; i < decoded_samples; i++) {
                                int32_t boosted = ((int32_t)pcm_buf[i] * 3) >> 1; // 1.5x speaker boost
                                if (boosted > 32767) boosted = 32767;
                                if (boosted < -32768) boosted = -32768;

                                int32_t sample32 = boosted << 16;
                                i2s_buf[i * 2]     = sample32;
                                i2s_buf[i * 2 + 1] = sample32;
                            }
                            i2s_channel_write(tx_chan, i2s_buf, decoded_samples * 2 * sizeof(int32_t), &bytes_io, pdMS_TO_TICKS(50));
                        }
                    }
                }
            } else {
                TickType_t now = xTaskGetTickCount();
                if (is_receiving && (now - last_rx_tick) > rx_hold_ticks) {
                    is_receiving = false;
                    rx_led_state = 0;
                    gpio_set_level(PIN_STATUS_LED, 0);
                    opus_decoder_ctl(dec, OPUS_RESET_STATE);
                }

                if (is_receiving) {
                    esp_rom_delay_us(500);
                } else {
                    vTaskDelay(1);
                }
            }
        }
    }
}

// ============================================================================
// 4. Wi-Fi & HTTPS/HTTP OTA Update Logic (Triggered by BOOT GPIO 0)
// ============================================================================
static void ota_download_task(void *pvParameter) {
    esp_http_client_config_t http_cfg = {
        .url = OTA_FIRMWARE_URL,
        .timeout_ms = 10000,
        .buffer_size = 4096,
    };
    esp_https_ota_config_t ota_cfg = {
        .http_config = &http_cfg,
    };

    if (esp_https_ota(&ota_cfg) == ESP_OK) {
        ESP_LOGI(TAG, "OTA Firmware Update Complete! Blinking LED 3 times & rebooting...");
        ota_mode_active = false;
        gpio_set_level(PIN_STATUS_LED, 0);
        vTaskDelay(pdMS_TO_TICKS(200));

        for (int i = 0; i < 3; i++) {
            gpio_set_level(PIN_STATUS_LED, 1);
            vTaskDelay(pdMS_TO_TICKS(150));
            gpio_set_level(PIN_STATUS_LED, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
        }
        esp_restart();
    } else {
        ESP_LOGW(TAG, "No update pulled (check URL/server). Press BOOT again to return to Walkie-Talkie.");
    }

    vTaskDelete(NULL);
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (ota_mode_active) {
            esp_wifi_connect();
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Wi-Fi Connected (IP: " IPSTR "). Checking for OTA update...", IP2STR(&event->ip_info.ip));
        xTaskCreate(ota_download_task, "ota_download_task", 8192, NULL, 5, NULL);
    }
}

static void wifi_init_sta(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
}

// ============================================================================
// 5. Main Entry Point
// ============================================================================

void app_main(void) {
    // 1. NVS for Wi-Fi
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. Configure GPIOs
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_STATUS_LED) | (1ULL << PIN_AMP_SD) |
                        (1ULL << PIN_SX_NSS) | (1ULL << PIN_SX_RST) |
                        (1ULL << PIN_SX_RXEN) | (1ULL << PIN_SX_TXEN),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out_conf);
    gpio_set_level(PIN_SX_NSS, 1);
    gpio_set_level(PIN_STATUS_LED, 0);

    gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << PIN_SX_BUSY) | (1ULL << PIN_SX_DIO1),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&in_conf);

    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << PIN_PTT_BTN) | (1ULL << PIN_OTA_BTN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn_conf);

    // 3. Initialize SPI & I2S
    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_SX_MISO,
        .mosi_io_num = PIN_SX_MOSI,
        .sclk_io_num = PIN_SX_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 8 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &sx_spi));

    i2s_audio_init();
    wifi_init_sta(); // Initialized, but radio remains OFF until GPIO 0 is pressed

    // 4. Start Opus Walkie-Talkie Task on Core 1 (32 KB stack required for Opus)
    xTaskCreatePinnedToCore(walkie_opus_task, "walkie_opus", 32768, NULL, 5, &walkie_task_handle, 1);

    // 5. Monitor BOOT Button (GPIO 0) on Core 0:
    //    - Double-Click (< 400 ms): Cycle RF Channel (Ch 1 -> Ch 2 -> Ch 3)
    //    - Single-Click: Toggle Wi-Fi OTA Mode
    int last_ota_btn = 1;
    int pending_clicks = 0;
    int click_timer_ticks = 0;
    int blink_counter = 0;

    while (1) {
        int cur_btn = gpio_get_level(PIN_OTA_BTN);
        if (last_ota_btn == 1 && cur_btn == 0) {
            vTaskDelay(pdMS_TO_TICKS(30)); // Debounce press
            if (gpio_get_level(PIN_OTA_BTN) == 0) {
                pending_clicks++;
                click_timer_ticks = 0;

                // Wait for button release so a held press doesn't double-count
                while (gpio_get_level(PIN_OTA_BTN) == 0) {
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
            }
        }
        last_ota_btn = gpio_get_level(PIN_OTA_BTN);

        if (pending_clicks > 0) {
            click_timer_ticks++;

            if (pending_clicks >= 2) {
                // DOUBLE-CLICK DETECTED -> Cycle Channel (only when not in OTA mode)
                pending_clicks = 0;
                click_timer_ticks = 0;
                if (!ota_mode_active && !channel_change_req) {
                    current_channel = (current_channel + 1) % 3;
                    channel_change_req = true;
                }
            } else if (click_timer_ticks >= 16) { // 16 * 25 ms = 400 ms window expired -> SINGLE-CLICK
                pending_clicks = 0;
                click_timer_ticks = 0;
                ota_mode_active = !ota_mode_active;

                if (ota_mode_active) {
                    ESP_LOGI(TAG, "BOOT Single-Click -> Walkie-Talkie Paused. Starting Wi-Fi OTA...");
                    ESP_ERROR_CHECK(esp_wifi_start());
                } else {
                    ESP_LOGI(TAG, "BOOT Single-Click -> Stopping Wi-Fi. Resuming Walkie-Talkie...");
                    gpio_set_level(PIN_STATUS_LED, 0);
                    ESP_ERROR_CHECK(esp_wifi_disconnect());
                    ESP_ERROR_CHECK(esp_wifi_stop());
                }
            }
        }

        // Blink onboard LED slowly (every 500 ms) while in Wi-Fi OTA Mode
        if (ota_mode_active) {
            blink_counter++;
            if (blink_counter >= 20) {
                gpio_set_level(PIN_STATUS_LED, !gpio_get_level(PIN_STATUS_LED));
                blink_counter = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}
