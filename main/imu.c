#include "imu.h"

#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "i2c.h"
#include "lsm6dsv320x_reg.h"
#include "platform.h"
#include "telemetry.h"
#include "vigilant_i2c_device.h"

static const char* TAG = "STM IMU";

#define BOOT_TIME 10  // ms
static stmdev_ctx_t dev_ctx;

static int32_t platform_write(void* device, uint8_t reg, const uint8_t* bufp,
                              uint16_t len);
static int32_t platform_read(void* device, uint8_t reg, uint8_t* bufp,
                             uint16_t len);
static void platform_delay(uint32_t ms);

bool imu_init(void) {
    static uint8_t whoamI;
    static VigilantI2CDevice device;
    static lsm6dsv320x_filt_settling_mask_t filt_settling_mask;

    device.address = 0x6A;
    device.whoami_reg = LSM6DSV320X_WHO_AM_I;
    device.expected_whoami = LSM6DSV320X_ID;

    if (i2c_add_device(&device) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register to I2C bus");
        return false;
    }

    /* Initialize mems driver interface */
    dev_ctx.write_reg = platform_write;
    dev_ctx.read_reg = platform_read;
    dev_ctx.mdelay = platform_delay;
    dev_ctx.handle = (void*)&device;

    /* Wait sensor boot time */
    platform_delay(BOOT_TIME);

    /* Check device ID */
    if (lsm6dsv320x_get_device_id(&dev_ctx, &whoamI) != 0) {
        ESP_LOGE(TAG, "Failed to get device ID");
        return false;
    }
    if (whoamI != LSM6DSV320X_ID) {
        ESP_LOGE(TAG, "Unexpected device ID: %d (instead of %d)", whoamI,
                 LSM6DSV320X_ID);
        return false;
    }

    /* Perform device power-on-reset */
    lsm6dsv320x_sw_por(&dev_ctx);

    /* Enable Block Data Update */
    lsm6dsv320x_set_block_data_update(&dev_ctx, PROPERTY_ENABLE);

    /* Set Output Data Rate.
     * Selected data rate have to be equal or greater with respect
     * with MLC data rate.
     */
    lsm6dsv320x_xl_setup(&dev_ctx, LSM6DSV320X_ODR_AT_60Hz,
                         LSM6DSV320X_XL_HIGH_PERFORMANCE_MD);
    lsm6dsv320x_set_hg_xl_data_rate(&dev_ctx, LSM6DSV320X_HG_XL_ODR_AT_960Hz,
                                    1);
    lsm6dsv320x_gy_setup(&dev_ctx, LSM6DSV320X_ODR_AT_120Hz,
                         LSM6DSV320X_GY_HIGH_PERFORMANCE_MD);

    /* Set full scale
     * INFO: Full scale affects unit conversion in imu_read()*/
    lsm6dsv320x_set_xl_full_scale(&dev_ctx, LSM6DSV320X_16g);
    lsm6dsv320x_set_hg_xl_full_scale(&dev_ctx, LSM6DSV320X_320g);
    lsm6dsv320x_set_gy_full_scale(&dev_ctx, LSM6DSV320X_4000dps);

    /* Configure filtering chain */
    filt_settling_mask.drdy = PROPERTY_ENABLE;
    filt_settling_mask.irq_xl = PROPERTY_ENABLE;
    filt_settling_mask.irq_g = PROPERTY_ENABLE;
    lsm6dsv320x_set_filt_settling_mask(&dev_ctx, filt_settling_mask);
    lsm6dsv320x_set_filt_gy_lp1(&dev_ctx, PROPERTY_ENABLE);
    lsm6dsv320x_set_filt_gy_lp1_bandwidth(&dev_ctx, LSM6DSV320X_GY_ULTRA_LIGHT);
    lsm6dsv320x_set_filt_xl_lp2(&dev_ctx, PROPERTY_ENABLE);
    lsm6dsv320x_set_filt_xl_lp2_bandwidth(&dev_ctx, LSM6DSV320X_XL_STRONG);

    ESP_LOGI(TAG, "Initialization successful");

    return true;
}

bool imu_read(float Xl[3], float hg_Xl[3], float Rte[3], float* Temp,
              bool Updated[4]) {
    lsm6dsv320x_data_ready_t status;
    static int16_t raw_vec[3];
    static int16_t raw_scal;
    static float xl[3];     // mg
    static float hg_xl[3];  // mg
    static float rte[3];    // mdps
    static float temp;      // degC
    static bool updated[4] = {
        false, false, false,
        false};  // Checks which sensors were updated this pass
    bool errors = false;

    /* Get sensor status */
    lsm6dsv320x_get_flag_data_ready(&dev_ctx, &status);

    if (status.drdy_xl == 1) {  // Only update if new sensor data available
        memset(raw_vec, 0x00, 3 * sizeof(int16_t));
        if (lsm6dsv320x_get_acceleration_raw(&dev_ctx, raw_vec) == 0) {
            /* Convert raw data
             * INFO: Conversion functions depend on sensor full-scale setting */
            xl[0] = lsm6dsv320x_from_fs16_to_mg(raw_vec[0]);
            xl[1] = lsm6dsv320x_from_fs16_to_mg(raw_vec[1]);
            xl[2] = lsm6dsv320x_from_fs16_to_mg(raw_vec[2]);
            updated[0] = true;
        } else {
            ESP_LOGE(TAG, "low_g accelerometer read error");
            errors = true;
        }
    }

    if (status.drdy_hgxl == 1) {  // Only update if new sensor data available
        memset(raw_vec, 0x00, 3 * sizeof(int16_t));
        if (lsm6dsv320x_get_hg_acceleration_raw(&dev_ctx, raw_vec) == 0) {
            /* Convert raw data
             * INFO: Conversion functions depend on sensor full-scale setting */
            hg_xl[0] = lsm6dsv320x_from_fs320_to_mg(raw_vec[0]);
            hg_xl[1] = lsm6dsv320x_from_fs320_to_mg(raw_vec[1]);
            hg_xl[2] = lsm6dsv320x_from_fs320_to_mg(raw_vec[2]);
            updated[1] = true;
        } else {
            ESP_LOGE(TAG, "high_g accelerometer read error");
            errors = true;
        }
    }

    if (status.drdy_gy == 1) {  // Only update if new sensor data available
        memset(raw_vec, 0x00, 3 * sizeof(int16_t));
        if (lsm6dsv320x_get_angular_rate_raw(&dev_ctx, raw_vec) == 0) {
            /* Convert raw data
             * INFO: Conversion functions depend on sensor full-scale setting */
            rte[0] = lsm6dsv320x_from_fs4000_to_mdps(raw_vec[0]);
            rte[1] = lsm6dsv320x_from_fs4000_to_mdps(raw_vec[1]);
            rte[2] = lsm6dsv320x_from_fs4000_to_mdps(raw_vec[2]);
            updated[2] = true;
        } else {
            ESP_LOGE(TAG, "gyrometer read error");
            errors = true;
        }
    }
    if (status.drdy_temp == 1) {  // Only update if new sensor data available
        memset(&raw_scal, 0x00, sizeof(int16_t));
        if (lsm6dsv320x_get_temperature_raw(&dev_ctx, &raw_scal) == 0) {
            /* Convert raw data */
            temp = lsm6dsv320x_from_lsb_to_celsius(raw_scal);
            updated[3] = true;
        } else {
            ESP_LOGE(TAG, "thermometer read error");
            errors = true;
        }
    }
    memcpy(Xl, xl, sizeof(xl));
    memcpy(hg_Xl, hg_xl, sizeof(hg_xl));
    memcpy(Rte, rte, sizeof(rte));
    *Temp = temp;
    memcpy(Updated, updated, sizeof(updated));
    return !errors;
}

static void imu_task(void* arg) {
    int count = 0;

    float Xl[3] = {0.f, 0.f, 0.f};
    float hg_Xl[3] = {0.f, 0.f, 0.f};
    float Rte[3] = {0.f, 0.f, 0.f};
    float Temp = 0.f;
    bool Updated[4] = {false, false, false, false};

    TickType_t last_wake_time = xTaskGetTickCount();
    sensor_channel_t* channel = arg;

    // Check if the channel and its config are valid
    if (channel == NULL || channel->config == NULL ||
        channel->config->name == NULL) {
        ESP_LOGE(TAG, "Invalid task argument");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "%d: sensor task running, channel: %s", count++,
             channel->config->name);
    while (1) {  // the main loop for gathering and submitting sensor data

        imu_read(Xl, hg_Xl, Rte, &Temp, Updated);

        // write to queue to simulate a measurement being sent
        sensor_measurement_t measurement = {
            .timestamp_us = (uint64_t)esp_timer_get_time(),
            .flags = MEASUREMENT_VALID,
        };
        memcpy(measurement.data.imu_stm.Xl, Xl, sizeof(Xl));
        memcpy(measurement.data.imu_stm.hg_Xl, hg_Xl, sizeof(hg_Xl));
        memcpy(measurement.data.imu_stm.Rte, Rte, sizeof(Rte));
        measurement.data.imu_stm.Temp = Temp;
        memcpy(measurement.data.imu_stm.Updated, Updated, sizeof(Updated));

        esp_err_t err = pipeline_submit_measurement(channel, &measurement, 0);

        if (err == ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "Measurement dropped, total: %lu",
                     (unsigned long)channel->dropped_measurements);
        } else if (err != ESP_OK) {
            ESP_LOGE(TAG, "Submission failed: %s", esp_err_to_name(err));
        }

        xTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(channel->config->nominal_period_us / 1000));
    }
}

esp_err_t imu_sensor_init(void) {
    if (!imu_init()) {
        ESP_LOGE(TAG, "Failed to initialize");
        return ESP_FAIL;
    }

    // create a config for the example sensor channel we want to create
    static const sensor_channel_config_t imu_stm_config = {
        .id = 3,  // channel id, must be unique for each channel
        .name = "STM IMU",
        .measurement_type = MEASUREMENT_IMU_STM,
        .nominal_period_us = 100000,
    };

    esp_err_t err = pipeline_create_channel(&imu_stm_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create sensor channel: %s",
                 esp_err_to_name(err));
        return err;
    }

    // now we can find the channel we just created and start a task for it
    sensor_channel_t* channel = NULL;

    err = sensor_registry_find(get_sensor_registry(), imu_stm_config.id,
                               &channel);

    if (err != ESP_OK || channel == NULL) {
        ESP_LOGE(TAG, "Failed to find channel: %s", esp_err_to_name(err));

        return err != ESP_OK ? err : ESP_ERR_NOT_FOUND;
    }

    // start FreeRTOS task
    BaseType_t result = xTaskCreate(imu_task, TAG, 4096, channel, 5, NULL);

    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create task");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

static int32_t platform_write(void* device, uint8_t reg, const uint8_t* bufp,
                              uint16_t len) {
    int32_t err;
    err = (int32_t)i2c_write_regs((VigilantI2CDevice*)device, reg, bufp,
                                  (size_t)len);
    return err;
}
static int32_t platform_read(void* device, uint8_t reg, uint8_t* bufp,
                             uint16_t len) {
    int32_t err;
    err = (int32_t)i2c_read_regs((VigilantI2CDevice*)device, reg, bufp,
                                 (size_t)len);
    return err;
}
static void platform_delay(uint32_t ms) { WE_Delay(ms); }
