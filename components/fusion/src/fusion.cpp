#include "fusion.h"

#include <stdint.h>

#include <format>
#include <string>

#include "SIMPLE_EKF.h"
#include "esp_log.h"
#include "telemetry.h"

static const float EKF_freq = 10.0f;  // Hz
static const float g0 = 9.80665;      // m/s^2
static const char* TAG = "fusion";

constexpr float mg2SI(float mg) { return (mg / 1000.0f - 1) * 9.80665f; }

constexpr void ekf_logPerf(float meas, float kal, float cov, float tstmp) {
    ESP_LOGI(TAG, "[EKF] Performance (@ %f s): meas = %f, kal = %f, cov = %f,",
             tstmp, meas, kal, cov);
}

constexpr void ekf_logState(SimpleEKF& ekf, float tstmp) {
    std::string mess = std::format("[EKF] State (@ {} s): ", tstmp);
    for (int i = 0; i < ekf.NUMX; i++) {
        mess += std::format("state {} = {}, ", i, ekf.X(i, 0));
    }
    ESP_LOGI(TAG, "%s", mess.c_str());
}

void ekf_predict(SimpleEKF& ekf, float dt) {
    // Prediction step
    ekf.Process(nullptr, dt);
}
void ekf_correct(SimpleEKF& ekf, float dd_z, float dt) {
    // Observation matrix
    dspm::Mat H(1, 4);
    H *= 0;
    H(0, 2) = 1.0f;

    // Measurement noise vector covariance
    float R = ekf.config_.S_z / dt;

    float predicted = ekf.X(2, 0);
    float measured = dd_z;

    // Correction step
    ekf.Update(H, &measured, &predicted, &R);
}

void fusionProcess(void* pvParameters) {
    // FIXME: Adapt this bloc to the baro channel
    sensor_channel_t* imu_channel = (sensor_channel_t*)pvParameters;
    if (imu_channel == NULL || imu_channel->config == NULL ||
        imu_channel->queue == NULL) {
        ESP_LOGE(TAG, "IMU consumer task received an invalid channel");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "[IMU Consumer] IMU channel found with ID: %d",
             imu_channel->config->id);

    SimpleEKF simple_ekf;
    simple_ekf.Init();
    ESP_LOGI(TAG, "[EKF] EKF initiated.");

    uint64_t last_timestamp = 0;

    while (1) {
        sensor_measurement_t measurement;
        QueueHandle_t queue = imu_channel->queue;

        if (xQueueReceive(queue, &measurement, portMAX_DELAY) == pdPASS) {
            // log the measurement data for debugging
            float dt = 1.0f / EKF_freq;
            if (last_timestamp != 0) {
                dt = (measurement.timestamp_us - last_timestamp) / 1e6f;
            }
            // prevent dt from being too small or big
            if (dt <= 0.0f || dt > 1.0f) {
                dt = 1.0f / EKF_freq;
            }
            last_timestamp = measurement.timestamp_us;
            ESP_LOGI(TAG,
                     "[IMU Consumer] Received measurement: Accel: [%.2f, %.2f, "
                     "%.2f], Gyro: [%.2f, %.2f, %.2f], Temp: %.2f, Time: %f.",
                     measurement.data.imu_low_g.xAcc,
                     measurement.data.imu_low_g.yAcc,
                     measurement.data.imu_low_g.zAcc,
                     measurement.data.imu_low_g.xRate,
                     measurement.data.imu_low_g.yRate,
                     measurement.data.imu_low_g.zRate,
                     measurement.data.imu_low_g.temperature,
                     measurement.timestamp_us / 1e6f);

            ekf_predict(simple_ekf, dt);

            float z_acc = mg2SI(
                measurement.data.imu_low_g.zAcc);  // Convert from mg to m/s^2
            ekf_correct(simple_ekf, z_acc, dt);

            ekf_logState(simple_ekf, last_timestamp / 1e6f);
            ekf_logPerf(z_acc, simple_ekf.X(2, 0), simple_ekf.P(2, 2),
                        last_timestamp / 1e6f);
        }
    }
}

esp_err_t fusionInit(void) {
    ESP_LOGI(TAG, "Initializing fusion module...");

    sensor_channel_id_t channel =
        2;  // example for channel of the low_g_imu sensor
    sensor_channel_id_t baro_channel = 11;
    sensor_channel_t* out_channel = NULL;
    sensor_channel_registry_t* registry = get_sensor_registry();
    esp_err_t err = sensor_registry_find(registry, channel, &out_channel);
    esp_err_t baro_err =
        sensor_registry_find(registry, baro_channel, &out_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to find IMU channel: %s", esp_err_to_name(err));
        return err;
    }
    if (baro_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to find barometer channel: %s",
                 esp_err_to_name(baro_err));
        return baro_err;
    }
    // FIXME: I don't know how to adapt this to the baro
    if (out_channel == NULL || out_channel->queue == NULL ||
        out_channel->config == NULL ||
        out_channel->config->measurement_type != MEASUREMENT_IMU_LOW_G) {
        ESP_LOGE(TAG, "Invalid low-G IMU channel");
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t result =
        xTaskCreate(fusionProcess, TAG, 8192, out_channel, 5, NULL);

    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create fusion task");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
