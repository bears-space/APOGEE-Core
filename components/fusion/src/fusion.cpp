#include "fusion.h"

#include <stdint.h>

#include <format>
#include <string>

#include "SIMPLE_EKF.h"
#include "esp_log.h"
#include "telemetry.h"

static const float g0 = 9.80665;         // m/s^2
static const float EKF_period = 100.0f;  // ms

static const char* TAG = "fusion";

typedef struct {
    sensor_channel_t* imu_channel;
    sensor_channel_t* baro_channel;
} fusion_task_args_t;

constexpr uint64_t max(uint64_t a, uint64_t b) {
    if (a > b) {
        return a;
    } else {
        return b;
    }
}
constexpr float mg2SI(float mg) { return (mg / 1e3f - 1) * g0; }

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
void ekf_correct_imu(SimpleEKF& ekf, float dd_z, float dt) {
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

void ekf_correct_baro(SimpleEKF& ekf, float p, float dt) {
    // Observation matrix
    dspm::Mat H(1, 4);
    H *= 0;
    H(0, 3) = 1.0f;

    // Measurement noise vector covariance
    float R = ekf.config_.S_p / dt;

    float predicted = ekf.X(3, 0);
    float measured = p;

    // Correction step
    ekf.Update(H, &measured, &predicted, &R);
}

void fusionProcess(void* pvParameters) {
    fusion_task_args_t* args = (fusion_task_args_t*)pvParameters;
    TickType_t last_wake_time = xTaskGetTickCount();

    if (args == NULL || args->imu_channel == NULL ||
        args->imu_channel->queue == NULL || args->imu_channel->config == NULL ||
        args->baro_channel == NULL || args->baro_channel->queue == NULL ||
        args->baro_channel->config == NULL) {
        ESP_LOGE(TAG, "Fusion consumer task received invalid channels");
        vTaskDelete(NULL);
        return;
    }

    sensor_channel_t* imu_channel = args->imu_channel;
    sensor_channel_t* baro_channel = args->baro_channel;

    QueueHandle_t imu_queue = imu_channel->queue;
    // WARN: The current implementation of the barometer is a SIMULATION!
    QueueHandle_t baro_queue = baro_channel->queue;

    SimpleEKF simple_ekf;
    simple_ekf.Init();
    ESP_LOGI(TAG, "[EKF] EKF initiated.");

    uint64_t last_timestamp_imu = 0;
    uint64_t last_timestamp_baro = 0;

    float Xl[3];
    float hg_Xl[3];
    float Rte[3];
    float Temp;
    bool Updated[4];

    while (1) {
        float dt = EKF_period / 1e3f;

        sensor_measurement_t imu_measurement;
        sensor_measurement_t baro_measurement;

        ekf_predict(simple_ekf, dt);
        if (xQueueReceive(imu_queue, &imu_measurement, 0) == pdPASS) {
            if (last_timestamp_imu != 0) {
                dt = (imu_measurement.timestamp_us - last_timestamp_imu) / 1e6f;
            }
            // prevent dt from being too small or big
            if (dt <= 0.0f || dt > 1.0f) {
                dt = EKF_period / 1e3f;
            }
            last_timestamp_imu = imu_measurement.timestamp_us;
            memcpy(Xl, imu_measurement.data.imu_stm.Xl, sizeof(Xl));
            memcpy(hg_Xl, imu_measurement.data.imu_stm.hg_Xl, sizeof(hg_Xl));
            memcpy(Rte, imu_measurement.data.imu_stm.Rte, sizeof(Rte));
            Temp = imu_measurement.data.imu_stm.Temp;
            memcpy(Updated, imu_measurement.data.imu_stm.Updated,
                   sizeof(Updated));

            if (Updated[1]) {
                ESP_LOGI(TAG,
                         "[IMU Consumer] Received measurement: %.2f, %.2f, "
                         "%.2f, Time %f.",
                         hg_Xl[0], hg_Xl[1], hg_Xl[2], last_timestamp_imu);
                float z_acc = mg2SI(hg_Xl[2]);  // Convert from mg to m/s^2
                ekf_correct_imu(simple_ekf, z_acc, dt);

                // ekf_logPerf(z_acc, simple_ekf.X(2, 0), simple_ekf.P(2, 2),
                //             last_timestamp_imu / 1e6f);
            }
        }
        if (xQueueReceive(baro_queue, &baro_measurement, 0) == pdPASS) {
            if (last_timestamp_baro != 0) {
                dt = (baro_measurement.timestamp_us - last_timestamp_baro) /
                     1e6f;
            }
            // prevent dt from being too small or big
            if (dt <= 0.0f || dt > 1.0f) {
                dt = EKF_period / 1e3f;
            }
            last_timestamp_baro = baro_measurement.timestamp_us;
            // log the measurement data for debugging
            ESP_LOGI(TAG,
                     "[BARO Consumer] Received measurement: "
                     "Press: %.2f, Temp: %.2f, Time: %f.",
                     baro_measurement.data.barometer.pressure_pa,
                     baro_measurement.data.barometer.temperature_c,
                     baro_measurement.timestamp_us / 1e6f);

            float p = baro_measurement.data.barometer.pressure_pa;
            ekf_correct_baro(simple_ekf, p, dt);
            ekf_logPerf(p, simple_ekf.X(3, 0), simple_ekf.P(3, 3),
                        last_timestamp_baro / 1e6f);
        }
        ekf_logState(simple_ekf,
                     max(last_timestamp_imu, last_timestamp_imu) / 1e6f);
        xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(EKF_period));
    }
}

esp_err_t fusionInit(void) {
    ESP_LOGI(TAG, "Initializing fusion module...");

    sensor_channel_registry_t* registry = get_sensor_registry();
    sensor_channel_t* out_channel = NULL;
    sensor_channel_t* baro_out_channel = NULL;
    sensor_channel_id_t imu_channel = 3;
    sensor_channel_id_t baro_channel = 11;

    esp_err_t imu_err =
        sensor_registry_find(registry, imu_channel, &out_channel);
    esp_err_t baro_err =
        sensor_registry_find(registry, baro_channel, &baro_out_channel);

    if (imu_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to find IMU channel: %s",
                 esp_err_to_name(imu_err));
        return imu_err;
    }
    if (baro_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to find barometer channel: %s",
                 esp_err_to_name(baro_err));
        return baro_err;
    }
    if (out_channel == NULL || out_channel->queue == NULL ||
        out_channel->config == NULL ||
        out_channel->config->measurement_type != MEASUREMENT_IMU_STM) {
        ESP_LOGE(TAG, "Invalid IMU channel");
        return ESP_ERR_INVALID_STATE;
    }
    if (baro_out_channel == NULL || baro_out_channel->queue == NULL ||
        baro_out_channel->config == NULL ||
        baro_out_channel->config->measurement_type != MEASUREMENT_BAROMETER) {
        ESP_LOGE(TAG, "Invalid IMU channel");
        return ESP_ERR_INVALID_STATE;
    }

    static fusion_task_args_t task_args = {
        .imu_channel = out_channel,
        .baro_channel = baro_out_channel,
    };

    BaseType_t result =
        xTaskCreate(fusionProcess, TAG, 8192, &task_args, 5, NULL);

    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create fusion task");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
