#include "fusion.h"

#include <stdint.h>

#include <format>
#include <string>

#include "APOGEE_EKF.h"
#include "esp_err.h"
#include "esp_log.h"
#include "telemetry.h"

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
constexpr float mg2SI(float mg) { return (mg / 1e3f - 1) * 9.08665; }
constexpr float mdps2SI(float mdps) {
    return (mdps / 1e3f) * (3.14159265 / 180);
}

constexpr void clamp(float* dt) {
    if (*dt <= 0.0f || *dt > 1.0f) {
        *dt = EKF_period / 1e3f;  // dt is in seconds and ELF_Period in ms
    }
}

constexpr void ekf_logPerf(float meas, float kal, float cov, float tstmp) {
    ESP_LOGI(TAG, "[EKF] Performance (@ %f s): meas = %f, kal = %f, cov = %f,",
             tstmp, meas, kal, cov);
}

constexpr void ekf_logState(ApogeeEKF& ekf, float tstmp) {
    std::string mess = std::format("[EKF] State (@ {} s): ", tstmp);
    for (int i = 0; i < ekf.NUMX; i++) {
        mess += std::format("state {} = {}, ", i, ekf.X(i, 0));
    }
    ESP_LOGI(TAG, "%s", mess.c_str());
}

void ekf_predict(ApogeeEKF& ekf, float dt) {
    // Prediction step
    ekf.Process(nullptr, dt);
}
void ekf_correct_acc(ApogeeEKF& ekf, float acc[3], float dt) {
    // Observation matrix
    dspm::Mat H(3, ekf.NUMX);
    H *= 0;
    H(0, 2) = 1.0f;
    H(1, 5) = 1.0f;
    H(2, 8) = 1.0f;

    // Measurement noise vector covariance
    float R[3] = {ekf.config.S_x / dt, ekf.config.S_y, ekf.config.S_z};

    float predicted[3] = {ekf.X(2, 0), ekf.X(5, 0), ekf.X(8, 0)};
    float measured[3] = {mg2SI(acc[0]), mg2SI(acc[1]), mg2SI(acc[2])};

    // Correction step
    ekf.Update(H, measured, predicted, R);
}
void ekf_correct_rte(ApogeeEKF& ekf, float rte[3], float dt) {
    // Observation matrix
    dspm::Mat H(3, ekf.NUMX);
    H *= 0;
    H(0, 10) = 1.0f;
    H(1, 12) = 1.0f;
    H(2, 14) = 1.0f;

    // Measurement noise vector covariance
    float R[3] = {ekf.config.S_wx / dt, ekf.config.S_wy, ekf.config.S_wz};

    float predicted[3] = {ekf.X(10, 0), ekf.X(12, 0), ekf.X(14, 0)};
    float measured[3] = {mdps2SI(rte[0]), mdps2SI(rte[1]), mdps2SI(rte[2])};

    // Correction step
    ekf.Update(H, measured, predicted, R);
}

void ekf_correct_baro(ApogeeEKF& ekf, float p, float dt) {
    // Observation matrix
    dspm::Mat H(1, ekf.NUMX);
    H *= 0;
    H(0, ekf.NUMX - 1) = 1.0f;

    // Measurement noise vector covariance
    float R = ekf.config.S_p / dt;

    float predicted = ekf.X(ekf.NUMX - 1, 0);
    float measured = p;  // Pa

    // Correction step
    ekf.Update(H, &measured, &predicted, &R);
}

void ekf_correct_imu(ApogeeEKF& ekf, float dd_z, float dt) {
    // Observation matrix
    dspm::Mat H(1, 4);
    H *= 0;
    H(0, 2) = 1.0f;

    // Measurement noise vector covariance
    float R = ekf.config.S_z / dt;

    float predicted = ekf.X(2, 0);
    float measured = dd_z;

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
        ESP_LOGE(TAG, "Task received invalid channels");
        vTaskDelete(NULL);
        return;
    }

    sensor_channel_t* imu_channel = args->imu_channel;
    sensor_channel_t* baro_channel = args->baro_channel;

    QueueHandle_t imu_queue = imu_channel->queue;
    // WARN: The current implementation of the barometer is a SIMULATION!
    QueueHandle_t baro_queue = baro_channel->queue;

    ApogeeEKF apogee_ekf;

    uint64_t last_timestamp_imu = 0;
    uint64_t last_timestamp_baro = 0;

    float Xl[3];
    float hg_Xl[3];
    float Rte[3];
    bool Updated[4];

    apogee_ekf.Init();
    ESP_LOGI(TAG, "[EKF] EKF initiated");

    while (1) {
        float dt = EKF_period / 1e3f;

        sensor_measurement_t imu_measurement;
        sensor_measurement_t baro_measurement;

        ekf_predict(apogee_ekf, dt);
        if (xQueueReceive(imu_queue, &imu_measurement, 0) == pdPASS) {
            if (last_timestamp_imu != 0) {
                dt = (imu_measurement.timestamp_us - last_timestamp_imu) / 1e6f;
            }
            clamp(&dt);
            last_timestamp_imu = imu_measurement.timestamp_us;
            memcpy(Xl, imu_measurement.data.imu_stm.Xl, sizeof(Xl));
            memcpy(hg_Xl, imu_measurement.data.imu_stm.hg_Xl, sizeof(hg_Xl));
            memcpy(Rte, imu_measurement.data.imu_stm.Rte, sizeof(Rte));
            memcpy(Updated, imu_measurement.data.imu_stm.Updated,
                   sizeof(Updated));

            if (Updated[0]) {
                ESP_LOGI(TAG,
                         "[IMU Consumer] Received measurement: %.2f, %.2f, "
                         "%.2f, Time %f.",
                         Xl[0], Xl[1], Xl[2], last_timestamp_imu);
                ekf_correct_acc(apogee_ekf, Xl, dt);
            }
            if (Updated[1]) {
                ESP_LOGI(TAG,
                         "[IMU Consumer] Received measurement: %.2f, %.2f, "
                         "%.2f, Time %f.",
                         hg_Xl[0], hg_Xl[1], hg_Xl[2], last_timestamp_imu);
                ekf_correct_acc(apogee_ekf, hg_Xl, dt);
            }
            if (Updated[2]) {
                ESP_LOGI(TAG,
                         "[IMU Consumer] Received measurement: %.2f, %.2f, "
                         "%.2f, Time %f.",
                         Rte[0], Rte[1], Rte[2], last_timestamp_imu);
                ekf_correct_rte(apogee_ekf, Rte, dt);
            }
        }
        if (xQueueReceive(baro_queue, &baro_measurement, 0) == pdPASS) {
            if (last_timestamp_baro != 0) {
                dt = (baro_measurement.timestamp_us - last_timestamp_baro) /
                     1e6f;
            }
            clamp(&dt);
            last_timestamp_baro = baro_measurement.timestamp_us;
            // log the measurement data for debugging
            ESP_LOGI(TAG,
                     "[BARO Consumer] Received measurement: "
                     "Press: %.2f, Temp: %.2f, Time: %f.",
                     baro_measurement.data.barometer.pressure_pa,
                     baro_measurement.data.barometer.temperature_c,
                     baro_measurement.timestamp_us / 1e6f);

            float p = baro_measurement.data.barometer.pressure_pa;
            ekf_correct_baro(apogee_ekf, p, dt);
            ekf_logPerf(p, apogee_ekf.X(3, 0), apogee_ekf.P(3, 3),
                        last_timestamp_baro / 1e6f);
        }
        ekf_logState(apogee_ekf,
                     max(last_timestamp_imu, last_timestamp_baro) / 1e6f);
        xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(EKF_period));
    }
}

esp_err_t fusionInit(void) {
    ESP_LOGI(TAG, "Initializing module...");

    sensor_channel_registry_t* registry = get_sensor_registry();
    sensor_channel_t* imu_out_channel = NULL;
    sensor_channel_t* baro_out_channel = NULL;
    esp_err_t err;

    err =
        sensor_check_queue(registry, 3, &imu_out_channel, MEASUREMENT_IMU_STM);
    if (err != ESP_OK) {
        return err;
    }
    err = sensor_check_queue(registry, 11, &baro_out_channel,
                             MEASUREMENT_BAROMETER);
    if (err != ESP_OK) {
        return err;
    }

    static fusion_task_args_t task_args = {
        .imu_channel = imu_out_channel,
        .baro_channel = baro_out_channel,
    };

    BaseType_t result =
        xTaskCreate(fusionProcess, TAG, 8192, &task_args, 5, NULL);

    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create task");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
