#include <unistd.h>

#include "barometer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "fusion.h"
#include "i2c.h"
#include "imu.h"
#include "platform.h"
#include "telemetry.h"
#include "thermometer.h"
#include "vigilant.h"

void app_main(void) {
    VigilantConfig VgConfig = {.unique_component_name = "Vigilant ESP Test",
                               .network_mode = NW_MODE_APSTA};
    ESP_ERROR_CHECK(vigilant_init(VgConfig));

    ESP_ERROR_CHECK(pipeline_init());

    ESP_ERROR_CHECK(barometer_sensor_init());
    ESP_ERROR_CHECK(thermometer_sensor_init());
    ESP_ERROR_CHECK(imu_sensor_init());

    ESP_ERROR_CHECK(fusionInit());
}
