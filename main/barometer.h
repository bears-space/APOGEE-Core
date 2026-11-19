#pragma once

#include <stdint.h>
#include <unistd.h>

#include "WSEN_PADS_2511020213301.h"
#include "barometer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c.h"
#include "ltqnorm.h"
#include "platform.h"
#include "telemetry.h"
#include "vigilant.h"
esp_err_t barometer_sensor_init(void);
