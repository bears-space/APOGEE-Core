#pragma once

#include <unistd.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c.h"
#include "lsm6dsv320x_reg.h"
#include "platform.h"
#include "vigilant.h"

esp_err_t imu_sensor_init(void);
