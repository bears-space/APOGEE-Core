#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

#include <stdint.h>

#define FLIGHT_TIMER_MS 60000
#define TAG "flight"
#define QUEUE_LENGTH 10 // change to actual queue Length 
static TimerHandle_t flight_timer = NULL;
static state_t current_state = STATE_IDLE;
static QueueHandle_t sensor_queue;
typedef enum { 
    STATE_IDLE = 0, 
    STATE_ARMED, 
    STATE_ASCENDING_BOOST,
    STATE_ASCENDING_COAST,
    STATE_DESCENDING_1,
    STATE_DESCENDING_2,
    STATE_LANDED 
} state_t;

typedef struct sensor_data {
    int data; // change to actual struct 
} sensor_data_t;


esp_err_t flight_logic_init(void){
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase()); 
        err = nvs_flash_init(); 
    }
    if(err != ESP_OK) return err;

    state_t current_state = get_flight_state_nvs();
    ESP_LOGI(TAG, "current state: %d", current_state);

    sensor_queue = xQueueCreate(QUEUE_LENGTH, sizeof(sensor_data_t));


}

static state_t get_flight_state_nvs(void) {
    nvs_handle_t h;
    uint8_t value = STATE_IDLE;
    esp_err_t err = nvs_open("flight", NVS_READONLY, &h); 
    if (err == ESP_OK) {
        if (nvs_get_u8(h, "state", &value) != ESP_OK) {
            value = STATE_IDLE;
        }
        nvs_close(h);
    }
    return (state_t)value;
}

static void set_flight_state_nvs(state_t state) {
    nvs_handle_t h;
    esp_err_t err = nvs_open("flight", NVS_READWRITE, &h); 
    if (err == ESP_OK) {
        nvs_set_u8(h, "state", (uint8_t)state);
        nvs_commit(h);
        nvs_close(h);
    }
    
}

void myTimerCallback(TimerHandle_t xTimer) {
    ESP_LOGI(TAG, "Timer expired!")
}

static esp_err_t start_timer(void) {
    flight_timer = xTimerCreate(
        "Flight Logic Timer",
        pdMS_TO_TICKS(FLIGHT_TIMER_MS),
        pdTRUE,
        (void *)0,
        myTimerCallback);
    if (flight_timer == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTimerStart(flight_timer, 0) != pdPASS) {
        ESP_LOGE(TAG, "failed to start timer");
        return ESP_FAIL;
    }
    return ESP_OK;
}