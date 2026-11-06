/**
 * @file control_system.c
 * @brief Control system implementation.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "control_system.h"
#include "safety_system.h"
#include "udp_interface.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <math.h>

static const char *TAG = "Control System"; /**< Tag for logging purposes */

static control_system_config_t cfg = {0}; /**< Configuration for the control system */

static EventGroupHandle_t control_system_event_group = NULL; /**< Event group for control system events */
#define CONTROL_SYSTEM_INITIALIZED_BIT BIT0                  /**< Bit indicating control system is initialized in the event group */

/**
 * @brief Triangle wave with period 1 and output range [0, 1].
 * @param x Phase of the wave in cycles.
 * @return Triangle wave value in the range [0, 1].
 */
static float triangle_wave(float x)
{
    float phase = x - floorf(x);              // Fractional part in [0, 1)
    return 1.0f - 2.0f * fabsf(phase - 0.5f); // 0 at integers, 1 at half-integers
}

esp_err_t control_system_init(const control_system_config_t *config)
{
    ESP_LOGI(TAG, "Initializing control system...");

    // Create control system event group if it doesn't exist
    if (control_system_event_group == NULL)
    {
        control_system_event_group = xEventGroupCreate();
        if (control_system_event_group == NULL)
        {
            ESP_LOGE(TAG, "Failed to create control system event group");
            return ESP_FAIL;
        }
    }
    else if (xEventGroupGetBits(control_system_event_group) & CONTROL_SYSTEM_INITIALIZED_BIT)
    {
        ESP_LOGW(TAG, "Control system already initialized.");
        return ESP_OK;
    }

    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Initialize all control system components
    ESP_ERROR_CHECK(encoder_driver_init(&cfg.encoder_config));
    ESP_ERROR_CHECK(motor_driver_init(&cfg.motor_driver_config));

    // Set the control system initialized bit in the event group
    xEventGroupSetBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_LOGI(TAG, "Control system initialized.");
    return ESP_OK;
}

void control_system_task(void *arg)
{
    // Register the control system task with the safety system
    ESP_ERROR_CHECK(safety_system_register_task());

    // Wait for initialization
    xEventGroupWaitBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    // Main control loop
    float shaft_angles[2] = {0.0f, 0.0f};

    TickType_t last_wake = xTaskGetTickCount();

    while (!safety_system_is_shutting_down())
    {
        // Read encoder positions every control cycle
        encoder_driver_get_angles(shaft_angles);
        udp_interface_add_control_sample(shaft_angles[0], shaft_angles[1]);

        // Task 1.4: Calculate motor voltages
        float t = (float)esp_timer_get_time() / 1e6f;

        float motor_voltages[2] = {
            sinf(0.2f * (float)M_PI * t),
            -(2.0f * triangle_wave(0.5f * t) - 1.0f)};

        // Set motor voltages
        motor_driver_set_voltage(motor_voltages);

        // Wait for next control cycle
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }

    // Cleanup
    xEventGroupClearBits(control_system_event_group,
                         CONTROL_SYSTEM_INITIALIZED_BIT);

    ESP_ERROR_CHECK(safety_system_unregister_task());
    ESP_LOGI(TAG, "Control system task finished.");
    vTaskDelete(NULL);
}
