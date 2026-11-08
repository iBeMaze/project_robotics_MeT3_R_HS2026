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
    ESP_ERROR_CHECK(motor_model_init(&cfg.motor_model_config));

    // Set the control system initialized bit in the event group
    xEventGroupSetBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_LOGI(TAG, "Control system initialized.");
    return ESP_OK;
}

void control_system_task(void *arg)
{
    ESP_ERROR_CHECK(safety_system_register_task());

    xEventGroupWaitBits(
        control_system_event_group,
        CONTROL_SYSTEM_INITIALIZED_BIT,
        pdFALSE,
        pdTRUE,
        portMAX_DELAY);

    float shaft_angles[2] = {0.0f, 0.0f};
    float q[2] = {0.0f, 0.0f};
    float qd[2] = {0.0f, 0.0f};
    float motor_voltages[2] = {0.0f, 0.0f};

    TickType_t last_wake = xTaskGetTickCount();

    float Q_test[2] = {0.01f, 0.01f}; // Radmoment [Nm]
    float qd_test[2] = {1.0f, 1.0f};  // Radgeschwindigkeit [rad/s]
    float U_test[2] = {0.0f, 0.0f};

    motor_model_calc_voltage(Q_test, qd_test, U_test);

    ESP_LOGI(TAG, "Modelltest: U_A = %.3f V, U_B = %.3f V",
             U_test[0], U_test[1]);

    while (!safety_system_is_shutting_down())
    {
        // Motorwellenwinkel auslesen
        encoder_driver_get_angles(shaft_angles);

        // Radposition und Radgeschwindigkeit berechnen
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);

        // Beide Radpositionen an das WebGUI senden
        udp_interface_add_control_sample(q[0], q[1]);

        // Für den Test von Hand 0 V vorgeben
        motor_driver_set_voltage(motor_voltages);

        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }

    xEventGroupClearBits(
        control_system_event_group,
        CONTROL_SYSTEM_INITIALIZED_BIT);

    motor_model_cleanup();

    ESP_ERROR_CHECK(safety_system_unregister_task());
    ESP_LOGI(TAG, "Control system task finished.");
    vTaskDelete(NULL);
}
