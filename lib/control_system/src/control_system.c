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
    ESP_ERROR_CHECK(pd_controller_init(&cfg.pd_controller_config));
    ESP_ERROR_CHECK(pi_controller_init(&cfg.pi_controller_config));
    ESP_ERROR_CHECK(kinematics_init(&cfg.kinematics_config));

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

    // Das Motorenmodell verarbeitet weiterhin beide Motoren.
    float shaft_angles[2] = {0.0f, 0.0f};
    float q[2] = {0.0f, 0.0f};
    float qd[2] = {0.0f, 0.0f};
    float Q[2] = {0.0f, 0.0f};
    float motor_voltages[2] = {0.0f, 0.0f};
    float qd_B_des = 0.0f;

    // Motorseitige Maximalgeschwindigkeit auf die Radseite umrechnen.
    const float max_wheel_velocity =
        cfg.motor_model_config.params[1].max_velocity /
        cfg.motor_model_config.params[1].transmission_ratio;

    // Aktuelle Stellung von Rad A als Nullstellung speichern.
    encoder_driver_get_angles(shaft_angles);
    motor_model_calc_q(shaft_angles, q);
    const float q_A_zero = q[0];

    pi_controller_reset_integrator();
    pi_controller_enable_integrator();

    // Kinematik-Zustände initialisieren
    float xi[3] = {0.0f, 0.0f, 0.0f};  // x, y, phi
    float xid[3] = {0.0f, 0.0f, 0.0f}; // vx, vy, omega
    const float wheel_radius_m = 0.04f;

    TickType_t last_wake = xTaskGetTickCount();

    while (!safety_system_is_shutting_down())
    {
        // 1. Motorwellenwinkel erfassen und in Radgrössen umrechnen.
        encoder_driver_get_angles(shaft_angles);
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);

        // 2. Radwinkelgeschwindigkeit [rad/s] in Umfangsgeschwindigkeit [m/s] umrechnen.
        const float wheel_velocity[2] = {
            wheel_radius_m * qd[0], // links, falls Motor A links sitzt
            wheel_radius_m * qd[1]  // rechts, falls Motor B rechts sitzt
        };

        // 3. Globale Geschwindigkeit berechnen und Pose aktualisieren.
        kinematics_calc_fw_kin_odom(wheel_velocity, xi, xid);

        // 4. Pose und Geschwindigkeit an das WebGUI senden.
        udp_interface_add_control_sample(xi, xid);

        // 5. Bis zum nächsten Regelzyklus warten.
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }

    pi_controller_disable_integrator();
    pi_controller_reset_integrator();

    motor_voltages[0] = 0.0f;
    motor_voltages[1] = 0.0f;
    motor_driver_set_voltage(motor_voltages);

    xEventGroupClearBits(
        control_system_event_group,
        CONTROL_SYSTEM_INITIALIZED_BIT);

    motor_model_cleanup();
    pd_controller_cleanup();
    pi_controller_cleanup();

    ESP_ERROR_CHECK(safety_system_unregister_task());
    ESP_LOGI(TAG, "Control system task finished.");
    vTaskDelete(NULL);
}
