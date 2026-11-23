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

    TickType_t last_wake = xTaskGetTickCount();

    while (!safety_system_is_shutting_down())
    {
        // 1. Motorwellenwinkel über die Encoder erfassen.
        encoder_driver_get_angles(shaft_angles);

        // 2. Motorwellenwinkel in Radwinkel q [rad] umrechnen.
        //    Dabei Getriebeübersetzung und Drehrichtung berücksichtigen.
        motor_model_calc_q(shaft_angles, q);

        // 3. Radgeschwindigkeiten qd [rad/s] aus der Winkeländerung berechnen.
        motor_model_calc_qd(q, qd);

        // 4. Aus der Auslenkung von Rad A den normierten Sollwert bilden.
        //    Eine volle Umdrehung gegenüber der Startposition entspricht 100 %.
        float command = (q[0] - q_A_zero) / (2.0f * 3.14159265f);

        // Sollwert auf -100 % bis +100 % begrenzen.
        // Das Vorzeichen bestimmt die gewünschte Drehrichtung.
        if (command > 1.0f)
        {
            command = 1.0f;
        }
        else if (command < -1.0f)
        {
            command = -1.0f;
        }

        // 5. Sollgeschwindigkeit von Rad B [rad/s] berechnen.
        qd_B_des = command * max_wheel_velocity;

        // 6. Drehmoment für Rad B mit dem PI-Geschwindigkeitsregler berechnen.
        //    dim = 1: Die übergebenen Zeiger zeigen jeweils auf einen Einzelwert.
        //    Für Rad A wird kein Drehmoment angefordert.
        Q[0] = 0.0f;
        pi_controller_calc_Q(&qd[1], &qd_B_des, &Q[1]);

        // 7. Drehmomente und aktuelle Radgeschwindigkeiten
        //    mithilfe des Motorenmodells in Motorspannungen umrechnen.
        motor_model_calc_voltage(Q, qd, motor_voltages);

        // Motor A dient als manueller Sollwertgeber.
        // Seine Spannung explizit auf null setzen, da das Motorenmodell
        // auch bei Q[0] = 0 eine Gegen-EMK-Kompensation berechnen kann.
        motor_voltages[0] = 0.0f;

        // 8. Motorspannungen an den Treiber übergeben.
        motor_driver_set_voltage(motor_voltages);

        // 9. Soll- und Istgeschwindigkeit von Rad B [rad/s]
        //    zum Vergleich an das WebGUI senden.
        udp_interface_add_control_sample(qd_B_des, qd[1]);

        // 10. Bis zum nächsten Regelzyklus warten.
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
