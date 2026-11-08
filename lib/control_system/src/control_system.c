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

    TickType_t last_wake = xTaskGetTickCount();

    while (!safety_system_is_shutting_down())
    {
        // 1. Motorwellenwinkel über die Encoder erfassen.
        encoder_driver_get_angles(shaft_angles);

        // 2. Getriebeübersetzung und Drehrichtung berücksichtigen.
        //    q enthält danach die Radwinkel in rad.
        motor_model_calc_q(shaft_angles, q);

        // 3. Radgeschwindigkeiten aus der Winkeländerung berechnen.
        //    qd enthält die Geschwindigkeiten in rad/s.
        motor_model_calc_qd(q, qd);

        // 4. Rad A dient als Sollwert für Rad B.
        //    Der PD-Regler hat dim = 1 und verarbeitet deshalb
        //    jeweils genau einen Wert an den übergebenen Adressen:
        //      Istwert: q[1] = Winkel von Rad B
        //      Sollwert: q[0] = Winkel von Rad A
        //      Ausgang: Q[1] = gewünschtes Drehmoment für Rad B
        Q[0] = 0.0f;
        pd_controller_calc_Q(&q[1], &q[0], &Q[1]);

        // 5. Raddrehmoment und Radgeschwindigkeit in Spannung umrechnen.
        motor_model_calc_voltage(Q, qd, motor_voltages);

        // 6. Rad A erhält keine aktive Ansteuerspannung.
        //    Explizit nach dem Motorenmodell setzen, weil dieses auch
        //    bei Q[0] = 0 einen geschwindigkeitsabhängigen Anteil berechnet.
        motor_voltages[0] = 0.0f;

        // 7. Spannungen an die Motoren ausgeben.
        motor_driver_set_voltage(motor_voltages);

        // 8. Sollwinkel und Istwinkel im WebGUI vergleichen.
        udp_interface_add_control_sample(q[0], q[1]);

        // 9. Bis zum nächsten Regelzyklus warten.
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }

    xEventGroupClearBits(
        control_system_event_group,
        CONTROL_SYSTEM_INITIALIZED_BIT);

    motor_model_cleanup();
    pd_controller_cleanup();

    ESP_ERROR_CHECK(safety_system_unregister_task());
    ESP_LOGI(TAG, "Control system task finished.");
    vTaskDelete(NULL);
}
