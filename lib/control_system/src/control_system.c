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
#include "end_effector_kinematics.h"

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
    ESP_ERROR_CHECK(position_controller_init(&cfg.position_controller_config));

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

    // Motor- und Reglergrössen.
    float shaft_angles[2] = {0.0f, 0.0f};
    float q[2] = {0.0f, 0.0f};
    float qd[2] = {0.0f, 0.0f};
    float qd_des[2] = {0.0f, 0.0f};
    float Q[2] = {0.0f, 0.0f};
    float motor_voltages[2] = {0.0f, 0.0f};

    // Kinematik-Zustände des Roboters.
    float xi[3] = {0.0f, 0.0f, 0.0f};
    float xid[3] = {0.0f, 0.0f, 0.0f};

    // Kinematik-Zustände des Endeffektors (Aufgabe 6.1).
    float xi_tcp[3] = {0.0f, 0.0f, 0.0f};
    float xid_tcp[3] = {0.0f, 0.0f, 0.0f};

    // Globale Sollgeschwindigkeit des Endeffektors [m/s].
    float xid_tcp_des[2] = {0.0f, 0.0f};

    // Lineare Radgeschwindigkeiten [m/s].
    float wheel_velocity[2] = {0.0f, 0.0f};
    float wheel_velocity_des[2] = {0.0f, 0.0f};

    const float wheel_radius_m = 0.04f;

    // Sollgeschwindigkeit des Roboters [vx, vy, omega].
    // Wird vom Positionsregler berechnet.
    float xid_des[3] = {0.0f, 0.0f, 0.0f};

    pi_controller_reset_integrator();
    pi_controller_enable_integrator();

    TickType_t last_wake = xTaskGetTickCount();

    while (!safety_system_is_shutting_down())
    {
        // 1. Encoder auslesen und Radgrössen berechnen.
        encoder_driver_get_angles(shaft_angles);
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);

        // 2. Winkelgeschwindigkeit in lineare
        // Radgeschwindigkeit umrechnen.
        wheel_velocity[0] = wheel_radius_m * qd[0];
        wheel_velocity[1] = wheel_radius_m * qd[1];

        // 3. Vorwärtskinematik und Odometrie (Aufgabe 4.1).
        kinematics_calc_fw_kin_odom(
            wheel_velocity, xi, xid);

        // 3.1 Vorwärtskinematik des Endeffektors (Aufgabe 6.1).
        end_effector_kinematics_calc_fw(
            xi, xid, xi_tcp, xid_tcp);

        // 4. TCP-Positionsregler (Aufgabe 6.2).
        position_controller_run_tcp(
            xi_tcp, xid_tcp_des);

        // 4.1 Inverse Endeffektor-Kinematik (Aufgabe 6.1).
        end_effector_kinematics_calc_inv(
            xi, xid_tcp_des, xid_des);

        // Roboter-Sollgeschwindigkeiten gemeinsam begrenzen.
        float scale = 1.0f;

        const float max_v =
            cfg.position_controller_config.max_linear_velocity_x;

        const float max_omega =
            cfg.position_controller_config.max_angular_velocity;

        if (fabsf(xid_des[0]) > max_v)
        {
            scale = fminf(scale, max_v / fabsf(xid_des[0]));
        }

        if (fabsf(xid_des[2]) > max_omega)
        {
            scale = fminf(scale, max_omega / fabsf(xid_des[2]));
        }

        xid_des[0] *= scale;
        xid_des[2] *= scale;

        // 5. Rückwärtskinematik (Aufgabe 4.2).
        // Roboter-Sollgeschwindigkeit -> Rad-Sollgeschwindigkeit.
        kinematics_calc_inv_kin(
            xid_des, wheel_velocity_des);

        // 6. Lineare Radgeschwindigkeit [m/s]
        // in Radwinkelgeschwindigkeit [rad/s] umrechnen.
        qd_des[0] = wheel_velocity_des[0] / wheel_radius_m;
        qd_des[1] = wheel_velocity_des[1] / wheel_radius_m;

        // 7. PI-Geschwindigkeitsregler.
        // Ist- und Sollgeschwindigkeit -> Drehmoment.
        pi_controller_calc_Q(qd, qd_des, Q);

        // 8. Motor-Modell.
        // Drehmoment und Istgeschwindigkeit -> Spannung.
        motor_model_calc_voltage(Q, qd, motor_voltages);

        // 9. Motorspannungen setzen.
        motor_driver_set_voltage(motor_voltages);

        // 10. TCP-Pose und TCP-Geschwindigkeit per UDP senden.
        udp_interface_add_control_sample(xi_tcp, xid_tcp);

        // 11. Auf den nächsten Regelzyklus warten.
        xTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(cfg.task_period_ms));
    }

    // Regelung deaktivieren und Motoren stoppen.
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
