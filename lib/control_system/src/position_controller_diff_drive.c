/**
 * @file position_controller_diff_drive.c
 * @brief Cartesian position controller for differential drive robots implementation file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "position_controller_diff_drive.h"
#include "common_math.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>
#include <math.h>
#include "position_controller_end_effector.h"

static position_controller_config_t cfg = {0}; /**< Configuration for the position controller */

static EventGroupHandle_t event_group = NULL; /**< Event group for position controller events */
#define TARGET_REACHED_BIT BIT0               /**< Bit for target reached event */
#define TARGET_ABORTED_BIT BIT1               /**< Bit for target aborted event */

static float _xi_d[3] = {0.0f, 0.0f, 0.0f};  /**< Desired position and orientation in the global frame [x, y, phi] */
static SemaphoreHandle_t _xi_d_mutex = NULL; /**< Mutex for protecting access to shared desired position and orientation */

esp_err_t position_controller_init(const position_controller_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.position_tolerance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    // Create an event group for position controller events
    event_group = xEventGroupCreate();
    if (event_group == NULL)
    {
        return ESP_FAIL;
    }

    // Set the initial state of the event group
    xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
    xEventGroupClearBits(event_group, TARGET_ABORTED_BIT);

    // Create a mutex for protecting access to shared desired position and orientation
    _xi_d_mutex = xSemaphoreCreateMutex();
    if (_xi_d_mutex == NULL)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

bool position_controller_set_target(const float xi_d[3])
{
    if (xi_d == NULL)
    {
        return false;
    }

    // Update the desired position and orientation
    xSemaphoreTake(_xi_d_mutex, portMAX_DELAY);
    for (int i = 0; i < 3; i++)
    {
        _xi_d[i] = xi_d[i];
    }
    xSemaphoreGive(_xi_d_mutex);

    // Clear the target reached bit
    xEventGroupClearBits(event_group, TARGET_REACHED_BIT | TARGET_ABORTED_BIT);
    return true;
}

bool position_controller_is_target_reached(void)
{
    return (xEventGroupGetBits(event_group) & TARGET_REACHED_BIT) != 0;
}

void position_controller_abort(void)
{
    // Set the target aborted bit
    xEventGroupSetBits(event_group, TARGET_ABORTED_BIT);
}

void position_controller_run(const float xi[3], float xid_d[3])
{
    if (xi == NULL || xid_d == NULL)
    {
        return;
    }

    // Standardmässig keine Bewegung anfordern.
    xid_d[0] = 0.0f;
    xid_d[1] = 0.0f;
    xid_d[2] = 0.0f;

    // Bei Abbruch oder erreichtem Ziel nicht weiterfahren.
    EventBits_t events = xEventGroupGetBits(event_group);

    if (events & (TARGET_ABORTED_BIT | TARGET_REACHED_BIT))
    {
        return;
    }

    // Sollpose geschützt auslesen.
    float target[3];

    xSemaphoreTake(_xi_d_mutex, portMAX_DELAY);

    for (int i = 0; i < 3; i++)
    {
        target[i] = _xi_d[i];
    }

    xSemaphoreGive(_xi_d_mutex);

    // Positionsfehler im globalen Koordinatensystem.
    float dx = target[0] - xi[0];
    float dy = target[1] - xi[1];

    float rho = sqrtf(dx * dx + dy * dy);

    // Zielposition innerhalb der Toleranz erreicht.
    if (rho <= cfg.position_tolerance)
    {
        xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
        return;
    }

    // Winkel gamma und delta berechnen.
    float gamma = atan2f(dy, dx) - xi[2];
    gamma = atan2f(sinf(gamma), cosf(gamma));

    float delta = gamma + xi[2] - target[2];
    delta = atan2f(sinf(delta), cosf(delta));

    // Translationsgeschwindigkeit.
    float v = cfg.k1 * rho * cosf(gamma);

    // Rotationsgeschwindigkeit.
    float omega;

    if (fabsf(gamma) > 0.001f)
    {
        omega = cfg.k2 * gamma + cfg.k1 * sinf(gamma) * cosf(gamma) * (gamma + cfg.k3 * delta) / gamma;
    }
    else
    {
        omega = cfg.k2 * gamma + cfg.k1 * cosf(gamma) * (gamma + cfg.k3 * delta);
    }

    // Sollgeschwindigkeiten begrenzen.
    v = fmaxf(-cfg.max_linear_velocity_x,
              fminf(v, cfg.max_linear_velocity_x));

    omega = fmaxf(-cfg.max_angular_velocity,
                  fminf(omega, cfg.max_angular_velocity));

    // Ausgabe im Roboterkoordinatensystem.
    xid_d[0] = v;
    xid_d[1] = 0.0f;
    xid_d[2] = omega;
}

void position_controller_run_tcp(
    const float xi_tcp[3],
    float xid_tcp_des[2])
{
    // Standardmässig keine Bewegung anfordern.
    xid_tcp_des[0] = 0.0f;
    xid_tcp_des[1] = 0.0f;

    // Bei Abbruch oder erreichtem Ziel nicht weiterfahren.
    EventBits_t events = xEventGroupGetBits(event_group);

    if (events & (TARGET_ABORTED_BIT | TARGET_REACHED_BIT))
    {
        return;
    }

    // Sollposition geschützt auslesen.
    float target[3];

    xSemaphoreTake(_xi_d_mutex, portMAX_DELAY);

    for (int i = 0; i < 3; i++)
    {
        target[i] = _xi_d[i];
    }

    xSemaphoreGive(_xi_d_mutex);

    // TCP-Positionsregler ausführen.
    bool reached = position_controller_end_effector_run(
        xi_tcp,
        target,
        cfg.k1,
        cfg.position_tolerance,
        fminf(cfg.max_linear_velocity_x, 0.05f),
        xid_tcp_des);

    // Ziel erreicht an Sequencer melden.
    if (reached)
    {
        xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
    }
}
