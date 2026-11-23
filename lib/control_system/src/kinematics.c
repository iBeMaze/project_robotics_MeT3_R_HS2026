/**
 * @file kinematics.c
 * @brief Kinematics implementation for the robot system.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "kinematics.h"
#include "common_math.h"
#include <math.h>

static kinematics_config_t cfg = {0}; /**< Configuration for the kinematics module */

esp_err_t kinematics_init(const kinematics_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.wheel_distance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

void kinematics_calc_fw_kin_odom(const float qd[2], float xi[3], float xid[3])
{
    // Umfangsgeschwindigkeiten der Räder [m/s].
    const float v_left = qd[0];
    const float v_right = qd[1];

    // Vorwärtskinematik im Roboterkoordinatensystem.
    const float v = (v_left + v_right) * 0.5f;
    const float omega = (v_right - v_left) / cfg.wheel_distance;

    // Fahrgeschwindigkeit ins globale Koordinatensystem drehen.
    const float phi = xi[2];
    xid[0] = v * cosf(phi); // vx [m/s]
    xid[1] = v * sinf(phi); // vy [m/s]
    xid[2] = omega;         // Winkelgeschwindigkeit [rad/s]

    // Odometrie: globale Geschwindigkeit über einen Zeitschritt integrieren.
    xi[0] += xid[0] * cfg.dt; // x [m]
    xi[1] += xid[1] * cfg.dt; // y [m]
    xi[2] += xid[2] * cfg.dt; // phi [rad]
}

void kinematics_calc_inv_kin(const float xid_d[3], float qd_d[2])
{
    // Sollgeschwindigkeiten im Roboterkoordinatensystem.
    const float vx = xid_d[0];
    const float omega = xid_d[2];

    // Abstand von der Robotermitte zu einem Rad.
    const float half_b = cfg.wheel_distance / 2.0f;

    // Lineare Sollgeschwindigkeiten der beiden Räder [m/s].
    qd_d[0] = vx - half_b * omega; // Links
    qd_d[1] = vx + half_b * omega; // Rechts
}
