/**
 * @file pd_controller.c
 * @brief PD position controller implementation file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "pd_controller.h"
#include "common_math.h"
#include <stdlib.h>
#include <string.h>

static pd_controller_config_t cfg = {0}; /**< Configuration for the PD position controller */

static float *e_prev = NULL; /**< Pointer to store the previous position errors */

esp_err_t pd_controller_init(const pd_controller_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.kp < 0.0f ||
        cfg.kd < 0.0f ||
        cfg.M == NULL ||
        cfg.dim <= 0)
    {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0; i < cfg.dim; i++)
    {
        if (cfg.M[i * cfg.dim + i] <= 0.0f) // Check diagonal elements of the mass matrix
        {
            return ESP_FAIL;
        }
    }

    // Allocate memory for the previous position errors
    e_prev = malloc(sizeof(float) * cfg.dim);
    if (e_prev == NULL)
    {
        return ESP_FAIL;
    }

    // Initialize the previous position errors to zero
    memset(e_prev, 0, sizeof(float) * cfg.dim);

    return ESP_OK;
}

void pd_controller_cleanup(void)
{
    if (e_prev != NULL)
    {
        free(e_prev);
        e_prev = NULL;
    }
}

void pd_controller_calc_Q(const float *q, const float *q_d, float *Q)
{
    /*
     * Eingänge:
     *   q   = aktuelle Positionen [rad oder m]
     *   q_d = gewünschte Positionen / Sollpositionen [rad oder m]
     *
     * Ausgang:
     *   Q   = berechnete Drehmomente [Nm] oder Kräfte [N]
     *
     * Regelgesetz:
     *   Fehler:         e = q_d - q
     *   Fehleränderung: de/dt ≈ (e - e_prev) / dt
     *   Beschleunigung: a = kp * e + kd * de/dt
     *   Stellgrösse:    Q = M * a
     *
     * Bei einem einzelnen Rad enthält M dessen Trägheitsmoment J.
     * Dann vereinfacht sich die letzte Gleichung zu Q = J * a.
     */

    // Alle Ausgangswerte auf null setzen.
    // Anschliessend werden die Beiträge mit += aufsummiert.
    // Ohne diesen Schritt würden Werte vom letzten Aufruf erhalten bleiben.
    for (uint8_t i = 0; i < cfg.dim; i++)
    {
        Q[i] = 0.0f;
    }

    // Für jede Koordinate j den Positionsfehler und den PD-Anteil berechnen.
    // Bei dim = 1 wird diese Schleife genau einmal ausgeführt.
    for (uint8_t j = 0; j < cfg.dim; j++)
    {
        // Abstand zwischen Sollposition und aktueller Position.
        // Positiver Fehler bedeutet: Die Position soll zunehmen.
        float error = q_d[j] - q[j];

        // Zeitliche Änderung des Fehlers durch einen Differenzenquotienten.
        // cfg.dt ist der Abstand zwischen zwei Aufrufen in Sekunden.
        // Bei veränderlichem Sollwert geht auch dessen Änderung hier ein.
        float error_derivative = (error - e_prev[j]) / cfg.dt;

        // P-Anteil: Reagiert proportional auf den Positionsfehler.
        // D-Anteil: Reagiert auf die Änderung des Positionsfehlers.
        // Bei festem Sollwert wirkt der D-Anteil der Bewegung entgegen
        // und dämpft dadurch das System.
        //
        // kp [1/s²] und kd [1/s] ergeben zusammen eine gewünschte
        // Beschleunigung in [rad/s²] beziehungsweise [m/s²].
        float acceleration = cfg.kp * error + cfg.kd * error_derivative;

        // Matrix-Vektor-Multiplikation Q = M * a.
        // Der Beschleunigungsanteil der Koordinate j trägt über die
        // Matrixeinträge M[i,j] zu den Ausgangsgrössen Q[i] bei.
        for (uint8_t i = 0; i < cfg.dim; i++)
        {
            // M ist als eindimensionales Array zeilenweise gespeichert.
            // Der Eintrag in Zeile i, Spalte j hat den Index:
            //     i * cfg.dim + j
            //
            // Für dim = 1 ergibt sich einfach:
            //     Q[0] = J * acceleration
            Q[i] += cfg.M[i * cfg.dim + j] * acceleration;
        }

        // Aktuellen Fehler für den nächsten Aufruf speichern.
        // Erst nach der Berechnung der Fehleränderung überschreiben.
        e_prev[j] = error;
    }
}
