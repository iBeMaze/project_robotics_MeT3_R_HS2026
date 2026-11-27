#include "position_controller_end_effector.h"
#include <math.h>

bool position_controller_end_effector_run(
    const float xi_tcp[3],
    const float xi_tcp_des[3],
    float kp,
    float tolerance,
    float max_velocity,
    float xid_tcp_des[2])
{
    // Positionsfehler im globalen Koordinatensystem.
    const float dx = xi_tcp_des[0] - xi_tcp[0];
    const float dy = xi_tcp_des[1] - xi_tcp[1];

    // Euklidische Distanz zum Ziel.
    const float rho = sqrtf(dx * dx + dy * dy);

    // Zielposition innerhalb der Toleranz erreicht.
    if (rho <= tolerance)
    {
        xid_tcp_des[0] = 0.0f;
        xid_tcp_des[1] = 0.0f;

        return true;
    }

    // P-Regler mit Begrenzung der Geschwindigkeit.
    const float velocity = fminf(kp * rho, max_velocity);

    // Geschwindigkeitsbetrag mit Einheitsvektor multiplizieren.
    xid_tcp_des[0] = velocity * dx / rho;
    xid_tcp_des[1] = velocity * dy / rho;

    return false;
}
