
/**
 * @file end_effector_kinematics.c
 * @brief Kinematics of the robot end effector.
 */

#include "end_effector_kinematics.h"
#include <math.h>

// Position des TCP im Roboterkoordinatensystem [m].
// Beispielwerte, am Roboter nachmessen!
#define TCP_OFFSET_X 0.18f
#define TCP_OFFSET_Y 0.00f

void end_effector_kinematics_calc_fw(
    const float xi[3],
    const float xid[3],
    float xi_tcp[3],
    float xid_tcp[3])
{
    const float phi = xi[2];
    const float omega = xid[2];

    const float c = cosf(phi);
    const float s = sinf(phi);

    // TCP-Versatz ins globale Koordinatensystem drehen.
    const float rx = TCP_OFFSET_X * c - TCP_OFFSET_Y * s;
    const float ry = TCP_OFFSET_X * s + TCP_OFFSET_Y * c;

    // Globale Position des Endeffektors.
    xi_tcp[0] = xi[0] + rx;
    xi_tcp[1] = xi[1] + ry;
    xi_tcp[2] = phi;

    // Globale Geschwindigkeit des Endeffektors.
    // Relativkinematik: v_TCP = v_R + omega x r_TCP.
    xid_tcp[0] = xid[0] - omega * ry;
    xid_tcp[1] = xid[1] + omega * rx;
    xid_tcp[2] = omega;
}

void end_effector_kinematics_calc_inv(
    const float xi[3],
    const float xid_tcp_des[2],
    float xid_des[3])
{
    const float phi = xi[2];

    const float c = cosf(phi);
    const float s = sinf(phi);

    // TCP-Sollgeschwindigkeit vom globalen
    // ins Roboterkoordinatensystem transformieren.
    const float vx = c * xid_tcp_des[0] + s * xid_tcp_des[1];

    const float vy = -s * xid_tcp_des[0] + c * xid_tcp_des[1];

    // Rückwärtskinematik des Endeffektors.
    const float omega = vy / TCP_OFFSET_X;
    const float v = vx + omega * TCP_OFFSET_Y;

    // Ausgabe im Roboterkoordinatensystem.
    xid_des[0] = v;
    xid_des[1] = 0.0f;
    xid_des[2] = omega;
}
