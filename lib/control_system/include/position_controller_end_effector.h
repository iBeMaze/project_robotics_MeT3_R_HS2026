#include <stdbool.h>

/**
 * @brief Calculates the desired TCP velocity.
 *
 * @param xi_tcp Current TCP pose in global coordinates.
 * @param xi_tcp_des Desired TCP position.
 * @param kp Position controller gain [1/s].
 * @param tolerance Position tolerance [m].
 * @param max_velocity Maximum TCP velocity [m/s].
 * @param xid_tcp_des Desired TCP velocity [vx, vy].
 * @return true if the target position is reached.
 */
bool position_controller_end_effector_run(
    const float xi_tcp[3],
    const float xi_tcp_des[3],
    float kp,
    float tolerance,
    float max_velocity,
    float xid_tcp_des[2]);