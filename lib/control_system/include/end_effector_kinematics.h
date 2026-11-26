
/**
 * @file end_effector_kinematics.h
 * @brief Kinematics of the robot end effector.
 */

#pragma once

/**
 * @brief Calculates the TCP position and velocity
 *        in the global coordinate system.
 *
 * @param xi Robot pose [x, y, phi].
 * @param xid Robot velocity [vx, vy, omega].
 * @param xi_tcp TCP pose [x, y, phi].
 * @param xid_tcp TCP velocity [vx, vy, omega].
 */
void end_effector_kinematics_calc_fw(
    const float xi[3],
    const float xid[3],
    float xi_tcp[3],
    float xid_tcp[3]);

/**
 * @brief Calculates the required robot velocity
 *        from the desired global TCP velocity.
 *
 * @param xi Robot pose [x, y, phi].
 * @param xid_tcp_des Desired TCP velocity [vx, vy].
 * @param xid_des Desired robot velocity [v, 0, omega].
 */
void end_effector_kinematics_calc_inv(
    const float xi[3],
    const float xid_tcp_des[2],
    float xid_des[3]);
