/**
 * @file config.c
 * @brief Configuration constants for the robot system.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 *
 * @warning DO NOT add any other content besides #define statements to this file.
 * This file is intended to be included only in main.c to provide configuration constants.
 * DO NOT include this file in other source files besides main.c.
 *
 * @todo Replace these constants to match your specific robot.
 */

#pragma once

// Safety system configuration constants
#define SAFETY_SYSTEM_TASK_PERIOD_MS 1     /**< Safety system task period [ms] */
#define SAFETY_SYSTEM_EVENT_QUEUE_LENGTH 3 /**< Safety system event queue length [-] */

// I2C master configuration constants
#define I2C_MASTER_SCL_IO 33 /**< GPIO pin for I2C master SCL */
#define I2C_MASTER_SDA_IO 32 /**< GPIO pin for I2C master SDA */

// UPD interface configuration constants
#define UPD_INTERFACE_HOSTNAME "robot_1"     /**< Hostname for the ESP32 on the network */
#define UPD_INTERFACE_UDP_PORT 3333          /**< UDP port for communication */
#define UPD_INTERFACE_TASK_PERIOD_MS 20      /**< Network task period [ms] */
#define UPD_INTERFACE_TELEMETRY_QUEUE_LEN 64 /**< Length of the telemetry queue [-] */

// Encoder driver configuration constantsö
#define ENCODER_DRIVER_ENC_A_PPR 16.0f /**< Encoder A pulses per revolution */
#define ENCODER_DRIVER_ENC_B_PPR 16.0f /**< Encoder B pulses per revolution */

// Motor driver configuration constants
#define MOTOR_DRIVER_BUS_VOLTAGE_UPDATE_PERIOD_MS 10000 /**< Bus voltage update period [ms] */
#define MOTOR_DRIVER_MIN_BUS_VOLTAGE 5.0f               /**< Minimum bus voltage [V] */
#define MOTOR_DRIVER_MOTOR_A_FREE_SPIN false            /**< Motor A free spin configuration */
#define MOTOR_DRIVER_MOTOR_B_FREE_SPIN false            /**< Motor B free spin configuration */

// Control system configuration constants
#define CONTROL_SYSTEM_TASK_PERIOD_MS 5                                               /**< Control system task period [ms] */
#define CONTROL_SYSTEM_TASK_PERIOD_S ((float)CONTROL_SYSTEM_TASK_PERIOD_MS / 1000.0f) /**< Control system task period [s] */

// Sequencer configuration constants
#define SEQUENCER_TASK_PERIOD_MS 100 /**< Sequencer task period [ms] */

// Motor model configuration constants
#define MOTOR_MODEL_TRANSMISSION_RATIO 33.0f         /**< Motor transmission ratio [- or 1/m] */
#define MOTOR_MODEL_ARMATURE_RESISTANCE 8.0f         /**< Motor armature resistance [Ohm] */
#define MOTOR_MODEL_MOTOR_CONSTANT 0.00844f          /**< Motor constant [Nm/A] */
#define MOTOR_MODEL_MAX_TORQUE_INTERMITTENT 0.00459f /**< Maximum intermittent input shaft torque [Nm] */
#define MOTOR_MODEL_MAX_VELOCITY 523.60f             /**< Maximum input shaft velocity [rad/s] */
#define MOTOR_MODEL_INVERT_DIRECTION false           /**< Flag to indicate if the motor direction should be inverted */

// PD-Regler für ein frei drehendes Rad
#define PD_CONTROLLER_KP 4200.0f
#define PD_CONTROLLER_KD 90.0f

// PI-Regler für ein einzelnes Rad
#define PI_CONTROLLER_KP 86.96f
#define PI_CONTROLLER_KI 3857.88f
#define PI_CONTROLLER_INTEGRAL_LIMIT 0.1f

// Radträgheit plus auf die Radachse umgerechnete Rotorträgheit [kg*m^2]
#define PD_CONTROLLER_INERTIA 0.000094052f

// Kinematics configuration constants
#define KINEMATICS_WHEEL_DISTANCE_M 0.155f /**< Distance between the wheels [m] */

// Cartesian position controller configuration
#define POSITION_CONTROLLER_K1 1.0f
#define POSITION_CONTROLLER_K2 1.5f
#define POSITION_CONTROLLER_K3 1.0f

#define POSITION_CONTROLLER_POSITION_TOLERANCE 0.02f    // [m]
#define POSITION_CONTROLLER_ORIENTATION_TOLERANCE 0.05f // [rad]

#define POSITION_CONTROLLER_MAX_LINEAR_VELOCITY_X 0.10f // [m/s]
#define POSITION_CONTROLLER_MAX_ANGULAR_VELOCITY 1.0f   // [rad/s]
