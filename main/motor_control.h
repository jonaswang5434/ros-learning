#pragma once

#include <esp_err.h>
#include <mico_motor_interfaces/msg/dual_motor_command.h>
#include <mico_motor_interfaces/msg/dual_motor_status.h>

esp_err_t motor_control_init(void);
esp_err_t motor_control_set_command(
	const mico_motor_interfaces__msg__DualMotorCommand *command);
void motor_control_get_status(
	mico_motor_interfaces__msg__DualMotorStatus *status);
