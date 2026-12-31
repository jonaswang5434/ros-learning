#include "motor_control.h"

#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/pulse_cnt.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "bdc_motor.h"

#define CONTROL_PERIOD_MS 10
#define COMMAND_TIMEOUT_US 500000
#define ANGLE_TOLERANCE_COUNTS 2

#define BDC_MCPWM_TIMER_RESOLUTION_HZ 10000000
#define BDC_MCPWM_FREQ_HZ 25000
#define BDC_MCPWM_GPIO_A 15
#define BDC_MCPWM_GPIO_B 16
#define BDC_ENCODER_GPIO_A 10
#define BDC_ENCODER_GPIO_B 9
#define BDC_ENCODER_PCNT_HIGH_LIMIT 1000
#define BDC_ENCODER_PCNT_LOW_LIMIT -1000
#define ENCODER_COUNTS_PER_OUTPUT_REV 440.0f

#define MOTOR_MIN_PWM 70
#define MOTOR_MAX_PWM 300
#define ANGLE_TO_SPEED_KP 2.0f
#define SPEED_TO_PWM_KP 80.0f
#define SPEED_TO_PWM_KI 20.0f
#define SPEED_INTEGRAL_MAX 200.0f

static const char *TAG = "motor_control";
static bdc_motor_handle_t motor;
static pcnt_unit_handle_t encoder;
static portMUX_TYPE motor_state_mux = portMUX_INITIALIZER_UNLOCKED;
static mico_motor_interfaces__msg__DualMotorCommand target_command;
static mico_motor_interfaces__msg__DualMotorStatus motor_status;
static int64_t last_command_time_us;
static bool received_command;

static esp_err_t initialize_hardware(void)
{
	const bdc_motor_config_t motor_config = {
		.pwm_freq_hz = BDC_MCPWM_FREQ_HZ,
		.pwma_gpio_num = BDC_MCPWM_GPIO_A,
		.pwmb_gpio_num = BDC_MCPWM_GPIO_B,
	};
	const bdc_motor_mcpwm_config_t mcpwm_config = {
		.group_id = 0,
		.resolution_hz = BDC_MCPWM_TIMER_RESOLUTION_HZ,
	};
	ESP_RETURN_ON_ERROR(
		bdc_motor_new_mcpwm_device(&motor_config, &mcpwm_config, &motor),
		TAG, "Failed to initialize motor driver");

	const pcnt_unit_config_t unit_config = {
		.high_limit = BDC_ENCODER_PCNT_HIGH_LIMIT,
		.low_limit = BDC_ENCODER_PCNT_LOW_LIMIT,
		.flags.accum_count = true,
	};
	ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_config, &encoder), TAG,
		"Failed to initialize encoder");

	const pcnt_glitch_filter_config_t filter_config = {
		.max_glitch_ns = 1000,
	};
	ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(encoder, &filter_config),
		TAG, "Failed to configure encoder glitch filter");

	pcnt_channel_handle_t channel_a = NULL;
	const pcnt_chan_config_t channel_a_config = {
		.edge_gpio_num = BDC_ENCODER_GPIO_A,
		.level_gpio_num = BDC_ENCODER_GPIO_B,
	};
	ESP_RETURN_ON_ERROR(pcnt_new_channel(encoder, &channel_a_config, &channel_a),
		TAG, "Failed to configure encoder channel A");

	pcnt_channel_handle_t channel_b = NULL;
	const pcnt_chan_config_t channel_b_config = {
		.edge_gpio_num = BDC_ENCODER_GPIO_B,
		.level_gpio_num = BDC_ENCODER_GPIO_A,
	};
	ESP_RETURN_ON_ERROR(pcnt_new_channel(encoder, &channel_b_config, &channel_b),
		TAG, "Failed to configure encoder channel B");

	ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(
		channel_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
		PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG,
		"Failed to configure encoder channel A edges");
	ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(
		channel_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
		PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG,
		"Failed to configure encoder channel A levels");
	ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(
		channel_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
		PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG,
		"Failed to configure encoder channel B edges");
	ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(
		channel_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
		PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG,
		"Failed to configure encoder channel B levels");
	ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(
		encoder, BDC_ENCODER_PCNT_HIGH_LIMIT), TAG,
		"Failed to configure encoder upper watch point");
	ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(
		encoder, BDC_ENCODER_PCNT_LOW_LIMIT), TAG,
		"Failed to configure encoder lower watch point");
	ESP_RETURN_ON_ERROR(pcnt_unit_enable(encoder), TAG,
		"Failed to enable encoder");
	ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(encoder), TAG,
		"Failed to clear encoder count");
	ESP_RETURN_ON_ERROR(pcnt_unit_start(encoder), TAG,
		"Failed to start encoder");
	ESP_RETURN_ON_ERROR(bdc_motor_enable(motor), TAG,
		"Failed to enable motor driver");
	return ESP_OK;
}

static void motor_control_task(void *arg)
{
	(void)arg;
	int current_count = 0;
	int previous_count = 0;
	ESP_ERROR_CHECK(pcnt_unit_get_count(encoder, &previous_count));
	int64_t previous_time_us = esp_timer_get_time();
	float speed_integral = 0.0f;
	int last_direction = 0;

	while (true) {
		vTaskDelay(pdMS_TO_TICKS(CONTROL_PERIOD_MS));

		const int64_t now_us = esp_timer_get_time();
		const float elapsed_s = (now_us - previous_time_us) / 1000000.0f;
		if (elapsed_s <= 0.0f) {
			continue;
		}
		ESP_ERROR_CHECK(pcnt_unit_get_count(encoder, &current_count));
		const int count_delta = current_count - previous_count;
		const float current_speed =
			(count_delta * 2.0f * (float)M_PI) /
			(ENCODER_COUNTS_PER_OUTPUT_REV * elapsed_s);
		const float current_angle =
			current_count * 2.0f * (float)M_PI /
			ENCODER_COUNTS_PER_OUTPUT_REV;

		mico_motor_interfaces__msg__DualMotorCommand target;
		bool has_command;
		int64_t command_time_us;
		portENTER_CRITICAL(&motor_state_mux);
		target = target_command;
		has_command = received_command;
		command_time_us = last_command_time_us;
		portEXIT_CRITICAL(&motor_state_mux);

		const bool command_timeout = !has_command ||
			(now_us - command_time_us > COMMAND_TIMEOUT_US);
		const bool enabled = !command_timeout && target.motor1.enable;
		const double target_count_value =
			(double)target.motor1.target_angle *
			ENCODER_COUNTS_PER_OUTPUT_REV / (2.0 * M_PI);
		const int target_count = (int)lround(target_count_value);
		const int64_t position_error =
			(int64_t)target_count - current_count;

		if (!enabled || target.motor1.target_speed <= 0.0f ||
			llabs(position_error) <= ANGLE_TOLERANCE_COUNTS) {
			ESP_ERROR_CHECK(bdc_motor_coast(motor));
			speed_integral = 0.0f;
			last_direction = 0;
		} else {
			const float error_rad =
				position_error * 2.0f * (float)M_PI /
				ENCODER_COUNTS_PER_OUTPUT_REV;
			const float desired_speed = copysignf(
				fminf(fabsf(error_rad) * ANGLE_TO_SPEED_KP,
					target.motor1.target_speed),
				error_rad);
			const int direction = (desired_speed > 0.0f) ? 1 : -1;
			if (direction != last_direction) {
				ESP_ERROR_CHECK(bdc_motor_coast(motor));
				ESP_ERROR_CHECK(direction > 0 ?
					bdc_motor_forward(motor) : bdc_motor_reverse(motor));
				last_direction = direction;
				speed_integral = 0.0f;
			}

			const float speed_error =
				fabsf(desired_speed) - fabsf(current_speed);
			speed_integral = fminf(fmaxf(
				speed_integral + SPEED_TO_PWM_KI * speed_error * elapsed_s,
				-SPEED_INTEGRAL_MAX), SPEED_INTEGRAL_MAX);
			float pwm = SPEED_TO_PWM_KP * speed_error + speed_integral;
			pwm = fminf(fmaxf(pwm, MOTOR_MIN_PWM), MOTOR_MAX_PWM);
			ESP_ERROR_CHECK(bdc_motor_set_speed(motor, (uint32_t)pwm));
		}

		portENTER_CRITICAL(&motor_state_mux);
		motor_status.motor1.current_angle = current_angle;
		motor_status.motor1.current_speed = current_speed;
		motor_status.motor1.enabled = enabled;
		motor_status.motor2.current_angle = 0.0f;
		motor_status.motor2.current_speed = 0.0f;
		motor_status.motor2.enabled = false;
		motor_status.command_timeout = command_timeout;
		portEXIT_CRITICAL(&motor_state_mux);

		previous_count = current_count;
		previous_time_us = now_us;
	}
}

esp_err_t motor_control_init(void)
{
	ESP_RETURN_ON_ERROR(initialize_hardware(), TAG,
		"Failed to initialize motor control hardware");
	if (xTaskCreate(motor_control_task, "motor_control", 4096, NULL, 6, NULL)
		!= pdPASS) {
		ESP_ERROR_CHECK(bdc_motor_disable(motor));
		return ESP_ERR_NO_MEM;
	}
	return ESP_OK;
}

esp_err_t motor_control_set_command(
	const mico_motor_interfaces__msg__DualMotorCommand *command)
{
	if (command == NULL ||
		!isfinite(command->motor1.target_speed) ||
		!isfinite(command->motor1.target_angle) ||
		!isfinite(command->motor2.target_speed) ||
		!isfinite(command->motor2.target_angle) ||
		command->motor1.target_speed < 0.0f ||
		command->motor2.target_speed < 0.0f) {
		return ESP_ERR_INVALID_ARG;
	}

	const double target_count =
		(double)command->motor1.target_angle *
		ENCODER_COUNTS_PER_OUTPUT_REV / (2.0 * M_PI);
	if (!isfinite(target_count) || target_count < INT_MIN ||
		target_count > INT_MAX) {
		return ESP_ERR_INVALID_ARG;
	}
	if (command->motor2.enable) {
		ESP_LOGW(TAG, "Motor2 is not configured; its command will be ignored");
	}

	portENTER_CRITICAL(&motor_state_mux);
	target_command = *command;
	last_command_time_us = esp_timer_get_time();
	received_command = true;
	portEXIT_CRITICAL(&motor_state_mux);
	return ESP_OK;
}

void motor_control_get_status(
	mico_motor_interfaces__msg__DualMotorStatus *status)
{
	portENTER_CRITICAL(&motor_state_mux);
	*status = motor_status;
	portEXIT_CRITICAL(&motor_state_mux);
}
