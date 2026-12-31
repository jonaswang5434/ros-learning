#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <std_msgs/msg/int32.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <rmw_microros/rmw_microros.h>
#endif

#define RCCHECK(fn) do { \
	rcl_ret_t temp_rc = fn; \
	if (temp_rc != RCL_RET_OK) { \
		ESP_LOGE(TAG, "Failed status on line %d: %d", __LINE__, (int)temp_rc); \
		vTaskDelete(NULL); \
		return; \
	} \
} while (0)

#define RCSOFTCHECK(fn) do { \
	rcl_ret_t temp_rc = fn; \
	if (temp_rc != RCL_RET_OK) { \
		ESP_LOGW(TAG, "Failed status on line %d: %d", __LINE__, (int)temp_rc); \
	} \
} while (0)

#define PUBLISH_PERIOD_MS 1000
#define AGENT_PING_TIMEOUT_MS 1000
#define AGENT_RETRY_DELAY_MS 2000

static const char *TAG = "int32_sub_pub";
static rcl_publisher_t publisher;
static rcl_subscription_t subscriber;
static std_msgs__msg__Int32 send_msg;
static std_msgs__msg__Int32 recv_msg;

static void timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
	(void)last_call_time;
	if (timer == NULL) {
		return;
	}

	RCSOFTCHECK(rcl_publish(&publisher, &send_msg, NULL));
	printf("Sent: %d\n", (int)send_msg.data);
	send_msg.data++;
}

static void subscription_callback(const void *msgin)
{
	if (msgin == NULL) {
		return;
	}

	const std_msgs__msg__Int32 *msg = msgin;
	printf("Received: %d\n", (int)msg->data);
}

static void micro_ros_task(void *arg)
{
	(void)arg;
	rcl_allocator_t allocator = rcl_get_default_allocator();
	rclc_support_t support;

	rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
	RCCHECK(rcl_init_options_init(&init_options, allocator));

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
	rmw_init_options_t *rmw_options =
		rcl_init_options_get_rmw_init_options(&init_options);
	RCCHECK(rmw_uros_options_set_udp_address(
		CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));

	ESP_LOGI(TAG, "Waiting for micro-ROS Agent at %s:%s",
		CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
	while (rmw_uros_ping_agent_options(
			AGENT_PING_TIMEOUT_MS, 1, rmw_options) != RMW_RET_OK) {
		ESP_LOGW(TAG, "Agent unavailable at %s:%s; retrying",
			CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
		vTaskDelay(pdMS_TO_TICKS(AGENT_RETRY_DELAY_MS));
	}
	ESP_LOGI(TAG, "micro-ROS Agent is reachable");
#endif

	RCCHECK(rclc_support_init_with_options(
		&support, 0, NULL, &init_options, &allocator));

	rcl_node_t node = rcl_get_zero_initialized_node();
	RCCHECK(rclc_node_init_default(
		&node, "int32_publisher_subscriber_rclc", "", &support));

	RCCHECK(rclc_publisher_init_default(
		&publisher,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
		"int32_publisher"));

	RCCHECK(rclc_subscription_init_default(
		&subscriber,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
		"int32_subscriber"));

	if (!std_msgs__msg__Int32__init(&send_msg) ||
		!std_msgs__msg__Int32__init(&recv_msg)) {
		ESP_LOGE(TAG, "Failed to initialize Int32 messages");
		vTaskDelete(NULL);
		return;
	}

	rcl_timer_t timer = rcl_get_zero_initialized_timer();
	RCCHECK(rclc_timer_init_default2(
		&timer,
		&support,
		RCL_MS_TO_NS(PUBLISH_PERIOD_MS),
		timer_callback,
		true));

	rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
	RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
	RCCHECK(rclc_executor_set_timeout(&executor, RCL_MS_TO_NS(1000)));
	RCCHECK(rclc_executor_add_timer(&executor, &timer));
	RCCHECK(rclc_executor_add_subscription(
		&executor, &subscriber, &recv_msg, &subscription_callback, ON_NEW_DATA));

	send_msg.data = 0;
	ESP_LOGI(TAG,
		"Ready: publish /int32_publisher, subscribe /int32_subscriber");
	while (true) {
		RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
		vTaskDelay(pdMS_TO_TICKS(100));
	}
}

void app_main(void)
{
#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN) || defined(CONFIG_MICRO_ROS_ESP_NETIF_ENET)
	ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif

	if (xTaskCreate(
			micro_ros_task,
			"uros_task",
			CONFIG_MICRO_ROS_APP_STACK,
			NULL,
			CONFIG_MICRO_ROS_APP_TASK_PRIO,
			NULL) != pdPASS) {
		ESP_LOGE(TAG, "Failed to create micro-ROS task");
	}
}
