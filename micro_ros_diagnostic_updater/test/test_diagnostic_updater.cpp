// Copyright (c) 2020 - for information on the respective copyright owner
// see the NOTICE file and/or the repository
// https://github.com/micro-ROS/micro_ros_diagnostics.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <stdio.h>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>

extern "C"
{
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include "micro_ros_diagnostic_updater/micro_ros_diagnostic_updater.h"
}

static int diagnostic_mockup_counter_0 = 0;
static int diagnostic_mockup_counter_1 = 0;

typedef struct diagnostic_mockup_context_t
{
  int value;
  int calls;
} diagnostic_mockup_context_t;

rcl_ret_t
update_function_mockup_0(
  diagnostic_value_t values[MICRO_ROS_DIAGNOSTIC_UPDATER_MAX_VALUES_PER_TASK],
  uint8_t * number_of_values)
{
  ++diagnostic_mockup_counter_0;

  *number_of_values = 1;

  rclc_diagnostic_value_set_int(&values[0], 17);
  rclc_diagnostic_value_set_level(
    &values[0],
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticStatus__OK);

  return RCL_RET_OK;
}

rcl_ret_t
update_function_mockup_1(
  diagnostic_value_t values[MICRO_ROS_DIAGNOSTIC_UPDATER_MAX_VALUES_PER_TASK],
  uint8_t * number_of_values)
{
  ++diagnostic_mockup_counter_1;

  *number_of_values = 1;
  rclc_diagnostic_value_set_int(&values[0], 42);
  rclc_diagnostic_value_set_level(
    &values[0],
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticStatus__STALE);

  return RCL_RET_OK;
}

rcl_ret_t
update_function_mockup_with_context(
  diagnostic_value_t values[MICRO_ROS_DIAGNOSTIC_UPDATER_MAX_VALUES_PER_TASK],
  uint8_t * number_of_values,
  void * context)
{
  diagnostic_mockup_context_t * task_context =
    static_cast<diagnostic_mockup_context_t *>(context);
  ++task_context->calls;

  *number_of_values = 1;
  rclc_diagnostic_value_set_int(&values[0], task_context->value);

  return RCL_RET_OK;
}

TEST(TestDiagnosticUpdater, create_diagnostic_task) {
  diagnostic_task_t task;
  rcl_ret_t rc = rclc_diagnostic_task_init(&task, 0, 0, &update_function_mockup_0);
  EXPECT_EQ(RCL_RET_OK, rc);
  EXPECT_EQ(&update_function_mockup_0, task.function);
  EXPECT_EQ(nullptr, task.function_with_context);
  EXPECT_EQ(nullptr, task.context);
}

TEST(TestDiagnosticUpdater, create_diagnostic_task_with_context) {
  diagnostic_mockup_context_t context = {73, 0};
  diagnostic_task_t task;
  rcl_ret_t rc = rclc_diagnostic_task_init_with_context(
    &task, 0, 0, &update_function_mockup_with_context, &context);

  ASSERT_EQ(RCL_RET_OK, rc);
  EXPECT_EQ(&context, task.context);
  EXPECT_EQ(nullptr, task.function);
  EXPECT_EQ(&update_function_mockup_with_context, task.function_with_context);

  rc = rclc_diagnostic_call_task(&task);
  EXPECT_EQ(RCL_RET_OK, rc);
  EXPECT_EQ(1, context.calls);
  EXPECT_EQ(1, task.number_of_values);
  EXPECT_EQ(73, task.values[0].int_value);
}

TEST(TestDiagnosticUpdater, create_diagnostic_task_with_context_rejects_nulls) {
  diagnostic_task_t task;

  EXPECT_EQ(
    RCL_RET_INVALID_ARGUMENT,
    rclc_diagnostic_task_init_with_context(
      nullptr, 0, 0, &update_function_mockup_with_context, nullptr));
  EXPECT_EQ(
    RCL_RET_INVALID_ARGUMENT,
    rclc_diagnostic_task_init_with_context(&task, 0, 0, nullptr, nullptr));
}

TEST(TestDiagnosticUpdater, create_diagnostic_values) {
  diagnostic_value_t value;

  rclc_diagnostic_value_set_int(&value, 17);
  EXPECT_EQ(value.int_value, 17);
  EXPECT_EQ(
    value.value_type,
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticKeyValue__VALUE_INT);

  rclc_diagnostic_value_lookup(&value, 17);
  EXPECT_EQ(value.value_id, 17);
  EXPECT_EQ(
    value.value_type,
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticKeyValue__VALUE_LOOKUP);

  rclc_diagnostic_value_set_level(
    &value,
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticStatus__OK);
  EXPECT_EQ(
    value.level,
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticStatus__OK);
  rclc_diagnostic_value_set_level(
    &value,
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticStatus__WARN);
  EXPECT_EQ(
    value.level,
    micro_ros_diagnostic_msgs__msg__MicroROSDiagnosticStatus__WARN);

  rclc_diagnostic_value_lookup(&value, std::numeric_limits<uint16_t>::max());
  EXPECT_EQ(value.value_id, std::numeric_limits<uint16_t>::max());
}

TEST(TestDiagnosticUpdater, task_ids_use_full_uint16_range) {
  diagnostic_task_t task;
  const uint16_t max_id = std::numeric_limits<uint16_t>::max();

  rcl_ret_t rc = rclc_diagnostic_task_init(
    &task, max_id, max_id, &update_function_mockup_0);

  EXPECT_EQ(RCL_RET_OK, rc);
  EXPECT_EQ(max_id, task.hardware_id);
  EXPECT_EQ(max_id, task.updater_id);
}

TEST(TestDiagnosticUpdater, create_updater) {
  rclc_support_t support;
  rcl_ret_t rc;

  // node
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rc = rclc_support_init(&support, 0, nullptr, &allocator);
  const char * my_name = "test_updater_node";
  const char * my_namespace = "";
  rcl_node_t node = rcl_get_zero_initialized_node();
  rc = rclc_node_init_default(&node, my_name, my_namespace, &support);

  // executor
  rclc_executor_t executor;
  executor = rclc_executor_get_zero_initialized_executor();
  unsigned int num_handles = 1;
  rclc_executor_init(&executor, &support.context, num_handles, &allocator);

  // updater
  diagnostic_updater_t updater;
  rc = rclc_diagnostic_updater_init(&updater, &node, &executor);
  ASSERT_EQ(RCL_RET_OK, rc);
  EXPECT_TRUE(rcl_subscription_is_valid(&updater.force_update_subscriber));

  // updater
  rc = rclc_diagnostic_updater_fini(&updater, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);
  EXPECT_FALSE(rcl_subscription_is_valid(&updater.force_update_subscriber));
  rcl_reset_error();
  EXPECT_EQ(0u, executor.info.number_of_subscriptions);

  // executor, node, support
  EXPECT_EQ(RCL_RET_OK, rclc_executor_fini(&executor));
  EXPECT_EQ(RCL_RET_OK, rcl_node_fini(&node));
  EXPECT_EQ(RCL_RET_OK, rclc_support_fini(&support));
}

TEST(TestDiagnosticUpdater, updaters_have_independent_value_buffers) {
  rclc_support_t support;
  rcl_ret_t rc;

  // node
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rc = rclc_support_init(&support, 0, nullptr, &allocator);
  const char * my_name = "test_independent_updaters_node";
  const char * my_namespace = "";
  rcl_node_t node = rcl_get_zero_initialized_node();
  rc = rclc_node_init_default(&node, my_name, my_namespace, &support);

  // executor
  rclc_executor_t executor;
  executor = rclc_executor_get_zero_initialized_executor();
  unsigned int num_handles = 2;
  rclc_executor_init(&executor, &support.context, num_handles, &allocator);

  // updaters
  diagnostic_updater_t updater_0;
  diagnostic_updater_t updater_1;
  rc = rclc_diagnostic_updater_init(&updater_0, &node, &executor);
  ASSERT_EQ(RCL_RET_OK, rc);
  rc = rclc_diagnostic_updater_init(&updater_1, &node, &executor);
  ASSERT_EQ(RCL_RET_OK, rc);

  EXPECT_EQ(updater_0.key_value_buffer, updater_0.diag_status.values.data);
  EXPECT_EQ(updater_1.key_value_buffer, updater_1.diag_status.values.data);
  EXPECT_NE(updater_0.diag_status.values.data, updater_1.diag_status.values.data);
  EXPECT_EQ(
    MICRO_ROS_DIAGNOSTIC_UPDATER_MAX_VALUES_PER_TASK,
    updater_0.diag_status.values.capacity);
  EXPECT_EQ(
    MICRO_ROS_DIAGNOSTIC_UPDATER_MAX_VALUES_PER_TASK,
    updater_1.diag_status.values.capacity);

  updater_0.key_value_buffer[0].key = 17;
  updater_1.key_value_buffer[0].key = 42;
  EXPECT_EQ(17, updater_0.diag_status.values.data[0].key);
  EXPECT_EQ(42, updater_1.diag_status.values.data[0].key);

  rc = rclc_diagnostic_updater_fini(&updater_0, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);
  rc = rclc_diagnostic_updater_fini(&updater_1, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);

  // executor, node, support
  EXPECT_EQ(RCL_RET_OK, rclc_executor_fini(&executor));
  EXPECT_EQ(RCL_RET_OK, rcl_node_fini(&node));
  EXPECT_EQ(RCL_RET_OK, rclc_support_fini(&support));
}

TEST(TestDiagnosticUpdater, updater_add_tasks) {
  rclc_support_t support;
  rcl_ret_t rc;

  // node
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rc = rclc_support_init(&support, 0, nullptr, &allocator);
  const char * my_name = "test_updater_node";
  const char * my_namespace = "";
  rcl_node_t node = rcl_get_zero_initialized_node();
  rc = rclc_node_init_default(&node, my_name, my_namespace, &support);

  // executor
  rclc_executor_t executor;
  executor = rclc_executor_get_zero_initialized_executor();
  unsigned int num_handles = 1;
  rclc_executor_init(&executor, &support.context, num_handles, &allocator);

  // updater
  diagnostic_updater_t updater;
  rc = rclc_diagnostic_updater_init(&updater, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);

  diagnostic_task_t task;
  rc = rclc_diagnostic_task_init(&task, 17, 0, &update_function_mockup_0);
  EXPECT_EQ(RCL_RET_OK, rc);

  rc = rclc_diagnostic_updater_add_task(&updater, &task);
  EXPECT_EQ(RCL_RET_OK, rc);

  for (unsigned int i = 1; i < MICRO_ROS_DIAGNOSTIC_UPDATER_MAX_TASKS_PER_UPDATER; ++i) {
    rc = rclc_diagnostic_updater_add_task(&updater, &task);
    EXPECT_EQ(RCL_RET_OK, rc);
  }

  // Should exceed maximum number of tasks per updater
  rc = rclc_diagnostic_updater_add_task(&updater, &task);
  EXPECT_EQ(RCL_RET_ERROR, rc);

  // updater
  rc = rclc_diagnostic_updater_fini(&updater, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);

  // executor, node, support
  EXPECT_EQ(RCL_RET_OK, rclc_executor_fini(&executor));
  EXPECT_EQ(RCL_RET_OK, rcl_node_fini(&node));
  EXPECT_EQ(RCL_RET_OK, rclc_support_fini(&support));
}

TEST(TestDiagnosticUpdater, updater_update) {
  rclc_support_t support;
  rcl_ret_t rc;

  // node
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rc = rclc_support_init(&support, 0, nullptr, &allocator);
  const char * my_name = "test_updater_node";
  const char * my_namespace = "";
  rcl_node_t node = rcl_get_zero_initialized_node();
  rc = rclc_node_init_default(&node, my_name, my_namespace, &support);

  // executor
  rclc_executor_t executor;
  executor = rclc_executor_get_zero_initialized_executor();
  unsigned int num_handles = 1;
  rclc_executor_init(&executor, &support.context, num_handles, &allocator);

  // updater
  diagnostic_updater_t updater;
  rc = rclc_diagnostic_updater_init(&updater, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);

  diagnostic_task_t task0, task1;
  rc = rclc_diagnostic_task_init(
    &task0,
    0, 0,
    &update_function_mockup_0);
  rc = rclc_diagnostic_task_init(
    &task1,
    0, 0,
    &update_function_mockup_1);

  rc = rclc_diagnostic_updater_add_task(&updater, &task0);
  rc = rclc_diagnostic_updater_update(&updater);
  EXPECT_EQ(1, diagnostic_mockup_counter_0);

  rc = rclc_diagnostic_updater_add_task(&updater, &task1);
  rc = rclc_diagnostic_updater_update(&updater);
  rc = rclc_diagnostic_updater_update(&updater);
  EXPECT_EQ(3, diagnostic_mockup_counter_0);
  EXPECT_EQ(2, diagnostic_mockup_counter_1);
  EXPECT_EQ(RCL_RET_OK, rc);

  // updater
  rc = rclc_diagnostic_updater_fini(&updater, &node, &executor);
  EXPECT_EQ(RCL_RET_OK, rc);

  // executor, node, support
  EXPECT_EQ(RCL_RET_OK, rclc_executor_fini(&executor));
  EXPECT_EQ(RCL_RET_OK, rcl_node_fini(&node));
  EXPECT_EQ(RCL_RET_OK, rclc_support_fini(&support));
}
