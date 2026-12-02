/**
 * @file    micro_ros_link.h
 * @brief   Shared start-up of the micro-ROS example tasks: Wi-Fi, agent, session and node.
 *
 * @details Every micro-ROS example (micro_ros_task, micro_ros_image_task, micro_ros_cmd_task)
 *          begins the same way, so the sequence lives here once:
 *            1. connect to the Wi-Fi network (credentials from Kconfig);
 *            2. wait until the micro-ROS agent answers;
 *            3. create the micro-ROS session and one node;
 *            4. synchronize the clock with the agent.
 *
 * @note    The precompiled library (components/micro_ros) supports ONE session and ONE node,
 *          and rcl is not thread-safe. Therefore only one micro-ROS example task can run at a
 *          time: main.c refuses to compile if two of them are enabled.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#ifndef MICRO_ROS_LINK_H_
#define MICRO_ROS_LINK_H_

#include <stdbool.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>

/**
 * @brief Stack of the micro-ROS tasks, in bytes.
 * @note  The rcl/rclc initialization does not fit in the small stack used by the other example
 *        tasks.
 */
#define MICRO_ROS_TASK_STACK_SIZE   16384

/** @brief Everything a micro-ROS task needs after @ref micro_ros_link_open succeeded. */
typedef struct {
    rcl_allocator_t allocator;  /**< Default rcl allocator (heap). */
    rclc_support_t  support;    /**< Session / context. Needed to create an executor. */
    rcl_node_t      node;       /**< The only node of the robot. Needed to create publishers and subscriptions. */
} micro_ros_link_t;

/**
 * @brief Brings the robot onto the ROS 2 graph.
 *
 * @details Blocks until Wi-Fi has an IP address and the agent answers, which can be forever if
 *          the agent is not running (a warning is logged every second). Returns false only when
 *          an rcl call fails.
 *
 * @param[out] link      Filled with the session and the node.
 * @param[in]  node_name Name of the ROS 2 node, without namespace.
 *
 * @return true when the node is ready; false on error (the caller should end its task).
 */
bool micro_ros_link_open(micro_ros_link_t *link, const char *node_name);

#endif /* MICRO_ROS_LINK_H_ */
