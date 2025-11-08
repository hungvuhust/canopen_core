//    Copyright 2022 Christoph Hellmann Santos
//
//    Licensed under the Apache License, Version 2.0 (the "License");
//    you may not use this file except in compliance with the License.
//    You may obtain a copy of the License at
//
//        http://www.apache.org/licenses/LICENSE-2.0
//
//    Unless required by applicable law or agreed to in writing, software
//    distributed under the License is distributed on an "AS IS" BASIS,
//    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//    See the License for the specific language governing permissions and
//    limitations under the License.
#ifndef MASTER_NODE_HPP_
#define MASTER_NODE_HPP_

#include "canopen_core/node_interfaces/node_canopen_master.hpp"
#include <rclcpp/rclcpp.hpp>

namespace ros2_canopen {
/**
 * @brief Canopen Master Interface
 *
 * This class provides the interface that all master's that are loaded
 * by the device container need to implement.
 */
class CanopenMasterInterface {
public:
  /**
   * @brief Initialise the master
   *
   * This function should initialise the master's functionality.
   * It will be called by the device container after the node was
   * added to the ros executor.
   */
  virtual void                                        init()         = 0;
  /**
   * @brief Shutdown the driver
   *
   * This function should shutdown all functionality and make sure that
   * the master will exit cleanly. It will be called by the device container
   * before exiting.
   *
   */
  virtual void                                        shutdown()     = 0;
  /**
   * @brief Get the master object
   *
   * This function should return the lely master object. It should
   * throw a ros2_canopen::MasterException if the master object
   * was not yet set.
   *
   * @return std::shared_ptr<lely::canopen::AsyncMaster>
   */
  virtual std::shared_ptr<lely::canopen::AsyncMaster> get_master()   = 0;
  /**
   * @brief Get the executor object
   *
   * This function gets the lely executor object. It should throw
   * a ros2_canopen::MasterException if the executor object is not
   * yet instantiated.
   *
   * @return std::shared_ptr<lely::ev::Executor>
   */
  virtual std::shared_ptr<lely::ev::Executor>         get_executor() = 0;

  /**
   * @brief Get the node base interface object
   *
   * This function should return the NodeBaseInterface of the associated
   * ROS node. This is used by device container to add the master to the
   * ros executor.
   *
   * @return rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
   */
  virtual rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
  get_node_base_interface() = 0;

  /**
   * @brief Check whether the node is a lifecycle node
   *
   * @return true
   * @return false
   */
  virtual bool is_lifecycle() = 0;
};

/**
 * @brief Canopen Master
 *
 * This class implements the Canopen Master Interface and is derived
 * from rclcpp::Node. All unmanaged master nodes should inherit from
 * this class.
 *
 */
class CanopenMaster : public CanopenMasterInterface, public rclcpp::Node {
public:
  std::shared_ptr<node_interfaces::NodeCanopenMasterInterface>
      node_canopen_master_;
  explicit CanopenMaster(
      const rclcpp::NodeOptions &node_options = rclcpp::NodeOptions())
      : rclcpp::Node("canopen_master", node_options) {
  }
  /**
   * @brief Initialises the driver
   *
   * This function initialises the driver. It is called by the
   * device container after adding the node to the ros executor.
   * This function uses the NodeCanopenMasterInterface. It will
   * call init(), configure() and activate(). If this function
   * does not throw, the driver is successfully initialised and
   * ready to be used.
   *
   */
  virtual void init() override;

  /**
   * @brief Shuts the master down
   *
   * This function is called by the device container before exiting,
   * it should enable a clean exit of the master and especially join
   * all threads. It will call the shutdown() function of the
   * NodeCanopenMasterInterface object associated with this class.
   */
  virtual void shutdown() override;

  /**
   * @brief Get the master object
   *
   * This function should return the lely master object. It should
   * throw a ros2_canopen::MasterException if the master object
   * was not yet set.
   *
   * @return std::shared_ptr<lely::canopen::AsyncMaster>
   */
  virtual std::shared_ptr<lely::canopen::AsyncMaster> get_master() override;
  /**
   * @brief Get the executor object
   *
   * This function gets the lely executor object. It should throw
   * a ros2_canopen::MasterException if the executor object is not
   * yet instantiated.
   *
   * @return std::shared_ptr<lely::ev::Executor>
   */
  virtual std::shared_ptr<lely::ev::Executor>         get_executor() override;
  /**
   * @brief Get the node base interface object
   *
   * This function should return the NodeBaseInterface of the associated
   * ROS node. This is used by device container to add the master to the
   * ros executor.
   *
   * @return rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
   */
  virtual rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
  get_node_base_interface() override {
    return rclcpp::Node::get_node_base_interface();
  }
  /**
   * @brief Check whether the node is a lifecycle node
   *
   * @return false
   */
  virtual bool is_lifecycle() { return false; }
};

} // namespace ros2_canopen

#endif
