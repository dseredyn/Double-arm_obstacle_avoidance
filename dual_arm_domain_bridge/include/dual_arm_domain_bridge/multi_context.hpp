// Shared multi-domain context template (used by uplink bridge and downlink client)
// Core technique: multiple rclcpp Contexts within one process, each assigned a different ROS_DOMAIN
//   (InitOptions::set_domain_id, supported in Humble)
// Rule: nodes from different contexts cannot share an executor → one context, one executor, one thread
#ifndef DUAL_ARM_DOMAIN_BRIDGE__MULTI_CONTEXT_HPP_
#define DUAL_ARM_DOMAIN_BRIDGE__MULTI_CONTEXT_HPP_

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>
#include <thread>

namespace dual_arm_domain_bridge
{

// Four components of one domain: context + node + executor + spin thread
struct DomainNode
{
  std::shared_ptr<rclcpp::Context> context;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::thread spin_thread;

  void start()
  {
    spin_thread = std::thread([this]() {executor->spin();});
  }

  void join()
  {
    if (spin_thread.joinable()) {spin_thread.join();}
  }
};

// Create a node attached to the specified DOMAIN
// first_context = true initializes logging (only once per process)
inline DomainNode make_domain_node(
  const std::string & node_name, size_t domain_id, bool first_context)
{
  DomainNode d;

  rclcpp::InitOptions init_opts;
  init_opts.auto_initialize_logging(first_context);
  init_opts.set_domain_id(domain_id);     // [Key] DDS domain of this context
  init_opts.shutdown_on_signal = true;    // Ctrl+C → shut down context → executor returns

  d.context = std::make_shared<rclcpp::Context>();
  d.context->init(0, nullptr, init_opts);

  rclcpp::NodeOptions node_opts;
  node_opts.context(d.context);
  d.node = std::make_shared<rclcpp::Node>(node_name, node_opts);

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = d.context;
  d.executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(exec_opts);
  d.executor->add_node(d.node);
  return d;
}

}  // namespace dual_arm_domain_bridge

#endif  // DUAL_ARM_DOMAIN_BRIDGE__MULTI_CONTEXT_HPP_
