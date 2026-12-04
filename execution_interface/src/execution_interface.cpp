/**
 * This node is responsible for reading from the Whole Body Controller & passing torque values directly to the OCS2 simulatioj in Gazebo
 * 
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

class ExecutionInterface : public rclcpp::Node{
  public:
    ExecutionInterface() : Node( "execution_interface" ){
      RCLCPP_INFO( get_logger(), "execution_interface started" );

      // // Joint State Subscriber
      // jointSubscriber = create_subscription<sensor_msgs::msg::JointState>( "/joint_states", rclcpp::QoS( 10 ).reliable(), 
      //   [this](const sensor_msgs::msg::JointState::SharedPtr msg ){
      //     jointCallback(msg);
      //   }
      // );

      // Publisher of Torques to Robot
      torquePublisher = create_publisher<std_msgs::msg::Float64MultiArray>("/effort_controller/commands", 10);

      // Subscriber from WBC
      wbcSubscriber = create_subscription<std_msgs::msg::Float64MultiArray>("/ctrl_msgs/torque_output", rclcpp::QoS( 1 ).best_effort(), 
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg ){ onWBCCommand(msg);} );
    }
  private:
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wbcSubscriber;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torquePublisher;
    
    void onWBCCommand( const std_msgs::msg::Float64MultiArray::SharedPtr msg ){
      
      // Generate the message to send to the torque publisher
      std_msgs::msg::Float64MultiArray torqueMsg;
      torqueMsg.data = msg->data;
      torquePublisher -> publish(torqueMsg);
    }
};


int main(int argc, char ** argv)
{
  rclcpp::init( argc, argv );
  rclcpp::spin(std::make_shared<ExecutionInterface>()); // Block until Ctrl+C
  rclcpp::shutdown();
  return 0;
}
