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

      // Joint State Subscriber
      jointSubscriber = create_subscription<sensor_msgs::msg::JointState>( "/joint_states", rclcpp::QoS( 10 ).reliable(), 
        [this](const sensor_msgs::msg::JointState::SharedPtr msg ){
          jointCallback(msg);
        }
      );

      // Publisher of Torques to Robot
      torquePublisher = create_publisher<std_msgs::msg::Float64MultiArray>("/effort_controller/commands", 10);

    }
  private:
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSubscriber;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torquePublisher;
    
    void jointCallback( const sensor_msgs::msg::JointState::SharedPtr msg ){
      if( msg->position.size() > 0){
        RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 500, "%s: %.3f", msg->name[0].c_str(), msg->position[0] );
      }

      // Generate the message to send to the torque publisher
      std_msgs::msg::Float64MultiArray torqueMsg;
      torqueMsg.data = std::vector<double>(12, 0.0);
      torqueMsg.data[2] = -5.0;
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
