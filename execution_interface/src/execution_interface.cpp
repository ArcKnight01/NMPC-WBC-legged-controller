/**
 * This node is responsible for reading the Whole Body Controller's joint torques & passing them to the effort
 * controller (/effort_controller/commands), which applies them in Gazebo or on the robot.
 *
 * It is the last node before the motors, so it
 *   - forwards only well-formed commands: exactly 12 finite torques (the effort controller's joint order)
 *   - sends zero torques once if the WBC stops for longer than command_timeout, instead of letting the effort
 *     controller hold the last torque forever (zero torque leaves the joints limp, which is the safe failure)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <cmath>

class ExecutionInterface : public rclcpp::Node{
  public:
    ExecutionInterface() : Node( "execution_interface" ){
      RCLCPP_INFO( get_logger(), "execution_interface started" );

      // How long the WBC may be silent before the torques are zeroed (s)
      commandTimeout = declare_parameter( "command_timeout", 0.1 );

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

      // Watchdog on the steady clock: it measures real elapsed time, whether or not sim time runs
      watchdogTimer = create_wall_timer( std::chrono::milliseconds( 20 ), [this]{ onWatchdog(); } );
    }
  private:
    static constexpr std::size_t NUM_JOINTS = 12;

    double       commandTimeout;
    rclcpp::Clock steadyClock{ RCL_STEADY_TIME };
    rclcpp::Time  lastCommandTime{ 0, 0, RCL_STEADY_TIME };
    bool          isZeroed = true;     // nothing has been forwarded yet

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wbcSubscriber;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torquePublisher;
    rclcpp::TimerBase::SharedPtr watchdogTimer;

    void onWBCCommand( const std_msgs::msg::Float64MultiArray::SharedPtr msg ){
      // Only forward well-formed commands: the effort controller maps data[ i ] to its i-th joint
      if( msg->data.size() != NUM_JOINTS ){
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "WBC command has %zu torques, expected 12; ignored", msg->data.size() );
        return;
      }
      for( const double torque : msg->data ){
        if( !std::isfinite( torque ) ){
          RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "WBC command has a NaN or infinite torque; ignored" );
          return;
        }
      }

      // Generate the message to send to the torque publisher
      std_msgs::msg::Float64MultiArray torqueMsg;
      torqueMsg.data = msg->data;
      torquePublisher -> publish(torqueMsg);

      lastCommandTime = steadyClock.now();
      isZeroed        = false;
    }

    void onWatchdog(){
      // WBC silent too long: send zero torques once, so the effort controller does not hold the last command
      if( isZeroed || ( steadyClock.now() - lastCommandTime ).seconds() <= commandTimeout ){
        return;
      }

      std_msgs::msg::Float64MultiArray zeroMsg;
      zeroMsg.data.assign( NUM_JOINTS, 0.0 );
      torquePublisher -> publish(zeroMsg);
      isZeroed = true;

      RCLCPP_WARN( get_logger(), "No WBC command for %.3f s (command_timeout): sent zero torques", commandTimeout );
    }
};


int main(int argc, char ** argv)
{
  rclcpp::init( argc, argv );
  rclcpp::spin(std::make_shared<ExecutionInterface>()); // Block until Ctrl+C
  rclcpp::shutdown();
  return 0;
}
