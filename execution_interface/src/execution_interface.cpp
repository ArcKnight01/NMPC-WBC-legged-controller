/**
 * This node is responsible for reading the Whole Body Controller's joint torques & passing them to the effort
 * controller (/effort_controller/commands), which applies them in Gazebo or on the robot.
 *
 * It is the last node before the motors, so it
 *   - forwards only well-formed commands: exactly 12 finite torques (the effort controller's joint order)
 *   - sends zero torques once if the WBC stops for longer than command_timeout, instead of letting the effort
 *     controller hold the last torque forever (zero torque leaves the joints limp, which is the safe failure)
 *
 * The Go2 hardware (gz_quadruped_hardware, and the Unitree SDK hardware) applies, per joint,
 *     tau = tau_cmd + kp ( q_cmd - q ) + kd ( qdot_cmd - qdot )
 * so with each torque it also sends kp = 0, kd = joint_damping and qdot_cmd = the WBC's planned joint rate
 * (ctrl_msgs/joint_velocity_reference, published just before the torque) to the kp, kd and velocity forward
 * controllers. This is the joint damping of legubiao's StateOCS2 (kp 0, kd default_kd, vel_des). Sending kp = 0 also
 * clears the stand gains a previous controller left in the hardware (they otherwise keep pulling the legs to the stand
 * pose). joint_damping 0 is torque only. Without a fresh reference, qdot_cmd is 0; on the watchdog, the torque and
 * qdot_cmd are zeroed and kd stays (damped limp).
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

class ExecutionInterface : public rclcpp::Node{
  public:
    ExecutionInterface() : Node( "execution_interface" ){
      RCLCPP_INFO( get_logger(), "execution_interface started" );

      // How long the WBC may be silent before the torques are zeroed (s)
      commandTimeout = declare_parameter( "command_timeout", 0.1 );
      // Joint damping kd of the hardware PD law, N m s/rad; 0 = torque only (kp is always sent as 0)
      jointDamping   = declare_parameter( "joint_damping", 0.0 );
      if( !std::isfinite( jointDamping ) || jointDamping < 0.0 ){
        throw std::invalid_argument( "joint_damping must be finite and non-negative" );
      }

      // // Joint State Subscriber
      // jointSubscriber = create_subscription<sensor_msgs::msg::JointState>( "/joint_states", rclcpp::QoS( 10 ).reliable(),
      //   [this](const sensor_msgs::msg::JointState::SharedPtr msg ){
      //     jointCallback(msg);
      //   }
      // );

      // Publisher of Torques to Robot
      torquePublisher = create_publisher<std_msgs::msg::Float64MultiArray>("/effort_controller/commands", 10);
      // Publishers of the hardware PD terms (forward command controllers on the velocity, kp and kd interfaces)
      velocityPublisher = create_publisher<std_msgs::msg::Float64MultiArray>("/velocity_controller/commands", 10);
      kpPublisher       = create_publisher<std_msgs::msg::Float64MultiArray>("/kp_controller/commands", 10);
      kdPublisher       = create_publisher<std_msgs::msg::Float64MultiArray>("/kd_controller/commands", 10);
      // Planned joint rates of each WBC torque, published by the WBC just before the torque
      referenceSubscriber = create_subscription<std_msgs::msg::Float64MultiArray>("/ctrl_msgs/joint_velocity_reference", rclcpp::QoS( 1 ).best_effort(),
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg ){ onVelocityReference(msg);} );

      // Subscriber from WBC
      wbcSubscriber = create_subscription<std_msgs::msg::Float64MultiArray>("/ctrl_msgs/torque_output", rclcpp::QoS( 1 ).best_effort(),
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg ){ onWBCCommand(msg);} );

      // Watchdog on the steady clock: it measures real elapsed time, whether or not sim time runs
      watchdogTimer = create_wall_timer( std::chrono::milliseconds( 20 ), [this]{ onWatchdog(); } );
    }
  private:
    static constexpr std::size_t NUM_JOINTS = 12;

    double       commandTimeout;
    double       jointDamping;
    std::vector<double> velocityReference;   // planned joint rates since the last torque; empty = none
    rclcpp::Clock steadyClock{ RCL_STEADY_TIME };
    rclcpp::Time  lastCommandTime{ 0, 0, RCL_STEADY_TIME };
    bool          isZeroed = true;     // nothing has been forwarded yet

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wbcSubscriber;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torquePublisher;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocityPublisher;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr kpPublisher;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr kdPublisher;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr referenceSubscriber;

    static std_msgs::msg::Float64MultiArray makeArray( const std::vector<double> & values ){
      std_msgs::msg::Float64MultiArray message;
      message.data = values;
      return message;
    }

    void publishJointGains( const std::vector<double> & velocities ){
      // kp = 0 always; kd = joint_damping; qdot_cmd = the planned joint rates (zeros without a reference)
      velocityPublisher->publish( makeArray( velocities ) );
      kpPublisher->publish( makeArray( std::vector<double>( NUM_JOINTS, 0.0 ) ) );
      kdPublisher->publish( makeArray( std::vector<double>( NUM_JOINTS, jointDamping ) ) );
    }

    void onVelocityReference( const std_msgs::msg::Float64MultiArray::SharedPtr msg ){
      // keep a well-formed reference until the next torque pairs with it
      if( msg->data.size() != NUM_JOINTS ){
        return;
      }
      for( const double rate : msg->data ){
        if( !std::isfinite( rate ) ){
          return;
        }
      }
      velocityReference = msg->data;
    }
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
      publishJointGains( velocityReference.empty() ? std::vector<double>( NUM_JOINTS, 0.0 ) : velocityReference );
      velocityReference.clear();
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
      publishJointGains( std::vector<double>( NUM_JOINTS, 0.0 ) );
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
