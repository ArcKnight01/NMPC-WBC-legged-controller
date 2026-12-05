/**
 * This node is responsible for publishing a schedule of when each foot will touch the ground
 * 
*/

#include <rclcpp/rclcpp.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>
#include <vector>
#include <cmath>
#include <stdexcept>

using traversability_aware_legged_interfaces::msg::GaitSchedule;

class GaitScheduler : public rclcpp::Node{
  public:
    GaitScheduler() : Node( "gait_scheduler" ){
        RCLCPP_INFO( get_logger(), "gait_scheduler started" );

        // Load the relevant parameters from the .yaml file
        // (defaults: OCS2's trot, so a missing gait.yaml still gives a sensible gait)
        period = declare_parameter( "gait.period", 0.6 );
        dutyFactor = declare_parameter( "gait.duty_factor", 0.5 );
        phi = declare_parameter<std::vector<double>>( "gait.phi", { 0.0, 0.5, 0.5, 0.0 } );

        if( period <= 0.0 ){
            throw std::invalid_argument( "gait.period must be > 0" );
        }

        // Only the trot is implemented (diagonal pairs alternating every half period, FL + RR first), so any other
        // duty factor or phase offsets would be silently ignored: refuse them instead
        const std::vector<double> trotOffsets = { 0.0, 0.5, 0.5, 0.0 };
        bool isTrot = std::abs( dutyFactor - 0.5 ) < 1e-9 && phi.size() == trotOffsets.size();
        for( std::size_t leg = 0; isTrot && leg < phi.size(); ++leg ){
            isTrot = std::abs( phi[ leg ] - trotOffsets[ leg ] ) < 1e-9;
        }
        if( !isTrot ){
            throw std::invalid_argument( "Only the trot is implemented: gait.duty_factor must be 0.5 and gait.phi [0.0, 0.5, 0.5, 0.0] (FL FR RL RR)" );
        }
        RCLCPP_INFO( get_logger(), "gait: period %.3f s, duty factor %.2f", period, dutyFactor );

        // Publisher of the Gait Schedule
        gaitPublisher = create_publisher<GaitSchedule>( "/gait_scheduler/gait_schedule", rclcpp::QoS( 1 ).reliable() );

        // Create a timer to periodically publish the gait
        timer = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds( 0.01 ), [this]{
            onTimer();
        });
    }

  private:
    double period;
    double dutyFactor;
    std::vector<double> phi;

    rclcpp::Publisher<GaitSchedule>::SharedPtr gaitPublisher;
    rclcpp::TimerBase::SharedPtr timer;

    void onTimer(){
        // Get the curret time
        const rclcpp::Time stamp = now();
        const double tNow = stamp.seconds();

        // Wait for the clock to start
        if( tNow == 0 ){ return; }

        // Create a new message & set the header
        GaitSchedule msg;
        msg.header.stamp = stamp;
        msg.horizon = period;  
        msg.event_times.push_back( tNow );

        // Figure out which half-period (trot phase) we are in, from tNow only: even k is FL + RR, odd k is FR + RL.
        // The small epsilon makes a time exactly on a boundary (sim time lands on one every T/2) count as the new
        // phase, instead of the end of the old one, which floating-point rounding would otherwise give.
        const double    halfPeriod = period / 2.0;
        const long long k          = static_cast<long long>( std::floor( tNow / halfPeriod + 1e-9 ) );

        // Generate the current expected state
        msg.contacts.push_back( ( k % 2 == 0 ) ? GaitSchedule::TROT_FL_RR : GaitSchedule::TROT_FR_RL );

        // When the window ends
        const double tEnd = tNow + msg.horizon;

        // Go through each later phase boundary inside the window and send it; each time comes straight from its
        // index, so the current state and the boundaries always agree and nothing drifts
        for( long long index = k + 1; index * halfPeriod < tEnd; ++index ){
            msg.event_times.push_back( index * halfPeriod );
            msg.contacts.push_back( ( index % 2 == 0 ) ? GaitSchedule::TROT_FL_RR : GaitSchedule::TROT_FR_RL );
        }

        // Send it
        gaitPublisher->publish( msg );
        
    }
};


int main(int argc, char ** argv)
{
  rclcpp::init( argc, argv );
  rclcpp::spin(std::make_shared<GaitScheduler>()); // Block until Ctrl+C
  rclcpp::shutdown();
  return 0;
}
