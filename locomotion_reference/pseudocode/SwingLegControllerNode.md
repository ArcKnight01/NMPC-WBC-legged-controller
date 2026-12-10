# SwingLegControllerNode

[`SwingLegControllerNode.hpp`](../include/locomotion_reference/nodes/SwingLegControllerNode.hpp)

![Locomotion Reference: Swing Trajectory Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.svg)

## 1. Set up the node

$$
\mathcal N = \big(\text{parameters},\ \text{RobotKinematics}(\text{URDF}),\ \text{SwingTrajectory}(h),\ \text{publisher},\ \text{four subscriptions},\ \text{timer}\big)
$$

- Inputs: the parameters of `swing.yaml` and `geometry.yaml`.
- Outputs: the node, with its core objects, the `~/joint_positions` publisher, the subscriptions and the control timer; `std::invalid_argument` when `joint_names` does not list 12 joints, `foot_frames` does not list 4 feet, or one is not in the URDF.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::SwingLegControllerNode -->

```cpp
SwingLegControllerNode::SwingLegControllerNode( const rclcpp::NodeOptions & options ) : Node( "swing_leg_controller", options )
{


    // pseudo-code:
    // periods, swing fraction, timeout, IK settings, swing height, topics = parameters ( swing.yaml )
    // joint names ( geometry.yaml ) and foot frames, refused unless 12 and 4
    // robotKinematics = RobotKinematics( URDF, joint names, foot frames, IK settings ),  swingTrajectory = SwingTrajectory( h )
    // create the joint positions publisher, the four subscriptions and the control timer ( every control period )


    RCLCPP_INFO( get_logger(), "swing_leg_controller started" );


    // Load the parameters (swing.yaml and geometry.yaml)
    rcl_interfaces::msg::ParameterDescriptor descriptor;

    descriptor.description = "Time between control steps, s.";
    controlPeriod = declare_parameter( "control_period", DEFAULT_CONTROL_PERIOD, descriptor );

    descriptor.description = "Fraction of the swing the foot trajectory takes, after which the foot holds the foothold.";
    swingTimeFraction = declare_parameter( "swing_time_fraction", DEFAULT_SWING_TIME_FRACTION, descriptor );

    descriptor.description = "Age of any input after which nothing is published, s.";
    inputTimeout = declare_parameter( "input_timeout", DEFAULT_INPUT_TIMEOUT, descriptor );

    descriptor.description = "Inverse kinematics residual above which a foot target is reported out of reach, m.";
    inverseKinematicsWarnResidual = declare_parameter( "ik.warn_residual", DEFAULT_IK_WARN_RESIDUAL, descriptor );

    descriptor.description = "How far the foot rises above the straight line from lift-off to touchdown at mid-swing, m.";
    const double swingHeight = declare_parameter( "swing.height", DEFAULT_SWING_HEIGHT, descriptor );


    descriptor.description = "Input topic of the gait schedule.";
    const std::string gaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );

    descriptor.description = "Input topic of the footholds: [ x, y, z ] per leg, FL FR RL RR, odom frame.";
    const std::string footholdsTopic = declare_parameter( "footholds_topic", std::string( DEFAULT_FOOTHOLDS_TOPIC ), descriptor );

    descriptor.description = "Input topic of the odometry: pose in the odom frame.";
    const std::string odometryTopic = declare_parameter( "odometry_topic", std::string( DEFAULT_ODOMETRY_TOPIC ), descriptor );

    descriptor.description = "Input topic of the measured joint states.";
    const std::string jointStatesTopic = declare_parameter( "joint_states_topic", std::string( DEFAULT_JOINT_STATES_TOPIC ), descriptor );

    descriptor.description = "Output topic of the 12 joint angle references, rad, joint_names order.";
    const std::string jointPositionsTopic = declare_parameter( "joint_positions_topic", std::string( DEFAULT_JOINT_POSITIONS_TOPIC ), descriptor );


    // The robot model: the URDF (default: go2_description's), the joint order and the foot frames
    descriptor.description = "Path of the robot's URDF; empty for go2_description's urdf/robot.urdf.";
    std::string urdfPath = declare_parameter( "urdf_path", std::string( DEFAULT_URDF_PATH ), descriptor );
    if ( urdfPath.empty() )
    {
        urdfPath = ament_index_cpp::get_package_share_directory( "go2_description" ) + "/urdf/robot.urdf";
    }

    descriptor.description = "The 12 joint names, FL FR RL RR, each hip thigh calf (geometry.yaml).";
    const std::vector<std::string> jointNameList = declare_parameter<std::vector<std::string>>( "joint_names", std::vector<std::string>(), descriptor );
    if ( jointNameList.size() != NUM_JOINTS )
    {
        throw std::invalid_argument( "joint_names must list the 12 joints; is geometry.yaml loaded?" );
    }
    std::copy( jointNameList.begin(), jointNameList.end(), jointNames.begin() );

    descriptor.description = "The 4 foot frame names in the URDF, FL FR RL RR.";
    const std::vector<std::string> footFrameList = declare_parameter<std::vector<std::string>>( "foot_frames", DEFAULT_FOOT_FRAMES, descriptor );
    if ( footFrameList.size() != NUM_LEGS )
    {
        throw std::invalid_argument( "foot_frames must list the 4 feet, FL FR RL RR" );
    }
    std::array<std::string, NUM_LEGS> footFrames;
    std::copy( footFrameList.begin(), footFrameList.end(), footFrames.begin() );


    InverseKinematicsSettings inverseKinematicsSettings;

    descriptor.description = "Damped least squares Newton iterations per leg and control step.";
    inverseKinematicsSettings.maximumIterations = declare_parameter( "ik.maximum_iterations", DEFAULT_IK_MAXIMUM_ITERATIONS, descriptor );

    descriptor.description = "Inverse kinematics stops when the foot is this close to its target, m.";
    inverseKinematicsSettings.tolerance = declare_parameter( "ik.tolerance", DEFAULT_IK_TOLERANCE, descriptor );

    descriptor.description = "Damping lambda of the least squares step, m; keeps steps bounded near singularities.";
    inverseKinematicsSettings.damping = declare_parameter( "ik.damping", DEFAULT_IK_DAMPING, descriptor );


    // Core objects (ROS-free)
    robotKinematics = std::make_unique<RobotKinematics>( urdfPath, jointNames, footFrames, inverseKinematicsSettings );
    swingTrajectory = std::make_unique<SwingTrajectory>( swingHeight );

    RCLCPP_INFO( get_logger(), "Loaded the robot model from %s", urdfPath.c_str() );


    // Publisher first, since the timer callback uses it: reliable with depth 1, only the latest reference matters
    jointPositionsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( jointPositionsTopic, rclcpp::QoS( 1 ).reliable() );


    // Subscriptions: each callback only stores the latest input and when it arrived; the timer does the work.
    // Depth 1 and reliable where only the latest matters; depth 10 for the joint states, which arrive at the
    // simulation's rate and may come in bursts
    gaitScheduleSubscription = create_subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>( gaitScheduleTopic, rclcpp::QoS( 1 ).reliable(),
        std::bind( &SwingLegControllerNode::gaitScheduleCallback, this, std::placeholders::_1 ) );
    footholdsSubscription = create_subscription<std_msgs::msg::Float64MultiArray>( footholdsTopic, rclcpp::QoS( 1 ).reliable(),
        std::bind( &SwingLegControllerNode::footholdsCallback, this, std::placeholders::_1 ) );
    odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odometryTopic, rclcpp::QoS( 1 ).reliable(),
        std::bind( &SwingLegControllerNode::odometryCallback, this, std::placeholders::_1 ) );
    jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( jointStatesTopic, rclcpp::QoS( 10 ).reliable(),
        std::bind( &SwingLegControllerNode::jointStatesCallback, this, std::placeholders::_1 ) );


    // Timer on the node clock, so it follows sim time
    controlTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( controlPeriod ),
                                         std::bind( &SwingLegControllerNode::controlTimerCallback, this ) );
}
```

An empty `urdf_path` loads go2_description's `urdf/robot.urdf`.

## 2. Store the gait schedule

$$
\mathcal S \leftarrow \operatorname{convert}(m)
$$

- Inputs: $m$, the `GaitSchedule` message.
- Outputs: the stored contact schedule and its arrival time.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::gaitScheduleCallback -->

```cpp
void SwingLegControllerNode::gaitScheduleCallback( const traversability_aware_legged_interfaces::msg::GaitSchedule::SharedPtr message )
{


    // pseudo-code:
    // latestGaitSchedule = convert( message ),  arrival = now


    latestGaitSchedule = convertGaitScheduleMessageToContactSchedule( *message );
    gaitScheduleTime   = now();
}
```

Callbacks only convert and store; the timer does the work.

## 3. Store the footholds

$$
\mathbf f_i \leftarrow (m_{3i}, m_{3i+1}, m_{3i+2})
$$

- Inputs: $m$, the footholds message, 12 values, odom frame.
- Outputs: the four stored footholds (m) and their arrival time; a message without 12 values is ignored.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::footholdsCallback -->

```cpp
void SwingLegControllerNode::footholdsCallback( const std_msgs::msg::Float64MultiArray::SharedPtr message )
{


    // pseudo-code:
    // ignore the message unless it has 12 values
    // footholds = convert( message ) ( odom frame ),  arrival = now


    if ( message->data.size() != 3 * NUM_LEGS )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 2000, "Footholds message has %zu values, expected 12; ignored", message->data.size() );
        return;
    }


    footholds     = convertFootholdsMessageToFootholds( *message );
    footholdsTime = now();
}
```

Ignoring a malformed message lets the age check stop the node if no good one follows.

## 4. Store the odometry

$$
(\mathbf p, q, \mathbf v, \boldsymbol\omega) \leftarrow \operatorname{convert}(m)
$$

- Inputs: $m$, the odometry: pose in the odom frame, twist in the base frame.
- Outputs: the base state in the odom frame and its arrival time.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::odometryCallback -->

```cpp
void SwingLegControllerNode::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
{


    // pseudo-code:
    // latestOdometry = convert( message ) ( odom frame ),  arrival = now


    latestOdometry = convertOdometryMessageToBaseState( *message );
    odometryTime   = now();
}
```

Only the pose is used by the control step.

## 5. Store the measured joint angles

$$
q_k \leftarrow m.\text{position}\big[\operatorname{index}(\text{jointNames}_k)\big]
$$

for $k = 1..12$.

- Inputs: $m$, the joint states, in their own order.
- Outputs: the 12 measured angles (rad) in the `joint_names` order and their arrival time, only when all 12 were found.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::jointStatesCallback -->

```cpp
void SwingLegControllerNode::jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message )
{


    // pseudo-code:
    // q = convert( message ) by joint name
    // when all 12 joints were found: measured q = q,  arrival = now


    // /joint_states is in its own (alphabetical) order: match by name into the joint_names order
    const std::optional<JointVector> positions = convertJointStateMessageToJointVector( *message, jointNames );


    // only a complete message counts, so a partial one can neither mix old and new angles nor refresh the age
    if ( positions )
    {
        measuredJointPositions = *positions;
        jointStatesTime        = now();
    }
}
```

A partial message can neither mix old and new angles nor refresh the age.

## 6. Compute and publish the joint references

<a id="controltimercallback-pseudocode"></a>

[alg:locomotion-control-timer-callback](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#alg:locomotion-control-timer-callback) · [`lrg_system` / `swing`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-controltimercallback) · [`locomotion_reference::SwingLegControllerNode::controlTimerCallback()`](../src/nodes/SwingLegControllerNode.cpp#L251) · Exact · live when swing controller is launched.


$$
\mathbf q_i = \operatorname{IK}_i\Big(R(q)^{-1}\big(\mathbf x_i(t) - \mathbf p\big),\ \mathbf q_{meas}\Big)
$$

- Inputs: the stored schedule, footholds, odometry and joint angles; $\mathbf x_i(t)$, leg $i$'s target: on the swing curve from its lift-off point to $\mathbf f_i$ (with `computeSwingDuration` and `computeSwingTime`) while it swings, its planted position while it stands.
- Outputs: the 12 joint angles (rad) on `~/joint_positions`; nothing when any input is missing or older than `input_timeout`.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::controlTimerCallback -->

```cpp
void SwingLegControllerNode::controlTimerCallback()
{


    // pseudo-code:
    // wait for every input; stop when any is older than input_timeout
    // for each leg i:
    //     stance: at touchdown planted_i = last swing target_i;  target_i = planted_i (none before the first swing)
    //     swing:  at lift-off t_lo_i = t, p_lo_i = planted_i or computeWorldPosition( p, q, FK_i( q_measured ) )
    //             T_swing   = computeSwingDuration( t_lo_i, next touchdown or t, swing_time_fraction, dt )
    //             t_swing   = computeSwingTime( t, t_lo_i, T_swing )
    //             target_i  = SwingTrajectory( p_lo_i, foothold_i, t_swing, T_swing ).position
    //     q_i = IK_i( computeFramePosition( p, q, target_i ), seed q_measured ) when there is a target, else q_measured_i
    // publish q


    // Wait for every input
    const bool hasJointStates = jointStatesTime.nanoseconds() != 0;
    if ( !latestGaitSchedule || !latestOdometry || !footholds || !hasJointStates || latestGaitSchedule->contacts.empty() )
    {
        RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 2000, "Waiting for %s%s%s%s",
                              latestGaitSchedule ? "" : "the gait schedule, ", footholds ? "" : "the footholds, ",
                              latestOdometry ? "" : "the odometry, ", hasJointStates ? "" : "the joint states" );
        return;
    }


    // Stop publishing when any input is lost: a reference built on a frozen input is wrong
    const double ages[ 4 ] = { computeAge( gaitScheduleTime ), computeAge( footholdsTime ), computeAge( odometryTime ), computeAge( jointStatesTime ) };
    if ( *std::max_element( ages, ages + 4 ) > inputTimeout )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing: gait schedule %.3f s, footholds %.3f s, "
                              "odometry %.3f s, joint states %.3f s old (input_timeout %.3f s)", ages[ 0 ], ages[ 1 ], ages[ 2 ], ages[ 3 ], inputTimeout );
        return;
    }


    const double tNow = now().seconds();


    // Base pose, odom frame
    const Eigen::Vector3d    basePosition    = latestOdometry->p;
    const Eigen::Quaterniond baseOrientation = latestOdometry->q;

    JointVector   jointPositions = measuredJointPositions;
    const uint8_t contacts       = computeContactsAt( *latestGaitSchedule, tNow );


    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        std::optional<Eigen::Vector3d> footTarget;     // odom frame; none: repeat the measured angles

        if ( isLegInStance( contacts, leg ) )
        {
            // Touchdown: the foot is planted where its swing ended
            if ( isSwinging[ leg ] )
            {
                isSwinging[ leg ]       = false;
                plantedPositions[ leg ] = lastSwingTargets[ leg ];
            }
            footTarget = plantedPositions[ leg ];     // none before the leg's first swing
        }
        else
        {
            // 1. Lift-off: remember when, and where the foot left the ground (odom frame, so it stays fixed as the body moves)
            if ( !isSwinging[ leg ] )
            {
                isSwinging[ leg ]       = true;
                liftOffTimes[ leg ]     = tNow;
                liftOffPositions[ leg ] = plantedPositions[ leg ].value_or(
                    computeWorldPosition( basePosition, baseOrientation, robotKinematics->computeFootPosition( leg, measuredJointPositions ) ) );
            }

            // 2. Desired foot position: the trajectory takes swing_time_fraction of the swing, then holds the foothold
            const std::optional<double> touchdownTime = computeNextTouchdownTime( *latestGaitSchedule, leg, tNow );
            const double                swingDuration = computeSwingDuration( liftOffTimes[ leg ], touchdownTime.value_or( tNow ), swingTimeFraction, controlPeriod );
            const double                swingTime     = computeSwingTime( tNow, liftOffTimes[ leg ], swingDuration );

            const FootReference footReference = swingTrajectory->computeFootReference(
                liftOffPositions[ leg ], ( *footholds )[ leg ], swingTime, swingDuration );
            lastSwingTargets[ leg ] = footReference.position;
            footTarget              = footReference.position;
        }

        // 3. Joint angles (Pinocchio IK), with the target in the base frame
        if ( footTarget )
        {
            const Eigen::Vector3d footInBase = computeFramePosition( basePosition, baseOrientation, *footTarget );
            double                residual   = 0.0;
            jointPositions.segment<3>( 3 * leg ) = robotKinematics->solveInverseKinematics( leg, footInBase, measuredJointPositions, &residual );
            if ( residual > inverseKinematicsWarnResidual )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Leg %d foot target out of reach: IK is %.3f m off "
                                      "(ik.warn_residual %.3f m)", leg, residual, inverseKinematicsWarnResidual );
            }
        }
    }


    // Publish the 12 angles in the joint_names order
    jointPositionsPublisher->publish( convertJointVectorToJointPositionsMessage( jointPositions ) );
}
```

Before a leg's first swing it repeats the measured angles, and before its first touchdown the lift-off point is the measured foot.

## 7. Compute the age of an input

$$
a = t_{now} - t_{arrival}
$$

- Inputs: $t_{arrival}$, the arrival time on the node clock, zero when it never arrived.
- Outputs: $a$ (s), infinite when it never arrived.

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::computeAge -->

```cpp
double SwingLegControllerNode::computeAge( const rclcpp::Time & arrival ) const
{


    // pseudo-code:
    // age = now - arrival, or infinity when it never arrived


    return arrival.nanoseconds() == 0 ? std::numeric_limits<double>::infinity() : ( now() - arrival ).seconds();
}
```

The same rule as block 7 of `FootholdPlanner.md`, in its own node.

## Sources

- C. Gehring et al., "Practice Makes Perfect: An Optimization-Based Approach to Controlling Agile Motions for a Quadruped Robot," IEEE Robotics & Automation Magazine, 23(1), 2016. doi:10.1109/MRA.2015.2505910
- S. R. Buss, "Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares Methods," University of California, San Diego, 2004.
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- [swing_leg_controller.md](../docs/swing_leg_controller.md), the component document with the derivations and hand-checked examples.

## Notes

- Touchdown is decided by the schedule, not by measured contact.
