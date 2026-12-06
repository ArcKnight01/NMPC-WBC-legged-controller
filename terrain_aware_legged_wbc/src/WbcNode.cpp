#include <pinocchio/fwd.hpp>
#include "terrain_aware_legged_wbc/WbcNode.hpp"
#include "terrain_aware_legged_wbc/WbcSampling.hpp"
#include "terrain_aware_legged_wbc/WbcQpAssembly.hpp"
#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"
#include "locomotion_reference/nodes/MessageConversions.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/string.hpp>
#include <traversability_aware_legged_interfaces/msg/measured_foot_contact.hpp>
#include <chrono>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>

namespace terrain_aware_legged_wbc {
namespace mpc = terrain_aware_legged_mpc;
using FootContact = traversability_aware_legged_interfaces::msg::MeasuredFootContact;
using GridMap = grid_map_msgs::msg::GridMap;
using Policy = ocs2_msgs::msg::MpcFlattenedController;
using JointVector = Eigen::Matrix<double,12,1>;
using Clock = std::chrono::steady_clock;

namespace {
void require(bool condition, const char * reason) { if (!condition) throw std::runtime_error(reason); }
void requireFresh(double stamp, double time, double age) {
    require(stamp>0 && stamp<=time && time-stamp<=age,"Source stamp outside freshness window");
}
std::string publisherIdentity(const rclcpp::MessageInfo &info) {
    std::ostringstream id;
    const auto &gid = info.get_rmw_message_info().publisher_gid;
    bool known = false;
    for (const auto byte : gid.data) { known |= byte != 0; id << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte); }
    require(known,"Missing DDS publisher identity");
    return id.str();
}
struct ContactRecord { double stamp, touchdown; bool stance; };
struct MapRecord { double stamp; locomotion_reference::TerrainMap terrain; };
struct FrozenContact { double touchdown, mapStamp; Eigen::Vector3d position; Eigen::Matrix3d frame; };
struct RateHistory { double time; size_t mode; JointVector velocity; };
}

struct WbcNode::ControlState {
    std::unique_ptr<ocs2::PinocchioInterface> measuredModel, desiredModel;
    std::vector<std::string> jointNames;
    std::deque<StampedBase> base;
    std::deque<StampedJoints> joints;
    std::deque<MapRecord> maps;
    std::array<std::deque<ContactRecord>,4> contacts;
    std::array<std::optional<FrozenContact>,4> frozen;
    std::optional<ocs2::PrimalSolution> policy;
    std::optional<RateHistory> history;
    std::set<std::string> retired;
    std::string writer, odomFrame, baseFrame;
    uint64_t epoch=0, sequence=0, tick=0;
    double origin=0, lastClock=0, mass, friction, stateAge, policyAge, skew, contactAge, mapAge, deadline, rcond;
    double linearMomentumTolerance, angularMomentumTolerance, linearRateTolerance, angularRateTolerance;
    double forceTolerance, torqueTolerance, stanceTolerance, swingTolerance, frictionTolerance;
    int iterations;
    bool useTerrain, currentTick, feedback;
    JointVector limits;
    WbcTaskSettings settings;
    rclcpp::Subscription<FootContact>::SharedPtr contactSubscription;
    rclcpp::Subscription<GridMap>::SharedPtr mapSubscription;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr feedbackPublisher;

    void report(const std::string &reason) const {
        std_msgs::msg::String message;
        message.data = "tick="+std::to_string(tick)+" writer="+writer+" epoch="+std::to_string(epoch)+
            " sequence="+std::to_string(sequence)+" "+reason;
        status->publish(message);
    }

    std::array<Eigen::Matrix3d,4> contactFrames(double time, const ContactFlags &planned) {
        std::array<Eigen::Matrix3d,4> frames;
        for (size_t i=0; i<4; ++i) {
            frames[i].setIdentity();
            const auto &records = contacts[i];
            const auto end = std::upper_bound(records.begin(),records.end(),time,
                [](double t,const ContactRecord &r){return t<r.stamp;});
            require(end!=records.begin(),"Missing measured contact");
            const auto &record = *std::prev(end);
            requireFresh(record.stamp,time,contactAge);
            if (planned[i]!=record.stance) report("contact disagreement leg="+std::to_string(i));
            if (!record.stance || !frozen[i] || frozen[i]->touchdown!=record.touchdown) frozen[i].reset();
            if (!useTerrain || !planned[i]) continue;
            require(record.stance && record.touchdown>0,"No observed touchdown for planned stance");
            if (!frozen[i]) {
                const auto mapEnd = std::upper_bound(maps.begin(),maps.end(),record.touchdown,
                    [](double t,const MapRecord &r){return t<r.stamp;});
                require(mapEnd!=maps.begin(),"No causal map for touchdown");
                const auto &map = *std::prev(mapEnd);
                requireFresh(map.stamp,record.touchdown,mapAge);
                const auto body = convertMeasuredState(base,joints,record.touchdown,skew,policy->modeSchedule_);
                const auto positions = mpc::computeFootPositions(*measuredModel,mpc::getGeneralizedConfigurationFromRigidBodyState(body));
                const auto normal = map.terrain.computeSurfaceNormal(positions[i].head<2>());
                require(normal && normal->allFinite() && normal->z()>0 && normal->norm()>0,"Unknown measured touchdown normal");
                const Eigen::Vector3d unit = normal->normalized();
                Eigen::Index axis;
                unit.cwiseAbs().minCoeff(&axis);
                frozen[i] = FrozenContact{record.touchdown,map.stamp,positions[i],mpc::buildContactFrame(Eigen::Vector3d::Unit(axis),unit)};
            }
            frames[i] = frozen[i]->frame;
        }
        return frames;
    }

    JointVector runWbc(double time, const mpc::RigidBodyState &body, const NominalSample &sample) {
        const auto &model = measuredModel->getModel();
        const auto flags = mpc::computeContactFlagsFromMode(sample.mode);
        const auto frames = contactFrames(time,flags);
        const auto q = mpc::getGeneralizedConfigurationFromRigidBodyState(body);
        require(std::abs(std::cos(q[4]))>rcond,"Measured chart singular");
        const auto v = mpc::buildGeneralizedVelocityFromRigidBodyState(body);
        const auto measured = computeMeasuredModelTerms(model,measuredModel->getData(),q,v);
        const auto qStar = getDesiredConfigurationFromPlannedState(sample.state);
        const Eigen::Matrix<double,6,18> map = mpc::computeCentroidalMomentumMatrix(*desiredModel,qStar);
        const Eigen::FullPivLU<Eigen::Matrix<double,6,6>> decomposition(map.leftCols<6>());
        require(map.allFinite() && decomposition.rank()==6 && decomposition.rcond()>=rcond,"Desired centroidal base block ill-conditioned");
        const auto vStar = computeDesiredGeneralizedVelocity(sample.state,sample.input,map,mass);
        const Eigen::Matrix<double,6,1> momentumError = map*vStar-mass*sample.state.head<6>();
        require(momentumError.head<3>().norm()<=linearMomentumTolerance && momentumError.tail<3>().norm()<=angularMomentumTolerance,
                "Velocity reconstruction residual");
        const auto desired = computeDesiredModelTerms(desiredModel->getModel(),desiredModel->getData(),qStar,vStar);
        const JointVector rate = sample.input.tail<12>();
        const auto previous = history;
        require(!previous || time>previous->time,"Repeated or regressed derivative stamp");
        history = RateHistory{time,sample.mode,rate};
        const auto &events = policy->modeSchedule_.eventTimes;
        require(previous && time-previous->time<=stateAge && previous->mode==sample.mode &&
                std::lower_bound(events.begin(),events.end(),previous->time)==std::lower_bound(events.begin(),events.end(),time),
                "Primed derivative history");
        const auto acceleration = computeDesiredJointAcceleration(rate,previous->velocity,time-previous->time);
        const auto momentumRate = computeDesiredCentroidalMomentumRateFromPlannedContactForces(sample.input,desired.footPositions,desired.comPosition,mass);
        const auto baseAcceleration = computeDesiredBaseAcceleration(momentumRate,map,desired.centroidalMomentumMatrixRate,vStar,acceleration);
        const Eigen::Matrix<double,6,1> rateError = map.leftCols<6>()*baseAcceleration + map.rightCols<12>()*acceleration
            + desired.centroidalMomentumMatrixRate*vStar-momentumRate;
        require(rateError.head<3>().norm()<=linearRateTolerance && rateError.tail<3>().norm()<=angularRateTolerance,
                "Acceleration reconstruction residual");
        const auto constraints = buildWbcConstraints(measured,flags,frames,friction,limits);
        const auto cost = buildWbcCost(measured,desired,baseAcceleration,sample.input,flags,settings);
        const auto qp = buildWeightedQp(cost,constraints);
        const auto result = solveWeightedQp(qp.H,qp.g,qp.bounds,qp.rows,iterations);
        require(result.status==qpOASES::SUCCESSFUL_RETURN,"qpOASES initialization/solve failed");
        require(result.primalStatus==qpOASES::SUCCESSFUL_RETURN,"qpOASES primal retrieval failed");
        const int stanceRows = 3 * std::count(flags.begin(),flags.end(),true);
        Eigen::VectorXd tolerances = Eigen::VectorXd::Constant(qp.rows.A.rows(),frictionTolerance);
        tolerances.head<3>().setConstant(forceTolerance);
        tolerances.segment<15>(3).setConstant(torqueTolerance);
        tolerances.segment(18,stanceRows).setConstant(stanceTolerance);
        tolerances.segment(18+stanceRows,12-stanceRows).setConstant(swingTolerance);
        require(isQpSolutionValid(result,qp.rows,qp.bounds,tolerances),"QP primal violates physical row or variable bound");
        return getFeedforwardTorque(result.solution);
    }
};

WbcNode::WbcNode(const rclcpp::NodeOptions &options) : Node("wbc_node",options),state(std::make_unique<ControlState>()) {
    auto &s = *state;
    const std::string description = ament_index_cpp::get_package_share_directory("go2_description");
    auto taskFile = declare_parameter("task_file",description+"/config/ocs2/task.info");
    auto urdf = declare_parameter("urdf_file",description+"/urdf/robot.urdf");
    if (taskFile.empty()) taskFile = description+"/config/ocs2/task.info";
    if (urdf.empty()) urdf = description+"/urdf/robot.urdf";
    for (auto leg : {"FL","FR","RL","RR"}) for (auto joint : {"hip","thigh","calf"})
        s.jointNames.push_back(std::string(leg)+"_"+joint+"_joint");
    require(declare_parameter("joint_names",s.jointNames)==s.jointNames,"Incompatible effort joint order");
    s.measuredModel = std::make_unique<ocs2::PinocchioInterface>(ocs2::centroidal_model::createPinocchioInterface(urdf,s.jointNames));
    s.desiredModel = std::make_unique<ocs2::PinocchioInterface>(*s.measuredModel);
    const auto &model = s.measuredModel->getModel();
    require(model.nq==18 && model.nv==18,"Invalid Go2 root/chart");
    Eigen::Vector3d legLimits;
    ocs2::loadData::loadEigenMatrix(taskFile,"torqueLimitsTask",legLimits);
    for (size_t i=0; i<12; ++i) {
        const auto id = model.getJointId(s.jointNames[i]);
        require(id<model.njoints && model.joints[id].idx_q()==int(i+6) && model.joints[id].idx_v()==int(i+6),"Model joint order mismatch");
        s.limits[i] = legLimits[i%3];
        require(s.limits[i]>0 && s.limits[i]<=model.effortLimit[i+6],"Task torque limit outside URDF effort bound");
    }
    for (auto name : {"FL_foot","FR_foot","RL_foot","RR_foot"}) require(model.existFrame(name),"Missing foot frame");
    s.mass = pinocchio::computeTotalMass(model);
    require(std::isfinite(s.mass) && s.mass>0,"Invalid model mass");
    const auto positive = [this](const char *name, double initial=-1.0) {
        const double v = declare_parameter(name,initial);
        if (!(v>0 && std::isfinite(v))) throw std::invalid_argument(std::string("Set positive finite startup parameter ")+name);
        return v;
    };
    const auto taskValue = [&](const char *key) {
        double value = std::numeric_limits<double>::quiet_NaN();
        ocs2::loadData::loadCppDataType(taskFile,key,value);
        require(std::isfinite(value) && value>=0,"Invalid WBC task.info entry");
        return value;
    };
    const auto setting = [this](const char *name, double initial) {
        const auto value = declare_parameter(name,initial);
        require(std::isfinite(value) && value>=0,"Invalid nonnegative task setting");
        return value;
    };
    s.friction = positive("friction_coefficient",taskValue("frictionConeTask.frictionCoefficient"));
    s.settings = {setting("swing_kp",taskValue("swingLegTask.kp")), setting("swing_kd",taskValue("swingLegTask.kd")),
        setting("base_acceleration_weight",std::pow(taskValue("weight.baseAccel"),2)),
        setting("swing_weight",std::pow(taskValue("weight.swingLeg"),2)),setting("contact_force_weight",std::pow(taskValue("weight.contactForce"),2))};
    s.stateAge=positive("state_max_age"); s.policyAge=positive("policy_max_age"); s.skew=positive("state_max_skew");
    s.contactAge=positive("contact_max_age",0.05); s.mapAge=positive("terrain_timeout",2.0);
    s.deadline=positive("control_deadline"); s.rcond=positive("minimum_reciprocal_condition");
    require(s.rcond<=1,"minimum_reciprocal_condition exceeds one");
    s.linearMomentumTolerance=positive("linear_momentum_tolerance"); s.angularMomentumTolerance=positive("angular_momentum_tolerance");
    s.linearRateTolerance=positive("linear_momentum_rate_tolerance"); s.angularRateTolerance=positive("angular_momentum_rate_tolerance");
    s.forceTolerance=positive("base_force_residual"); s.torqueTolerance=positive("generalized_torque_residual");
    s.stanceTolerance=positive("stance_acceleration_residual"); s.swingTolerance=positive("swing_force_residual");
    s.frictionTolerance=positive("friction_force_residual");
    s.iterations=declare_parameter("max_working_set_recalculations",20);
    require(s.iterations>0,"Invalid working set budget");
    s.odomFrame=declare_parameter<std::string>("odom_frame","odom"); s.baseFrame=declare_parameter<std::string>("base_frame","base");
    const auto geometry=declare_parameter<std::string>("contact_geometry","terrain");
    require(geometry=="terrain" || geometry=="world_up","Unknown contact_geometry");
    s.useTerrain=geometry=="terrain";
    const auto timing=declare_parameter<std::string>("sample_time","aligned_state");
    require(timing=="aligned_state" || timing=="current_tick","Unknown sample_time");
    s.currentTick=timing=="current_tick";
    s.feedback=declare_parameter("feedback_diagnostics",true);
    const auto stateQos=rclcpp::SensorDataQoS();
    const auto policyQos=rclcpp::QoS(1).reliable().transient_local();
    s.status=create_publisher<std_msgs::msg::String>("~/status",10);
    if (s.feedback) s.feedbackPublisher=create_publisher<std_msgs::msg::Float64MultiArray>("~/evaluated_policy_input",stateQos);
    torquePublisher=create_publisher<std_msgs::msg::Float64MultiArray>("/ctrl_msgs/torque_output",rclcpp::QoS(1).best_effort());
    policySubscription=create_subscription<Policy>("mpc_policy",policyQos,std::bind(&WbcNode::policyCallback,this,std::placeholders::_1,std::placeholders::_2));
    odometrySubscription=create_subscription<nav_msgs::msg::Odometry>("state_estimation/odom",stateQos,std::bind(&WbcNode::odometryCallback,this,std::placeholders::_1));
    jointStatesSubscription=create_subscription<sensor_msgs::msg::JointState>("joint_states",stateQos,std::bind(&WbcNode::jointStatesCallback,this,std::placeholders::_1));
    s.contactSubscription=create_subscription<FootContact>("state_estimation/measured_contact",10,[this](FootContact::ConstSharedPtr msg){
        try {
            require(msg->foot_index<4,"Invalid contact leg");
            const auto stamp=mpc::convertTimeToSeconds(msg->header.stamp);
            requireFresh(stamp,now().seconds(),state->contactAge);
            require(!msg->header.frame_id.empty() && msg->touchdown_time>=0 && msg->touchdown_time<=stamp,"Invalid force/event provenance");
            admitRecord(state->contacts[msg->foot_index],ContactRecord{stamp,msg->touchdown_time,msg->in_contact},state->stateAge);
        } catch(const std::exception &error){state->report(error.what());}
    });
    if (s.useTerrain) s.mapSubscription=create_subscription<GridMap>("elevation_mapping_node/elevation_map_raw",1,[this](GridMap::ConstSharedPtr msg){
        try {
            const double stamp=mpc::convertTimeToSeconds(msg->header.stamp);
            requireFresh(stamp,now().seconds(),state->mapAge);
            require(msg->header.frame_id==state->odomFrame,"Invalid elevation frame");
            grid_map::GridMap map;
            require(grid_map::GridMapRosConverter::fromMessage(*msg,map,{"elevation"},false,false) && map.exists("elevation"),
                    "Invalid elevation grid");
            admitRecord(state->maps,MapRecord{stamp,locomotion_reference::convertGridMapToTerrainMap(map)},state->mapAge+state->stateAge);
        } catch(const std::exception &error){state->report(error.what());}
    });
    controlTimer=create_wall_timer(std::chrono::duration<double>(1/positive("control_rate",200)),std::bind(&WbcNode::controlTimerCallback,this));
}
WbcNode::~WbcNode() = default;

void WbcNode::policyCallback(Policy::ConstSharedPtr message, const rclcpp::MessageInfo &info) {
    auto &s=*state;
    try {
        const auto writer=publisherIdentity(info);
        const double origin=message->init_observation.time;
        requireFresh(origin,now().seconds(),s.policyAge);
        require(!s.retired.count(writer),"Retired policy publisher");
        require(writer!=s.writer || message->reset_epoch>s.epoch ||
                (message->reset_epoch==s.epoch && message->policy_sequence>s.sequence && origin>=s.origin),"Retired or out-of-order policy");
        require(writer==s.writer || !s.policy || origin>=s.origin,"Older publisher session");
        auto candidate=decodeWbcPolicy(*message);
        if (writer!=s.writer || message->reset_epoch!=s.epoch) {
            if (!s.writer.empty() && writer!=s.writer) s.retired.insert(s.writer);
            s.history.reset();
        }
        s.policy=std::move(candidate);
        s.writer=writer; s.origin=origin; s.epoch=message->reset_epoch; s.sequence=message->policy_sequence;
    } catch(const std::exception &error){s.report(error.what());}
}

void WbcNode::odometryCallback(nav_msgs::msg::Odometry::ConstSharedPtr message) {
    auto &s=*state;
    try {
        require(message->header.frame_id==s.odomFrame && message->child_frame_id==s.baseFrame,"Odometry frame mismatch");
        auto record=convertMeasuredBase(*message);
        requireFresh(record.stamp,now().seconds(),s.stateAge);
        admitRecord(s.base,record,s.stateAge+s.contactAge);
    } catch(const std::exception &error){s.report(error.what());}
}
void WbcNode::jointStatesCallback(sensor_msgs::msg::JointState::ConstSharedPtr message) {
    auto &s=*state;
    try {
        const auto stamp=mpc::convertTimeToSeconds(message->header.stamp);
        requireFresh(stamp,now().seconds(),s.stateAge);
        auto values=mpc::convertJointStateMessageToJointVectors(*message,s.jointNames);
        require(values.positions.allFinite() && values.velocities.allFinite(),"Invalid joint state");
        admitRecord(s.joints,StampedJoints{stamp,values},s.stateAge+s.contactAge);
    } catch(const std::exception &error){s.report(error.what());}
}
void WbcNode::controlTimerCallback() {
    auto &s=*state;
    const auto started=Clock::now();
    const double tickTime=now().seconds();
    ++s.tick;
    try {
        if(tickTime<s.lastClock) {
            s.history.reset(); s.policy.reset(); s.base.clear(); s.joints.clear(); s.maps.clear();
            s.contacts={}; s.frozen={};
        }
        s.lastClock=tickTime;
        require(s.policy && !s.base.empty() && !s.joints.empty(),"Waiting for policy and measurements");
        requireFresh(s.origin,tickTime,s.policyAge);
        require(std::abs(s.base.back().stamp-s.joints.back().stamp)<=s.skew,"Inter-source skew");
        const double time=s.currentTick ? tickTime : std::min(s.base.back().stamp,s.joints.back().stamp);
        requireFresh(time,tickTime,s.stateAge);
        const auto sample=sampleWbcPolicy(*s.policy,time);
        const auto body=convertMeasuredState(s.base,s.joints,time,s.skew,s.policy->modeSchedule_);
        if(s.feedback) {
            const auto estimated=mpc::buildCentroidalState(body,sample.state[9],*s.measuredModel,s.mass);
            const auto evaluated=s.policy->controllerPtr_->computeInput(time,estimated);
            require(evaluated.size()==24 && evaluated.allFinite(),"Invalid feedback diagnostic");
            std_msgs::msg::Float64MultiArray diagnostic;
            diagnostic.data.assign(evaluated.data(),evaluated.data()+evaluated.size());
            s.feedbackPublisher->publish(diagnostic);
        }
        const auto torque=s.runWbc(time,body,sample);
        const double dispatch=now().seconds();
        require(dispatch>=tickTime && dispatch<=s.policy->timeTrajectory_.back(),"Policy expired before dispatch");
        requireFresh(s.origin,dispatch,s.policyAge);
        requireFresh(time,dispatch,s.stateAge);
        const auto &events=s.policy->modeSchedule_.eventTimes;
        require(std::lower_bound(events.begin(),events.end(),time)==std::lower_bound(events.begin(),events.end(),dispatch),
                "Contact phase ended before dispatch");
        require(std::chrono::duration<double>(Clock::now()-started).count()<=s.deadline,"Control deadline exceeded");
        std_msgs::msg::Float64MultiArray command;
        command.data.assign(torque.data(),torque.data()+torque.size());
        torquePublisher->publish(command);
    } catch(const std::exception &error){s.report(error.what());}
}
}
RCLCPP_COMPONENTS_REGISTER_NODE(terrain_aware_legged_wbc::WbcNode)
