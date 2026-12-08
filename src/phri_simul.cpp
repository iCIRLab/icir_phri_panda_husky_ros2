#include "icir_phri_panda_husky/phri_simul.h"

using namespace std;
using namespace pinocchio;
using namespace Eigen;
using namespace RobotController;

int main(int argc, char **argv)
{   
    //Ros setting
    rclcpp::init(argc, argv);
    node_ = rclcpp::Node::make_shared("icir_phri_panda_husky");
    
    dt = 0.001;
    time_ = 0.0;
    rclcpp::Rate loop_rate(1.0/dt);

    /////////////// Robot Wrapper ///////////////
    // ROS1은 "/robot_group" 처럼 전역 파라미터 서버를 읽었다. ROS2엔 전역 서버가
    // 없어 launch가 이 노드의 파라미터로 직접 넘긴다. 이름/값은 그대로다.
    group_name       = node_->declare_parameter<std::string>("robot_group", "ns1");
    isrobotiq_       = node_->declare_parameter<bool>("robotiq_gripper", false);
    ismobile_        = node_->declare_parameter<bool>("mobile", true);
    issimulation_    = node_->declare_parameter<bool>("issimulation", true);
    iscalibration_   = node_->declare_parameter<bool>("iscalibration", false);
    cout << "robotiq_gripper   " << isrobotiq_ << endl;
    cout << "ismobile   " << ismobile_ << endl;
    cout << "issimulation   " << issimulation_ << endl;    
    cout << "iscalibration   " << iscalibration_ << endl;
    // true only in the Nav2 launch (publishes odom); other launches leave it false.
    const bool ispublishodom = node_->declare_parameter<bool>("publish_odom", false);

    ctrl_ = new RobotController::FrankaHuskyWrapper(group_name, issimulation_, ismobile_, isrobotiq_, iscalibration_, node_); 
    ctrl_->initialize();    
    ctrl_->get_dt(dt);

    // start directly in a control mode (e.g. 106 = Nav2) instead of waiting for a key.
    // Applied in the loop after the first joint_states: entering a mode builds its trajectories
    // from the current state, and before that the state is all zero (-> jump at start).
    const int initial_mode = node_->declare_parameter<int>("initial_mode", 0);
    bool initial_mode_pending = (initial_mode != 0);

    traj_length_in_time_ = ctrl_->trajectory_length_in_time();

    // 토픽 이름은 ROS1 그대로다. 상대 이름이라 노드 네임스페이스(ns1) 아래로 붙어
    // /ns1/mujoco_ros/mujoco_ros_interface/... 가 되고, 이는 MujocoRosInterfacePlugin
    // 이 여는 이름과 같다.
    //
    // ⚠ 1kHz 상태/지령 토픽은 best-effort(SensorDataQoS) 다. RELIABLE 로 두면 이 루프가
    // 못 따라갈 때 DDS writer 가 블록되고, 발행 쪽이 controller_manager RT 루프
    // (MujocoRosInterfacePlugin::update) 라서 MuJoCo 물리까지 멈춘다. ROS1 roscpp 는
    // 큐가 넘치면 버렸으니 성질도 이쪽이 맞다. 키 입력/명령처럼 놓치면 안 되는 저빈도
    // 토픽은 RELIABLE 로 남긴다.
    const auto rt_qos = rclcpp::SensorDataQoS();
    /////////////// mujoco sub : from mujoco to here ///////////////    
    auto jointState = node_->create_subscription<sensor_msgs::msg::JointState>(
        "mujoco_ros/mujoco_ros_interface/joint_states", rt_qos, &JointStateCallback);
    auto mujoco_command_sub = node_->create_subscription<std_msgs::msg::String>(
        "mujoco_ros/mujoco_ros_interface/sim_command_sim2con", 5, &simCommandCallback);
    auto mujoco_time_sub = node_->create_subscription<std_msgs::msg::Float32>(
        "mujoco_ros/mujoco_ros_interface/sim_time", rt_qos, &simTimeCallback);
    auto ctrl_type_sub = node_->create_subscription<std_msgs::msg::Int16>(
        "mujoco_ros/mujoco_ros_interface/ctrl_type", 1, &ctrltypeCallback);
    auto remote_key_sub = node_->create_subscription<std_msgs::msg::String>(
        "mujoco_ros/mujoco_ros_interface/remote_key", 1, &remoteKeyCallback);

    /////////////// mujoco pub : from here to mujoco ///////////////    
    mujoco_command_pub_ = node_->create_publisher<std_msgs::msg::String>(
        "mujoco_ros/mujoco_ros_interface/sim_command_con2sim", 5);
    robot_command_pub_ = node_->create_publisher<mujoco_ros2_control_msgs::msg::JointSet>(
        "mujoco_ros/mujoco_ros_interface/joint_set", rt_qos);
    mujoco_run_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
        "mujoco_ros/mujoco_ros_interface/sim_run", rt_qos);

    /////////////// object estimation /////////////// 
    joint_states_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 5);
    object_parameter_pub_ = node_->create_publisher<icir_phri_msgs::msg::ObjectParameter>("object_parameter", 5);
    wrench_mesured_pub_ = node_->create_publisher<geometry_msgs::msg::Wrench>("wrench_measured", 5);
    vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("object_velocity", 5);
    accel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("object_acceleration", 5);

    /////////////// robot - ctrl(phri_hqp), robot(robot_wrapper) ///////////////        
    ee_state_pub_ = node_->create_publisher<geometry_msgs::msg::Transform>(
        "mujoco_ros/mujoco_ros_interface/ee_state", 5);
    if (ismobile_) base_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
        "mujoco_ros/mujoco_ros_interface/base_state", 5);

    //husky_odom
    if (ismobile_) br_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);

    /////////////// Nav2 (mode 106) ///////////////
    auto cmd_vel_sub = node_->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, &cmdVelCallback);
    if (ismobile_ && ispublishodom) odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    // measurement points from icir_cleanroom meas_points_node (sent once, kept: transient local)
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr meas_points_sub;
    if (ismobile_) meas_points_sub = node_->create_subscription<geometry_msgs::msg::PoseArray>(
        "meas_points", rclcpp::QoS(1).transient_local(), &measPointsCallback);
    if (ismobile_) meas_marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("meas_markers", 1);

    // msg 
    ee_state_msg_ = geometry_msgs::msg::Transform();  // obtained from "robot_->position"
    if (ismobile_) {
        robot_command_msg_.torque.resize(13);        // wheels (4) + robot (7) + gripper (2)
        base_state_msg_.position.resize(3);          // robot_->getMobilePosition 
    }
    else {
        robot_command_msg_.torque.resize(9);         // robot (7) + gripper(2) --> from here to mujoco    
    }        

    sim_run_msg_.data = true;
    isgrasp_ = false; 

    // ************ object estimation *************** //               
    isstartestimation_ = false;
    getObjParam_init();
    isFextapplication_ = false;
    isobjectdynamics_ = false;
    isFextcalibration_ = false;
    est_time_ = 0.0;
    // ********************************************** //        

    while (rclcpp::ok()){        
        //mujoco sim run 
        mujoco_run_pub_->publish(sim_run_msg_);
       
        //keyboard
        keyboard_event();

        if (initial_mode_pending && joint_state_received_) {
            ctrl_->ctrl_update(initial_mode);
            initial_mode_pending = false;
        }

        // ctrl computation
        ctrl_->compute(time_); //make control input for 1kHz, joint state will be updated 1kHz from the mujoco

        // get output
        ctrl_->mass(robot_mass_);
        ctrl_->nle(robot_nle_);
        ctrl_->g(robot_g_);  // dim model.nv, [Nm]
        ctrl_->state(state_);
        ctrl_->JWorld(robot_J_world_);     //world

        // ctrl_->g_joint7(robot_g_local_);  //g [m/s^2] w.r.t joint7 axis
        // ctrl_->JLocal(robot_J_local_);     //local
        // ctrl_->dJLocal(robot_dJ_local_);   //local
        ctrl_->g_local_offset(robot_g_local_);    //local
        ctrl_->JLocal_offset(robot_J_local_);     //local
        ctrl_->dJLocal_offset(robot_dJ_local_);   //local

        // get control input from hqp controller
        ctrl_->franka_output(franka_qacc_); //get control input
        franka_torque_ = robot_mass_ * franka_qacc_ + robot_nle_;   // tau = M*ddq + nle

        // apply object dynamics
        param_true_ << 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0; //param = [m, cx, cy, cz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]
        if (isobjectdynamics_) {
            FT_object_ = objdyn.h(param_true_, vel_param.toVector(), acc_param.toVector(), robot_g_local_);
            franka_torque_ -= robot_J_local_.transpose() * FT_object_;
        }

        // apply Fext for compliance control
        if (isFextapplication_) {
            if (!isFextcalibration_) {
                Fext_cali_ << robot_J_local_.transpose().col(0) * FT_measured(0);
                Fext_cali_ += robot_J_local_.transpose().col(1) * FT_measured(1);
                Fext_cali_ += robot_J_local_.transpose().col(2) * FT_measured(2);
                isFextcalibration_ = true;
                cout << Fext_cali_.transpose() << endl;
            }
            else {
                franka_torque_ += 0.3*robot_J_local_.transpose().col(0) * FT_measured(0);
                franka_torque_ += 0.3*robot_J_local_.transpose().col(1) * FT_measured(1);
                franka_torque_ += 0.3*robot_J_local_.transpose().col(2) * FT_measured(2);
                franka_torque_ -= 0.3*Fext_cali_;
            }
        }

        // get husky control input
        if (ismobile_) ctrl_->husky_output(husky_qacc_);           

        // set control input to mujoco
        setGripperCommand();                               //set gripper torque by trigger value
        setRobotCommand();
        robot_command_pub_->publish(robot_command_msg_);   //pub total command to mujoco
       
        // get state
        if (ismobile_) getBaseState();                    //obtained from "robot_->getMobilePosition", and publish for monitoring
        getEEState();
        publishArmReachMarker();
        vel_accel_pub();
        FT_measured_pub();
        getObjParam();
        ObjectParameter_pub();
        
        rclcpp::spin_some(node_);
        loop_rate.sleep();        
    }//while

    rclcpp::shutdown();
    return 0;
}

// ************************************************ object estimation start *************************************************** //                       
void vel_accel_pub(){
    geometry_msgs::msg::Twist vel_msg, accel_msg;   

    //************* obtained from pinocchio ***********// 
    //**** velocity (data.v) is identical with mujoco velocity, 
    //**** but acceleration (data.a) is not reasnoble for both local and global cases.
    // ctrl_->velocity(vel_param);                //LOCAL
    // ctrl_->acceleration(acc_param);            //LOCAL
    
    // ctrl_->velocity_origin(vel_param);         //GLOBAL
    // ctrl_->acceleration_origin2(acc_param);     //GLOBAL                

    //************* obtained from mujoco : LOCAL **************//
    vel_param.linear()[0] = v_mujoco[0];
    vel_param.linear()[1] = v_mujoco[1];
    vel_param.linear()[2] = v_mujoco[2];
    vel_param.angular()[0] = v_mujoco[3];
    vel_param.angular()[1] = v_mujoco[4];
    vel_param.angular()[2] = v_mujoco[5];

    acc_param.linear()[0] = a_mujoco_filtered[0];
    acc_param.linear()[1] = a_mujoco_filtered[1];
    acc_param.linear()[2] = a_mujoco_filtered[2];
    acc_param.angular()[0] = a_mujoco_filtered[3];
    acc_param.angular()[1] = a_mujoco_filtered[4];
    acc_param.angular()[2] = a_mujoco_filtered[5];

    //************************ publish ************************//
    vel_msg.linear.x = vel_param.linear()[0];
    vel_msg.linear.y = vel_param.linear()[1];
    vel_msg.linear.z = vel_param.linear()[2];
    vel_msg.angular.x = vel_param.angular()[0];
    vel_msg.angular.y = vel_param.angular()[1];
    vel_msg.angular.z = vel_param.angular()[2];

    accel_msg.linear.x = acc_param.linear()[0];
    accel_msg.linear.y = acc_param.linear()[1];
    accel_msg.linear.z = acc_param.linear()[2];
    accel_msg.angular.x = acc_param.angular()[0];
    accel_msg.angular.y = acc_param.angular()[1];
    accel_msg.angular.z = acc_param.angular()[2];

    vel_pub_->publish(vel_msg);
    accel_pub_->publish(accel_msg);
}

void FT_measured_pub() {
    if (isstartestimation_) {
        if (time_ - est_time_ < traj_length_in_time_) {            
        }
        else {
            cout << "end estimation" << endl;
            isstartestimation_ = false;
            
            cout << "estimated parameter" << endl;
            cout << param.transpose() << endl;
            
            param.setZero();
            ekf->init(time_, param);
        }
    }

    //actually, franka_torque_ is not a measured torque but command torque, because measurment is not available
    tau_estimated = robot_mass_ * ddq_mujoco + robot_nle_;        
    tau_ext = -franka_torque_ + tau_estimated;        
    
    Fext_global_ = robot_J_world_.transpose().completeOrthogonalDecomposition().pseudoInverse() * tau_ext;  //global
    ctrl_->Fext_update(Fext_global_);        
    
    FT_measured = robot_J_local_.transpose().completeOrthogonalDecomposition().pseudoInverse() * tau_ext;  //local    
    geometry_msgs::msg::Wrench FT_measured_msg;  
    FT_measured_msg.force.x = saturation(FT_measured[0],50);
    FT_measured_msg.force.y = saturation(FT_measured[1],50);
    FT_measured_msg.force.z = saturation(FT_measured[2],50);
    FT_measured_msg.torque.x = saturation(FT_measured[3],10);
    FT_measured_msg.torque.y = saturation(FT_measured[4],10);
    FT_measured_msg.torque.z = saturation(FT_measured[5],10);
    wrench_mesured_pub_->publish(FT_measured_msg);    
}

void getObjParam(){
    // *********************************************************************** //
    // ************************** object estimation ************************** //
    // *********************************************************************** //
    // mujoco output     : JointStateCallback (motion) : 9 = 7(joint) + 2(gripper)  for pose & velocity & effort, same with rviz jointstate
    // pinocchio input   : state_.q_, v_      (motion) : 7 = 7(joint)               for q,v
    // controller output : state_.torque_     (torque) : 7 = 7(joint)               for torque, pinocchio doesn't control gripper
    // mujoco input      : robot_command_msg_ (torque) : 9 = 7(joint) + 2(gripper)  robot_command_msg_.torque.resize(9); 
    
    //*--- p cross g = (py*gz-pz*gy)i + (pz*gx-px*gz)j + (px*gy-py*gx)k ---*//

    //*--- FT_measured & vel_param & acc_param is LOCAL frame ---*//

    if (isstartestimation_) {

        h = objdyn.h(param, vel_param.toVector(), acc_param.toVector(), robot_g_local_); //Vector3d(0,0,9.81)
        H = objdyn.H(param, vel_param.toVector(), acc_param.toVector(), robot_g_local_); //Vector3d(0,0,9.81)

        ekf->update(FT_measured, dt, A, H, h);
        param = ekf->state();   

        //20260528, TODO: verify if this function is necessary
        if (fabs(fabs(robot_g_local_(0)) - 9.81) < 0.02) param[1] = 0.0; //if x axis is aligned with global gravity axis, corresponding param is not meaninful 
        if (fabs(fabs(robot_g_local_(1)) - 9.81) < 0.02) param[2] = 0.0; //if y axis is aligned with global gravity axis, corresponding param is not meaninful 
        if (fabs(fabs(robot_g_local_(2)) - 9.81) < 0.02) param[3] = 0.0; //if z axis is aligned with global gravity axis, corresponding param is not meaninful 
    }
}

void ObjectParameter_pub(){
    icir_phri_msgs::msg::ObjectParameter objparam_msg;  
    objparam_msg.com.resize(3);
    objparam_msg.inertia.resize(6);      

    objparam_msg.mass = saturation(param[0],5.0);
    
    //local coordinate--------------------//
    objparam_msg.com[0] = saturation(param[1],0.6); 
    objparam_msg.com[1] = saturation(param[2],0.6); 
    objparam_msg.com[2] = saturation(param[3],0.6);  
    //-------------------------------------//

    //global coordinate--------------------//
    // Eigen::Vector3d com_global;
    // SE3 oMi;
    
    // ctrl_->position_offset(oMi);
    // oMi.translation().setZero();
    // com_global = oMi.act(Vector3d(param[1], param[2], param[3])); //local to global  

    // objparam_msg.com[0] = saturation(com_global[0],0.6); 
    // objparam_msg.com[1] = saturation(com_global[1],0.6); 
    // objparam_msg.com[2] = saturation(com_global[2],0.6); 
    //-------------------------------------//

    object_parameter_pub_->publish(objparam_msg);              
}

void getObjParam_init(){
    n_param = 10;
    m_FT = 6;

    A.resize(n_param, n_param); // System dynamics matrix
    H.resize(m_FT,    n_param); // Output matrix
    Q.resize(n_param, n_param); // Process noise covariance
    R.resize(m_FT,    m_FT); // Measurement noise covariance
    P.resize(n_param, n_param); // Estimate error covariance
    h.resize(m_FT,    1); // observation      
    param.resize(n_param);    
    FT_measured.resize(m_FT);    
    ddq_mujoco.resize(7);
    tau_estimated.resize(7);
    tau_ext.resize(7);
    v_mujoco.resize(6);
    a_mujoco.resize(6);
    a_mujoco_filtered.resize(6);   
    FT_object_.resize(6); 
    param_true_.resize(n_param);
    Fext_cali_.resize(7);
    Fext_global_.resize(m_FT);

    A.setIdentity();         //knwon, identity
    Q.setIdentity();         //design parameter
    R.setIdentity();         //design parameter    
    P.setIdentity();         //updated parameter
    h.setZero();             //computed parameter
    H.setZero();             //computed parameter    
    param.setZero();   
    FT_measured.setZero();
    vel_param.setZero();
    acc_param.setZero();
    ddq_mujoco.setZero();
    tau_estimated.setZero();
    tau_ext.setZero();
    v_mujoco.setZero();
    a_mujoco.setZero();
    a_mujoco_filtered.setZero();
    FT_object_.setZero();
    param_true_.setZero();
    Fext_cali_.setZero();
    Fext_global_.setZero();

    Q(0,0) *= 0.01;
    Q(1,1) *= 0.0001;
    Q(2,2) *= 0.0001;
    Q(3,3) *= 0.0001;
    R *= 100000;
    
    // Construct the filter
    ekf = new EKF(dt, A, H, Q, R, P, h);
    
    // Initialize the filter  
    ekf->init(time_, param);
}  

double saturation(double x, double limit) {
    if (x > limit) return limit;
    else if (x < -limit) return -limit;
    else return x;
}
// ************************************************ object estimation end *************************************************** //                       

void simCommandCallback(const std_msgs::msg::String::SharedPtr msg){
    std::string buf;
    buf = msg->data;

    if (buf == "RESET")
    {
        std_msgs::msg::String rst_msg_;
        rst_msg_.data = "RESET";
        mujoco_command_pub_->publish(rst_msg_);
    }

    if (buf == "INIT")
    {
        std_msgs::msg::String rst_msg_;
        rst_msg_.data = "INIT";
        mujoco_command_pub_->publish(rst_msg_);
        mujoco_time_ = 0.0;
    }
}

void simTimeCallback(const std_msgs::msg::Float32::SharedPtr msg){
    mujoco_time_ = msg->data;
    time_ = mujoco_time_;
}

// Arm reach region (cylinder around panda_link0) for the measurement points. The points themselves are
// drawn by icir_cleanroom meas_points_node on the same topic.
// Attached to the RViz arm mount frame (<ns>_rviz_panda_link0), so it moves and turns with the drawn robot.
void publishArmReachMarker(){
    static int cnt = 0;
    if (!meas_marker_pub_ || (cnt++ % 100) != 0) return;   // 1 kHz loop -> 10 Hz

    const double zmin = ctrl_->meas_z_min(), zmax = ctrl_->meas_z_max();
    visualization_msgs::msg::Marker c;
    c.header.frame_id = group_name + "_rviz_panda_link0";   // z up, same height as the controller's check; stamp 0 -> latest TF
    c.ns = "arm_reach";
    c.id = 0;
    c.type = visualization_msgs::msg::Marker::CYLINDER;
    c.action = visualization_msgs::msg::Marker::ADD;
    c.pose.orientation.w = 1.0;
    c.pose.position.z = 0.5*(zmin + zmax);
    c.scale.x = c.scale.y = 2.0*ctrl_->meas_reach_radius();
    c.scale.z = zmax - zmin;
    c.color.r = 0.2f;
    c.color.g = 0.5f;
    c.color.b = 1.0f;
    c.color.a = 0.15f;

    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(c);
    meas_marker_pub_->publish(arr);
}

void JointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg){ 
    if (ismobile_ && msg->velocity.size() < 10) {
        RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                              "Expected four wheel velocities after the MuJoCo free joint");
        return;
    }
    // from mujoco
    // msg.position : 7(odom) + 4(wheel) + 7(joint) + 2(gripper)
    // msg.velocity : 6(odom) + 4(wheel) + 7(joint) + 2(gripper)    

    //update state to pinocchio
    // state_.q_      //12 odom (3 - x,y,theta) + husky (2) + franka (7)
    // state_.v_      //12
    // state_.dv_     //12
    // state_.torque_ //9  nv-3, odom dof eliminated <-- used as control command

    sensor_msgs::msg::JointState msg_tmp;
    msg_tmp = *msg;    

    joint_states_publish(msg_tmp);
    ctrl_->franka_update(msg_tmp);
    joint_state_received_ = true;

    if (ismobile_) {
        ctrl_->husky_update(msg_tmp);

        //tf pub of "husky_odom"
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp    = node_->get_clock()->now();
        transform.header.frame_id = "husky_odom";
        transform.child_frame_id  = group_name + "_rviz_base_link";
        odom_update(msg_tmp);
        transform.transform.translation.x = odom_x_;
        transform.transform.translation.y = odom_y_;
        transform.transform.translation.z = msg_tmp.position[2];
        transform.transform.rotation.w = cos(0.5*odom_yaw_);
        transform.transform.rotation.x = 0.0;
        transform.transform.rotation.y = 0.0;
        transform.transform.rotation.z = sin(0.5*odom_yaw_);
        br_->sendTransform(transform);

        // Odom for Nav2 (only if publish_odom is true); same pose/stamp as the tf.
        if (odom_pub_) odom_publish(msg_tmp, transform.header.stamp);

        v_mujoco.setZero();
        a_mujoco.setZero();    
        for (int i=0; i<7; i++){ 
            ddq_mujoco[i] = msg_tmp.effort[10+i];
            v_mujoco += robot_J_local_.col(i) * msg_tmp.velocity[10+i];                                           //jacobian is LOCAL
            a_mujoco += robot_dJ_local_.col(i) * msg_tmp.velocity[10+i] + robot_J_local_.col(i) * msg_tmp.effort[10+i]; //jacobian is LOCAL
        }      
    } 
    else {
        v_mujoco.setZero();
        a_mujoco.setZero();    
        for (int i=0; i<7; i++){ 
            ddq_mujoco[i] = msg_tmp.effort[i];
            v_mujoco += robot_J_local_.col(i) * msg_tmp.velocity[i];                                                 //jacobian is LOCAL
            a_mujoco += robot_dJ_local_.col(i) * msg_tmp.velocity[i] + robot_J_local_.col(i) * msg_tmp.effort[i];    //jacobian is LOCAL        
        }
    }

    // Filtering
    double cutoff = 20.0; // Hz //20
    double RC = 1.0 / (cutoff * 2.0 * M_PI);    
    double alpha = dt / (RC + dt);

    a_mujoco_filtered = alpha * a_mujoco + (1 - alpha) * a_mujoco_filtered;            
}

void odom_update(const sensor_msgs::msg::JointState& msg){
    const double R = 0.1651; // wheel radius[m]
    const double wl = 0.5 * (msg.position[7] + msg.position[9]); // left wheel
    const double wr = 0.5 * (msg.position[8] + msg.position[10]); // right wheel

    // heading: ideal gyro (MuJoCo yaw, no drift)
    const double yaw = atan2(2.*(msg.position[3]*msg.position[6] + msg.position[4]*msg.position[5]),
                             1. - 2.*(msg.position[5]*msg.position[5] + msg.position[6]*msg.position[6]));

    if (!odom_init_) {   // odom starts at (0, 0, 0) like the real robot; AMCL places it on the map
        odom_x_ = 0.0; odom_y_ = 0.0; odom_yaw_ = 0.0; odom_yaw0_ = yaw;
        odom_wl_ = wl; odom_wr_ = wr; odom_init_ = true;
        return;
    }
    const double ds = 0.5*R*((wl - odom_wl_) + (wr - odom_wr_));  // travelled distance (encoders)
    odom_yaw_ = std::remainder(yaw - odom_yaw0_, 2.0*M_PI);      // heading relative to start
    odom_x_  += ds*cos(odom_yaw_);
    odom_y_  += ds*sin(odom_yaw_);
    odom_wl_ = wl;  odom_wr_ = wr;
    odom_v_ = 0.25*R*(msg.velocity[6] + msg.velocity[7] + msg.velocity[8] + msg.velocity[9]);
    odom_w_ = msg.velocity[5];
}

void odom_publish(const sensor_msgs::msg::JointState& msg, const builtin_interfaces::msg::Time& stamp){
    if (++odom_decim_ < 20) return;
    odom_decim_ = 0;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp    = stamp;
    odom.header.frame_id = "husky_odom";
    odom.child_frame_id  = group_name + "_rviz_base_link";
    odom.pose.pose.position.x = odom_x_;
    odom.pose.pose.position.y = odom_y_;
    odom.pose.pose.position.z = msg.position[2];
    odom.pose.pose.orientation.w = cos(0.5*odom_yaw_);
    odom.pose.pose.orientation.z = sin(0.5*odom_yaw_);

    odom.twist.twist.linear.x = odom_v_;
    odom.twist.twist.angular.z = odom_w_;

    const double cov[6] = {1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4};
    for (int i = 0; i < 6; i++) {
        odom.pose.covariance[7*i]  = cov[i];
        odom.twist.covariance[7*i] = cov[i];
    }
    odom_pub_->publish(odom);
}

void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg){
    // cmd_vel from Nav2 (base frame); stored always, used only in mode 106.
    ctrl_->navcmd_update(msg->linear.x, msg->angular.z);
}

void measPointsCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg){
    // measurement points (map frame = MuJoCo world), position only; used in mode 106.
    std::vector<Vector3d> points;
    for (const auto & pose : msg->poses)
        points.emplace_back(pose.position.x, pose.position.y, pose.position.z);
    ctrl_->setMeasPoints(points);
}

void joint_states_publish(const sensor_msgs::msg::JointState& msg){
    // mujoco callback msg
    // msg.position : 7(odom) + 4(wheel) + 7(joint) + finger(2)
    // msg.velocity : 6(odom) + 4(wheel) + 7(joint) + finger(2)

    sensor_msgs::msg::JointState joint_states;
    joint_states.header.stamp = node_->get_clock()->now();    

    if (ismobile_){
        //revolute joint name in rviz urdf (husky_panda_hand_rviz_ns1.urdf)
        joint_states.name = {"ns1_husky_front_left_wheel", "ns1_husky_front_right_wheel", "ns1_husky_rear_left_wheel", "ns1_husky_rear_right_wheel", "ns1_panda_joint1","ns1_panda_joint2","ns1_panda_joint3","ns1_panda_joint4","ns1_panda_joint5","ns1_panda_joint6","ns1_panda_joint7","ns1_panda_finger_joint1","ns1_panda_finger_joint2"};    

        joint_states.position.resize(13); //husky(4) + panda(7) + finger(2), rviz urdf doesn't have odom joint
        joint_states.velocity.resize(13); //husky(4) + panda(7) + finger(2), rviz urdf doesn't have odom joint

        for (int i=0; i<13; i++){ 
            joint_states.position[i] = msg.position[7+i];
            joint_states.velocity[i] = msg.velocity[6+i];
        }        
    }
    else {
        //revolute joint name in rviz urdf (panda_arm_hand_l_rviz.urdf)
        joint_states.name = {"panda_joint1","panda_joint2","panda_joint3","panda_joint4","panda_joint5","panda_joint6","panda_joint7","panda_finger_joint1","panda_finger_joint2"};            

        joint_states.position.resize(9); //panda(7) + finger(2)
        joint_states.velocity.resize(9); //panda(7) + finger(2)

        for (int i=0; i<9; i++){ 
            joint_states.position[i] = msg.position[i];
            joint_states.velocity[i] = msg.velocity[i];
        }
    }        

    joint_states_pub_->publish(joint_states);    
}

void ctrltypeCallback(const std_msgs::msg::Int16::SharedPtr msg){
    RCLCPP_WARN(node_->get_logger(), "%d", msg->data);
    
    if (msg->data != 899){
        int data = msg->data;
        ctrl_->ctrl_update(data);
    }
    else{
        if (isgrasp_)
            isgrasp_=false;
        else
            isgrasp_=true;
    }
}

void setRobotCommand(){
    robot_command_msg_.mode = 1; //0:position control, 1:torque control
    robot_command_msg_.header.stamp = node_->get_clock()->now();
    robot_command_msg_.time = time_;   
    
    if (ismobile_) {
        robot_command_msg_.torque[0] = husky_qacc_(0);
        robot_command_msg_.torque[2] = husky_qacc_(0);
        robot_command_msg_.torque[1] = husky_qacc_(1);
        robot_command_msg_.torque[3] = husky_qacc_(1);

        for (int i=0; i<7; i++)
            robot_command_msg_.torque[i+4] = franka_torque_(i);
    }
    else {
        for (int i=0; i<7; i++)
            robot_command_msg_.torque[i] = franka_torque_(i);    
    }    
}

void setGripperCommand(){
    int left_finger, right_finger;
    if (ismobile_) {
        left_finger = 11;
        right_finger = 12;        
    }
    else {
        left_finger = 7;
        right_finger = 8;        
    }
    
    if (isgrasp_){
        robot_command_msg_.torque[left_finger] = -200.0;
        robot_command_msg_.torque[right_finger] = -200.0;
    }
    else{
        robot_command_msg_.torque[left_finger] = 100.0;
        robot_command_msg_.torque[right_finger] = 100.0;
    }
}

void getEEState(){
    Vector3d pos;
    Quaterniond q;
    ctrl_->ee_state(pos, q);

    ee_state_msg_.translation.x = pos(0);
    ee_state_msg_.translation.y = pos(1);
    ee_state_msg_.translation.z = pos(2);

    ee_state_msg_.rotation.x = q.x();
    ee_state_msg_.rotation.y = q.y();
    ee_state_msg_.rotation.z = q.z();
    ee_state_msg_.rotation.w = q.w();
    ee_state_pub_->publish(ee_state_msg_);
}

void getBaseState(){
    Vector3d pos;
    ctrl_->base_state(pos);

    for (int i=0; i<3; i++)
        base_state_msg_.position[i] = pos(i);

    base_state_pub_->publish(base_state_msg_);
}

void process_key(int key){
        int msg = 0;
        switch (key){
            //------------- basic motion -------------------------------------------------//  
            case 'g': //gravity mode
                msg = 0;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "Gravity mode" << endl;
                cout << " " << endl;
                break;
            case 'h': //home
                msg = 1;
                ctrl_->ctrl_update(msg, JointMoveType::Home, 3.0);
                cout << " " << endl;
                cout << "home position" << endl;
                cout << " " << endl;
                break;    
            case 'f': //stop with maintaining current position          
                msg = 1;
                ctrl_->ctrl_update(msg, JointMoveType::Hold, 3.0);
                cout << " " << endl;
                cout << "stop with maintaining current position" << endl;
                cout << " " << endl;
                break;      
            case 'r': //ready posture
                msg = 1;
                ctrl_->ctrl_update(msg, JointMoveType::Ready, 3.0);
                cout << " " << endl;
                cout << "ready position" << endl;
                cout << " " << endl;
                break;

            //------------- estimation motion -------------------------------------------------//                                   
            case 'w': //identification motion w/o mobile motion, getcalibration available
                msg = 11;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "identification motion w/o mobile motion, getcalibration available" << endl;
                cout << " " << endl;
                break;   
            case 'e': //identification motion w/ mobile motion
                msg = 12;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "identification motion w/ mobile motion" << endl;
                cout << " " << endl;
                break; 

            //------------- control motion -------------------------------------------------//              
            case 'c': //admittance control
                msg = 21;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "admittance control" << endl;
                cout << " " << endl;
                break;                          
            case 'v': //impedance control
                msg = 22;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "impedance control" << endl;
                cout << " " << endl;
                break;               
            case 'n': //impedance control with nonzero K
                msg = 2;
                ctrl_->ctrl_update(msg, 0, 0.0, 5.0); //maintain current pose, in here, axis has no meaning
                cout << " " << endl;
                cout << "impedance control with nonzero K" << endl;
                cout << " " << endl;
                break;     

            //------------- arm ee jog -------------------------------------------------//       
            case 'i': //move ee +0.1z
                msg = 2;                
                ctrl_->ctrl_update(msg, 2, 0.1, 2.0); //z-axis, 0.1m, 2.0sec
                cout << " " << endl;
                cout << "move ee +0.1 z" << endl;
                cout << " " << endl;
                break;         
            case 'k': //move ee -0.1z
                msg = 2;
                ctrl_->ctrl_update(msg, 2, -0.1, 2.0); //z-axis, 0.1m, 2.0sec
                cout << " " << endl;
                cout << "move ee -0.1 z" << endl;
                cout << " " << endl;
                break;         
            case 'l': //move ee +0.1x
                msg = 2;
                ctrl_->ctrl_update(msg, 0, 0.1, 2.0); //z-axis, 0.1m, 2.0sec
                cout << " " << endl;
                cout << "move ee +0.1 x" << endl;
                cout << " " << endl;
                break;                                   
            case 'j': //move ee -0.1x
                msg = 2;
                ctrl_->ctrl_update(msg, 0, -0.1, 2.0); //z-axis, 0.1m, 2.0sec
                cout << " " << endl;
                cout << "move ee -0.1 x" << endl;
                cout << " " << endl;
                break;   
            case 'u': //move ee +0.1y
                msg = 2;
                ctrl_->ctrl_update(msg, 1, 0.1, 2.0); //z-axis, 0.1m, 2.0sec
                cout << " " << endl;
                cout << "move ee +0.1 y" << endl;
                cout << " " << endl;
                break;                                   
            case 'o': //move ee -0.1y
                msg = 2;
                ctrl_->ctrl_update(msg, 1, -0.1, 2.0); //z-axis, 0.1m, 2.0sec
                cout << " " << endl;
                cout << "move ee -0.1 y" << endl;
                cout << " " << endl;
                break;    

            //------------- mobile jog -------------------------------------------------//                  
            case 'a': //move mobile +1.5x with maintaining current arm posture
                msg = 3;
                ctrl_->ctrl_update(msg, 0, 1.5, 5.0); //z-axis, 1.5m, 5.0sec
                cout << " " << endl;
                cout << "move mobile +1.5x with maintaining current arm posture" << endl;
                cout << " " << endl;
                break; 
            case 's': //move mobile -1.5x with maintaining current arm posture
                msg = 3;
                ctrl_->ctrl_update(msg, 0, -1.5, 5.0); //z-axis, -1.5m, 5.0sec
                cout << " " << endl;
                cout << "move mobile -1.5x with maintaining current arm posture" << endl;
                cout << " " << endl;
                break;

            //------------- whole body motion ------------------------------------------//  
            case '1': //test move: wholebody motion for 0.3x & -0.1z ee pos in global coordinate
                msg = 4;
                ctrl_->ctrl_update(msg, WBDMoveType::DeltaInGlobal, Vector3d(0.3, 0.0, -0.1), 2.0);
                cout << " " << endl;
                cout << "test move: wholebody motion for 0.3x & -0.1z ee pos in global coordinate" << endl;
                cout << " " << endl;                    
                break;  
            case '2': //test move: wholebody motion for 0.3x & 0.1z ee pos in local coordinate
                msg = 4;
                ctrl_->ctrl_update(msg, WBDMoveType::DeltaInLocal, Vector3d(0.3, 0.0, 0.1), 2.0);
                cout << " " << endl;
                cout << "test move: wholebody motion for 0.3x & 0.1z ee pos in local coordinate" << endl;
                cout << " " << endl;                    
                break;  
            case '3': //test move: chicken head motion with +0.1m mobile motion
                msg = 101;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "test move: chicken head motion with +0.1m mobile motion" << endl;
                cout << " " << endl;                
                break; 
            case '4': //test move: chicken head motion with -0.1m mobile motion
                msg = 102;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "test move: chicken head motion with -0.1m mobile motion" << endl;
                cout << " " << endl;                
                break;    
            case '5': //test move: mobile base backward during 5sec, maintaining posture
                msg = 103;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "test move: mobile base backward during 5sec, maintaining posture" << endl;
                cout << " " << endl;                
                break; 
            case '6': //test move: path planner based mobile motion with SE3 maintenance
                msg = 104;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "test move: forward with maintin SE3" << endl;
                cout << " " << endl;                
                break;   
            case '7': //test move: path planner based mobile-only motion with joint posture maintenance
                msg = 105;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "test move: forward with maintin SE3" << endl;
                cout << " " << endl;                
                break; 
            case '8': //test move: long range wholebody motion for 2.3x & 1.5y & -0.1z ee pos in local coordinate
                msg = 4;                
                ctrl_->ctrl_update(msg, WBDMoveType::DeltaInGlobal, Vector3d(2.3, 1.5, -0.1), 5.0);
                cout << " " << endl;
                cout << "test move: long range wholebody motion for 2.3x & 1.5y & -0.1z ee pos in local coordinate" << endl;
                cout << " " << endl;
                break;
            case '9': //Nav2 autonomous driving: follow Nav2 cmd_vel with joint posture maintenance
                msg = 106;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "Nav2 mode: follow /" << group_name << "/cmd_vel with maintaining arm posture" << endl;
                cout << " " << endl;
                break;

            //---------------------- cmd -------------------------------------------------//             
            case 'q': //object estimation
                if (isstartestimation_){
                    // cout << "end estimation" << endl;
                    // isstartestimation_ = false;
                    // param.setZero();
                    // ekf->init(time_, param);
                }
                else{
                    cout << "start estimation" << endl;
                    isstartestimation_ = true; 

                    est_time_ = time_;

                    msg = 11;
                    ctrl_->ctrl_update(msg);
                    cout << " " << endl;
                    cout << "identification motion w/o mobile motion, getcalibration available" << endl;
                    cout << " " << endl;
                }
                break;       
            case 'x': //object dynamics
                if (isobjectdynamics_){
                    cout << "eliminate object dynamics" << endl;
                    isobjectdynamics_ = false;                    
                }
                else{
                    cout << "apply object dynamics" << endl;
                    isobjectdynamics_ = true; 
                }
                break;   
            case 'b': //apply Fext
                if (isFextapplication_){
                    cout << "end applying Fext" << endl;
                    isFextapplication_ = false;                    
                    isFextcalibration_ = false;
                }
                else{
                    cout << "start applying Fext" << endl;
                    isFextapplication_ = true; 
                }
                break;    

            //---------------------- etc -------------------------------------------------//                        
            case 'p': //print current EE state
                msg = 99;
                ctrl_->ctrl_update(msg);
                cout << " " << endl;
                cout << "print current EE state" << endl;
                cout << " " << endl;
                break;           
            case 'z': //grasp
                if (isgrasp_){
                    cout << "Release hand" << endl;
                    isgrasp_ = false;
                }
                else{
                    cout << "Grasp object" << endl;
                    isgrasp_ = true; 
                }
                break;
        }
}

void keyboard_event(){
    // getchar() 는 fd 0 을 읽는다. ros2 launch 아래에서 fd 0 은 /dev/null 이라
    // keyboard_fd() 가 고른 디스크립터에서 직접 읽어야 한다.
    if (_kbhit()){
        char c;
        if (read(keyboard_fd(), &c, 1) == 1)
            process_key(c);
    }
}

void remoteKeyCallback(const std_msgs::msg::String::SharedPtr msg){
    if (!msg->data.empty())
        process_key(msg->data[0]);
}

