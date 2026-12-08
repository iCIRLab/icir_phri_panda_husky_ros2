#include "icir_phri_panda_husky/panda_husky_hqp.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cmath>

using namespace pinocchio;
using namespace Eigen;
using namespace std;
using namespace icirhqp;
using namespace icirhqp::trajectory;
using namespace icirhqp::math;
using namespace icirhqp::tasks;
using namespace icirhqp::solver;
using namespace icirhqp::robot;
using namespace icirhqp::contacts;

namespace {
    // planar yaw from a 2D mobile SE3 (matches getMobilePosition's rotation convention)
    inline double mobileYaw(const pinocchio::SE3 & H){
        return atan2(-H.rotation()(0,1), H.rotation()(0,0));
    }
    // write a planar pose (x, y, yaw) into an SE3 (z / roll / pitch left untouched)
    inline void setPlanarPose(pinocchio::SE3 & H, double x, double y, double theta){
        H.translation()(0) = x;
        H.translation()(1) = y;
        H.rotation().setIdentity();
        H.rotation()(0,0) =  cos(theta);
        H.rotation()(0,1) = -sin(theta);
        H.rotation()(1,0) =  sin(theta);
        H.rotation()(1,1) =  cos(theta);
    }
}

namespace RobotController{
    FrankaHuskyWrapper::FrankaHuskyWrapper(const std::string & robot_node, const bool & issimulation, const bool & ismobile, const bool & isrobotiq, const bool & iscalibration, rclcpp::Node::SharedPtr node)
    : robot_node_(robot_node), issimulation_(issimulation), ismobile_(ismobile), isrobotiq_(isrobotiq), getcalibration_(iscalibration), node_(node)
    {
        time_ = 0.;        
        node_index_ = 0;
        cnt_ = 0;

        mode_change_ = false;
        ctrl_mode_ = 0;                
    }

    void FrankaHuskyWrapper::initialize(){        
        // Robot for pinocchio
        // ROS1은 "/<ns>/robot_urdf_path" 처럼 전역 파라미터 서버를 읽었다. ROS2엔
        // 전역 서버가 없어 launch가 이 노드의 파라미터로 직접 넘긴다 -> 이름에서
        // 네임스페이스가 빠진다. 값과 의미는 그대로다.
        const string model_path = declare_or_get<string>("robot_urdf_path", "");
        const string urdf_name  = declare_or_get<string>("robot_urdf", "");  //"panda_arm_hand_l.urdf" w/o mobile, "husky_panda_hand.urdf" w/ mobile
        if (model_path.empty() || urdf_name.empty())
            throw std::runtime_error("robot_urdf_path / robot_urdf parameter is empty");

        vector<string> package_dirs;
        package_dirs.push_back(model_path);
        string urdfFileName = package_dirs[0] + urdf_name;

        robot_ = std::make_shared<RobotWrapper>(urdfFileName, package_dirs, ismobile_, false); //first false : w/o mobile, true : w/ mobile
        model_ = robot_->model();
        
        //nq_/nv_/na_ is # of joint w.r.t pinocchio model ("panda_arm_hand_l.urdf"), so there is no gripper joints
        nq_ = robot_->nq(); //12 : odom (3 - x,y,theta) + husky (2) + franka (7)
        nv_ = robot_->nv(); //12
        na_ = robot_->na(); //9  : nv-3, odom dof eliminated

        // State (for pinocchio)
        state_.q_.setZero(nq_);
        state_.v_.setZero(nv_);
        state_.dv_.setZero(nv_);
        state_.torque_.setZero(na_);
        state_.tau_.setZero(na_);

        // tsid
        tsid_ = std::make_shared<InverseDynamicsFormulationAccForce>("tsid", *robot_);
        tsid_->computeProblemData(time_, state_.q_, state_.v_);
        data_ = tsid_->data();

        // tasks
        postureTask_ = std::make_shared<TaskJointPosture>("task-posture", *robot_);
        
        VectorXd posture_gain;
        if (ismobile_) posture_gain.resize(na_-2);
        else           posture_gain.resize(na_);
        
        if (!issimulation_) //for real
            posture_gain << 100., 100., 100., 200., 200., 200., 200.;
        else // for simulation        	
            // posture_gain << 40000., 40000., 40000., 40000., 40000., 40000., 40000.;
        	posture_gain << 4000., 4000., 4000., 4000., 4000., 4000., 4000.;

        postureTask_->Kp(posture_gain);
        postureTask_->Kd(2.0*postureTask_->Kp().cwiseSqrt());
        
        //////////////////// EE offset ////////////////////////////////////////        
        //When offset is applied, the control characteristics seems to be changed (gain tuning is needed)
        //This offset is applied to both reference (in this code) and feedback (in task_se3_equality.cpp)        
        if (isrobotiq_) joint7_to_finger_ = 0.247; //0.247 (z-axis) = 0.222(distance from link7 to left_inner_finger) + 0.025(finger center length)         
        else            joint7_to_finger_ = 0.2054; //0.2054 (z-axis) = 0.107(distance from link7 to EE) + 0.0584(hand length) + 0.04(finger length)          
        // other tools (e.g. the gas sensor of the Nav2 scenes, 0.299) set the joint7 -> EE offset directly
        const double ee_offset_z = declare_or_get<double>("ee_offset_z", -1.0);
        if (ee_offset_z > 0.0) joint7_to_finger_ = ee_offset_z;
        RCLCPP_INFO(node_->get_logger(), "EE offset (joint7 -> EE, z): %.4f m", joint7_to_finger_);
        this->eeoffset_update(); 
        
        this->R_joint7();   //make rotation matrix of joint7 from global to local          

        //////////////////// human grasp position (object length) //////////////////////////////////////// 
        //define object length 
        obj_length_global_ = Vector3d(0.0, -1.5, 0.0); // 1.5 length in global y axis                                
        obj_length_local_  = R_joint7_atHome_ * obj_length_global_; // global to local                

        this->EstimationMotion();
        
        //trajectory length in time for object parameter estimation
        traj_length_in_time_ = 10.0;    
        ///////////////////////////////////////////////////////////////////////        

        VectorXd ee_gain(6);        
        if (!issimulation_) { //for real                
            ee_gain << 100., 100., 100., 400., 400., 600.;                
        }
        else { //for simulation
            ee_gain << 1000., 1000., 1000., 2000., 2000., 2000.;
        }                                
        
        eeTask_ = std::make_shared<TaskSE3Equality>("task-se3", *robot_, "panda_joint7", ee_offset_); //here, ee_offset_ is applied to current pos value
        // 원본은 `ee_gain * Vector::Ones(6)` 였다. 6x1 * 6x1 은 잘못된 행렬곱이라
        // Eigen 이 assert 를 건다. ROS1은 Release(NDEBUG) 빌드라 assert 가 꺼져 있었고,
        // 곱의 inner dimension 이 lhs.cols()=1 이라 결과가 ee_gain(i)*1.0, 즉 ee_gain
        // 그 자체였다. 값이 같으므로 의도대로 바로 넘긴다.
        eeTask_->Kp(ee_gain);
        // eeTask_->Kd(2.0*eeTask_->Kp().cwiseSqrt());        
        eeTask_->Kd(1.0*eeTask_->Kp().cwiseSqrt());

        // mode 106 measurement: EE tip position only (translation rows; mobile task errors are in the
        // world-oriented frame). A separate task with the mask set once here, before its first compute:
        // TaskSE3Equality::setMask sizes the constraint from m_J_local.cols(), which drops from nv to
        // nv-3 after the first compute on the mobile robot -> calling setMask later breaks the task.
        eePosTask_ = std::make_shared<TaskSE3Equality>("task-se3-pos", *robot_, "panda_joint7", ee_offset_);
        eePosTask_->Kp(ee_gain);
        eePosTask_->Kd(1.0*eePosTask_->Kp().cwiseSqrt());
        {
            VectorXd mask = VectorXd::Zero(6);
            mask.head<3>().setOnes();
            eePosTask_->setMask(mask);
        }                        

        torqueBoundsTask_ = std::make_shared<TaskJointBounds>("task-torque-bounds", *robot_);
        icirhqp::math::Vector dq_max = 500000.0*icirhqp::math::Vector::Ones(na_);
        dq_max(0) = 500.; //? 
        dq_max(1) = 500.; //?
        icirhqp::math::Vector dq_min = -dq_max;
        torqueBoundsTask_->setJointBounds(dq_min, dq_max);        

        if (ismobile_) {
            mobileTask_ori_ = std::make_shared<TaskMobileEquality>("task-mobile-ori", *robot_, true); //ori
            mobileTask_ori_->Kp(400.0*Vector3d::Ones());
            mobileTask_ori_->Kd(2.0*mobileTask_ori_->Kp().cwiseSqrt());

            mobileTask_trans_ = std::make_shared<TaskMobileEquality>("task-mobile-trans", *robot_, false); //trans
            mobileTask_trans_->Kp(400.0*Vector3d::Ones());
            mobileTask_trans_->Kd(2.0*mobileTask_trans_->Kp().cwiseSqrt());

            // mode 106: base accel fixed to the Nav2 reference
            wheelAccTask_ = std::make_shared<TaskWheelAcc>("task-wheel-acc", *robot_);

        }

        // trajecotries
        sampleEE_.resize(12, 6); //12=3(translation)+9(rotation matrix), 6=3(translation)+3(rotation)

        if (ismobile_) samplePosture_.resize(na_-2); //na_=9 (husky 2 + franka 7)
        else           samplePosture_.resize(na_); //na_=7 franka 7

        trajPosture_Cubic_ = std::make_shared<TrajectoryEuclidianCubic>("traj_posture");
        trajPosture_Constant_ = std::make_shared<TrajectoryEuclidianConstant>("traj_posture_constant");
        trajPosture_Timeopt_ = std::make_shared<TrajectoryEuclidianTimeopt>("traj_posture_timeopt");

        trajEE_Cubic_ = std::make_shared<TrajectorySE3Cubic>("traj_ee");
        trajEE_Constant_ = std::make_shared<TrajectorySE3Constant>("traj_ee_constant");
        Vector3d Maxvel_ee = Vector3d::Ones()*0.2;
        Vector3d Maxacc_ee = Vector3d::Ones()*0.2;
        trajEE_Timeopt_ = std::make_shared<TrajectorySE3Timeopt>("traj_ee_timeopt", Maxvel_ee, Maxacc_ee);
        
        if (ismobile_) {
            sampleMobile_.resize(12, 6);
            trajMobile_Cubic_ = std::make_shared<TrajectorySE3Cubic>("traj_mobile");
            trajMobile_Constant_ = std::make_shared<TrajectorySE3Constant>("traj_mobile_constant");
            Vector3d Maxvel_base = Vector3d::Ones()*1.0;
            Vector3d Maxacc_base = Vector3d::Ones()*1.0;
            trajMobile_Timeopt_ = std::make_shared<TrajectorySE3Timeopt>("traj_mobile_timeopt", Maxvel_base, Maxacc_base);
        }

        // solver
        solver_ = SolverHQPFactory::createNewSolver(SOLVER_HQP_QPOASES, "qpoases");

        // service
        // 서버(MobilePathPlannerServer)가 상대 이름으로 서비스를 열기 때문에 이름은
        // 네임스페이스 아래의 "plan_mobile_path" 다 (ROS1의 노드 private 이름과 다름).
        // 전용 노드를 컨트롤러와 같은 네임스페이스에 만들어 붙인다.
        srv_node_ = std::make_shared<rclcpp::Node>(
            "phri_mobile_path_client", node_->get_namespace());
        mobile_path_client_ = srv_node_->create_client<PlanMobilePath>("plan_mobile_path");
        initial_calibration_update_ = false;

        //ctrol parameters
        ee_jog_axis_ = 0; // 0:x, 1:y, 2:z
        ee_jog_delta_ = 0.0;
        ee_jog_duration_ = 2.0; 
        joint_move_type_ = JointMoveType::Home;
        joint_duration_  = 3.0;  
        wbd_pos_ = Vector3d::Zero();
        wbd_duration_ = 2.0;
        wbd_move_type_ = WBDMoveType::DeltaInGlobal;     

        //initial posture
        q_ref_.setZero(7);
        q_ref_(0) = 0.0;//M_PI /4.0;
        q_ref_(1) = 0.0 * M_PI / 180.0;
        q_ref_(3) = -M_PI / 2.0;
        q_ref_(5) = M_PI/ 2.0;        
        
        if (isrobotiq_) q_ref_(6) = -M_PI/ 2.0;                
        else            q_ref_(6) = -M_PI/ 4.0;        

        // ready posture: upper arm leaned back, forearm horizontal, EE pointing down
        const double lean = -1.2;
        q_ready_.resize(7);
        q_ready_ << 0.0, lean, 0.0, lean - M_PI/2.0, 0.0, M_PI/2.0, M_PI/4.0;

        //inertia shaping --------------------------------//
        Me_.resize(6,6);
        Me_inv_.resize(6,6);
        Me_inv_.setIdentity();                 
        eeTask_->setDesiredinertia(MatrixXd::Identity(6,6));
        if (ismobile_) {
            mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));
            mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));
        }
        //-----------------------------------------------//

        //Fh gain in global ------------------------------//        
        Fh_.resize(6,6);    
        Fh_.setZero();                 
        
        //case.1 :use translational axis        
        // Fh_.topLeftCorner(3,3).setIdentity();                
        
        //case.2 : only use rx-axis to move z-axis 
        Fh_(2,3) = -1.0 * 4.0;     
        //-----------------------------------------------//
        
        //Fh gain in local ------------------------------//
        Fh_local_.resize(6,6) ;        
        Fh_local_.setZero();
        
        //case.1 : use local rz-axis to move local y-axis
        Fh_local_(1,5) = -5.0;  
        //-----------------------------------------------//

        cout << " " << endl;
        cout << "Fh_" << endl;
        cout << Fh_ << endl;
        cout << " " << endl;
        cout << "Fh_local_" << endl;
        cout << Fh_local_ << endl;    

        if (ismobile_) loadMeasReach();
    }

    // Arm reach region for the measurement points (the points come later by topic: setMeasPoints).
    void FrankaHuskyWrapper::loadMeasReach(){
        meas_reach_radius_ = declare_or_get<double>("meas_reach_radius", 0.75);  // [m] horizontal, from panda_link0
        meas_z_min_        = declare_or_get<double>("meas_z_min", -0.3);         // [m] height rel. to panda_link0
        meas_z_max_        = declare_or_get<double>("meas_z_max",  0.5);
        RCLCPP_INFO(node_->get_logger(), "[meas] reach r=%.2f m, dz=[%.2f, %.2f] m (from panda_link0)",
                    meas_reach_radius_, meas_z_min_, meas_z_max_);
    }

    // Measurement points from icir_cleanroom meas_points_node. Kept until the arm is free (updateMeasReach).
    void FrankaHuskyWrapper::setMeasPoints(const std::vector<Eigen::Vector3d>& points){
        meas_points_pending_ = points;
        meas_points_new_ = true;
    }

    // Panda joint ranges (husky_panda_hand.xml)
    static const double kArmLo[7] = {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
    static const double kArmHi[7] = { 2.8973,  1.7628,  2.8973, -0.0698,  2.8973,  3.7525,  2.8973};

    // Mode 106: extend the arm to measurement point idx. Only the EE tip position matters (any
    // orientation), so the EE task keeps the 3 translation rows only (mask). The EE reference goes
    // from the current EE position to the point in meas_extend_time and then stays there (world-fixed).
    // The task is added at priority 0 (like modes 2/4); the wheel accel stays fixed, so the arm alone
    // keeps the tip on the point while the base drives on. The posture task (ready) shapes the null space.
    // Offline check (straight pass at 0.1 m/s): joint margin > 0.15 rad over the whole reach window;
    // fixed-orientation versions (side / down) ran into joint limits.
    void FrankaHuskyWrapper::startMeasExtend(int idx){
        meas_done_[idx] = true;   // one try per pass (re-armed when the point leaves the reach)
        meas_H_start_ = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_;

        eePosTask_->setDesiredinertia(MatrixXd::Identity(6,6));
        tsid_->addMotionTask(*eePosTask_, 1.0, 0);               // reference set every tick by updateMeasHold

        nav_meas_idx_ = idx;
        nav_meas_retracting_ = false;
        nav_meas_t0_  = time_;
        updateMeasHold();   // reference before this tick's solve

        const Vector3d p = meas_points_[idx];
        RCLCPP_INFO(node_->get_logger(),
            "[106] extend to point %d (%.2f, %.2f, %.2f): EE tip position only, %.1f s, base(%.2f, %.2f, %.2f)",
            idx, p(0), p(1), p(2), meas_extend_time_, state_.q_(0), state_.q_(1), state_.q_(2));
    }

    // Every tick while extended: EE reference = point (pinocchio world), blended in from the EE position
    // at the start. Rotation rows are masked, so the reference rotation is only a placeholder.
    void FrankaHuskyWrapper::updateMeasHold(){
        const Vector3d p = meas_points_[nav_meas_idx_] - Vector3d(0.0, 0.0, mj_base_z_);   // MuJoCo -> pinocchio world
        const double s = std::min((time_ - nav_meas_t0_) / std::max(meas_extend_time_, 1e-3), 1.0);
        const double tau = 3.0*s*s - 2.0*s*s*s;
        const Vector3d p_ref = meas_H_start_.translation() + tau * (p - meas_H_start_.translation());

        sampleEE_.pos.head<3>() = p_ref;
        sampleEE_.pos.tail<9>() = Map<const Eigen::Matrix<double, 9, 1>>(meas_H_start_.rotation().data());
        sampleEE_.vel.setZero();
        sampleEE_.acc.setZero();
        eePosTask_->setReference(sampleEE_);

        // hold error log (MuJoCo world): tip - point, also along / across the base heading
        if (s >= 1.0){
            const Vector3d tip = (robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_).translation();
            const Vector3d e = tip - p;
            const double th = state_.q_(2);
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
                "[106] hold point %d: tip-point (%.3f, %.3f, %.3f) m |e|=%.3f, along heading %+.3f, across %+.3f, base v=%.2f yaw=%.2f",
                nav_meas_idx_, e(0), e(1), e(2), e.norm(),
                cos(th)*e(0) + sin(th)*e(1), -sin(th)*e(0) + cos(th)*e(1), nav_v_ref_, th);
        }

        // Retract when the point leaves the reach (larger radius than the extend check, hysteresis)
        // or a joint gets close to its limit
        const Vector3d d = meas_points_[nav_meas_idx_] - link0_world_;
        const double dxy = d.head<2>().norm();
        int jmin = 0;
        double mg = 1e9;
        for (int j = 0; j < 7; j++){
            const double m = std::min(state_.q_(5+j) - kArmLo[j], kArmHi[j] - state_.q_(5+j));
            if (m < mg){ mg = m; jmin = j; }
        }
        char reason[96];
        if (dxy > meas_retract_radius_ || d(2) < meas_z_min_ || d(2) > meas_z_max_){
            std::snprintf(reason, sizeof(reason), "out of reach (dxy=%.2f m, dz=%.2f m)", dxy, d(2));
            startMeasRetract(reason);
        }
        else if (mg < meas_retract_margin_){
            std::snprintf(reason, sizeof(reason), "joint%d near its limit (%.2f rad)", jmin + 1, mg);
            startMeasRetract(reason);
        }
    }

    // Retract: EE task off, joint-space move back to the ready posture (posture task, priority 1).
    // The base keeps driving.
    void FrankaHuskyWrapper::startMeasRetract(const std::string & reason){
        tsid_->removeTask("task-se3-pos");

        trajPosture_Cubic_->setInitSample(state_.q_.tail(7));
        trajPosture_Cubic_->setGoalSample(q_ready_);
        trajPosture_Cubic_->setDuration(meas_retract_time_);
        trajPosture_Cubic_->setStartTime(time_);

        nav_meas_retracting_ = true;
        nav_meas_t0_ = time_;
        RCLCPP_INFO(node_->get_logger(), "[106] retract from point %d: %s, %.1f s to ready, base(%.2f, %.2f, %.2f)",
                    nav_meas_idx_, reason.c_str(), meas_retract_time_,
                    state_.q_(0), state_.q_(1), state_.q_(2));
    }

    // Reach check of each measurement point (every tick, all modes). Logs only on enter/leave.
    void FrankaHuskyWrapper::updateMeasReach(){
        // new point list: apply only when the arm is not at a point (indices would change under it)
        if (meas_points_new_ && nav_meas_idx_ < 0){
            meas_points_ = meas_points_pending_;
            meas_in_reach_.assign(meas_points_.size(), false);
            meas_done_.assign(meas_points_.size(), false);
            meas_points_new_ = false;
            RCLCPP_INFO(node_->get_logger(), "[meas] %d point(s) received", (int)meas_points_.size());
            for (size_t i = 0; i < meas_points_.size(); i++)
                RCLCPP_INFO(node_->get_logger(), "[meas]   point %d (%.2f, %.2f, %.2f)", (int)i,
                            meas_points_[i](0), meas_points_[i](1), meas_points_[i](2));
        }

        link0_world_ = robot_->framePosition(data_, robot_->model().getFrameId("panda_link0")).translation();
        link0_world_(2) += mj_base_z_;

        for (size_t i = 0; i < meas_points_.size(); i++){
            const Vector3d d = meas_points_[i] - link0_world_;
            const double dxy = d.head<2>().norm();
            const bool in = (dxy <= meas_reach_radius_) && (d(2) >= meas_z_min_) && (d(2) <= meas_z_max_);
            if (in != meas_in_reach_[i]){
                meas_in_reach_[i] = in;
                RCLCPP_INFO(node_->get_logger(), "[meas] point %d %s reach: dxy=%.2f m, dz=%.2f m, base(%.2f, %.2f, %.2f)",
                            (int)i, in ? "IN" : "OUT of", dxy, d(2),
                            state_.q_(0), state_.q_(1), state_.q_(2));
            }
        }
    }      

    void FrankaHuskyWrapper::EstimationMotion(){ 
        //define hGr matrix in local coordinate
        hGr_local_.resize(3,6);
        hGr_local_.topLeftCorner(3,3).setIdentity();         
        hGr_local_.topRightCorner(3,3) = -1 * skew_matrix(obj_length_local_);

        cout << " " << endl;
        cout << "hGr_local" << endl;
        cout << hGr_local_ << endl;
        
        hGr_local_pinv_.resize(6,3);
        hGr_local_pinv_ = hGr_local_.completeOrthogonalDecomposition().pseudoInverse();

        cout << " " << endl;
        cout << "hGr_local_pinv_" << endl;
        cout << hGr_local_pinv_ << endl;

        hGr_local_Null_.resize(6,6);
        hGr_local_Null_ = MatrixXd::Identity(6,6) - hGr_local_pinv_* hGr_local_;

        cout << " " << endl;
        cout << "hGr_local_Null_" << endl;
        cout << hGr_local_Null_ << endl;

        //define P matrix
        P_global_.resize(6,6);
        P_global_.setIdentity();
        P_global_.bottomLeftCorner(3,3) = -1*skew_matrix(obj_length_global_);        

        P_local_.resize(6,6);
        P_local_.setIdentity();
        P_local_.bottomLeftCorner(3,3) = -1*skew_matrix(obj_length_local_);
    }
    
    void FrankaHuskyWrapper::R_joint7(){ 
        Matrix3d Rx, Ry, Rz;
        double anglex, angley, anglez;         
        if (isrobotiq_) {
            anglex = -180.0*M_PI/180.0;
            anglez =   90.0*M_PI/180.0;
            this->rotx(anglex, Rx);
            this->rotz(anglez, Rz);   
            R_joint7_atHome_ = Rz * Rx;            
        }
        else { //franka gripper
            anglex = -180.0*M_PI/180.0;
            anglez =   45.0*M_PI/180.0;
            this->rotx(anglex, Rx);
            this->rotz(anglez, Rz);   
            R_joint7_atHome_ = Rz * Rx;            
        }       
        cout << " " << endl;
        cout << "R_joint7_atHome_" << endl;
        cout << R_joint7_atHome_ << endl;            
    }

    void FrankaHuskyWrapper::eeoffset_update(){ 
        ee_offset_ = Vector3d(0.0, 0.0, joint7_to_finger_); //w.r.t joint7

        T_offset_.setIdentity();
        T_offset_.translation(ee_offset_);                

        Adj_mat_.resize(6,6);
        Adj_mat_.setIdentity();
        Adj_mat_.topRightCorner(3,3) = -1 * skew_matrix(ee_offset_); //due to "A cross B = -B cross A"
    }

    void FrankaHuskyWrapper::franka_update(const sensor_msgs::msg::JointState& msg){ //for simulation (mujoco)
        // mujoco callback msg
        // msg.position : 7(odom) + 4(wheel) + 7(joint) + 2(gripper)
        // msg.velocity : 6(odom) + 4(wheel) + 7(joint) + 2(gripper) 

        assert(issimulation_);        
        for (int i=0; i< 7; i++){
            if (ismobile_) {
                state_.q_(i+5) = msg.position[i+11];
                state_.v_(i+5) = msg.velocity[i+10];            
            }
            else {                
                state_.q_(i) = msg.position[i];
                state_.v_(i) = msg.velocity[i];
            }
        }        
    }
    void FrankaHuskyWrapper::franka_update(const Vector7d& q, const Vector7d& qdot){ //for experiment
        assert(!issimulation_);
        state_.q_.tail(7) = q;
        state_.v_.tail(7) = qdot;
    }        

    void FrankaHuskyWrapper::franka_update(const Vector7d& q, const Vector7d& qdot, const Vector7d& tau){ //for experiment, use pinocchio::aba
        assert(!issimulation_);
        state_.q_.tail(7) = q;
        state_.v_.tail(7) = qdot;

        state_.tau_.tail(7) = tau;
    }     

    void FrankaHuskyWrapper::husky_update(const sensor_msgs::msg::JointState& msg){ //for simulation (mujoco)
        // mujoco callback msg
        // msg.position : 7(odom) + 4(wheel) + 7(joint) + 2(gripper)
        // msg.velocity : 6(odom) + 4(wheel) + 7(joint) + 2(gripper)

        assert(issimulation_);
        for (int i=0; i<2; i++){ //odom x, y
            state_.q_(i) = msg.position[i];
            state_.v_(i) = msg.velocity[i];
        }

        double theta = atan2(2.* (msg.position[5] * msg.position[4] + msg.position[6] * msg.position[3]), 1- 2.*(pow( msg.position[6], 2) + pow(msg.position[5], 2))); //odom yaw
        state_.q_(2) = theta;
        state_.v_(2) = msg.velocity[5];
        mj_base_z_   = msg.position[2];   // free joint z (for world-frame measurement points)

        // only for front wheel (not used)
        state_.q_(3) = msg.position[7];
        state_.q_(4) = msg.position[8];
        state_.v_(3) = msg.velocity[6];
        state_.v_(4) = msg.velocity[7];
    }

    void FrankaHuskyWrapper::husky_update(const Vector3d& base_pos, const Vector3d& base_vel, const Vector2d& wheel_pos, const Vector2d& wheel_vel){ //for experiment
        assert(!issimulation_);
        for (int i=0; i<3; i++){
            state_.q_(i) = base_pos(i);
            state_.v_(i) = base_vel(i);
        }
        for (int i=0; i<2; i++){
            state_.q_(i+3) = wheel_pos(i);
            state_.v_(i+3) = wheel_vel(i);
        }
    }

    void FrankaHuskyWrapper::Fext_update(const Vector6d& Fext){ //for simulation & experiment
        Fext_ = Fext;
    }   

    void FrankaHuskyWrapper::ctrl_update(const int& msg){
        ctrl_mode_ = msg;
        mode_change_ = true;
        RCLCPP_INFO(node_->get_logger(), "[ctrltypeCallback] %d", ctrl_mode_);
    }

    //ctrl_update for EE_jog
    void FrankaHuskyWrapper::ctrl_update(const int& msg, int axis, double delta, double duration){
        ee_jog_axis_     = axis;
        ee_jog_delta_    = delta;
        ee_jog_duration_ = duration;
        ctrl_mode_    = msg;
        mode_change_  = true;
        RCLCPP_INFO(node_->get_logger(), "[ctrltypeCallback] mode=%d, axis=%d, delta=%.3f, dur=%.2f", ctrl_mode_, ee_jog_axis_, ee_jog_delta_, ee_jog_duration_);
    }

    //ctrl_update for joint posture
    void FrankaHuskyWrapper::ctrl_update(const int& msg, JointMoveType type, double duration){
        joint_move_type_ = type;
        joint_duration_  = duration;
        ctrl_mode_       = msg;
        mode_change_     = true;
        RCLCPP_INFO(node_->get_logger(), "[ctrltypeCallback] mode=%d, joint_move type=%d, dur=%.2f", msg, static_cast<int>(type), duration);
    }  

    //ctrl_update for wholebody motion
    void FrankaHuskyWrapper::ctrl_update(const int& msg, WBDMoveType type, const Vector3d& wbd_pos, double duration){
        wbd_move_type_ = type;
        wbd_pos_       = wbd_pos;
        wbd_duration_  = duration;
        ctrl_mode_     = msg;
        mode_change_   = true;
        RCLCPP_INFO(node_->get_logger(), "[ctrltypeCallback] mode=%d, wbd_move type=%d, dur=%.2f", msg, static_cast<int>(type), duration);
    }

    void FrankaHuskyWrapper::resetAllTasks() {
        tsid_->removeTask("task-mobile-ori");
        tsid_->removeTask("task-mobile-trans");
        tsid_->removeTask("task-se3");
        tsid_->removeTask("task-posture");
        tsid_->removeTask("task-torque-bounds");
        tsid_->removeTask("task-wheel-acc");
        tsid_->removeTask("task-se3-pos");
    }

    void FrankaHuskyWrapper::initPostureTraj(double duration, JointMoveType type){
        VectorXd q_tail = ismobile_ ? state_.q_.tail(na_-2) : state_.q_.tail(na_);
        trajPosture_Cubic_->setInitSample(q_tail);
        trajPosture_Cubic_->setDuration(duration);
        trajPosture_Cubic_->setStartTime(time_);

        switch (type) {
            case JointMoveType::Home:  q_goal_ = q_ref_; break; //home posture
            case JointMoveType::Hold:  q_goal_ = q_tail; break; //stop at current posture for safe
            case JointMoveType::Ready: q_goal_ = q_ready_; break; //ready posture
        }
        trajPosture_Cubic_->setGoalSample(q_goal_);
    }

    void FrankaHuskyWrapper::initMobileTraj(double duration){
        H_mobile_ref_ = robot_->getMobilePosition(data_, 5);//5 means state.q_ at panda joint 1 
        trajMobile_Cubic_->setStartTime(time_);
        trajMobile_Cubic_->setDuration(duration);
        trajMobile_Cubic_->setInitSample(H_mobile_ref_);
        trajMobile_Cubic_->setGoalSample(H_mobile_ref_);
    }

    void FrankaHuskyWrapper::initEETraj(double duration){
        H_ee_ref_ = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_; 
        eeTask_->setDesiredinertia(MatrixXd::Identity(6,6));
        trajEE_Cubic_->setStartTime(time_);
        trajEE_Cubic_->setDuration(duration);
        trajEE_Cubic_->setInitSample(H_ee_ref_);
    }

    void FrankaHuskyWrapper::updateMobile() {
        if (!ismobile_) return;
        trajMobile_Cubic_->setCurrentTime(time_);
        sampleMobile_ = trajMobile_Cubic_->computeNext();
        mobileTask_trans_->setReference(sampleMobile_);        
    }

    void FrankaHuskyWrapper::updateMobileOri(){
        if (!ismobile_) return;
        trajMobile_Cubic_->setCurrentTime(time_);
        sampleMobile_ = trajMobile_Cubic_->computeNext();
        mobileTask_ori_->setReference(sampleMobile_);
        mobileTask_trans_->setReference(sampleMobile_);
    }

    // ROS1의 mobile_path_client_.call(srv) 대체.
    // 전용 노드(srv_node_)만 스핀하므로 컨트롤러 노드의 실행자와 얽히지 않는다.
    // ROS1처럼 "호출 성공 여부"만 돌려주고, 경로가 비었는지는 호출부가 본다.
    bool FrankaHuskyWrapper::callMobilePathPlanner(){
        if (!mobile_path_client_->wait_for_service(std::chrono::seconds(1))){
            RCLCPP_WARN(node_->get_logger(),
                "[path] service 'plan_mobile_path' unavailable (planner server not running?)");
            return false;
        }

        auto request = std::make_shared<PlanMobilePath::Request>(mobile_path_req_);
        auto future  = mobile_path_client_->async_send_request(request);

        if (rclcpp::spin_until_future_complete(srv_node_, future, std::chrono::seconds(10))
            != rclcpp::FutureReturnCode::SUCCESS){
            RCLCPP_WARN(node_->get_logger(), "[path] planner call timed out");
            return false;
        }

        mobile_path_res_ = *future.get();
        return true;
    }

    void FrankaHuskyWrapper::setMujocoObstacles(){
        // Obstacles are provided by the launch file (rosparam), so the controller stays
        // scene-independent: each scene's launch sets its own list, no rebuild needed.
        //   obstacle_margin : double        (optional, default 0.15)
        //   obstacles       : float64[4N]   flattened [cx, cy, half_x, half_y] per box
        //                                   (world frame, meters)
        // Each entry mirrors a MuJoCo box (center pos + half-extent size); it is stored as an
        // axis-aligned Obstacle2D rectangle (x1,y1)-(x2,y2). The planner ALREADY inflates by the
        // Husky footprint (robot_shape_source), so 'margin' is only extra clearance -- keep it
        // small or the start can fall inside the inflated obstacle -> "no valid initial states".
        mobile_path_req_.obstacles2d.clear();

        const double margin = declare_or_get<double>("obstacle_margin", 0.15);

        // ⚠ ROS2 파라미터는 1-D 배열만 된다. ROS1이 올리던 [[cx,cy,hx,hy], ...] 를
        // launch가 길이 4N으로 평탄화해 넘기므로 4개씩 끊어 읽는다.
        const vector<double> obs_flat = declare_or_get<vector<double>>("obstacles", {});
        if (obs_flat.empty()){
            RCLCPP_WARN_ONCE(node_->get_logger(),
                "[obstacles] no 'obstacles' param -> planning without obstacles");
            return;
        }
        if (obs_flat.size() % 4 != 0){
            RCLCPP_WARN(node_->get_logger(),
                "[obstacles] length %d is not a multiple of 4 (need [cx,cy,half_x,half_y] per box) -> ignored",
                (int)obs_flat.size());
            return;
        }

        for (size_t i = 0; i + 3 < obs_flat.size(); i += 4){
            const double cx = obs_flat[i],     cy = obs_flat[i + 1];
            const double hx = obs_flat[i + 2], hy = obs_flat[i + 3];
            icir_path_planner_ros_interface::msg::Obstacle2D o;
            o.x1.data = cx - hx - margin;  o.y1.data = cy - hy - margin;
            o.x2.data = cx + hx + margin;  o.y2.data = cy + hy + margin;
            mobile_path_req_.obstacles2d.push_back(o);
        }
        RCLCPP_INFO_ONCE(node_->get_logger(),
                         "[obstacles] loaded %d obstacle(s) from param (margin=%.2f)",
                         (int)mobile_path_req_.obstacles2d.size(), margin);
    }

    // Receive Nav2 cmd_vel (used by mode 106).
    void FrankaHuskyWrapper::navcmd_update(double v, double w){
        if (!std::isfinite(v) || !std::isfinite(w)) return;
        nav_v_cmd_    = v;
        nav_w_cmd_    = w;
        nav_cmd_time_ = time_;
    }

    void FrankaHuskyWrapper::updatePosture() {
        trajPosture_Cubic_->setCurrentTime(time_);
        samplePosture_ = trajPosture_Cubic_->computeNext();
        postureTask_->setReference(samplePosture_);
    }
    
    void FrankaHuskyWrapper::updateEE() { 
        trajEE_Cubic_->setCurrentTime(time_);
        sampleEE_ = trajEE_Cubic_->computeNext();
        eeTask_->setReference(sampleEE_);
    }

    void FrankaHuskyWrapper::solveHQP() {  
        const HQPData & HQPData = tsid_->computeProblemData(time_, state_.q_, state_.v_);
        state_.torque_ = tsid_->getAccelerations(solver_->solve(HQPData));   
    }

    void FrankaHuskyWrapper::updateAndSolve(){
        bool hasOri = false;
        for (auto& task : tsid_->m_taskMotions){
            const std::string& name = task->task.name();
            if      (name == "task-mobile-ori")  { hasOri = true; updateMobileOri(); }
            else if (name == "task-mobile-trans" && !hasOri) updateMobile();
            else if (name == "task-posture")     updatePosture();
            else if (name == "task-se3")         updateEE();
        }
        solveHQP();
    }

    void FrankaHuskyWrapper::compute(const double& time){
        time_ = time;

        robot_->computeAllTerms(data_, state_.q_, state_.v_);
        if (ismobile_) updateMeasReach();
        // robot_->computeAllTerms_ABA(data_, state_.q_, state_.v_, state_.tau_); //to try to use data.ddq (only computed from ABA) However,the ddq value with ABA is not reasonalbe.        

        //---------------------------------------------------------------------------------------------------------//  
        //------------------------------------------ gravity motion -------------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//  
        if (ctrl_mode_ == 0){ //g // gravity mode
            state_.torque_.setZero();
        }
        
        //---------------------------------------------------------------------------------------------------------//  
        //------------------------------------------ posture motion -------------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//  
        if (ctrl_mode_ == 1){ //h //init position
            if (mode_change_){ 
                //remove               
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);    

                //posture  
                initPostureTraj(joint_duration_, joint_move_type_); 

                //mobility                
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);                    
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));       

                    initMobileTraj(joint_duration_);                        
                }         

                mode_change_ = false;             
            } 

            updateAndSolve();
        }  

        //---------------------------------------------------------------------------------------------------------//  
        //-------------------------------------- ee move w/o mobile------------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//   
        if (ctrl_mode_ == 2){ //EE move
            if (mode_change_){
                //remove      
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-16, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture
                initPostureTraj(ee_jog_duration_, JointMoveType::Hold);

                //ee
                initEETraj(ee_jog_duration_);
                H_ee_ref_.translation()(ee_jog_axis_) += ee_jog_delta_;                
                trajEE_Cubic_->setGoalSample(H_ee_ref_);

                //mobility                
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);                    
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));        

                    initMobileTraj(ee_jog_duration_);   
                }

                mode_change_ = false;                
            }

            updateAndSolve();
        }    

        //---------------------------------------------------------------------------------------------------------//  
        //-------------------------------------------- mobile jog -------------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//  
        if (ctrl_mode_ == 3){ //mobile jog mode
            if (mode_change_){
                //remove
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);

                //posture
                initPostureTraj(ee_jog_duration_, JointMoveType::Hold);

                //mobility                
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_ori_, 1.0, 1);
                    mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));     

                    tsid_->addMotionTask(*mobileTask_trans_, 0.1, 1);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));                         

                    H_mobile_ref_ = robot_->getMobilePosition(data_, 5); //5 means state.q_ at panda joint 1 
                    trajMobile_Cubic_->setStartTime(time_);
                    trajMobile_Cubic_->setDuration(ee_jog_duration_);
                    trajMobile_Cubic_->setInitSample(H_mobile_ref_);
                    
                    H_mobile_ref_.translation()(ee_jog_axis_) += ee_jog_delta_;
                    trajMobile_Cubic_->setGoalSample(H_mobile_ref_);     
                }

                mode_change_ = false;
                est_time_ = time_;
            }

            updateAndSolve();
            if (time_ > est_time_ + ee_jog_duration_ + 3.0) state_.torque_.head(2).setZero(); //3.0 is buffer time
        }   

        //---------------------------------------------------------------------------------------------------------//  
        //------------------------------------ whole body  motion -------------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//  
        if (ctrl_mode_ == 4){ //1 //test move: wholebody motion for 0.3x & -0.1z ee pos
            if (mode_change_){
                //remove         
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-16, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture 
                initPostureTraj(wbd_duration_, JointMoveType::Hold);

                //ee
                initEETraj(wbd_duration_);
                switch (wbd_move_type_) {
                    case WBDMoveType::Absolute:        H_ee_ref_.translation()  = wbd_pos_; break;
                    case WBDMoveType::DeltaInGlobal:   H_ee_ref_.translation() += wbd_pos_; break;
                    case WBDMoveType::DeltaInLocal:    H_ee_ref_.translation() += H_ee_ref_.rotation() * wbd_pos_; break;
                }

                trajEE_Cubic_->setGoalSample(H_ee_ref_);
                
                mode_change_ = false;                
            }            

            updateAndSolve();          
        }

        //---------------------------------------------------------------------------------------------------------//  
        //----------------------------------------- estimation motion ---------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//      
        if (ctrl_mode_ == 11){ //w //identification motion w/o mobile motion, getcalibration available 
            if (mode_change_){
                //remove  
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                // //posture   
                initPostureTraj(2.0, JointMoveType::Home);

                //ee
                eeTask_->setDesiredinertia(MatrixXd::Identity(6,6));
                H_ee_ref_ = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_; 

                //mobility                
                if (ismobile_) { 
                    target_time_ = traj_length_in_time_;

                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);                    
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));        

                    initMobileTraj(target_time_);    
                }
               
                mode_change_ = false;
                trjectory_end_ = false;
                
                est_time_ = time_;
                T_vel_.setIdentity();

                if (getcalibration_){
                    std::string path = ament_index_cpp::get_package_share_directory("icir_phri_panda_husky") + "/calibration/calibration.txt";
                    fout_.open(path);

                }
            }

            updateMobile();
            updatePosture();                       
            ////////////////// 

            VectorXd vel_vec, vel_vec_pseudo, vel_vec_null, vel_vec_null_forpseudo;            
            vel_vec.resize(6);
            vel_vec_pseudo.resize(3);   
            vel_vec_null.resize(6);                                
            vel_vec_null_forpseudo.resize(6);                                           
            if (time_ - est_time_ < target_time_){  
                //for pseudo motion----------------------------------------------------------//                
                vel_vec_pseudo << 0.0, 0.0, 0.0;                

                //vel_vec_pseudo should be used here to eliminate rx motion in pseudo motion. see the relation of matrix hGr_local_pinv_ and hGr_local_Null_
                vel_vec_null_forpseudo << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;                  
                //---------------------------------------------------------------------------//                

                //for null motion------------------------------------------------------------//
                if (time_ - est_time_ < traj_length_in_time_){                                        
                    double fx = 0.4;                                
                    double fy = 0.4;                                
                    double fz = 0.4;                                
                    if (isrobotiq_) { 
                        //to make global -x axis (5deg) & -y axis (3deg)
                        double anglex = -8*M_PI/180.0*2.0*M_PI*fx*cos(2.0*M_PI*fx*(time_ - est_time_));
                        double angley = +5*M_PI/180.0*2.0*M_PI*fy*cos(2.0*M_PI*fy*(time_ - est_time_));
                        double anglez = -3*M_PI/180.0*2.0*M_PI*fz*cos(2.0*M_PI*fz*(time_ - est_time_));                        
                        // double anglez = 0.0;                        
                    
                        vel_vec_null << 0.0, 0.0, 0.0, anglex, angley, anglez; //joint7 is 90deg rotated w.r.t. global coordinate
                    }
                    else {
                        //to make global -x axis (5deg) & -y axis (3deg)
                        double anglex = -5*M_PI/180.0*2.0*M_PI*fx*cos(2.0*M_PI*fx*(time_ - est_time_)) -3*M_PI/180.0*2.0*M_PI*fy*cos(2.0*M_PI*fy*(time_ - est_time_));
                        double angley = -5*M_PI/180.0*2.0*M_PI*fx*cos(2.0*M_PI*fx*(time_ - est_time_)) +3*M_PI/180.0*2.0*M_PI*fy*cos(2.0*M_PI*fy*(time_ - est_time_));                                            
                        
                        vel_vec_null << 0.0, 0.0, 0.0, anglex, angley, 0.0;
                    }

                    if (getcalibration_){
                    fout_ << Fext_.transpose() << "\n";
                    }                                
                }
                else { //when estimation is finished
                    if (!trjectory_end_){                    
                        trjectory_end_ = true;
                        
                        if (getcalibration_) {
                            fout_.close();          
                        }
                    }
                    vel_vec_null.setZero();
                }
                //---------------------------------------------------------------------------//                
                    
                vel_vec = hGr_local_pinv_ * vel_vec_pseudo + hGr_local_Null_ * (vel_vec_null_forpseudo + vel_vec_null);                
            }
            else{  //when pseudo motion is end                
                // maintain zero velocity after the trajectory is finished to avoid hard stop -----------//                                                
                vel_vec.setZero();                                
                // ------------------------------------------------------------------------------------//
            }

            T_vel_ = T_vel_ * vel_to_SE3(vel_vec, dt_);   //velocity integration to make position
            pinocchio::SE3 H_EE_ref_estimation;
            H_EE_ref_estimation = H_ee_ref_;                
            H_EE_ref_estimation = H_EE_ref_estimation * T_vel_;                
            SE3ToVector(H_EE_ref_estimation, sampleEE_.pos);

            eeTask_->setReference(sampleEE_);
            //////////////////

            solveHQP(); 
        }                   

        if (ctrl_mode_ == 12){ //e //identification motion w/ mobile motion 
            if (mode_change_){
                //remove  
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture
                initPostureTraj(2.0, JointMoveType::Home);

                //ee
                eeTask_->setDesiredinertia(MatrixXd::Identity(6,6));
                H_ee_ref_ = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_;

                //mobility                
                if (ismobile_) {                    
                    target_distance_ = 1.5;
                    target_time_ = 15.0;
                    // target_velocity_ = target_distance_ / target_time_;                                        
                    
                    //*----- Use of mobileTask and eeTask together diverge (why?) -----*//
                    // tsid_->addMotionTask(*mobileTask_ori_, 1.0, 1);                                        
                    // mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));     

                    tsid_->addMotionTask(*mobileTask_trans_, 0.1, 1);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));                         

                    H_mobile_ref_ = robot_->getMobilePosition(data_, 5); //5 means state.q_ at panda joint 1 
                    trajMobile_Cubic_->setStartTime(time_);
                    trajMobile_Cubic_->setDuration(target_time_);
                    trajMobile_Cubic_->setInitSample(H_mobile_ref_); 

                    H_mobile_ref_.translation()(0) += target_distance_;                   
                    trajMobile_Cubic_->setGoalSample(H_mobile_ref_);  
                }
               
                mode_change_ = false;
                trjectory_end_ = false;
                
                est_time_ = time_;
                T_vel_.setIdentity();                
            }

            updateMobile();
            updatePosture();                        
            ////////////////// 

            VectorXd vel_vec, vel_vec_pseudo, vel_vec_null, vel_vec_null_forpseudo;            
            vel_vec.resize(6);
            vel_vec_pseudo.resize(3);   
            vel_vec_null.resize(6);                                
            vel_vec_null_forpseudo.resize(6);                                           
            if (time_ - est_time_ < target_time_){  
                //for pseudo motion----------------------------------------------------------//                
                //constant velocity
                // vel_vec_pseudo  = R_joint7_atHome_ * Vector3d(target_velocity_, 0.0, 0.0); // -0.01 m/s in global x axis
                
                //cubic velocity
                double a1, a2, vel_tra;
                a1 = +6.0 / pow(target_time_, 2) * target_distance_;
                a2 = -6.0 / pow(target_time_, 3) * target_distance_;
                vel_tra = a1 * (time_ - est_time_) + a2 * pow(time_ - est_time_, 2);
                vel_vec_pseudo  = R_joint7_atHome_ * Vector3d(vel_tra, 0.0, 0.0); // -0.01 m/s in global x axis                

                //vel_vec_pseudo should be used here to eliminate rx motion in pseudo motion. see the relation of matrix hGr_local_pinv_ and hGr_local_Null_
                vel_vec_null_forpseudo << vel_vec_pseudo(0), vel_vec_pseudo(1), 0.0, 0.0, 0.0, 0.0;                  
                //---------------------------------------------------------------------------//                

                //for null motion------------------------------------------------------------//
                if (time_ - est_time_ < traj_length_in_time_){                                        
                    double fx = 0.4;                                
                    double fy = 0.4;                                
                    double fz = 0.4;                                
                    if (isrobotiq_) { 
                        //to make global -x axis (5deg) & -y axis (3deg)
                        double anglex = -8*M_PI/180.0*2.0*M_PI*fx*cos(2.0*M_PI*fx*(time_ - est_time_));
                        double angley = +5*M_PI/180.0*2.0*M_PI*fy*cos(2.0*M_PI*fy*(time_ - est_time_));
                        double anglez = -3*M_PI/180.0*2.0*M_PI*fz*cos(2.0*M_PI*fz*(time_ - est_time_));                        
                        // double anglez = 0.0;                        
                    
                        vel_vec_null << 0.0, 0.0, 0.0, anglex, angley, anglez;
                    }
                    else {
                        //to make global -x axis (5deg) & -y axis (3deg)
                        double anglex = -5*M_PI/180.0*2.0*M_PI*fx*cos(2.0*M_PI*fx*(time_ - est_time_)) -3*M_PI/180.0*2.0*M_PI*fy*cos(2.0*M_PI*fy*(time_ - est_time_));
                        double angley = -5*M_PI/180.0*2.0*M_PI*fx*cos(2.0*M_PI*fx*(time_ - est_time_)) +3*M_PI/180.0*2.0*M_PI*fy*cos(2.0*M_PI*fy*(time_ - est_time_));                                            
                        
                        vel_vec_null << 0.0, 0.0, 0.0, anglex, angley, 0.0;
                    }                    
                }
                else { //when estimation is finished
                    if (!trjectory_end_){                    
                        trjectory_end_ = true;                                             
                    }
                    vel_vec_null.setZero();
                }
                //---------------------------------------------------------------------------//                
                    
                vel_vec = hGr_local_pinv_ * vel_vec_pseudo + hGr_local_Null_ * (vel_vec_null_forpseudo + vel_vec_null);                
            }
            else{  //when pseudo motion is end                
                // maintain zero velocity after the trajectory is finished to avoid hard stop -----------//                                                
                vel_vec.setZero();                                
                // ------------------------------------------------------------------------------------//
            }

            T_vel_ = T_vel_ * vel_to_SE3(vel_vec, dt_);   //velocity integration to make position
            pinocchio::SE3 H_EE_ref_estimation;
            H_EE_ref_estimation = H_ee_ref_;                
            H_EE_ref_estimation = H_EE_ref_estimation * T_vel_;                
            SE3ToVector(H_EE_ref_estimation, sampleEE_.pos);

            eeTask_->setReference(sampleEE_);
            //////////////////

            solveHQP();            
        }           

        //---------------------------------------------------------------------------------------------------------//  
        //------------------------------------------- control motion ----------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------//   
        if (ctrl_mode_ == 21){ //c //admittance control
            if (mode_change_){
                //remove      
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture 
                initPostureTraj(2.0, JointMoveType::Home);

                //ee
                initEETraj(wbd_duration_);
                trajEE_Cubic_->setGoalSample(H_ee_ref_);

                //mobility                
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);                    
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));        

                    initMobileTraj(2.0); 
                }
               
                mode_change_ = false;
                
                est_time_ = time_;      
                initial_calibration_update_ = false;          
                
                //damping gain for addmittance control
                Dinv_gain_ << 0.01, 0.01, 0.01, 0.01, 0.01, 0.03; 
                Dinv_gain_ *= dt_;
            }

            updateMobile();
            updatePosture(); 
            //////////////////   
            if ((!initial_calibration_update_) && (time_ - est_time_ > 0.5)){ //update calibration after controller runs
                Fext_calibration_ = Fext_; //Fext is in GLOBAL
                initial_calibration_update_ = true;
                cout << "initial ext_calibration_" << endl;
                cout << Fext_calibration_.transpose() << endl;            

                bool a[6] = {false};
                for (int i=0; i<6; i++) {
                    a[i] = Dinv_gain_(i) * eeTask_->Kp()(i) < 1.0;
                }                
                cout << "Kf gain verification" << endl;
                cout << a[0] << "   "  << a[1] << "   "  << a[2] << "   "  << a[3] << "   "  << a[4] << "   "  << a[5] << endl;                                                                                
            }
            if (initial_calibration_update_) {                                                                                                                
                SE3 m_wMl;                
                m_wMl = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_;                                                
                m_wMl.translation() << 0.0, 0.0, 0.0;
                
                Force Fext_global;
                Fext_global = Fext_ - Fext_calibration_;

                Vector3d offset_vec_global, offset_vec_local;
                // offset_vec_global(0) =  Dinv_gain_(5) * noise_elimination(Fext_global.angular()(2), 0.3) * 0.0;
                // offset_vec_global(1) =  Dinv_gain_(1) * noise_elimination(Fext_global.linear()(1), 1.0) * 0.0;
                // offset_vec_global(2) = -Dinv_gain_(3) * noise_elimination(Fext_global.angular()(0), 0.0);                

                offset_vec_global(0) =  Dinv_gain_(0) * noise_elimination(Fext_global.linear()(0), 1.0);
                offset_vec_global(1) =  Dinv_gain_(1) * noise_elimination(Fext_global.linear()(1), 1.0);
                offset_vec_global(2) =  Dinv_gain_(2) * noise_elimination(Fext_global.linear()(2), 1.0);      

                offset_vec_local = m_wMl.actInv(offset_vec_global); //global to local                
                
                SE3 Fext_offset;
                Fext_offset.setIdentity();
                Fext_offset.translation() = offset_vec_local;  
                //////////////////  

                H_ee_ref_ = H_ee_ref_ * Fext_offset; //integration manner                                                                                                                             
                
                ////////////////////////////////////////////////////////
                // offset_vec_local.setZero();
                // offset_vec_local(2) = Dinv_gain_(3) * noise_elimination((Fext_-Fext_calibration_)(3), 1.0);                
                // H_ee_ref_.translation() += -offset_vec_local; //integration manner                                                                             

                // // calibration update --> hard to use, if position is changed a lot, the use of f button strategy is better than calibration update
                // if (fabs(Fext_offset.translation()(2)) < 1e-5) {
                //     Fext_calibration_ = Fext_;
                //     cout << "updated Fext_calibration_" << endl;
                //     cout << Fext_calibration_.transpose() << endl;            
                // } 
            }            
           
            SE3ToVector(H_ee_ref_, sampleEE_.pos);

            eeTask_->setReference(sampleEE_);
            //////////////////

            solveHQP();
        } 

        if (ctrl_mode_ == 22){ //v //impedance control
            if (mode_change_){
                //remove      
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture
                initPostureTraj(2.0, JointMoveType::Home);

                //ee
                initEETraj(wbd_duration_);
                trajEE_Cubic_->setGoalSample(H_ee_ref_);   

                //mobility
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);                    
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));        

                    initMobileTraj(2.0);   
                }
               
                mode_change_ = false;                                                
            }            

            updateMobile();
            updatePosture(); 
            //////////////////                        
            
            if (1) { 
                //to make K(x-xd)=0, put xd=x 
                H_ee_ref_.translation() = (robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_).translation();
                
                //inertia shaping    
                // Me_inv_ = 
                eeTask_->setDesiredinertia(Me_inv_);
            }
            else {   
                //to make K(x-xd)=0, put K=0 
                Vector6d a;
                a = eeTask_->Kp();
                a.head(3) << 0.0, 0.0, 0.0;
                eeTask_->Kp(a); //after this task, Kp should be returned to original gain
            }                        

            SE3ToVector(H_ee_ref_, sampleEE_.pos);

            eeTask_->setReference(sampleEE_);
            //////////////////

            solveHQP();
        }                               

        //---------------------------------------------------------------------------------------------------------//  
        //------------------------------------------- test motion -------------------------------------------------//  
        //---------------------------------------------------------------------------------------------------------// 
        if (ctrl_mode_ == 101){ //3 //test move: chicken head motion with +0.1m mobile motion
            if (mode_change_){
                //remove
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture
                initPostureTraj(2.0, JointMoveType::Home);

                //ee
                initEETraj(wbd_duration_);
                trajEE_Cubic_->setGoalSample(H_ee_ref_);

                //mobility                
                if (ismobile_) {
                    tsid_->addMotionTask(*mobileTask_ori_, 1.0, 0);
                    mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));     

                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));     

                    H_mobile_ref_ = robot_->getMobilePosition(data_, 5); //5 means state.q_ at panda joint 1 
                    trajMobile_Cubic_->setStartTime(time_);
                    trajMobile_Cubic_->setDuration(2.0);
                    trajMobile_Cubic_->setInitSample(H_mobile_ref_);
                    
                    H_mobile_ref_.translation()(0) += 0.1;
                    trajMobile_Cubic_->setGoalSample(H_mobile_ref_);     
                }

                mode_change_ = false;
                est_time_ = time_;
            }

            updateAndSolve();
            if (time_ > est_time_ + 2.0 + 3.0) state_.torque_.head(2).setZero();
        }  

        if (ctrl_mode_ == 102){ //4 //test move: chicken head motion with -0.1m mobile motion
            if (mode_change_){
                //remove
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture
                initPostureTraj(2.0, JointMoveType::Home);

                //ee
                initEETraj(wbd_duration_);
                trajEE_Cubic_->setGoalSample(H_ee_ref_);

                //mobility                
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_ori_, 1.0, 0);
                    mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));     

                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));                         

                    H_mobile_ref_ = robot_->getMobilePosition(data_, 5); //5 means state.q_ at panda joint 1 
                    trajMobile_Cubic_->setStartTime(time_);
                    trajMobile_Cubic_->setDuration(2.0);
                    trajMobile_Cubic_->setInitSample(H_mobile_ref_);
                    
                    H_mobile_ref_.translation()(0) -= 0.1;
                    trajMobile_Cubic_->setGoalSample(H_mobile_ref_);     
                }

                mode_change_ = false;
                est_time_ = time_;
            }

            updateAndSolve();
            if (time_ > est_time_ + 2.0 + 3.0) state_.torque_.head(2).setZero();
        }  

        if (ctrl_mode_ == 103){ //5 //test move: mobile base backward during 5sec, maintaining posture        
            if (mode_change_){
                //remove
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);

                //posture               
                initPostureTraj(2.0, JointMoveType::Home);            

                mode_change_ = false;
                est_time_ = time_;
            }
            // husky
            if (est_time_ + 5.0 > time_) {                
                state_.torque_(0) = -50.;
                state_.torque_(1) = -50.;                
            }          
            else{
                state_.torque_(0) = 0.0;
                state_.torque_(1) = 0.0;                
            }

            updatePosture(); 
            solveHQP();         
        }

        if (ctrl_mode_ == 104){ //test move: path planner based mobile motion with SE3 maintenance
            if (mode_change_){
                resetAllTasks();

                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 1);
                eeTask_->setDesiredinertia(MatrixXd::Identity(6,6));
                if (ismobile_) {
                    tsid_->addMotionTask(*mobileTask_ori_, 0.1, 1);
                    mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 1);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));
                }

                initPostureTraj(1.0, JointMoveType::Hold);
                initEETraj(1.0);
                trajEE_Cubic_->setGoalSample(H_ee_ref_);

                // store initial EE-mobile offset (global frame) and initial EE orientation
                {
                    pinocchio::SE3 H_mob_init = robot_->getMobilePosition(data_, 5);
                    T_vel_.translation() = H_ee_ref_.translation() - H_mob_init.translation();
                    T_vel_.rotation()    = H_ee_ref_.rotation();
                }

                // request path from planner
                H_mobile_ref_ = robot_->getMobilePosition(data_, 5);
                double cur_theta = mobileYaw(H_mobile_ref_);

                mobile_path_req_.current_mobile_state.x     = H_mobile_ref_.translation()(0);
                mobile_path_req_.current_mobile_state.y     = H_mobile_ref_.translation()(1);
                mobile_path_req_.current_mobile_state.theta = cur_theta;
                mobile_path_req_.target_mobile_pose.x       = H_mobile_ref_.translation()(0) + 2.3;
                mobile_path_req_.target_mobile_pose.y       = H_mobile_ref_.translation()(1) - 1.5;
                mobile_path_req_.target_mobile_pose.theta   = cur_theta - 0.707;
                // mobile_path_req_.obstacles2d.clear();
                setMujocoObstacles();

                RCLCPP_INFO(node_->get_logger(), "[104] request: start(%.2f, %.2f, %.2f) -> goal(%.2f, %.2f, %.2f)",
                    mobile_path_req_.current_mobile_state.x,
                    mobile_path_req_.current_mobile_state.y,
                    mobile_path_req_.current_mobile_state.theta,
                    mobile_path_req_.target_mobile_pose.x,
                    mobile_path_req_.target_mobile_pose.y,
                    mobile_path_req_.target_mobile_pose.theta);

                if (callMobilePathPlanner() && !mobile_path_res_.mobile_path.points.empty()){
                    node_num_ = (double)(mobile_path_res_.mobile_path.points.size()) - 1.0;
                    auto& first = mobile_path_res_.mobile_path.points.front();
                    auto& last  = mobile_path_res_.mobile_path.points.back();
                    RCLCPP_INFO(node_->get_logger(), "[104] Path received: %d waypoints, first(%.2f,%.2f) last(%.2f,%.2f)",
                        (int)node_num_+1, first.x, first.y, last.x, last.y);
                } else {
                    node_num_ = -1;
                    RCLCPP_WARN(node_->get_logger(), "Path planner call failed");
                }

                if (ismobile_) {
                    trajMobile_Cubic_->setStartTime(time_);
                    trajMobile_Cubic_->setDuration(0.001);
                    trajMobile_Cubic_->setInitSample(H_mobile_ref_);
                    trajMobile_Cubic_->setGoalSample(H_mobile_ref_);
                }

                mode_change_          = false;
                fine_adjust_init_        = false;
                mobile_path_succeed_  = false;
                stime_                = time_;
                prev_node_            = -1;
                node_index_           = 0;
            }

            if (ismobile_ && node_num_ != -1){
                int idx = (int)node_index_;
                auto& pt = mobile_path_res_.mobile_path.points[idx];

                setPlanarPose(H_mobile_ref_, pt.x, pt.y, pt.theta);

                if (node_index_ < node_num_){
                    if ((int)prev_node_ != idx){
                        trajMobile_Cubic_->setStartTime(time_);
                        trajMobile_Cubic_->setDuration(0.001);
                        trajMobile_Cubic_->setInitSample(robot_->getMobilePosition(data_, 5));
                        trajMobile_Cubic_->setGoalSample(H_mobile_ref_);

                        // EE reference follows mobile: fixed global orientation, position offset constant
                        H_ee_ref_.translation() = H_mobile_ref_.translation() + T_vel_.translation();
                        H_ee_ref_.rotation()    = T_vel_.rotation();
                        trajEE_Cubic_->setStartTime(time_);
                        trajEE_Cubic_->setDuration(0.001);
                        trajEE_Cubic_->setInitSample(robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_);
                        trajEE_Cubic_->setGoalSample(H_ee_ref_);

                        prev_node_ = (double)idx;
                        stime_     = time_;
                    }
                    if (stime_ + 0.1 <= time_)
                        node_index_ += 1.0;
                } else {
                    if (!fine_adjust_init_){
                        tsid_->updateTaskWeight("task-mobile-ori", 1.);
                        tsid_->updateTaskWeight("task-mobile-trans", 0.01);

                        trajMobile_Cubic_->setStartTime(time_);
                        trajMobile_Cubic_->setDuration(1.5);
                        trajMobile_Cubic_->setInitSample(robot_->getMobilePosition(data_, 5));
                        trajMobile_Cubic_->setGoalSample(H_mobile_ref_);

                        // EE reference follows mobile: fixed global orientation, position offset constant
                        H_ee_ref_.translation() = H_mobile_ref_.translation() + T_vel_.translation();
                        H_ee_ref_.rotation()    = T_vel_.rotation();

                        trajEE_Cubic_->setStartTime(time_);
                        trajEE_Cubic_->setDuration(1.5);
                        trajEE_Cubic_->setInitSample(robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_);
                        trajEE_Cubic_->setGoalSample(H_ee_ref_);

                        fine_adjust_init_ = true;
                    }

                    if (!mobile_path_succeed_){
                        pinocchio::SE3 cur = robot_->getMobilePosition(data_, 5);
                        double cur_th = mobileYaw(cur);
                        double ref_th = mobileYaw(H_mobile_ref_);
                        double th_err = fabs(cur_th - ref_th);
                        if (th_err > M_PI) th_err = 2*M_PI - th_err;
                        if (th_err < 0.05){
                            mobile_path_succeed_ = true;
                            RCLCPP_INFO(node_->get_logger(), "[104] Path complete. theta_err: %.3f rad -> holding position", th_err);
                        }
                    } 
                }
            }

            if (!mobile_path_succeed_) {
                pinocchio::SE3 mb_ = robot_->getMobilePosition(data_, 5);
                double th_ = mobileYaw(mb_);
                RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500, "[104] node: %d / %d, pos: %.2f %.2f theta: %.2f",
                    (int)node_index_, (int)node_num_,
                    mb_.translation()(0), mb_.translation()(1), th_);
            }

            updateAndSolve();
            if (mobile_path_succeed_) state_.torque_.head(2).setZero();
        }

        if (ctrl_mode_ == 105){ //test move: path planner based mobile-only motion with joint posture maintenance
            if (mode_change_){
                resetAllTasks();

                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                if (ismobile_) {
                    tsid_->addMotionTask(*mobileTask_ori_, 0.1, 1);
                    mobileTask_ori_->setDesiredinertia(MatrixXd::Identity(6,6));
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 1);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));
                }

                initPostureTraj(1.0, JointMoveType::Hold);

                // request path from planner
                H_mobile_ref_ = robot_->getMobilePosition(data_, 5);
                double cur_theta = mobileYaw(H_mobile_ref_);

                mobile_path_req_.current_mobile_state.x     = H_mobile_ref_.translation()(0);
                mobile_path_req_.current_mobile_state.y     = H_mobile_ref_.translation()(1);
                mobile_path_req_.current_mobile_state.theta = cur_theta;
                // Dubins is forward-only and the tables sit ahead/left, so aim the goal to the
                // OPEN right side (-y) to avoid the forward-left loop that clips the tables.
                mobile_path_req_.target_mobile_pose.x       = H_mobile_ref_.translation()(0) + 1.3;
                mobile_path_req_.target_mobile_pose.y       = H_mobile_ref_.translation()(1) + 2.5;
                mobile_path_req_.target_mobile_pose.theta   = cur_theta - 0.707;
                // mobile_path_req_.obstacles2d.clear();
                setMujocoObstacles();

                if (callMobilePathPlanner() && !mobile_path_res_.mobile_path.points.empty()){
                    node_num_ = (double)(mobile_path_res_.mobile_path.points.size()) - 1.0;
                } else {
                    node_num_ = -1;
                }

                mode_change_          = false;
                fine_adjust_init_        = false;
                mobile_path_succeed_  = false;
                stime_                = time_;
                prev_node_            = -1;
                node_index_           = 0;

                // logs
                RCLCPP_INFO(node_->get_logger(), "[105] request: start(%.2f, %.2f, %.2f) -> goal(%.2f, %.2f, %.2f)",
                    mobile_path_req_.current_mobile_state.x,
                    mobile_path_req_.current_mobile_state.y,
                    mobile_path_req_.current_mobile_state.theta,
                    mobile_path_req_.target_mobile_pose.x,
                    mobile_path_req_.target_mobile_pose.y,
                    mobile_path_req_.target_mobile_pose.theta);
                if (node_num_ != -1){
                    auto& first = mobile_path_res_.mobile_path.points.front();
                    auto& last  = mobile_path_res_.mobile_path.points.back();
                    RCLCPP_INFO(node_->get_logger(), "[105] Path received: %d waypoints, first(%.2f,%.2f) last(%.2f,%.2f)",
                        (int)node_num_+1, first.x, first.y, last.x, last.y);
                } else {
                    RCLCPP_WARN(node_->get_logger(), "[105] Path planner call failed");
                }
            } //mode_change finished

            if (ismobile_ && node_num_ != -1){
                int idx = (int)node_index_;
                auto& pt = mobile_path_res_.mobile_path.points[idx];

                setPlanarPose(H_mobile_ref_, pt.x, pt.y, pt.theta);

                if (node_index_ < node_num_){
                    if ((int)prev_node_ != idx){
                        prev_node_ = (double)idx;
                        stime_     = time_;
                    }
                    if (stime_ + 0.1 <= time_)
                        node_index_ += 1.0;
                } else {
                    if (!fine_adjust_init_){
                        tsid_->updateTaskWeight("task-mobile-ori", 1.);
                        tsid_->updateTaskWeight("task-mobile-trans", 0.01);

                        trajMobile_Cubic_->setStartTime(time_);
                        trajMobile_Cubic_->setDuration(1.5);
                        trajMobile_Cubic_->setInitSample(robot_->getMobilePosition(data_, 5));
                        trajMobile_Cubic_->setGoalSample(H_mobile_ref_);
                        fine_adjust_init_ = true;
                    }
                    
                    if (!mobile_path_succeed_){
                        pinocchio::SE3 cur = robot_->getMobilePosition(data_, 5);
                        double cur_th = mobileYaw(cur);
                        double ref_th = mobileYaw(H_mobile_ref_);
                        double th_err = fabs(cur_th - ref_th);
                        if (th_err > M_PI) th_err = 2*M_PI - th_err;
                        if (th_err < 0.05)
                            mobile_path_succeed_ = true;
                    }
                }

               
            } //   if (ismobile_ && node_num_ != -1)

            if (ismobile_ && node_num_ != -1 && node_index_ >= node_num_) {
                updateMobileOri();
            } else {
                SE3ToVector(H_mobile_ref_, sampleMobile_.pos);
                mobileTask_ori_->setReference(sampleMobile_);
                mobileTask_trans_->setReference(sampleMobile_);
            }
            updatePosture();
            solveHQP();

            // logs
            if (mobile_path_succeed_){
                state_.torque_.head(2).setZero();
                RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[105] Path complete, holding position");
            } else {
                pinocchio::SE3 mb_ = robot_->getMobilePosition(data_, 5);
                double th_ = mobileYaw(mb_);
                RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500, "[105] node: %d / %d, pos: %.2f %.2f theta: %.2f",
                    (int)node_index_, (int)node_num_,
                    mb_.translation()(0), mb_.translation()(1), th_);
            }
        }

        //---------------------------------------------------------------------------------------------------------//
        //------------------------------------- Nav2 cmd_vel following --------------------------------------------//
        //---------------------------------------------------------------------------------------------------------//
        // Base follows Nav2 cmd_vel outside the HQP: a PI on the measured base velocity gives the wheel
        // torques, which replace the wheel entries of the HQP result (wheels braked when idle).
        // Arm holds the ready posture via HQP. The base acceleration is given to the QP as a fixed
        // value (task-wheel-acc, priority 0), so the arm tasks are solved with the arm only.
        if (ctrl_mode_ == 106){ //9
            if (mode_change_){
                resetAllTasks();

                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                if (ismobile_) tsid_->addMotionTask(*wheelAccTask_, 1.0, 0);

                // arm: current -> ready posture (no motion when started from the home keyframe)
                initPostureTraj(2.0, JointMoveType::Ready);

                // Limits and gains (ROS params, defaults below)
                nav_cmd_timeout_   = declare_or_get<double>("nav_cmd_timeout", 0.5);        // [s]
                nav_max_lin_vel_   = declare_or_get<double>("nav_max_lin_vel", 0.5);        // [m/s]
                nav_max_ang_vel_   = declare_or_get<double>("nav_max_ang_vel", 1.0);        // [rad/s]
                nav_max_lin_acc_   = declare_or_get<double>("nav_max_lin_acc", 0.45);       // [m/s^2]
                nav_max_ang_acc_   = declare_or_get<double>("nav_max_ang_acc", 1.0);        // [rad/s^2]
                // wheel torque = PI(v error) -/+ PI(w error) [Nm]
                nav_kp_v_          = declare_or_get<double>("nav_kp_v", 200.0);
                nav_ki_v_          = declare_or_get<double>("nav_ki_v", 400.0);
                nav_kp_w_          = declare_or_get<double>("nav_kp_w", 40.0);
                nav_ki_w_          = declare_or_get<double>("nav_ki_w", 100.0);
                nav_max_wheel_tau_ = declare_or_get<double>("nav_max_wheel_torque", 80.0);  // [Nm]
                nav_wheel_brake_   = declare_or_get<double>("nav_wheel_brake", 30.0);       // [Nm/(rad/s)]

                nav_v_ref_ = nav_w_ref_ = 0.0;
                nav_v_cmd_ = nav_w_cmd_ = 0.0;
                nav_i_v_ = nav_i_w_ = 0.0;
                nav_cmd_time_  = -1.0e9;  // ignore cmd_vel received before entering
                nav_prev_time_ = time_;
                nav_wheel_acc_.setZero();

                // measurement (EE goal = point - standoff along the approach direction)
                meas_extend_time_  = declare_or_get<double>("meas_extend_time", 1.5);       // [s] EE to the point
                meas_retract_radius_ = declare_or_get<double>("meas_retract_radius", 0.8);  // [m] > meas_reach_radius
                meas_retract_margin_ = declare_or_get<double>("meas_retract_margin", 0.1);  // [rad] joint limit margin
                meas_retract_time_   = declare_or_get<double>("meas_retract_time", 1.5);    // [s] back to ready
                nav_meas_idx_   = -1;
                nav_meas_retracting_ = false;
                meas_done_.assign(meas_points_.size(), false);

                mode_change_ = false;
                RCLCPP_INFO(node_->get_logger(),
                    "[106] Nav2 cmd_vel following (HQP, Panda ready posture): base(%.2f, %.2f, %.2f), limits v=%.2f w=%.2f, wheel torque %.0f Nm",
                    state_.q_(0), state_.q_(1), state_.q_(2), nav_max_lin_vel_, nav_max_ang_vel_, nav_max_wheel_tau_);
            }

            double v_cmd = 0.0, w_cmd = 0.0, dt = 0.0;
            if (ismobile_) {
                // Use the real sim-time step; only guard against large jumps (e.g. sim reset)
                dt = std::clamp(time_ - nav_prev_time_, 0.0, 0.1);
                nav_prev_time_ = time_;

                // 1) Latest cmd_vel (stop on timeout) with velocity/accel limits
                //    (no slow-down for measurement: the base keeps the Nav2 speed)
                v_cmd = std::clamp(nav_v_cmd_, -nav_max_lin_vel_, nav_max_lin_vel_);
                w_cmd = std::clamp(nav_w_cmd_, -nav_max_ang_vel_, nav_max_ang_vel_);
                if (time_ - nav_cmd_time_ > nav_cmd_timeout_) v_cmd = w_cmd = 0.0;
                const double dv = std::clamp(v_cmd - nav_v_ref_, -nav_max_lin_acc_*dt, nav_max_lin_acc_*dt);
                const double dw = std::clamp(w_cmd - nav_w_ref_, -nav_max_ang_acc_*dt, nav_max_ang_acc_*dt);
                nav_v_ref_ += dv;
                nav_w_ref_ += dw;

                // 2) Base acceleration given to the HQP = reference acceleration (the base velocity PI
                //    below keeps the base close to the reference).
                //    Converted with the HQP model kinematics (RobotWrapper S: r = 0.165, b = 0.571/2,
                //    v = r(wl+wr)/2, w = r(wr-wl)/(2b)), so the model base accel equals the reference.
                //    The loop runs on wall time but time_ is sim time: on ticks where the sim has not stepped
                //    yet, dt = 0. Keep the last value then (setting 0 made the value flicker every tick).
                if (dt > 1e-6) {
                    const double a_v = dv/dt;   // 선가속도
                    const double a_w = dw/dt;   // 각가속도
                    const double r_model = 0.165, b_model = 0.571/2.0;  // 바퀴 반지름, 바퀴 간격/2
                    nav_wheel_acc_ << (a_v - b_model*a_w)/r_model, (a_v + b_model*a_w)/r_model; // 좌/우 바퀴 각가속도로 변환
                }
                wheelAccTask_->setWheelAcc(nav_wheel_acc_(0), nav_wheel_acc_(1));   // QP에 바퀴 가속도 고정
            }

            if (ismobile_) {
                // 3) Measurement: extend to the first new point in reach.
                //    A measured point is armed again once it has left the reach, so it is measured
                //    every time the robot passes by (but not re-extended right after a joint-limit retract).
                for (size_t i = 0; i < meas_done_.size(); i++)
                    if (meas_done_[i] && !meas_in_reach_[i] && (int)i != nav_meas_idx_) meas_done_[i] = false;
                if (nav_meas_idx_ < 0) {
                    for (size_t i = 0; i < meas_in_reach_.size(); i++)
                        if (meas_in_reach_[i] && !meas_done_[i]) { startMeasExtend((int)i); break; }
                }
                else if (nav_meas_idx_ >= 0 && !nav_meas_retracting_) updateMeasHold();   // may start the retract
                else if (nav_meas_retracting_ && time_ - nav_meas_t0_ >= meas_retract_time_) {
                    RCLCPP_INFO(node_->get_logger(), "[106] point %d done, arm at ready", nav_meas_idx_);
                    nav_meas_idx_ = -1;
                    nav_meas_retracting_ = false;
                }
            }

            // Arm: posture task, base accel fixed (torque_ = HQP accelerations [wheel 2, arm 7];
            // the wheel entries are replaced by the wheel torques below)
            updateAndSolve();

            if (ismobile_) {
                // 4) Measured base velocity (forward speed, yaw rate)
                const double th = state_.q_(2);
                const double v_meas = cos(th)*state_.v_(0) + sin(th)*state_.v_(1);
                const double w_meas = state_.v_(2);

                const bool idle = (v_cmd == 0.0 && w_cmd == 0.0 && nav_v_ref_ == 0.0 && nav_w_ref_ == 0.0);
                if (idle) {
                    // 5a) Idle: brake the wheels (front left, front right) so the base does not drift
                    nav_i_v_ = nav_i_w_ = 0.0;
                    for (int i = 0; i < 2; i++)
                        state_.torque_(i) = std::clamp(-nav_wheel_brake_*state_.v_(3+i), -nav_max_wheel_tau_, nav_max_wheel_tau_);
                } else {
                    // 5b) Moving: PI on base velocity with anti-windup
                    const double e_v = nav_v_ref_ - v_meas;
                    const double e_w = nav_w_ref_ - w_meas;
                    nav_i_v_ = std::clamp(nav_i_v_ + e_v*dt, -nav_max_wheel_tau_/nav_ki_v_, nav_max_wheel_tau_/nav_ki_v_);
                    nav_i_w_ = std::clamp(nav_i_w_ + e_w*dt, -nav_max_wheel_tau_/nav_ki_w_, nav_max_wheel_tau_/nav_ki_w_);
                    const double u_v = nav_kp_v_*e_v + nav_ki_v_*nav_i_v_;
                    const double u_w = nav_kp_w_*e_w + nav_ki_w_*nav_i_w_;

                    // Wheel torques: 0 = left, 1 = right (+ = forward)
                    state_.torque_(0) = std::clamp(u_v - u_w, -nav_max_wheel_tau_, nav_max_wheel_tau_);
                    state_.torque_(1) = std::clamp(u_v + u_w, -nav_max_wheel_tau_, nav_max_wheel_tau_);
                }

                RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                    "[106] cmd(v=%.2f w=%.2f) ref(v=%.2f w=%.2f) meas(v=%.2f w=%.2f) base(%.2f, %.2f, %.2f) tau(%.1f, %.1f)%s",
                    v_cmd, w_cmd, nav_v_ref_, nav_w_ref_, v_meas, w_meas,
                    state_.q_(0), state_.q_(1), th, state_.torque_(0), state_.torque_(1), idle ? " idle" : "");
            }
        }

        if (ctrl_mode_ == 99){ //p //print current ee state
            if (mode_change_){
                //remove     
                resetAllTasks();

                //add
                tsid_->addMotionTask(*postureTask_, 1e-6, 1);
                tsid_->addMotionTask(*torqueBoundsTask_, 1.0, 0);
                tsid_->addMotionTask(*eeTask_, 1.0, 0);

                //posture
                initPostureTraj(2.0, JointMoveType::Hold);

                //ee
                initEETraj(wbd_duration_);
                trajEE_Cubic_->setGoalSample(H_ee_ref_);

                cout << "current EE" << endl;
                cout << H_ee_ref_ << endl;

                //mobility                
                if (ismobile_) {                    
                    tsid_->addMotionTask(*mobileTask_trans_, 1.0, 0);
                    mobileTask_trans_->setDesiredinertia(MatrixXd::Identity(6,6));     

                    initMobileTraj(2.0); 
                }

                mode_change_ = false;                              
            }

            updateAndSolve();  
        }
    }        

    void FrankaHuskyWrapper::franka_output(VectorXd & qacc) { //from here to main code
        if (ismobile_) qacc = state_.torque_.tail(na_-2);
        else qacc = state_.torque_.tail(na_);
    }  
    void FrankaHuskyWrapper::husky_output(VectorXd & qvel) {
        qvel = state_.torque_.head(2);
    }  

    void FrankaHuskyWrapper::com(Eigen::Vector3d & com){
        //API:Vector of subtree center of mass positions expressed in the root joint of the subtree. 
        //API:In other words, com[j] is the CoM position of the subtree supported by joint j and expressed in the joint frame .         
        //API:The element com[0] corresponds to the center of mass position of the whole model and expressed in the global frame.
        com = robot_->com(data_);
    }

    void FrankaHuskyWrapper::position(pinocchio::SE3 & oMi){
        //API:Vector of absolute joint placements (wrt the world).
        oMi = robot_->position(data_, robot_->model().getJointId("panda_joint7"));
    }

    void FrankaHuskyWrapper::position_offset(pinocchio::SE3 & oMi){
        //API:Vector of absolute joint placements (wrt the world).
        oMi = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_;
    }

    void FrankaHuskyWrapper::position_link0_offset(pinocchio::SE3 & oMi){
        //API:Vector of absolute joint placements (wrt the world).
        SE3 panda_link0_ee;
        panda_link0_ee = robot_->framePosition(data_, robot_->model().getFrameId("panda_link0"));

        SE3 panda_joint7_offset;
        this->position_offset(panda_joint7_offset);
        
        oMi = panda_link0_ee.inverse() * panda_joint7_offset;    
    }

    void FrankaHuskyWrapper::velocity(pinocchio::Motion & vel){
        //API:Vector of joint velocities expressed at the centers of the joints.
        vel = robot_->velocity(data_, robot_->model().getJointId("panda_joint7"));

        // NOTES ////////////////////////////////////////////////////////////////////////////
        // data.v = f.placement.actInv(data.v[f.parent]), both are in LOCAL coordinate
        // T_offset.act(v_frame) is WRONG method, It means that applying offset w.r.t. global coord. to EE frame.                
        //////////////////////////////////////////////////////////////////////////////////////

        // code comparison ///////////////////////////        
        // To apply offset, Adj_mat should be used
        //////////////////////////////////////////////                                
        // cout << "data.v" << endl;
        // cout <<  robot_->velocity(data_, robot_->model().getJointId("panda_joint7")) << endl;        

        // cout << "data.v with Adj_mat_" << endl;
        // cout << vel.linear() + Adj_mat_.topRightCorner(3,3) * vel.angular() << endl;
        // cout << vel.angular() << endl;        
    }

    void FrankaHuskyWrapper::velocity_offset(pinocchio::Motion & vel){
        //API:Vector of joint velocities expressed at the centers of the joints.
        vel = robot_->velocity(data_, robot_->model().getJointId("panda_joint7"));
        
        vel.linear() = vel.linear() + Adj_mat_.topRightCorner(3,3) * vel.angular();
        vel.angular() = vel.angular(); 
    }

    void FrankaHuskyWrapper::velocity_origin(pinocchio::Motion & vel){
        //API:Vector of joint velocities expressed at the origin. (data.ov)
        //Same with "vel = m_wMl.act(v_frame);"
        vel = robot_->velocity_origin(data_, robot_->model().getJointId("panda_joint7"));
    }

    void FrankaHuskyWrapper::acceleration(pinocchio::Motion & accel){        
        //API:Vector of joint accelerations expressed at the centers of the joints frames. (data.a)
        accel = robot_->acceleration(data_, robot_->model().getJointId("panda_joint7"));                                        
    }

    void FrankaHuskyWrapper::acceleration_origin(pinocchio::Motion & accel){
        //API:Vector of joint accelerations expressed at the origin of the world. (data.oa)        
        //It is not available!!!!!!!!!!!!!!! (always zero), so acceleratioon_global is used.
        accel = robot_->acceleration_origin(data_, robot_->model().getJointId("panda_joint7"));
    }

    void FrankaHuskyWrapper::acceleration_origin2(pinocchio::Motion & accel){
        //It is defined becuase data.oa is not available (output always zero) 
        SE3 m_wMl;
        Motion a_frame;        
        robot_->framePosition(data_, robot_->model().getFrameId("panda_joint7"), m_wMl);       //data.oMi     
        robot_->frameAcceleration(data_, robot_->model().getFrameId("panda_joint7"), a_frame); //data.a         
        accel = m_wMl.act(a_frame);
    }

    void FrankaHuskyWrapper::force(pinocchio::Force & force){
        //API:Vector of body forces expressed in the local frame of the joint. 
        //API:For each body, the force represents the sum of all external forces acting on the body.
        force = robot_->force(data_, robot_->model().getJointId("panda_joint7"));
    }

    void FrankaHuskyWrapper::force_origin(pinocchio::Force & force){
        //API:Vector of body forces expressed in the world frame. 
        //API:For each body, the force represents the sum of all external forces acting on the body.        
        //It is not available!!!!!!!!!!!!!!! (always zero), so acceleratioon_global is used.
        force = robot_->force_origin(data_, robot_->model().getJointId("panda_joint7"));
    }

    void FrankaHuskyWrapper::force_origin2(pinocchio::Force & force){
        //It is defined becuase data.of is not available (output always zero)         
        SE3 m_wMl;
        Force f_frame;
        robot_->framePosition(data_, robot_->model().getFrameId("panda_joint7"), m_wMl);
        robot_->frameForce(data_, robot_->model().getFrameId("panda_joint7"), f_frame);
        force = m_wMl.act(f_frame);
    }

    void FrankaHuskyWrapper::tau(VectorXd & tau_vec){
        //API:Vector of joint torques (dim model.nv).
        //It is not available (output always zero)
        if (ismobile_) tau_vec = robot_->jointTorques(data_).tail(na_-2);
        else           tau_vec = robot_->jointTorques(data_).tail(na_);
    }

    void FrankaHuskyWrapper::ddq(VectorXd & ddq_vec){
        //API:The joint accelerations computed from ABA.
        //It is not available (output always zero), will be available with ABA method
        //even though with ABA method, the value is not reasonable (behave like torque, not ddq)
        if (ismobile_) ddq_vec = robot_->jointAcceleration(data_).tail(na_-2);
        else           ddq_vec = robot_->jointAcceleration(data_).tail(na_);
    }

    void FrankaHuskyWrapper::mass(MatrixXd & mass_mat){
        if (ismobile_) mass_mat = robot_->mass(data_).bottomRightCorner(na_-2, na_-2);
        else           mass_mat = robot_->mass(data_).bottomRightCorner(na_, na_);
    }

    void FrankaHuskyWrapper::nle(VectorXd & nle_vec){
        if (ismobile_) nle_vec = robot_->nonLinearEffects(data_).tail(na_-2);
        else           nle_vec = robot_->nonLinearEffects(data_).tail(na_);
    }

    void FrankaHuskyWrapper::g(VectorXd & g_vec){
        //API:Vector of generalized gravity (dim model.nv).
        if (ismobile_) g_vec = data_.g.tail(na_-2);
        else           g_vec = data_.g.tail(na_);
    }

    void FrankaHuskyWrapper::g_joint7(VectorXd & g_vec){
        Vector3d g_global;
        g_global << 0.0, 0.0, -9.81;
        
        SE3 m_wMl;                
        robot_->framePosition(data_, robot_->model().getFrameId("panda_joint7"), m_wMl);
        m_wMl.translation() << 0.0, 0.0, 0.0; //transform only with rotation
        g_vec = m_wMl.actInv(g_global);
    }

    void FrankaHuskyWrapper::g_local_offset(VectorXd & g_vec){
        Vector3d g_global;
        g_global << 0.0, 0.0, -9.81;
        
        SE3 m_wMl;                
        m_wMl = robot_->position(data_, robot_->model().getJointId("panda_joint7")) * T_offset_;        
        m_wMl.translation() << 0.0, 0.0, 0.0; //transform only with rotation                
        g_vec = m_wMl.actInv(g_global);
    }

    void FrankaHuskyWrapper::JWorld(MatrixXd & Jo){
        Data::Matrix6x Jo2;        
        Jo2.resize(6, robot_->nv());
        robot_->jacobianWorld(data_, robot_->model().getJointId("panda_joint7"), Jo2);
        Jo = Jo2.bottomRightCorner(6, 7);
    }

    void FrankaHuskyWrapper::JLocal(MatrixXd & Jo){
        Data::Matrix6x Jo2;        
        Jo2.resize(6, robot_->nv());
        robot_->frameJacobianLocal(data_, robot_->model().getFrameId("panda_joint7"), Jo2);        
        Jo = Jo2.bottomRightCorner(6, 7);
    }

    void FrankaHuskyWrapper::JLocal_offset(MatrixXd & Jo){
        Data::Matrix6x Jo2;        
        Jo2.resize(6, robot_->nv());
        robot_->frameJacobianLocal(data_, robot_->model().getFrameId("panda_joint7"), Jo2);        
        Jo = Jo2.bottomRightCorner(6, 7);
        Jo = Adj_mat_ * Jo;
    }

    void FrankaHuskyWrapper::dJLocal(MatrixXd & dJo){
        Data::Matrix6x dJo2;        
        dJo2.resize(6, robot_->nv());
        robot_->frameJacobianTimeVariationLocal(data_, robot_->model().getFrameId("panda_joint7"), dJo2);        
        dJo = dJo2.bottomRightCorner(6, 7);
    }

    void FrankaHuskyWrapper::dJLocal_offset(MatrixXd & dJo){
        Data::Matrix6x dJo2;        
        dJo2.resize(6, robot_->nv());
        robot_->frameJacobianTimeVariationLocal(data_, robot_->model().getFrameId("panda_joint7"), dJo2);        
        dJo = dJo2.bottomRightCorner(6, 7);
        dJo = Adj_mat_ * dJo;
    }

    void FrankaHuskyWrapper::MxLocal_offset(MatrixXd & Mx){
        MatrixXd M, J, J_inverse, J_transpose_inverse;
        this->mass(M);
        this->JLocal_offset(J);
        J_inverse = J.completeOrthogonalDecomposition().pseudoInverse();
        J_transpose_inverse = J.transpose().completeOrthogonalDecomposition().pseudoInverse();        

        Mx = J_transpose_inverse * M * J_inverse;    
    }

    void FrankaHuskyWrapper::MxGlobal(MatrixXd & Mx){
        MatrixXd M, J, J_inverse, J_transpose_inverse;
        this->mass(M);
        this->JWorld(J);
        J_inverse = J.completeOrthogonalDecomposition().pseudoInverse();
        J_transpose_inverse = J.transpose().completeOrthogonalDecomposition().pseudoInverse();        

        Mx = J_transpose_inverse * M * J_inverse;    
    }    

    void FrankaHuskyWrapper::Fh_gain_matrix(MatrixXd & Fh, MatrixXd & Fh_local, bool isinteractiongain){
        if (isinteractiongain) {
            Fh = Fh_;   
            Fh_local = Fh_local_;     
        }
        else {
            Fh.setZero();
            Fh_local.setZero();                      
        }
    }

    void FrankaHuskyWrapper::ee_state(Vector3d & pos, Eigen::Quaterniond & quat){
        for (int i=0; i<3; i++)
            pos(i) = robot_->position(data_, robot_->model().getJointId("panda_joint7")).translation()(i);

        Quaternion<double> q(robot_->position(data_, robot_->model().getJointId("panda_joint7")).rotation());
        quat = q;
    }

    void FrankaHuskyWrapper::base_state(Vector3d & base){
        base(0) = robot_->getMobilePosition(data_, 5).translation()(0); //5 means state.q_ at panda joint 1 
        base(1) = robot_->getMobilePosition(data_, 5).translation()(1); //5 means state.q_ at panda joint 1 
        base(2) = atan2(-robot_->getMobilePosition(data_, 5).rotation()(0, 1),robot_->getMobilePosition(data_, 5).rotation()(0,0)); //5 means state.q_ at panda joint 1 
    }

    void FrankaHuskyWrapper::rotx(double & angle, Eigen::Matrix3d & rot){
        rot.row(0) << 1,           0,           0;
        rot.row(1) << 0,           cos(angle), -sin(angle);
        rot.row(2) << 0,           sin(angle),  cos(angle);
    }

    void FrankaHuskyWrapper::roty(double & angle, Eigen::Matrix3d & rot){
        rot.row(0) <<  cos(angle),           0,            sin(angle);
        rot.row(1) <<  0,                    1,            0 ;
        rot.row(2) << -sin(angle),           0,            cos(angle);
    }

    void FrankaHuskyWrapper::rotz(double & angle, Eigen::Matrix3d & rot){
        rot.row(0) << cos(angle), -sin(angle),  0;
        rot.row(1) << sin(angle),  cos(angle),  0;
        rot.row(2) << 0,                    0,  1;
    }    
    
    MatrixXd FrankaHuskyWrapper::skew_matrix(const VectorXd& vec){
        double v1 = vec(0);
        double v2 = vec(1);
        double v3 = vec(2);

        Eigen::Matrix3d CM;
        CM <<     0, -1*v3,    v2,
                 v3,     0, -1*v1,
              -1*v2,    v1,     0;

        return CM;
    }

    pinocchio::SE3 FrankaHuskyWrapper::vel_to_SE3(VectorXd vel, double dt){        
        Quaterniond angvel_quat(1, vel(3) * dt * 0.5, vel(4) * dt * 0.5, vel(5) * dt * 0.5);        
        Matrix3d Rotm = angvel_quat.normalized().toRotationMatrix();                
        
        pinocchio::SE3 T;
        T.translation() = vel.head(3) * dt;
        T.rotation() = Rotm;

        return T;
    }

    void FrankaHuskyWrapper::get_dt(double dt){
        dt_ = dt;
    }

    double FrankaHuskyWrapper::trajectory_length_in_time(){        
        return  traj_length_in_time_;           
    }

    double FrankaHuskyWrapper::noise_elimination(double x, double limit) {
        double y;
        if (abs(x) > limit) y = x;
        else y = 0.0;
        
        return y;
    }
}// namespace
