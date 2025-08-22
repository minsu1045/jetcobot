#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <ruckig/ruckig.hpp>

class RuckigTrajectoryController : public rclcpp::Node
{
private:
    ruckig::Ruckig<6> otg_;
    ruckig::InputParameter<6> input_;
    
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    
    std::array<double, 6> current_positions_;
    bool positions_received_ = false;
    
public:
    RuckigTrajectoryController() : Node("ruckig_trajectory_controller"), otg_(0.01)
    {
        // JetCobot 관절 제한값 설정
        input_.max_velocity = {1.5, 1.5, 1.5, 2.0, 2.0, 2.0};
        input_.max_acceleration = {3.0, 3.0, 3.0, 5.0, 5.0, 5.0};
        input_.max_jerk = {6.0, 6.0, 6.0, 10.0, 10.0, 10.0};
        
        // 구독자: 현재 관절 상태
        joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10, 
            std::bind(&RuckigTrajectoryController::jointStateCallback, this, std::placeholders::_1));
        
        // 구독자: 궤적 명령 (로컬 PC에서 전송)
        traj_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            "/ruckig/trajectory_command", 10,
            std::bind(&RuckigTrajectoryController::trajectoryCallback, this, std::placeholders::_1));
        
        // 발행자: 부드러운 궤적 (ROS2 control로 전송)
        traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/arm_controller/joint_trajectory", 10);
        
        RCLCPP_INFO(this->get_logger(), "🚀 Ruckig Trajectory Controller 시작됨");
        RCLCPP_INFO(this->get_logger(), "📡 대기 중: /joint_states, /ruckig/trajectory_command");
    }
    
private:
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (msg->position.size() >= 6) {
            for (size_t i = 0; i < 6; i++) {
                current_positions_[i] = msg->position[i];
            }
            positions_received_ = true;
            
            // 5초마다 현재 위치 출력
            static auto last_print = this->now();
            if ((this->now() - last_print).seconds() > 5.0) {
                RCLCPP_INFO(this->get_logger(), "📍 현재 관절 위치: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
                    current_positions_[0], current_positions_[1], current_positions_[2],
                    current_positions_[3], current_positions_[4], current_positions_[5]);
                last_print = this->now();
            }
        }
    }
    
    void trajectoryCallback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
    {
        if (!positions_received_) {
            RCLCPP_WARN(this->get_logger(), "⚠️  아직 관절 상태를 받지 못했습니다. 대기 중...");
            return;
        }
        
        if (msg->points.empty()) {
            RCLCPP_WARN(this->get_logger(), "⚠️  빈 궤적 명령 수신");
            return;
        }
        
        // 목표 위치 설정
        auto& target_point = msg->points.back();
        if (target_point.positions.size() != 6) {
            RCLCPP_ERROR(this->get_logger(), "❌ 잘못된 관절 수: %zu (6개 필요)", target_point.positions.size());
            return;
        }
        
        RCLCPP_INFO(this->get_logger(), "🎯 새 궤적 명령 수신:");
        RCLCPP_INFO(this->get_logger(), "   시작: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
            current_positions_[0], current_positions_[1], current_positions_[2],
            current_positions_[3], current_positions_[4], current_positions_[5]);
        RCLCPP_INFO(this->get_logger(), "   목표: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
            target_point.positions[0], target_point.positions[1], target_point.positions[2],
            target_point.positions[3], target_point.positions[4], target_point.positions[5]);
        
        // Ruckig 입력 설정
        input_.current_position = current_positions_;
        for (size_t i = 0; i < 6; i++) {
            input_.target_position[i] = target_point.positions[i];
        }
        
        // 속도와 가속도 초기화
        std::fill(input_.current_velocity.begin(), input_.current_velocity.end(), 0.0);
        std::fill(input_.target_velocity.begin(), input_.target_velocity.end(), 0.0);
        std::fill(input_.current_acceleration.begin(), input_.current_acceleration.end(), 0.0);
        std::fill(input_.target_acceleration.begin(), input_.target_acceleration.end(), 0.0);
        
        // Ruckig로 부드러운 궤적 생성
        ruckig::Trajectory<6> trajectory;
        auto result = otg_.calculate(input_, trajectory);
        
        if (result == ruckig::Result::Working) {
            publishSmoothedTrajectory(trajectory);
            RCLCPP_INFO(this->get_logger(), "✅ 부드러운 궤적 생성 완료 (%.2f초)", trajectory.get_duration());
        } else {
            RCLCPP_ERROR(this->get_logger(), "❌ Ruckig 궤적 생성 실패");
        }
    }
    
    void publishSmoothedTrajectory(const ruckig::Trajectory<6>& trajectory)
    {
        auto smooth_traj = trajectory_msgs::msg::JointTrajectory();
        smooth_traj.header.stamp = this->now();
        smooth_traj.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
        
        double duration = trajectory.get_duration();
        
        // 10ms 간격으로 waypoint 생성
        for (double t = 0; t <= duration; t += 0.01) {
            auto point = trajectory_msgs::msg::JointTrajectoryPoint();
            
            std::array<double, 6> pos, vel, acc;
            trajectory.at_time(t, pos, vel, acc);
            
            point.positions.assign(pos.begin(), pos.end());
            point.velocities.assign(vel.begin(), vel.end());
            point.accelerations.assign(acc.begin(), acc.end());
            point.time_from_start = rclcpp::Duration::from_nanoseconds(t * 1e9);
            
            smooth_traj.points.push_back(point);
        }
        
        traj_pub_->publish(smooth_traj);
        RCLCPP_INFO(this->get_logger(), "📤 %zu개 웨이포인트로 부드러운 궤적 발행", smooth_traj.points.size());
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RuckigTrajectoryController>());
    rclcpp::shutdown();
    return 0;
}
