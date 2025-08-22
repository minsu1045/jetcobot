#include <ruckig/ruckig.hpp>
#include <iostream>
#include <vector>
#include <iomanip>

int main() {
    std::cout << "=== JetCobot Ruckig 기본 테스트 시작 ===" << std::endl;
    
    // 6DoF JetCobot용 설정
    ruckig::Ruckig<6> otg {0.01};  // 10ms 제어 주기
    ruckig::InputParameter<6> input;
    ruckig::Trajectory<6> trajectory;  // OutputParameter 대신 Trajectory 사용
    
    // 관절 제한값 설정 (JetCobot에 맞게 보수적으로 설정)
    input.max_velocity = {1.0, 1.0, 1.0, 1.5, 1.5, 1.5};
    input.max_acceleration = {2.0, 2.0, 2.0, 3.0, 3.0, 3.0};
    input.max_jerk = {4.0, 4.0, 4.0, 6.0, 6.0, 6.0};
    
    // 시작과 끝 위치 설정 (작은 움직임으로 테스트)
    input.current_position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    input.target_position = {0.2, -0.2, 0.1, 0.1, -0.1, 0.05};
    
    // 속도와 가속도는 0으로 시작/끝
    std::fill(input.current_velocity.begin(), input.current_velocity.end(), 0.0);
    std::fill(input.target_velocity.begin(), input.target_velocity.end(), 0.0);
    std::fill(input.current_acceleration.begin(), input.current_acceleration.end(), 0.0);
    std::fill(input.target_acceleration.begin(), input.target_acceleration.end(), 0.0);
    
    std::cout << "궤적 계산 중..." << std::endl;
    
    // 궤적 계산 (수정된 API)
    auto result = otg.calculate(input, trajectory);
    
    if (result == ruckig::Result::Working) {
        std::cout << "✅ Ruckig 기본 계산 성공!" << std::endl;
        std::cout << "계산된 궤적 시간: " << trajectory.get_duration() << "초" << std::endl;
        
        std::cout << "\n=== 궤적 샘플 (0.5초 간격) ===" << std::endl;
        std::cout << "시간\tJ1\tJ2\tJ3\tJ4\tJ5\tJ6" << std::endl;
        
        // 0.5초 간격으로 waypoint 출력
        for (double t = 0; t <= trajectory.get_duration(); t += 0.5) {
            std::array<double, 6> pos, vel, acc;
            trajectory.at_time(t, pos, vel, acc);
            
            std::cout << std::fixed << std::setprecision(2) << t << "s\t";
            for (int i = 0; i < 6; i++) {
                std::cout << pos[i] << "\t";
            }
            std::cout << std::endl;
        }
        
        std::cout << "\n✅ 테스트 완료! Ruckig가 정상 작동합니다." << std::endl;
        return 0;
        
    } else {
        std::cout << "❌ Ruckig 계산 실패: ";
        switch(result) {
            case ruckig::Result::ErrorInvalidInput:
                std::cout << "입력 파라미터 오류" << std::endl;
                break;
            case ruckig::Result::ErrorTrajectoryDuration:
                std::cout << "궤적 시간 오류" << std::endl;
                break;
            default:
                std::cout << "알 수 없는 오류" << std::endl;
        }
        return -1;
    }
}
