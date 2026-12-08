#ifndef __task_wheel_acc_hpp__
#define __task_wheel_acc_hpp__

#include <icir_hqp_controller/tasks/task_motion.hpp>
#include <icir_hqp_controller/math/constraint_equality.hpp>

namespace RobotController {

    // 모바일 HQP 변수 x = [바퀴 가속도 l, r, 팔 7] 중 바퀴 2개를 주어진 값으로 고정하는 등식 제약.
    // mode 106: 베이스는 HQP 밖에서 Nav2 cmd_vel 로 움직이므로, QP 는 그 베이스 가속도를
    // 정해진 값으로 받고 팔만 푼다 (EE 태스크가 베이스로 오차를 풀지 못하게).
    class TaskWheelAcc : public icirhqp::tasks::TaskMotion {
        public:
            TaskWheelAcc(const std::string & name, RobotWrapper & robot)
            : TaskMotion(name, robot), m_constraint(name, 2, robot.na())
            {
                icirhqp::math::Matrix A = icirhqp::math::Matrix::Zero(2, robot.na());
                A(0, 0) = 1.0;
                A(1, 1) = 1.0;
                m_constraint.setMatrix(A);
                m_constraint.setVector(icirhqp::math::Vector::Zero(2));
            }

            // 모델(RobotWrapper S 행렬) 기준 바퀴 각가속도 [rad/s^2]
            void setWheelAcc(double left, double right) { m_constraint.vector() << left, right; }

            int dim() const override { return 2; }
            const ConstraintBase & compute(const double, ConstRefVector, ConstRefVector, Data &) override { return m_constraint; }
            const ConstraintBase & getConstraint() const override { return m_constraint; }

        private:
            icirhqp::math::ConstraintEquality m_constraint;
    };

} // namespace RobotController

#endif
