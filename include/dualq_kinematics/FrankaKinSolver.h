#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include "dualq_kinematics/DualQuaternion.h"
#include "dualq_kinematics/PadenKahan.h"
#include "dualq_kinematics/ScrewCoordinates.h"

#include <array>
#include <optional>
#include <iostream>

#include <cmath>

namespace dualq_kinematics
{

    template<typename Scalar>
    /**
     * @class FrankaKinSolver
     * @brief Solves Inverse and Forward Kinematics for the Panda Franka Emika Robot as described in an urdf. Details on the mathematical procedure are provided in the README
     */
    class FrankaKinSolver 
    {
        public:

            using Quaternion = Eigen::Quaternion<Scalar>;
            using AngleAxis = Eigen::AngleAxis<Scalar>;
            using Translation = Eigen::Translation<Scalar, 3> ;
            using Transform = Eigen::Transform<Scalar,3, Eigen::Isometry>;
            using RotationMatrix = Eigen::Matrix<Scalar, 3, 3>;
            using Vector3 = Eigen::Matrix<Scalar, 3, 1>;
            using ScrewCoordinates = dualq_kinematics::ScrewCoordinates<Scalar>;
            using DualQuaternion = dualq_kinematics::DualQuaternion<Scalar>;

            using FirstPadenKahan = dualq_kinematics::FirstPadenKahanProblem<Scalar>;
            using SecondPadenKahan = dualq_kinematics::SecondPadenKahanProblem<Scalar>;
            using ThirdPadenKahan = dualq_kinematics::ThirdPadenKahanProblem<Scalar>;

            static constexpr Scalar c_dof = 7;

            static constexpr Scalar c_tolerance = 1e-6;

            /**
             * @brief Constructor for the solver 
             * @param p_screwCoordinatesPtr pointer to the ScrewCoordinates object
             */
            explicit FrankaKinSolver(const ScrewCoordinates* p_screwCoordinatesPtr);

            /**
             * @brief Sets an emergency for q1 to be used in singular position
             * @param p_q1Value_rad 0 to 1
             */
            bool setEmergencyQ1(const Scalar& p_q1Value_rad);

            /**
             * @brief Sets an emergency for q5 to be used in singular position
             * @param p_q5Value_rad 
             * @return returns true if value is within bounds
             */
            bool setEmergencyQ5(const Scalar& p_q5Value_rad);

            /**
             * @brief Sets discretization : value by which q7 is incremented during redundancy resolution as q7_new = q7_old + alpha * q7_range
             * @param p_alpha 
             * @return returns true if value is within bounds
             */
            void setDiscretization(const Scalar& p_alpha);

            /**
             * @brief Computes Forward Kinematics for the tip of the robot
             * @param p_jointValues_rad joint values 
             * @param p_tip2BaseComputed computed transform
             */
            void computeTipFK(const std::vector<double>& p_jointValues_rad, Eigen::Isometry3d& p_tip2BaseComputed) const noexcept;

            /**
             * @brief Computes Swivel Angle
             * @param p_tip2BaseWanted goal pose wanted
             * @param p_q5 current joint value for q5 in rad 
             * @param p_q6 current joint value for q6 in rad
             * @param p_q7 current joint value for q7 in rad
             * @param p_swivel SEW angle in rad as an optional, empty at SEW singularity
             */
            void computeSwivelAngle(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_q5, const Scalar& p_q6, const Scalar& p_q7, std::optional<Scalar>& p_swivel) const noexcept;

            /**
             * @brief Computes the position of the wrist (intersection of joint 5&6) from a target pose and q7
             * @param p_tip2BaseWanted target pose
             * @param p_q7 q7 value in rad
             * @param p_wrist vector reprensenting the wrist position
             */
            void computeWristPosition(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_q7, Vector3& p_wrist) const noexcept;

            /**
             * @brief Solves the Inverse Kinematics as 6DOF with q7 fixed
             * @param p_tip2BaseWanted target pose
             * @param p_q7 q7 value in rad
             * @param p_solutions vector of joint values within bounds solving the IK
             */
            void compute6DOFIK(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_q7, std::vector<std::vector<Scalar>>& p_solutions) const noexcept;

            /**
             * @brief Solves the Inverse Kinematics as 7DOF for a given swivel angle
             * @param p_tip2BaseWanted target pose
             * @param p_swivelAngle_rad swivel angle value in rad
             * @param p_solutions vector of joint values within bounds solving the IK
             */
            void compute7DOFIK(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_swivelAngle_rad, std::vector<std::vector<Scalar>>& p_solutions) const noexcept;
        
        private:

            /**
             * @brief Solves the Inverse Kinematics of Spherical Shoulder, used with redundancy to enhance readability of compute7DOFIK
             * @param p_g as described in README equations
             * @param p_g4 as described in README equations
             * @param p_solutions vector of joint values for the current branch, this method will fill it with the two sub-branches
             */
            void computeSphericalShoulderIK(const DualQuaternion& p_g, const DualQuaternion& p_g4, std::vector<std::vector<Scalar>>& p_solutions) const noexcept;

            /**
             * @brief Solves the Inverse Kinematics of Wrist and Elbow but returns the closest config to the one passed as q4, q5, q6, q7
             * @param p_tip2BaseWanted target pose for IK
             * @param p_q7Optimised q7 imposed for IK
             * @param p_closestConfig vector of joint values q4, q5, q6, ... (further elements of the vector will be ignored) that form a config (q7 imposed for these was close to the SEW wanted)
             * @return the config (q4,q5q6,q7) ensuring IK and q7 passed and closest to the config passed
             */
            std::vector<Scalar> computeClosestWristElbowIK(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_q7Optimised, const std::vector<Scalar>& p_closestConfig) const noexcept;

            /**
             * @brief returns the closest joint value to a reference between two possible choices
             * @param p_qA first possible choice for joint
             * @param p_qB second possible choice for joint
             * @param p_qReference reference value for joint
             * @param p_qClosest param that will be set to the closest joint
             */
            static void returnClosestJoint(const Scalar& p_qA, const Scalar& p_qB, const Scalar& p_qReference, Scalar& p_qClosest) noexcept;

            /**
             * @brief returns the closest joint vector value to a reference vector between two possible choices, ensure all vectors are of the same size
             * @param p_qA first possible choice for joint vector
             * @param p_qB second possible choice for joint vector
             * @param p_qReference reference value for joint vector
             * @param p_qClosest param that will be set to the closest joint vector
             */
            static void returnClosestJoints(const std::vector<Scalar>& p_qA, const std::vector<Scalar>& p_qB, const std::vector<Scalar>& p_qReference, std::vector<Scalar>& p_qClosest) noexcept;

            // Shared pointer of ScrewCoordinates object
            std::shared_ptr<ScrewCoordinates> m_screwCoordinatesPtr;

            // Tip2BaseInit shared pointer
            std::shared_ptr<DualQuaternion> m_tip2BaseInitPtr;

            // Screw Coordinates reprensented as dual quaternions
            std::vector<DualQuaternion> m_screwCoordinatesDualQ;

            // q1 to be used in singular position
            Scalar m_emergencyQ1_rad;

            // q5 to be used in singular position
            Scalar m_emergencyQ5_rad;

            Scalar m_discretization = 0.001;

            const Scalar m_redundancyTolerance = 0.01;// around 1 deg
    };
}

#include "dualq_kinematics/FrankaKinSolver.tpp"