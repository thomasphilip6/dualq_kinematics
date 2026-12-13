namespace dualq_kinematics
{
    
template<typename Scalar>
FrankaKinSolver<Scalar>::FrankaKinSolver(const ScrewCoordinates* p_screwCoordinatesPtr)
{
    m_screwCoordinatesPtr = std::make_shared<ScrewCoordinates>(*p_screwCoordinatesPtr);

    for (size_t i = 0; i < m_screwCoordinatesPtr->getJointsNames().size(); i++)
    {
        m_screwCoordinatesDualQ.push_back(DualQuaternion( m_screwCoordinatesPtr->getScrewAxes().at(i), m_screwCoordinatesPtr->getPositions().at(i) ));
    }

    //Check that all dual quaternions are unit dual quaternions
    // for (auto &&l_dq : m_screwCoordinatesDualQ)
    // {
    //     try
    //     {
    //         const bool l_isUnit = l_dq.isUnit(c_tolerance);
    //         if(!l_isUnit)
    //         {
    //             throw(l_isUnit);
    //         }
    //     }
    //     //todo change to a parameter to an error for better error handling
    //     catch(const bool& e)
    //     {
    //         //do something
    //     }
        
    // }

    m_tip2BaseInitPtr = std::make_shared<DualQuaternion>(DualQuaternion(m_screwCoordinatesPtr->getTip2BaseInit()));
    m_emergencyQ1_rad = M_PI / 2.0;
    m_emergencyQ5_rad = 0.0; 
}

template<typename Scalar>
bool FrankaKinSolver<Scalar>::setEmergencyQ1(const Scalar& p_q1Value_rad)
{
    if(
        p_q1Value_rad < m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(0)).max_position_ && 
        p_q1Value_rad > m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(0)).min_position_ 
    )
    {
        m_emergencyQ1_rad = p_q1Value_rad;
        return true;
    }
    return false;
}

template<typename Scalar>
bool FrankaKinSolver<Scalar>::setEmergencyQ5(const Scalar& p_q5Value_rad)
{
    if(
        p_q5Value_rad < m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).max_position_ && 
        p_q5Value_rad > m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).min_position_ 
    )
    {
        m_emergencyQ5_rad = p_q5Value_rad;
        return true;
    }
    return false;
}

template<typename Scalar>
void FrankaKinSolver<Scalar>::setDiscretization(const Scalar& p_alpha)
{
    m_discretization = p_alpha;
}

template<typename Scalar>
void FrankaKinSolver<Scalar>::computeTipFK(const std::vector<double>& p_jointValues_rad, Eigen::Isometry3d& p_tip2BaseComputed) const noexcept
{
    DualQuaternion l_tip2BaseDQComputed = (m_screwCoordinatesDualQ.at(0) * (p_jointValues_rad.at(0) * 0.5)).dqExp();
    for (size_t i = 1; i < p_jointValues_rad.size(); i++)
    {
        l_tip2BaseDQComputed = l_tip2BaseDQComputed * (m_screwCoordinatesDualQ.at(i)* (p_jointValues_rad.at(i) * 0.5)).dqExp();
    }
    l_tip2BaseDQComputed = l_tip2BaseDQComputed * *m_tip2BaseInitPtr;
    p_tip2BaseComputed = l_tip2BaseDQComputed.getTransform();    
}


template<typename Scalar>
void FrankaKinSolver<Scalar>::computeSwivelAngle(
    const Eigen::Isometry3d& p_tip2BaseWanted, 
    const Scalar& p_q5, 
    const Scalar& p_q6, 
    const Scalar& p_q7, 
    std::optional<Scalar>& p_swivel
) const noexcept
{

    // r7 = eeWanted.translation - df * eeWanted.z()
    Vector3 l_r7Vector;
    Quaternion l_wrist;

    const Scalar l_a7 = m_screwCoordinatesPtr->getPositions().at(6)(0);
    const Scalar l_a5 = m_screwCoordinatesPtr->getPositions().at(3)(0);
    const Scalar l_d1 = m_screwCoordinatesPtr->getPositions().at(1)(2);

    //l_d5 is the distance in z (robot at rest) between the elbow and the wrist
    const Scalar l_d5 = m_screwCoordinatesPtr->getPositions().at(5)(2) -  m_screwCoordinatesPtr->getPositions().at(3)(2);
    l_r7Vector = p_tip2BaseWanted.translation() - (m_screwCoordinatesPtr->getPositions().at(6)(2) - m_screwCoordinatesPtr->getTip2BaseInit().translation().z())*p_tip2BaseWanted.rotation().col(2);
    Quaternion l_r7(0.0, l_r7Vector(0), l_r7Vector(1), l_r7Vector(2));

    const Quaternion l_eeY(0.0, p_tip2BaseWanted.rotation().col(1)(0), p_tip2BaseWanted.rotation().col(1)(1), p_tip2BaseWanted.rotation().col(1)(2));
    const Quaternion l_s7(0.0, p_tip2BaseWanted.rotation().col(2)(0), p_tip2BaseWanted.rotation().col(2)(1), p_tip2BaseWanted.rotation().col(2)(2));
    Quaternion l_s6;
    
    l_s6 = DualQuaternion::quaternionExp(-p_q7*l_s7)*l_eeY;
    l_s6.normalize();

    //Vector product as product of two pure quaternion returns vector product for the vector part of the quaternion
    l_wrist = l_r7 - l_a7 * (l_s6*l_s7);

    Quaternion l_s5 = DualQuaternion::quaternionExp(-p_q6*l_s6)*l_s7;
    l_s5 = -1.0 * l_s5; // as s5 and s7 are (0,0,-1) and (0,0,1) at rest
    l_s5.normalize();

    Quaternion l_s4 = DualQuaternion::quaternionExp(-p_q5*l_s5)*l_s6;
    l_s4.normalize();

    Quaternion l_r4 = l_wrist - l_d5 * l_s5 - l_a5 * (l_s4 * l_s5);

    //Express wrist and r4 in the shoulder coordinate frame so that the angle is the SEW (shoulder - elbow - wrist) and not the the (base - elbow - wrist)
    l_wrist.z() = l_wrist.z() - l_d1;
    l_r4.z() = l_r4.z() - l_d1;

    //Computes the two planes, to create a PK1 with their normals around the wrist as the screw axis
    Quaternion l_plane1Normal(0.0, l_wrist.y(), -l_wrist.x(), 0);
    Quaternion l_plane2Normal = l_wrist * l_r4; //as quaternions aren't pure, we use this method
    Scalar l_sign = (DualQuaternion::quatMulScalarPart(l_plane2Normal, l_s4));
    if(l_sign < 0)
    {
        l_plane2Normal = (-1.0) * l_plane2Normal;
    }
    l_plane1Normal.normalize();
    l_plane2Normal.normalize();
    l_wrist.normalize();//convert l_r7 to a screw axis
    FirstPadenKahan l_swivelProblem;
    l_swivelProblem.computeFromProjectedPoints(l_wrist, l_plane1Normal, l_plane2Normal, -M_PI, +M_PI);
    p_swivel = l_swivelProblem.getResult();
}

template<typename Scalar>
void FrankaKinSolver<Scalar>::computeWristPosition(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_q7, Vector3& p_wrist) const noexcept
{
    // r7 = eeWanted.translation - df * eeWanted.z()

    const Scalar l_a7 = m_screwCoordinatesPtr->getPositions().at(6)(0);
    const Vector3 l_r7 = p_tip2BaseWanted.translation() - (m_screwCoordinatesPtr->getPositions().at(6)(2) - m_screwCoordinatesPtr->getTip2BaseInit().translation().z())*p_tip2BaseWanted.rotation().col(2);

    const Quaternion l_eeY(0.0, p_tip2BaseWanted.rotation().col(1)(0), p_tip2BaseWanted.rotation().col(1)(1), p_tip2BaseWanted.rotation().col(1)(2));
    const Quaternion l_s7(0.0, p_tip2BaseWanted.rotation().col(2)(0), p_tip2BaseWanted.rotation().col(2)(1), p_tip2BaseWanted.rotation().col(2)(2));
 
    Quaternion l_s6 = DualQuaternion::quaternionExp(-p_q7*l_s7)*l_eeY;
    l_s6.normalize();
    
    const Quaternion l_product = l_s6 * l_s7;
    p_wrist(0) = l_r7(0) - l_a7*(l_product.x());
    p_wrist(1) = l_r7(1) - l_a7*(l_product.y());
    p_wrist(2) = l_r7(2) - l_a7*(l_product.z());

}

template<typename Scalar>
void FrankaKinSolver<Scalar>::compute6DOFIK(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_q7, std::vector<std::vector<Scalar>>& p_solutions) const noexcept
{
    p_solutions.clear();
    // First compute right-end side l_g = l_eeWanted * l_ee0^-1 * l_g7^-1
    //todo add error management (dualq inverse, paden kahan problems not returning)
    DualQuaternion l_g = DualQuaternion(p_tip2BaseWanted) * m_tip2BaseInitPtr->inverse(c_tolerance).value() * ((m_screwCoordinatesDualQ.at(6)* (-p_q7 * 0.5)).dqExp());

    // Inverse Kinematic chain to get rid of spherical joint
    l_g.invert(c_tolerance);

    // For q2q3 solve later
    const Quaternion l_pointOnFirstScrewOnly = 
        Quaternion(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2)) - 0.3*m_screwCoordinatesDualQ.at(0).getRealPart();

    Quaternion l_pointOnLinesQ2Q3(0.0, m_screwCoordinatesPtr->getPositions().at(1)(0), m_screwCoordinatesPtr->getPositions().at(1)(1), m_screwCoordinatesPtr->getPositions().at(1)(2));
     
    //For q1 later
    const Quaternion l_pointNotOnFirstScrew = 
        Quaternion(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2)) - 0.3*m_screwCoordinatesDualQ.at(1).getRealPart();
    
    const Quaternion l_pointOnLineQ1(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2));    
    const Quaternion l_pointOnLinesQ5Q6(0.0, m_screwCoordinatesPtr->getPositions().at(5)(0), m_screwCoordinatesPtr->getPositions().at(5)(1), m_screwCoordinatesPtr->getPositions().at(5)(2));

    // ------------------- Solve for q4 ---------------- //
    const Quaternion l_shoulderQuat(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2));
    Quaternion l_shoulderTransformed = l_g.getTransformedVector(l_shoulderQuat);
    
    Vector3 l_wrist;
    computeWristPosition(p_tip2BaseWanted, p_q7, l_wrist);
    const Quaternion l_wristQuat(0.0, l_wrist(0), l_wrist(1), l_wrist(2));
    Quaternion l_wristInTipFrame = l_g.getTransformedVector(l_wristQuat);

    const Scalar l_delta = (l_shoulderTransformed - l_wristInTipFrame).norm();
    Quaternion l_pointOnlineQ4(0.0, m_screwCoordinatesPtr->getPositions().at(3)(0), m_screwCoordinatesPtr->getPositions().at(3)(1), m_screwCoordinatesPtr->getPositions().at(3)(2));
    const ThirdPadenKahan l_q4ThirdPKProbem(
        l_pointOnlineQ4,
        m_screwCoordinatesDualQ.at(3).getRealPart(), 
        l_shoulderQuat, 
        l_wristInTipFrame, 
        l_delta,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(3)).max_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(3)).min_position_
    );

    SecondPadenKahan l_q5Q6SecondPKProblem;

    for (size_t i = 0; i < l_q4ThirdPKProbem.getResults().size(); i++)
    {
        //Shoulder Sing : l_shoulderSingularityFree if false means that the subproblems causes l_pointOnFirstScrewOnly to be both on screw 1 & 3, in this case the usual cancelation of screw 1 doesn't work
        //Elbow Sing : l_elbowSingularityFree if false means that the subproblems causes screw 5 to be aligned with spherical shoulder, then the cancelation of screws to get q5 and q6 doesn't work
        bool l_elbowSingularityFree;
        std::vector<Scalar> l_solutionSet;
        l_solutionSet.resize(7);
        l_solutionSet.at(3) = l_q4ThirdPKProbem.getResults().at(i) * (-1); // * (-1) as kinematic chain was inverted
        
        const DualQuaternion l_g4 = ((m_screwCoordinatesDualQ.at(3)* (l_solutionSet.at(3) * 0.5)).dqExp());

        // ------------------- Solve for q5, q6 ---------------- //

        l_elbowSingularityFree = l_q5Q6SecondPKProblem.compute(
            l_pointOnLinesQ5Q6,
            m_screwCoordinatesDualQ.at(5).getRealPart(),
            m_screwCoordinatesDualQ.at(4).getRealPart(),
            l_g4.inverse(c_tolerance).value().getTransformedVector(l_shoulderQuat),
            l_shoulderTransformed,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).min_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).min_position_
        );

        size_t l_q5Q6SecondPKSolNb = l_q5Q6SecondPKProblem.getAngle1Result().size();
        FirstPadenKahan l_q6Problem;

        if(!l_elbowSingularityFree)
        {
            //q1 or q3 will compensate for this
            l_solutionSet.at(4) = m_emergencyQ5_rad;
            const DualQuaternion l_g5Inverted = ((m_screwCoordinatesDualQ.at(3)* (l_solutionSet.at(3) * 0.5)).dqExp());

            l_q6Problem.compute(
                l_pointOnLinesQ5Q6,
                m_screwCoordinatesDualQ.at(5).getRealPart(),
                (l_g5Inverted * (l_g4).inverse(c_tolerance).value()).getTransformedVector(l_shoulderQuat),
                l_shoulderTransformed,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).max_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).min_position_
            );

            if(l_q6Problem.getResult().has_value())
            {
                l_q5Q6SecondPKSolNb = 1;
            }
            else
            {
                l_q5Q6SecondPKSolNb = 0;
            }

        }

        SecondPadenKahan l_q2Q3SecondPKProblem;
        
        for(size_t j = 0; j < l_q5Q6SecondPKSolNb; j++)
        {
            //Singularity is detected if during the next subproblem the circles don't intersect (or they do because of tiny floating point values, then it is caught in the PK1 because the projection of the point is too close to zero)
            bool l_shoulderSingularityFree;
            
            if(l_elbowSingularityFree)
            {
                l_solutionSet.at(5) = -l_q5Q6SecondPKProblem.getAngle1Result().at(j); // * (-1) as kinematic chain was inverted
                l_solutionSet.at(4) = -l_q5Q6SecondPKProblem.getAngle2Result().at(j); // * (-1) as kinematic chain was inverted
            }
            else
            {
                l_solutionSet.at(5) = -l_q6Problem.getResult().value(); // * (-1) as kinematic chain was inverted
            }

            const DualQuaternion l_g5 = ((m_screwCoordinatesDualQ.at(4)* (l_solutionSet.at(4) * 0.5)).dqExp());
            const DualQuaternion l_g6 = ((m_screwCoordinatesDualQ.at(5)* (l_solutionSet.at(5) * 0.5)).dqExp());

            // ------------------- Solve for q2, q3 ---------------- //

            DualQuaternion l_rightHandSide = l_g4 * l_g5 * l_g6 * l_g;

            Quaternion l_endPoint = l_rightHandSide.getTransformedVector(l_pointOnFirstScrewOnly);
            
            l_shoulderSingularityFree = l_q2Q3SecondPKProblem.compute(
                l_pointOnLinesQ2Q3,
                m_screwCoordinatesDualQ.at(2).getRealPart(),
                m_screwCoordinatesDualQ.at(1).getRealPart(),
                l_pointOnFirstScrewOnly,
                l_endPoint,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).max_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).min_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).max_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).min_position_
            );

            if(!l_shoulderSingularityFree)
            {
                //Fix q1 at its emergency value and q3 will compensate for it in the following PK2 problem
                l_solutionSet.at(0) = m_emergencyQ1_rad;

                const DualQuaternion l_g1Inverted = (m_screwCoordinatesDualQ.at(0)* (-l_solutionSet.at(0) * 0.5)).dqExp();
                l_endPoint = l_rightHandSide.getTransformedVector(l_pointNotOnFirstScrew);

                l_q2Q3SecondPKProblem.compute(
                    l_pointOnLinesQ2Q3,
                    m_screwCoordinatesDualQ.at(2).getRealPart(),
                    m_screwCoordinatesDualQ.at(1).getRealPart(),
                    l_g1Inverted.getTransformedVector(l_pointNotOnFirstScrew),
                    l_endPoint,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).max_position_,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).min_position_,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).max_position_,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).min_position_
                );

                for(size_t k = 0; k < l_q2Q3SecondPKProblem.getAngle1Result().size(); k++)
                {
                
                    l_solutionSet.at(2) = -l_q2Q3SecondPKProblem.getAngle1Result().at(k); // * (-1) as kinematic chain was inverted
                    l_solutionSet.at(1) = -l_q2Q3SecondPKProblem.getAngle2Result().at(k); // * (-1) as kinematic chain was inverted
                    p_solutions.push_back(l_solutionSet);
                }
                
                continue;
            }

            FirstPadenKahan l_q1Problem;
            for(size_t k = 0; k < l_q2Q3SecondPKProblem.getAngle1Result().size(); k++)
            {
            
                l_solutionSet.at(2) = -l_q2Q3SecondPKProblem.getAngle1Result().at(k); // * (-1) as kinematic chain was inverted
                l_solutionSet.at(1) = -l_q2Q3SecondPKProblem.getAngle2Result().at(k); // * (-1) as kinematic chain was inverted
                const DualQuaternion l_g2 = ((m_screwCoordinatesDualQ.at(1)* (l_solutionSet.at(1) * 0.5)).dqExp());
                const DualQuaternion l_g3 = ((m_screwCoordinatesDualQ.at(2)* (l_solutionSet.at(2) * 0.5)).dqExp());

                // ------------------- Solve for q1 ---------------- //

                l_rightHandSide = l_g2 * l_g3 * l_g4 * l_g5 * l_g6 * l_g;
            
                const Quaternion l_endPointQ1 = l_rightHandSide.getTransformedVector(l_pointNotOnFirstScrew);
                l_q1Problem.compute(
                    l_pointOnLineQ1,
                    m_screwCoordinatesDualQ.at(0).getRealPart(),
                    l_pointNotOnFirstScrew,
                    l_endPointQ1,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(0)).max_position_,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(0)).min_position_
                );

                if(l_q1Problem.getResult().has_value())
                {
                    l_solutionSet.at(0) = -l_q1Problem.getResult().value();
                    p_solutions.push_back(l_solutionSet);
                }
            }

        }

    }

    //fill q7 for every set of solutions
    for (auto &&l_solution : p_solutions)
    {
        l_solution.at(6) = p_q7;
    }
    
    return; 

}

template<typename Scalar>
void FrankaKinSolver<Scalar>::computeSphericalShoulderIK(const DualQuaternion& p_g, const DualQuaternion& p_g4, std::vector<std::vector<Scalar>>& p_solutions) const noexcept
{

    //todo improve this
    std::vector<Scalar> l_solutionSet = p_solutions.at(0);
    p_solutions.clear();

    // ------------------- Solve for q2, q3 ---------------- //

    const DualQuaternion l_g5 = ((m_screwCoordinatesDualQ.at(4)* (l_solutionSet.at(4) * 0.5)).dqExp());
    const DualQuaternion l_g6 = ((m_screwCoordinatesDualQ.at(5)* (l_solutionSet.at(5) * 0.5)).dqExp());

    const Quaternion l_pointOnFirstScrewOnly = 
            Quaternion(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2)) - 0.3*m_screwCoordinatesDualQ.at(0).getRealPart();

    //For q1 later
    const Quaternion l_pointNotOnFirstScrew = 
        Quaternion(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2)) - 0.3*m_screwCoordinatesDualQ.at(1).getRealPart();
    
    Quaternion l_pointOnLinesQ2Q3(0.0, m_screwCoordinatesPtr->getPositions().at(1)(0), m_screwCoordinatesPtr->getPositions().at(1)(1), m_screwCoordinatesPtr->getPositions().at(1)(2));
    
    const Quaternion l_pointOnLineQ1(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2));    

    DualQuaternion l_rightHandSide = p_g4 * l_g5 * l_g6 * p_g;

    Quaternion l_endPoint = l_rightHandSide.getTransformedVector(l_pointOnFirstScrewOnly);

    SecondPadenKahan l_q2Q3SecondPKProblem;

    bool l_shoulderSingularityFree = l_q2Q3SecondPKProblem.compute(
        l_pointOnLinesQ2Q3,
        m_screwCoordinatesDualQ.at(2).getRealPart(),
        m_screwCoordinatesDualQ.at(1).getRealPart(),
        l_pointOnFirstScrewOnly,
        l_endPoint,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).max_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).min_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).max_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).min_position_
    );

    if(!l_shoulderSingularityFree)
    {
        //Fix q1 at its emergency value and q3 will compensate for it in the following PK2 problem
        l_solutionSet.at(0) = m_emergencyQ1_rad;

        const DualQuaternion l_g1Inverted = (m_screwCoordinatesDualQ.at(0)* (-l_solutionSet.at(0) * 0.5)).dqExp();
        l_endPoint = l_rightHandSide.getTransformedVector(l_pointNotOnFirstScrew);

        l_q2Q3SecondPKProblem.compute(
            l_pointOnLinesQ2Q3,
            m_screwCoordinatesDualQ.at(2).getRealPart(),
            m_screwCoordinatesDualQ.at(1).getRealPart(),
            l_g1Inverted.getTransformedVector(l_pointNotOnFirstScrew),
            l_endPoint,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(2)).min_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(1)).min_position_
        );

        for(size_t k = 0; k < l_q2Q3SecondPKProblem.getAngle1Result().size(); k++)
        {

            l_solutionSet.at(2) = -l_q2Q3SecondPKProblem.getAngle1Result().at(k); // * (-1) as kinematic chain was inverted
            l_solutionSet.at(1) = -l_q2Q3SecondPKProblem.getAngle2Result().at(k); // * (-1) as kinematic chain was inverted
            p_solutions.push_back(l_solutionSet);
        }

        return;
    }

    FirstPadenKahan l_q1Problem;
    for(size_t k = 0; k < l_q2Q3SecondPKProblem.getAngle1Result().size(); k++)
    {

        l_solutionSet.at(2) = -l_q2Q3SecondPKProblem.getAngle1Result().at(k); // * (-1) as kinematic chain was inverted
        l_solutionSet.at(1) = -l_q2Q3SecondPKProblem.getAngle2Result().at(k); // * (-1) as kinematic chain was inverted
        const DualQuaternion l_g2 = ((m_screwCoordinatesDualQ.at(1)* (l_solutionSet.at(1) * 0.5)).dqExp());
        const DualQuaternion l_g3 = ((m_screwCoordinatesDualQ.at(2)* (l_solutionSet.at(2) * 0.5)).dqExp());

        // ------------------- Solve for q1 ---------------- //

        l_rightHandSide = l_g2 * l_g3 * p_g4 * l_g5 * l_g6 * p_g;

        const Quaternion l_endPointQ1 = l_rightHandSide.getTransformedVector(l_pointNotOnFirstScrew);
        l_q1Problem.compute(
            l_pointOnLineQ1,
            m_screwCoordinatesDualQ.at(0).getRealPart(),
            l_pointNotOnFirstScrew,
            l_endPointQ1,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(0)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(0)).min_position_
        );

        if(l_q1Problem.getResult().has_value())
        {
            l_solutionSet.at(0) = -l_q1Problem.getResult().value();
            p_solutions.push_back(l_solutionSet);
        }

    }
}

template<typename Scalar>
void FrankaKinSolver<Scalar>::returnClosestJoint(const Scalar& p_qA, const Scalar& p_qB, const Scalar& p_qReference, Scalar& p_qClosest) noexcept
{
    Scalar l_diffA = std::abs(p_qReference - p_qA);
    Scalar l_diffB = std::abs(p_qReference - p_qB);

    if(l_diffA > l_diffB)
    {
        p_qClosest = p_qB;
    }
    else
    {
        p_qClosest = p_qA;
    }
    return;
}

template<typename Scalar>
void FrankaKinSolver<Scalar>::returnClosestJoints(const std::vector<Scalar>& p_qA, const std::vector<Scalar>& p_qB, const std::vector<Scalar>& p_qReference, std::vector<Scalar>& p_qClosest) noexcept
{
    Scalar l_diffA;
    Scalar l_diffB;
    
    for (size_t i = 0; i < p_qA.size(); i++)
    {
        l_diffA = l_diffA + std::abs(p_qReference.at(i) - p_qA.at(i));
        l_diffB = l_diffB + std::abs(p_qReference.at(i) - p_qB.at(i));
    }

    if(l_diffA > l_diffB)
    {
        p_qClosest = p_qB;
    }
    else
    {
        p_qClosest = p_qA;
    }
    return;
}

template<typename Scalar>
std::vector<Scalar> FrankaKinSolver<Scalar>::computeClosestWristElbowIK(
    const Eigen::Isometry3d& p_tip2BaseWanted,
    const Scalar& p_q7Optimised,
    const std::vector<Scalar>& p_closestConfig
) const noexcept
{

    // First compute right-end side l_g = l_eeWanted * l_ee0^-1 * l_g7^-1
    //todo add error management (dualq inverse, paden kahan problems not returning)
    DualQuaternion l_g = DualQuaternion(p_tip2BaseWanted) * m_tip2BaseInitPtr->inverse(c_tolerance).value() * ((m_screwCoordinatesDualQ.at(6)* (-p_q7Optimised * 0.5)).dqExp());

    // Inverse Kinematic chain to get rid of spherical joint
    l_g.invert(c_tolerance);
    const Quaternion l_pointOnLinesQ5Q6(0.0, m_screwCoordinatesPtr->getPositions().at(5)(0), m_screwCoordinatesPtr->getPositions().at(5)(1), m_screwCoordinatesPtr->getPositions().at(5)(2));

    // ------------------- Solve for q4 ---------------- //
    const Quaternion l_shoulderQuat(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2));
    Quaternion l_shoulderTransformed = l_g.getTransformedVector(l_shoulderQuat);

    Vector3 l_wrist;
    computeWristPosition(p_tip2BaseWanted, p_q7Optimised, l_wrist);
    const Quaternion l_wristQuat(0.0, l_wrist(0), l_wrist(1), l_wrist(2));
    Quaternion l_wristInTipFrame = l_g.getTransformedVector(l_wristQuat);

    const Scalar l_delta = (l_shoulderTransformed - l_wristInTipFrame).norm();
    Quaternion l_pointOnlineQ4(0.0, m_screwCoordinatesPtr->getPositions().at(3)(0), m_screwCoordinatesPtr->getPositions().at(3)(1), m_screwCoordinatesPtr->getPositions().at(3)(2));
    const ThirdPadenKahan l_q4ThirdPKProbem(
        l_pointOnlineQ4,
        m_screwCoordinatesDualQ.at(3).getRealPart(), 
        l_shoulderQuat, 
        l_wristInTipFrame, 
        l_delta,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(3)).max_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(3)).min_position_
    );

    SecondPadenKahan l_q5Q6SecondPKProblem;
    std::vector<Scalar> l_solutionSet;
    std::vector<Scalar> l_emptyVector; //todo, clean that
    l_solutionSet.resize(4);// {q4, q5, q6}
    l_solutionSet.at(3) = p_q7Optimised;

    if(l_q4ThirdPKProbem.getResults().size() == 2)
    {
        returnClosestJoint(-l_q4ThirdPKProbem.getResults().at(0),  -l_q4ThirdPKProbem.getResults().at(1), p_closestConfig.at(0), l_solutionSet.at(0));
    }
    else if(l_q4ThirdPKProbem.getResults().size() == 1)
    {
        l_solutionSet.at(0) =  -l_q4ThirdPKProbem.getResults().at(0);
    }
    else
    {
        return l_emptyVector;
    }


    //Shoulder Sing : l_shoulderSingularityFree if false means that the subproblems causes l_pointOnFirstScrewOnly to be both on screw 1 & 3, in this case the usual cancelation of screw 1 doesn't work
    //Elbow Sing : l_elbowSingularityFree if false means that the subproblems causes screw 5 to be aligned with spherical shoulder, then the cancelation of screws to get q5 and q6 doesn't work
    bool l_elbowSingularityFree;

        
    const DualQuaternion l_g4 = ((m_screwCoordinatesDualQ.at(3)* (l_solutionSet.at(0) * 0.5)).dqExp());

    // ------------------- Solve for q5, q6 ---------------- //

    l_elbowSingularityFree = l_q5Q6SecondPKProblem.compute(
        l_pointOnLinesQ5Q6,
        m_screwCoordinatesDualQ.at(5).getRealPart(),
        m_screwCoordinatesDualQ.at(4).getRealPart(),
        l_g4.inverse(c_tolerance).value().getTransformedVector(l_shoulderQuat),
        l_shoulderTransformed,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).max_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).min_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).max_position_,
        -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).min_position_
    );

    size_t l_q5Q6SecondPKSolNb = l_q5Q6SecondPKProblem.getAngle1Result().size();
    FirstPadenKahan l_q6Problem;

    if(!l_elbowSingularityFree)
    {
        //q1 or q3 will compensate for this
        l_solutionSet.at(1) = m_emergencyQ5_rad;
        const DualQuaternion l_g5Inverted = ((m_screwCoordinatesDualQ.at(3)* (l_solutionSet.at(1) * 0.5)).dqExp());

        l_q6Problem.compute(
            l_pointOnLinesQ5Q6,
            m_screwCoordinatesDualQ.at(5).getRealPart(),
            (l_g5Inverted * (l_g4).inverse(c_tolerance).value()).getTransformedVector(l_shoulderQuat),
            l_shoulderTransformed,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).min_position_
        );

        if(l_q6Problem.getResult().has_value())
        {
            // {q4, q5, q6}
            l_solutionSet.at(2) = -l_q6Problem.getResult().value(); // * (-1) as kinematic chain was inverted
            return l_solutionSet;
        }
        else
        {
            return l_emptyVector;
        }

    }

    if(l_q5Q6SecondPKSolNb == 2)
    {
        //Among the two branches, return the one that has the closest joint angle to the closest config, that way, the SEW angle will be close
        std::vector<Scalar> l_qA = {-l_q5Q6SecondPKProblem.getAngle2Result().at(0), -l_q5Q6SecondPKProblem.getAngle1Result().at(0)};
        std::vector<Scalar> l_qB = {-l_q5Q6SecondPKProblem.getAngle2Result().at(1), -l_q5Q6SecondPKProblem.getAngle1Result().at(1)};
        std::vector<Scalar> l_qRef = {p_closestConfig.at(1), p_closestConfig.at(2)};// corresponds to q5, q6
        std::vector<Scalar> l_closestq5q6;
        returnClosestJoints(l_qA, l_qB, l_qRef, l_closestq5q6);
        // {q4, q5, q6}
        l_solutionSet.at(2) = l_closestq5q6.at(1);
        l_solutionSet.at(1) = l_closestq5q6.at(0);
        return l_solutionSet;
    }
    else if(l_q5Q6SecondPKSolNb == 1)
    {
        l_solutionSet.at(2) = -l_q5Q6SecondPKProblem.getAngle1Result().at(0); // * (-1) as kinematic chain was inverted
        l_solutionSet.at(1) = -l_q5Q6SecondPKProblem.getAngle2Result().at(0); // * (-1) as kinematic chain was inverted
        return l_solutionSet;
    }
    else
    {
        return l_emptyVector;
    }
}

template<typename Scalar>
void FrankaKinSolver<Scalar>::compute7DOFIK(const Eigen::Isometry3d& p_tip2BaseWanted, const Scalar& p_swivelAngle_rad, std::vector<std::vector<Scalar>>& p_solutions) const noexcept
{
    //First discretize q7 as q7_new = q7_old + m_discretization * q7_range
    const Scalar l_q7Range = std::abs(
        m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(6)).max_position_
        - m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(6)).min_position_
    );

    Scalar l_q7 = m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(6)).min_position_;

    std::optional<Scalar> l_computedSwivel;

    const size_t l_maxIterations = std::round(1 / m_discretization);

    p_solutions.clear();
    std::vector<std::vector<Scalar>> l_solvableBranches; // vector of solutions branch that may or may not be finally added to p_solutions

    std::vector<std::vector<Scalar>> l_closeToSEWConfigs; // vector of {q4, q5, q6, q7}
    std::vector<Scalar> l_closeToSEWConfigsErrors; // vector of SEW errors values that will correspond to above configs

    //Compute beginning of IK to find q5 and q6 then see if swivel is respected
    for(size_t l_redundancyIteration=0; l_redundancyIteration < l_maxIterations; l_redundancyIteration++)
    {

        // 8 solutions is enough
        if(p_solutions.size() >= 8)
        {
            return;
        }

        // if(FirstPadenKahan::compareFloatNum(l_q7, -2.77, 0.01))
        // {
        // //used to place breakpoint
        //     std::cout << "Investigation on special config test" << std::endl; 
        // }

        // First compute right-end side l_g = l_eeWanted * l_ee0^-1 * l_g7^-1
        //todo add error management (dualq inverse, paden kahan problems not returning)
        DualQuaternion l_g = DualQuaternion(p_tip2BaseWanted) * m_tip2BaseInitPtr->inverse(c_tolerance).value() * ((m_screwCoordinatesDualQ.at(6)* (-l_q7 * 0.5)).dqExp());

        // Inverse Kinematic chain to get rid of spherical joint
        l_g.invert(c_tolerance);

        const Quaternion l_pointOnLinesQ5Q6(0.0, m_screwCoordinatesPtr->getPositions().at(5)(0), m_screwCoordinatesPtr->getPositions().at(5)(1), m_screwCoordinatesPtr->getPositions().at(5)(2));

        // ------------------- Solve for q4 ---------------- //
        const Quaternion l_shoulderQuat(0.0, m_screwCoordinatesPtr->getPositions().at(0)(0), m_screwCoordinatesPtr->getPositions().at(0)(1), m_screwCoordinatesPtr->getPositions().at(0)(2));
        Quaternion l_shoulderTransformed = l_g.getTransformedVector(l_shoulderQuat);
        
        Vector3 l_wrist;
        computeWristPosition(p_tip2BaseWanted, l_q7, l_wrist);
        const Quaternion l_wristQuat(0.0, l_wrist(0), l_wrist(1), l_wrist(2));
        Quaternion l_wristInTipFrame = l_g.getTransformedVector(l_wristQuat);

        const Scalar l_delta = (l_shoulderTransformed - l_wristInTipFrame).norm();
        Quaternion l_pointOnlineQ4(0.0, m_screwCoordinatesPtr->getPositions().at(3)(0), m_screwCoordinatesPtr->getPositions().at(3)(1), m_screwCoordinatesPtr->getPositions().at(3)(2));
        const ThirdPadenKahan l_q4ThirdPKProbem(
            l_pointOnlineQ4,
            m_screwCoordinatesDualQ.at(3).getRealPart(), 
            l_shoulderQuat, 
            l_wristInTipFrame, 
            l_delta,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(3)).max_position_,
            -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(3)).min_position_
        );

        SecondPadenKahan l_q5Q6SecondPKProblem;

        for (size_t i = 0; i < l_q4ThirdPKProbem.getResults().size(); i++)
        {
            //Shoulder Sing : l_shoulderSingularityFree if false means that the subproblems causes l_pointOnFirstScrewOnly to be both on screw 1 & 3, in this case the usual cancelation of screw 1 doesn't work
            //Elbow Sing : l_elbowSingularityFree if false means that the subproblems causes screw 5 to be aligned with spherical shoulder, then the cancelation of screws to get q5 and q6 doesn't work
            bool l_elbowSingularityFree;
            std::vector<Scalar> l_solutionSet;
            l_solutionSet.resize(7);
            l_solutionSet.at(3) = l_q4ThirdPKProbem.getResults().at(i) * (-1); // * (-1) as kinematic chain was inverted
            
            const DualQuaternion l_g4 = ((m_screwCoordinatesDualQ.at(3)* (l_solutionSet.at(3) * 0.5)).dqExp());

            // ------------------- Solve for q5, q6 ---------------- //

            l_elbowSingularityFree = l_q5Q6SecondPKProblem.compute(
                l_pointOnLinesQ5Q6,
                m_screwCoordinatesDualQ.at(5).getRealPart(),
                m_screwCoordinatesDualQ.at(4).getRealPart(),
                l_g4.inverse(c_tolerance).value().getTransformedVector(l_shoulderQuat),
                l_shoulderTransformed,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).max_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).min_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).max_position_,
                -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(4)).min_position_
            );

            size_t l_q5Q6SecondPKSolNb = l_q5Q6SecondPKProblem.getAngle1Result().size();
            FirstPadenKahan l_q6Problem;

            if(!l_elbowSingularityFree)
            {
                //q1 or q3 will compensate for this
                l_solutionSet.at(4) = m_emergencyQ5_rad;
                const DualQuaternion l_g5Inverted = ((m_screwCoordinatesDualQ.at(3)* (l_solutionSet.at(3) * 0.5)).dqExp());

                l_q6Problem.compute(
                    l_pointOnLinesQ5Q6,
                    m_screwCoordinatesDualQ.at(5).getRealPart(),
                    (l_g5Inverted * (l_g4).inverse(c_tolerance).value()).getTransformedVector(l_shoulderQuat),
                    l_shoulderTransformed,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).max_position_,
                    -m_screwCoordinatesPtr->m_robotModelPtr->getVariableBounds(m_screwCoordinatesPtr->getJointsNames().at(5)).min_position_
                );

                if(l_q6Problem.getResult().has_value())
                {
                    l_q5Q6SecondPKSolNb = 1;
                }
                else
                {
                    l_q5Q6SecondPKSolNb = 0;
                }

            }

            // ------------------- Check Swivel Angle ---------------- //

            for(size_t j=0; j < l_q5Q6SecondPKSolNb; j++)
            {
                if(l_elbowSingularityFree)
                {
                    l_solutionSet.at(5) = -l_q5Q6SecondPKProblem.getAngle1Result().at(j); // * (-1) as kinematic chain was inverted
                    l_solutionSet.at(4) = -l_q5Q6SecondPKProblem.getAngle2Result().at(j); // * (-1) as kinematic chain was inverted
                }
                else
                {
                    l_solutionSet.at(5) = -l_q6Problem.getResult().value(); // * (-1) as kinematic chain was inverted
                }

                computeSwivelAngle(p_tip2BaseWanted, l_solutionSet.at(4), l_solutionSet.at(5), l_q7, l_computedSwivel);

                //If precision threshold is reached => keep solutions
                //If near threshold => keeps solutions for later on
                if(l_computedSwivel.has_value())
                {
                    Scalar l_swivelPrecision = std::abs(l_computedSwivel.value() - p_swivelAngle_rad);
                    if( l_swivelPrecision <= m_redundancyTolerance)
                    {
                        //Swivel is within bounds, compute q1, q2, q3 and return
                        l_solutionSet.at(6) = l_q7;
                        l_solvableBranches.clear();
                        l_solvableBranches.push_back(l_solutionSet);
                        computeSphericalShoulderIK(l_g, l_g4, l_solvableBranches);
                        for (auto &&l_ikBranch : l_solvableBranches)
                        {
                            p_solutions.push_back(l_ikBranch);
                        }
                        
                    }
                    else if(l_swivelPrecision <= (m_redundancyTolerance*25))
                    {
                        //In case refine search won't work, "close calls" are saved for the finest search 
                        const std::vector<Scalar> l_currentConfig = {l_solutionSet.at(3), l_solutionSet.at(4), l_solutionSet.at(5), l_q7};
                        l_closeToSEWConfigs.push_back(l_currentConfig);
                        l_closeToSEWConfigsErrors.push_back(l_swivelPrecision);

                    }
                }
            }
        }

        //Swivel Solution wasn't satisfying, increment q7
        l_q7 = l_q7 + m_discretization * l_q7Range;
    }

    //if no solutions were found, finest search begins
    if(p_solutions.size()==0 && l_closeToSEWConfigs.size() != 0)
    {
        //Sort the near threshold solutions so we only keep on solution among a pack of close ones
        std::vector<std::vector<Scalar>> l_bestToSEWConfigs; // vector of {q4, q5, q6, q7}
        std::vector<Scalar> l_bestToSEWConfigsErrors; // vector of SEW errors values that will correspond to above configs
        size_t l_minErrorIndex = 0;
        for (size_t i = 1; i < l_closeToSEWConfigs.size(); i++)
        {
          
            //two closeConfigs linked to the same minimum
            if(l_closeToSEWConfigs.at(i).at(3) == l_closeToSEWConfigs.at(i-1).at(3) + m_discretization * l_q7Range)
            {
                //find the closest to minimum among them
                if(l_closeToSEWConfigsErrors.at(i) < l_closeToSEWConfigsErrors.at(l_minErrorIndex))
                {
                    l_minErrorIndex = i;
                }
            }
            else
            {
                l_bestToSEWConfigs.push_back(l_closeToSEWConfigs.at(l_minErrorIndex));
                l_bestToSEWConfigsErrors.push_back(l_closeToSEWConfigsErrors.at(l_minErrorIndex));
                l_minErrorIndex = i;
            }
        }
        l_bestToSEWConfigs.push_back(l_closeToSEWConfigs.at(l_minErrorIndex));
        l_bestToSEWConfigsErrors.push_back(l_closeToSEWConfigsErrors.at(l_minErrorIndex));
        
        //todo test this
        //debug, test => in those cases what size is l_currentConfig
        std::cout << "close configs were filled with " << l_closeToSEWConfigs.size() << " elements" << std::endl;
        std::cout << "best configs were filled with " << l_bestToSEWConfigs.size() << " elements" << std::endl;

        //For fallback strategy, see later or ctr+f fallback
        bool l_fallbackSolutionFound = false;
        std::vector<std::vector<Scalar>> l_fallbackSolutions;
        Scalar l_fallbackSEWError = 1.0;

        //Interpolation Near best config to find the smallest error
        for(size_t i=0; i < l_bestToSEWConfigs.size(); i++)
        {
            l_q7 = l_bestToSEWConfigs.at(i).at(3);
            const Scalar l_fineDiscretization = m_discretization / 10.0;
            Scalar l_q7Refined = l_q7 - m_discretization* l_q7Range;
            //re-use of l_closeToSEWConfigs vectors
            l_closeToSEWConfigs.clear();
            l_closeToSEWConfigsErrors.clear();
            l_minErrorIndex = 0;
            size_t l_vectorCounter = 0;
            for (size_t j=0; j < 20; j++)
            {
                l_q7Refined = l_q7Refined + l_fineDiscretization * l_q7Range;
                const std::vector<Scalar> l_config = computeClosestWristElbowIK(p_tip2BaseWanted, l_q7Refined, l_bestToSEWConfigs.at(i));
                if(l_config.size() == 4)
                {
                    l_closeToSEWConfigs.push_back(l_config);
                    computeSwivelAngle(p_tip2BaseWanted, l_config.at(1), l_config.at(2), l_config.at(3), l_computedSwivel);
                    l_closeToSEWConfigsErrors.push_back(std::abs(l_computedSwivel.value() - p_swivelAngle_rad));
                    if(l_closeToSEWConfigsErrors.at(l_vectorCounter) < l_closeToSEWConfigsErrors.at(l_minErrorIndex))
                    {
                        l_minErrorIndex = l_vectorCounter;
                    }
                    l_vectorCounter +=1;
                }
            }

            for (size_t j=0; j < l_closeToSEWConfigs.size(); j++)
            {
                if(l_closeToSEWConfigsErrors.at(j) < m_redundancyTolerance)
                {
                    l_solvableBranches.clear();
                    l_solvableBranches.resize(2);
                    l_solvableBranches.at(0).resize(7);
                    l_solvableBranches.at(0).at(3) = l_closeToSEWConfigs.at(j).at(0);
                    l_solvableBranches.at(0).at(4) = l_closeToSEWConfigs.at(j).at(1); 
                    l_solvableBranches.at(0).at(5) = l_closeToSEWConfigs.at(j).at(2);
                    l_solvableBranches.at(0).at(6) = l_closeToSEWConfigs.at(j).at(3); 
                    
                    const DualQuaternion l_g4 = ((m_screwCoordinatesDualQ.at(3)* (l_solvableBranches.at(0).at(3) * 0.5)).dqExp());
                    DualQuaternion l_g = DualQuaternion(p_tip2BaseWanted) * m_tip2BaseInitPtr->inverse(c_tolerance).value() * ((m_screwCoordinatesDualQ.at(6)* (-l_solvableBranches.at(0).at(6) * 0.5)).dqExp());
                    l_g.invert(c_tolerance);

                    computeSphericalShoulderIK(l_g, l_g4, l_solvableBranches);
                    for (auto &&l_ikBranch : l_solvableBranches)
                    {
                        p_solutions.push_back(l_ikBranch);
                    } 

                    // 8 solutions is enough
                    if(p_solutions.size() >= 8)
                    {
                        return;
                    }
                }
                else if(l_closeToSEWConfigsErrors.at(j) > m_redundancyTolerance)
                {
                    if(l_fallbackSolutionFound==false || l_fallbackSEWError > l_closeToSEWConfigsErrors.at(j))
                    {
                        /*Sometimes, when solution wanted is very close to joint limits, the algorithm will fail to return smth with the best solution, 
                        so fallback solution is created by testing every close solutions
                        */ 
                        l_solvableBranches.clear();
                        l_solvableBranches.resize(2);
                        l_solvableBranches.at(0).resize(7);
                        l_solvableBranches.at(0).at(3) = l_closeToSEWConfigs.at(j).at(0);
                        l_solvableBranches.at(0).at(4) = l_closeToSEWConfigs.at(j).at(1); 
                        l_solvableBranches.at(0).at(5) = l_closeToSEWConfigs.at(j).at(2);
                        l_solvableBranches.at(0).at(6) = l_closeToSEWConfigs.at(j).at(3); 
                        
                        const DualQuaternion l_g4 = ((m_screwCoordinatesDualQ.at(3)* (l_solvableBranches.at(0).at(3) * 0.5)).dqExp());
                        DualQuaternion l_g = DualQuaternion(p_tip2BaseWanted) * m_tip2BaseInitPtr->inverse(c_tolerance).value() * ((m_screwCoordinatesDualQ.at(6)* (-l_solvableBranches.at(0).at(6) * 0.5)).dqExp());
                        l_g.invert(c_tolerance);

                        computeSphericalShoulderIK(l_g, l_g4, l_solvableBranches);   
                        if(l_solvableBranches.size() !=0)
                        {
                            l_fallbackSolutions.clear(); //if a better solution is found, we clear the content of previously found values
                            l_fallbackSolutionFound = true;
                            l_fallbackSEWError = l_closeToSEWConfigsErrors.at(j);
                            for (auto &&l_ikBranch : l_solvableBranches)
                            {
                                l_fallbackSolutions.push_back(l_ikBranch);
                            } 
                        }
                        
                    }
                }
            }  
            

        }

        //No solutions within tolerance found => return fallback branches
        if(p_solutions.size() ==0)
        {
            p_solutions = l_fallbackSolutions;
            std::cout << "creating fallback solution with q7 value : " << p_solutions.at(0).at(6) << std::endl;
        }
    }

}

} // namespace dualq_kinematics