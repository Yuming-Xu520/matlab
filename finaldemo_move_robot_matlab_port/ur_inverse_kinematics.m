function qSolutions = ur_inverse_kinematics(gDesired, robot_type)
%UR_INVERSE_KINEMATICS Wrapper that matches the Python API name.
%
% Returns 6xN matrix of IK solutions (columns are solutions).
    if nargin < 2 || isempty(robot_type)
        robot_type = 'ur5';
    end
    qSolutions = urInverseKin_POE_v2(gDesired, robot_type);
end
