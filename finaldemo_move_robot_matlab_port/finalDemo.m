function finalDemo(robotType)
%FINALDEMO MATLAB port of finalDemo.py
%
% Usage:
%   finalDemo()          % uses 'ur5'
%   finalDemo('ur5e')

    if nargin < 1 || isempty(robotType)
        robotType = 'ur5';
    end

    ur = ur5_interface();

    ur.switch_to_pendant_control();
    input('Press when ready (pendant control enabled). Press Enter to continue...','s');
    ur.switch_to_ros_control();

    q_abs = ur.get_current_joints();
    g_cur = urFwdKin_POE(q_abs - ur.home, robotType);

    move_by_g(ur, add_xyz(g_cur, 0.03, 0.00, 0.00), 'inverse', robotType);
    move_by_g(ur, add_xyz(g_cur, 0.00, 0.00, 0.13), 'inverse', robotType);
    move_by_g(ur, add_xyz(g_cur, 0.17, 0.00, 0.13), 'inverse', robotType);
    move_by_g(ur, add_xyz(g_cur, 0.17, 0.00, 0.00), 'inverse', robotType);
    move_by_g(ur, add_xyz(g_cur, 0.13, 0.00, 0.00), 'inverse', robotType);
end

function move_to_target(ur, q_target_rel)
    q_target_rel = q_target_rel(:);
    q_current_abs = ur.get_current_joints();
    q_current_rel = q_current_abs - ur.home;

    move_time = norm(abs(q_target_rel - q_current_rel)) / ur.speed_limit;
    move_time = max(move_time + 0.03, 0.10);

    ur.move_joints(q_target_rel + ur.home, move_time);
    pause(move_time);
end

function move_by_g(ur, g_desired, method, robotType)
    if nargin < 3 || isempty(method), method = 'inverse'; end
    if nargin < 4 || isempty(robotType), robotType = 'ur5'; end

    switch lower(method)
        case {'inverse','ik'}
            q_current = ur.get_current_joints() - ur.home;
            q_solutions = ur_inverse_kinematics(g_desired, robotType);

            if isempty(q_solutions)
                error('finalDemo:NoIK','No IK solutions found for the requested pose.');
            end

            q_best = select_best_ik(q_solutions, q_current);
            if isempty(q_best)
                error('finalDemo:NoIKBest','Failed to choose a best IK solution.');
            end

            move_to_target(ur, q_best);

        case {'rr','resolved_rate'}
            if exist('ur5RRcontrol','file') == 2
                ur5RRcontrol(g_desired, 5.0, ur, robotType);
            elseif exist('urRRcontrol','file') == 2
                urRRcontrol(g_desired, 5.0, ur, robotType);
            else
                error('finalDemo:NoRR','Resolved-rate controller not found on MATLAB path.');
            end

        otherwise
            error('finalDemo:BadMethod','Unknown method "%s".', method);
    end
end

function g = add_xyz(g0, dx, dy, dz)
    g = g0;
    g(1,4) = g(1,4) + dx;
    g(2,4) = g(2,4) + dy;
    g(3,4) = g(3,4) + dz;
end
