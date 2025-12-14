function ok = move_to_location(ur, g_target, method, robot_type, verbose)
%MOVE_TO_LOCATION MATLAB port of move_to_location() in move_robot.py

    if nargin < 3 || isempty(method), method = 'ik'; end
    if nargin < 4 || isempty(robot_type), robot_type = 'ur5'; end
    if nargin < 5 || isempty(verbose), verbose = true; end

    if ~isequal(size(g_target), [4,4])
        error('move_to_location:BadPose','g_target must be 4x4 homogeneous transformation.');
    end

    method = lower(string(method));
    if method ~= "ik" && method ~= "resolved_rate"
        error('move_to_location:BadMethod','method must be ''ik'' or ''resolved_rate''.');
    end

    if method == "ik"
        q_current = ur.get_current_joints() - ur.home;

        if verbose
            disp('Computing inverse kinematics solutions...');
        end

        q_solutions = ur_inverse_kinematics(g_target, robot_type);
        if isempty(q_solutions)
            error('move_to_location:NoIK','No valid IK solutions found for target pose.');
        end

        if verbose
            fprintf('Found %d IK solution(s)\n', size(q_solutions,2));
        end

        q_best = select_best_ik(q_solutions, q_current);
        if isempty(q_best)
            error('move_to_location:NoBest','Failed to select a best IK solution.');
        end

        if verbose
            disp('Selected solution closest to current configuration');
            fprintf('Joint target (deg): %s\n', mat2str(rad2deg(q_best(:).'), 4));
        end

        q_target_abs = q_best(:) + ur.home;
        q_current_abs = ur.get_current_joints();

        delta = abs(q_target_abs - q_current_abs);
        move_time = max(delta) / ur.speed_limit;
        move_time = max(move_time, 1.0);

        if verbose
            fprintf('Moving to target (estimated time: %.1f s)...\n', move_time);
        end

        ur.move_joints(q_target_abs, move_time);
        pause(move_time);

        if verbose
            disp('Motion complete via inverse kinematics');
        end

        ok = true;
        return;
    end

    if verbose
        disp('Using resolved-rate control...');
    end

    if exist('ur5RRcontrol','file') == 2
        ur5RRcontrol(g_target, 5.0, ur, robot_type);
        ok = true;
        return;
    elseif exist('urRRcontrol','file') == 2
        urRRcontrol(g_target, 5.0, ur, robot_type);
        ok = true;
        return;
    else
        error('move_to_location:NoRR','Resolved-rate controller not found on MATLAB path.');
    end
end

function ok = move_to_joint_config(ur, q_target, verbose)
%MOVE_TO_JOINT_CONFIG MATLAB port of move_to_joint_config() in move_robot.py

    if nargin < 3 || isempty(verbose), verbose = true; end
    q_target = q_target(:);

    if numel(q_target) ~= 6
        error('move_to_joint_config:BadSize','q_target must have 6 elements.');
    end

    q_target_abs = q_target + ur.home;
    q_current_abs = ur.get_current_joints();

    delta = abs(q_target_abs - q_current_abs);
    move_time = max(delta) / ur.speed_limit;
    move_time = max(move_time, 1.0);

    if verbose
        fprintf('Moving to joint configuration (time: %.1f s)...\n', move_time);
        fprintf('Target joints (deg): %s\n', mat2str(rad2deg(q_target(:).'), 4));
    end

    ur.move_joints(q_target_abs, move_time);
    pause(move_time);

    if verbose
        disp('Joint motion complete');
    end

    ok = true;
end
