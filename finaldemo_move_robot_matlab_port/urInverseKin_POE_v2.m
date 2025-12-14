function qs = urInverseKin_POE(gDesired, robotType, varargin)
%urInverseKin_POE  UR5/UR5e inverse kinematics (PoE frame convention).
%
% This is a MATLAB translation of the provided Python implementation
% (urInverseKin.py) that is consistent with the PoE forward kinematics
% used in urFwdKin.m.
%
% Syntax
%   qs = urInverseKin_POE(gDesired, robotType)
%   qs = urInverseKin_POE(gDesired, robotType, 'PosTol',1e-3,'RotTol',1e-2)
%
% Inputs
%   gDesired  4x4 homogeneous transform of the desired tool frame.
%   robotType 'ur5' or 'ur5e'
%
% Name-Value
%   'PosTol'  position tolerance for FK validation (default 1e-3)
%   'RotTol'  rotation Frobenius tolerance for FK validation (default 1e-2)
%
% Output
%   qs  6xN matrix; each column is a valid joint solution (radians).
%
% Notes
% - This solver can return up to 8 solutions.
% - Solutions are wrapped to (-pi, pi].
% - Validation is done by calling urFwdKin_POE(q, robotType).
%
% See also: selectBestIk_POE, urFwdKin

% ----------------------- parse inputs -----------------------
if nargin < 2 || isempty(robotType)
    robotType = 'ur5';
end
validateattributes(gDesired, {'numeric'}, {'size',[4 4]});
robotType = char(robotType);

p = inputParser;
p.addParameter('PosTol', 1e-3, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('RotTol', 1e-2, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.parse(varargin{:});
posTol = p.Results.PosTol;
rotTol = p.Results.RotTol;

[l0,l1,l2,l3,l4,l5] = localRobotParams(robotType);

R = gDesired(1:3,1:3);
pt = gDesired(1:3,4);

gst0_R = [1 0 0; 0 0 1; 0 -1 0];
gst0_R_inv = gst0_R.';

% ----------------------- wrist center -----------------------
% wrist center = tool position - l5 * tool z-axis
p_wc = pt - l5 * R(:,3);
r_xy = sqrt(p_wc(1)^2 + p_wc(2)^2);

% ----------------------- theta1 candidates ------------------
if r_xy < 1e-6
    theta1_options = 0;
elseif r_xy < abs(l3)
    qs = zeros(6,0); % unreachable
    return;
else
    psi = atan2(p_wc(2), p_wc(1));
    x_prime = sqrt(r_xy^2 - l3^2);

    theta1_options = [];
    xSigns = [1, -1];
    ySigns = [1, -1];
    for xs = xSigns
        for ys = ySigns
            t1 = psi - atan2(ys*l3, xs*x_prime);
            t1 = localWrapToPi(t1);
            if isempty(theta1_options)
                theta1_options(end+1) = t1; %#ok<AGROW>
            else
                diffs = localWrapToPi(t1 - theta1_options);
                if all(abs(diffs) >= 1e-6)
                    theta1_options(end+1) = t1; %#ok<AGROW>
                end
            end
        end
    end
end

% ----------------------- enumerate solutions ----------------
qs = zeros(6,0);

for theta1 = theta1_options
    R1_inv = localRz(-theta1);

    % R' = Rz(-q1) * R * gst0_R_inv
    % Assumed decomposition: R' = Ry(q234) * Rz(q5) * Ry(q6)
    R_prime = R1_inv * R * gst0_R_inv;

    cos_q5 = localClamp(R_prime(2,2), -1, 1);
    sin_q5_sq = 1 - cos_q5^2;

    if sin_q5_sq < 1e-10
        theta5_options = 0;
    else
        sin_q5 = sqrt(sin_q5_sq);
        theta5_options = [atan2( sin_q5, cos_q5), atan2(-sin_q5, cos_q5)];
    end

    for theta5 = theta5_options
        s5 = sin(theta5);

        if abs(s5) > 1e-6
            theta6 = atan2(R_prime(2,3)/s5, R_prime(2,1)/s5);
            theta234 = atan2(R_prime(3,2)/s5, -R_prime(1,2)/s5);
        else
            % wrist singularity
            theta6 = 0;
            theta234 = atan2(R_prime(3,1), R_prime(1,1));
        end

        % Axes after joints 1-4
        y_1234 = [-sin(theta1); cos(theta1); 0];
        z_1234 = [cos(theta1)*sin(theta234);
                  sin(theta1)*sin(theta234);
                  cos(theta234)];

        % Joint-4 point = wrist center - l3*y - l4*z
        p_j4 = p_wc - l3*y_1234 - l4*z_1234;

        % Transform to frame 1 (after theta1)
        p_j4_1 = R1_inv * p_j4;

        x = p_j4_1(1);
        z = p_j4_1(3) - l0;

        r_sq = x^2 + z^2;
        r = sqrt(r_sq);

        if (r > l1 + l2 + 1e-6) || (r < abs(l1 - l2) - 1e-6)
            continue; % unreachable
        end

        cos_q3 = (r_sq - l1^2 - l2^2) / (2*l1*l2);
        cos_q3 = localClamp(cos_q3, -1, 1);
        sin_q3_sq = 1 - cos_q3^2;
        if sin_q3_sq < 0
            continue;
        end

        s3 = sqrt(sin_q3_sq);
        theta3_options = [atan2( s3, cos_q3), atan2(-s3, cos_q3)];

        for theta3 = theta3_options
            A = l1 + l2*cos(theta3);
            B = l2*sin(theta3);

            theta2 = atan2(x, z) - atan2(B, A);
            theta4 = theta234 - theta2 - theta3;

            q = [theta1; theta2; theta3; theta4; theta5; theta6];
            q = localWrapToPi(q);

            if localValidateSolution(q, gDesired, robotType, posTol, rotTol)
                qs(:,end+1) = q; %#ok<AGROW>
            end
        end
    end
end

end

% ========================== helpers =========================

function [l0,l1,l2,l3,l4,l5] = localRobotParams(robotType)
    switch lower(strtrim(robotType))
        case 'ur5'
            l0 = 0.0892;  l1 = 0.425;  l2 = 0.392;
            l3 = 0.1093;  l4 = 0.09475; l5 = 0.0825;
        case 'ur5e'
            l0 = 0.1625;  l1 = 0.425;  l2 = 0.392;
            l3 = 0.1333;  l4 = 0.0997;  l5 = 0.0996;
        otherwise
            error('Unsupported robotType: %s (use ''ur5'' or ''ur5e'').', robotType);
    end
end

function R = localRz(theta)
    c = cos(theta); s = sin(theta);
    R = [c -s 0; s c 0; 0 0 1];
end

function x = localClamp(x, lo, hi)
    x = max(lo, min(hi, x));
end

function a = localWrapToPi(a)
    % Works for scalars/vectors/matrices.
    a = mod(a + pi, 2*pi) - pi;
end

function ok = localValidateSolution(q, gDesired, robotType, posTol, rotTol)
    ok = false;
    try
        g_fk = urFwdKin_POE(q, robotType);
        pos_err = norm(gDesired(1:3,4) - g_fk(1:3,4));
        rot_err = norm(gDesired(1:3,1:3) - g_fk(1:3,1:3), 'fro');
        ok = (pos_err < posTol) && (rot_err < rotTol);
    catch
        ok = false;
    end
end
