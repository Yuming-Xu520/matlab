function gst = urFwdKin_POE(q, type)
%URFWDKIN_POE PoE forward kinematics for UR5/UR5e.
%
%   gst = urFwdKin_POE(q, type)
%     q    : 6x1 (or 1x6) joint angles in radians
%     type : 'ur5' or 'ur5e'
%     gst  : 4x4 homogeneous transform of tool frame in base frame
%
% Direct MATLAB port of the provided Python urFwdKin.py.

    if nargin < 2 || isempty(type)
        type = 'ur5';
    end

    q = q(:);
    if numel(q) ~= 6
        error('urFwdKin_POE:BadInput','Joint angle vector q must have 6 elements.');
    end

    % Robot parameters (meters)
    switch lower(type)
        case 'ur5'
            l0 = 0.0892; l1 = 0.425; l2 = 0.392; l3 = 0.1093; l4 = 0.09475; l5 = 0.0825;
        case 'ur5e'
            l0 = 0.1625; l1 = 0.425; l2 = 0.392; l3 = 0.1333; l4 = 0.0997; l5 = 0.0996;
        otherwise
            error('urFwdKin_POE:BadType','Unsupported robot type. Use ''ur5'' or ''ur5e''.');
    end

    % Home configuration gst0
    gst0 = [ 1  0  0  0;
             0  0  1  l3 + l5;
             0 -1  0  l0 + l1 + l2 + l4;
             0  0  0  1];

    % Screw axes (space frame), columns are S1..S6
    S = [ 0  0  1  0  0  0;
          0  1  0 -l0 0  0;
          0  1  0 -(l0 + l1) 0  0;
          0  1  0 -(l0 + l1 + l2) 0  0;
          0  0  1  l3 0  0;
          0  1  0 -(l0 + l1 + l2 + l4) 0  0 ]';

    g = eye(4);
    for i = 1:6
        w = S(1:3,i);
        v = S(4:6,i);
        th = q(i);

        w_skew = [    0   -w(3)  w(2);
                   w(3)     0  -w(1);
                  -w(2)  w(1)    0  ];

        se3 = [w_skew*th, v*th; 0 0 0 0];
        g = g * expm(se3);
    end

    gst = g * gst0;
end
