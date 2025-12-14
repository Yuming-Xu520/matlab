function gst = urFwdKin(q, type)
    if strcmp(type, 'ur5')
        l0 = 0.0892; l1 = 0.425; l2 = 0.392; l3 = 0.1093; l4 = 0.09475; l5 = 0.0825;
    elseif strcmp(type, 'ur5e')
        l0 = 0.1625; l1 = 0.425; l2 = 0.392; l3 = 0.1333; l4 = 0.0997; l5 = 0.0996;
    else
        error('The second param should be either ''ur5'' or ''ur5e''.');
    end
    gst0 = [1, 0, 0, 0; 0, 0, 1, l3 + l5; 0, -1, 0, l0 + l1 + l2 + l4; 0, 0, 0, 1];
    S = [0, 0, 1, 0, 0, 0; 0, 1, 0, -l0, 0, 0; 0, 1, 0, -(l0 + l1), 0, 0; 0, 1, 0, -(l0 + l1 + l2), 0, 0; 0, 0, 1, l3, 0, 0; 0, 1, 0, -(l0 + l1 + l2 + l4), 0, 0]';
    g = eye(4);
    for i = 1:6
        w = S(1:3, i);
        v = S(4:6, i);
        th = q(i);
        w_skew = [0, -w(3), w(2); w(3), 0, -w(1); -w(2), w(1), 0];
        se3m = [w_skew * th, v * th; 0, 0, 0, 0];
        g = g * expm(se3m);
    end
    gst = g * gst0;
end
