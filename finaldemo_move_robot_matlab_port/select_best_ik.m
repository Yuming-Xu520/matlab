function qBest = select_best_ik(qSolutions, q_current)
%SELECT_BEST_IK Wrapper matching the Python API name.
    if nargin < 2
        q_current = [];
    end
    qBest = selectBestIk_POE_v2(qSolutions, q_current);
end
