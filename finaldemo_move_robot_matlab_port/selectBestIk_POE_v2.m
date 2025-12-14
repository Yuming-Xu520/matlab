function qBest = selectBestIk_POE(qSolutions, qCurrent)
%selectBestIk_POE  Choose the IK solution closest to the current joint vector.
%
%   qBest = selectBestIk_POE(qSolutions)
%   qBest = selectBestIk_POE(qSolutions, qCurrent)
%
% Inputs
%   qSolutions : 6xN matrix from urInverseKin_POE (each column is a solution)
%   qCurrent   : 6x1 (or 1x6) current joint angles in radians (optional)
%
% Output
%   qBest      : 6x1 best solution (empty if no solutions)
%
% Notes
% - Distance is computed using wrapped angular differences (handles +/-pi).

if nargin < 1 || isempty(qSolutions)
    qBest = [];
    return;
end

if size(qSolutions,1) ~= 6
    error('qSolutions must be a 6xN matrix.');
end

if nargin < 2 || isempty(qCurrent)
    qBest = qSolutions(:,1);
    return;
end

qCurrent = qCurrent(:);;
if numel(qCurrent) ~= 6
    error('qCurrent must have 6 elements.');
end

N = size(qSolutions,2);
bestIdx = 1;
bestDist = inf;

for k = 1:N
    dq = wrapToPiLocal(qSolutions(:,k) - qCurrent);
    d = norm(dq);
    if d < bestDist
        bestDist = d;
        bestIdx = k;
    end
end

qBest = qSolutions(:,bestIdx);

end

function a = wrapToPiLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end
