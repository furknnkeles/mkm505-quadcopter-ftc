function out = sim_simulink(P, mdl)
%SIM_SIMULINK  quad_ftc.slx'i P ile kosar; ciktiyi sim_loop.m ile ayni formata cevirir.
if nargin < 2, mdl = 'quad_ftc'; end
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'blocks'));
if ~bdIsLoaded(mdl), load_system(fullfile(here, [mdl '.slx'])); end
in = Simulink.SimulationInput(mdl);
in = in.setVariable('P', P);
tic; so = sim(in); wt = toc;
out.t = so.log_t(:);
f = {'X','X'; 'ref','ref'; 'y','y_main'; 'yaux','y_aux'; 'ycorr','y_corr'; 'fhat','f_hat'; ...
     'alarm','alarm'; 'info','info'; 'U','U'; 'Uapp','U_app'; 'ftrue','f_true'};
for i = 1:size(f,1)
    v = so.(['log_' f{i,2}]);
    if ndims(v) == 3, v = reshape(permute(v, [3 1 2]), size(v, 3), []); end  % [w x 1 x N] -> N x w
    if isvector(v), v = v(:); end
    out.(f{i,1}) = v;
end
out.wall_time = wt;
out.P = P;
end
