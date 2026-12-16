function p = satellite_config()
% Совместимость со сценариями, задающими начальные углы.
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'matlab'));
p=prepare_parameters();
p.initial=rmfield(p.initial,{'quaternion','body_rate'});
p=prepare_parameters(p);
end
