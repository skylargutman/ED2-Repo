% update_energy_swingup: load energy_swingup.m into SwingHoldPendulumExtra's "Energy swing-up"
% MATLAB Function block (added by fix_models_11) and regenerate the code. Use after tuning the
% constants in energy_swingup.m. Deploy with: bash tools/deploy_models_to_pi.sh SwingHoldPendulumExtra
work = 'C:\Users\super\Documents\ED2';
uart = 'C:\Users\super\Documents\ED2\ED2-Repo\MATLAB\Feedback Inverted Pendulum\RealTime Models\UART';
cd(work);
mdl = 'SwingHoldPendulumExtraPiMod2';
copyfile([mdl '.slx'], fullfile(work, ['backup_' datestr(now, 'yyyy-mm-dd_HHMM') '_' mdl '.slx']));
load_system(mdl);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Energy swing-up']);
assert(~isempty(ch), 'no "Energy swing-up" block: run fix_models_11 first');
ch.Script = fileread(fullfile(uart, 'energy_swingup.m'));
save_system(mdl);
set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
disp('update_energy_swingup done');
