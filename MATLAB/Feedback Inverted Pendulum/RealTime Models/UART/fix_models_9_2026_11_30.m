% fix_models_9 (2026-11-30): regenerate every ported model still on the 2026-11-06 code.
%
% fix_models_7 changed CartDataReader (angle First Order Hold starts at pi = hanging) but only
% PendSwingUp and SwingHoldPendulumExtra were regenerated, so the other models still started
% with the angle reading "upright" on step 1. This regenerates them, and fixes PendulumTest's
% MQTT broker typo "sisciencelabtoyou.com" in the model itself (it was only patched in the
% generated .mk/.h files before). build_pi.sh adds the UART-write guard on the Pi.
% Deploy afterwards with tools/deploy_models_to_pi.sh.
work = 'C:\Users\super\Documents\ED2';
cd(work);
models = {'CartControlPiMod2','CartIdentPiMod2','CraneIdentPiMod2','CraneStabPiMod2', ...
          'InvPendIdentPiMod2','PendStabPDPiMod2','PendulumFrictionPiMod2','PendulumTestPiMod2', ...
          'UpDownPendulumPiMod2'};
bk = fullfile(work, 'backup_2026-11-30_before_fixes_9');
if ~exist(bk, 'dir'), mkdir(bk); end
for k = 1:numel(models), copyfile([models{k} '.slx'], bk); end

% --- PendulumTest broker typo ------------------------------------------------------------
mdl = 'PendulumTestPiMod2';
load_system(mdl);
blks = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
nfix = 0;
for i = 1:numel(blks)
    dp = get_param(blks{i}, 'DialogParameters');
    if isempty(dp), continue; end
    f = fieldnames(dp);
    for j = 1:numel(f)
        try v = get_param(blks{i}, f{j}); catch, continue; end
        if ischar(v) && contains(v, 'sisciencelabtoyou')
            set_param(blks{i}, f{j}, strrep(v, 'sisciencelabtoyou', 'sciencelabtoyou'));
            fprintf('fixed %s / %s\n', blks{i}, f{j}); nfix = nfix + 1;
        end
    end
end
% model-level (configuration set) settings, e.g. the MQTT broker address of the target hardware
cs = getActiveConfigSet(mdl);
try
    hw = get_param(cs, 'CoderTargetData');
    s = jsonencode(hw);
    if contains(s, 'sisciencelabtoyou')
        hw = jsondecode(strrep(s, 'sisciencelabtoyou', 'sciencelabtoyou'));
        set_param(cs, 'CoderTargetData', hw); nfix = nfix + 1;
        disp('fixed broker in CoderTargetData');
    end
catch e
    fprintf('CoderTargetData check skipped: %s\n', e.message);
end
fprintf('PendulumTest: %d broker typo(s) fixed\n', nfix);
save_system(mdl); close_system(mdl, 0);

% --- regenerate ---------------------------------------------------------------------------
for k = 1:numel(models)
    mdl = models{k};
    fprintf('=== %s\n', mdl);
    try
        load_system(mdl);
        set_param(mdl, 'GenCodeOnly', 'on');
        slbuild(mdl);
        bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
        packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
        close_system(mdl, 0);
        c = fileread(fullfile([mdl '_ert_rtw'], [mdl '_data.c']));
        ini = regexp(c, 'FirstOrderHold_IniOut[^\n]*\n[^\n]*\n[^\n]*\n\s*([^,\n]+),', 'tokens', 'once');
        if isempty(ini), ini = {'?'}; end
        fprintf('RESULT %s OK (FirstOrderHold_IniOut = %s)\n', mdl, ini{1});
    catch e
        fprintf('RESULT %s FAILED: %s\n', mdl, e.message);
        close_system(mdl, 0);
    end
end
disp('fix_models_9 done');
