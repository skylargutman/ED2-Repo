% fix_models_12 (2026-11-30): SwingHoldPendulumExtra balance aims at the measured upright.
%
% With the energy swing-up (fix 11) the Feedback balance caught the pendulum and held it ~1.4 s,
% but the cart accelerated steadily left into the soft limit while the angle sat at +4..+8 deg
% (ESP32 frame). The angle reads true upright about 6 deg off on this rig (the ESP32's SwingBal
% trims 5.5-6.4 deg out on every run), so a balance aimed at 0 keeps "correcting" a 6 deg error
% by accelerating the cart. Upright in the ESP32 frame is +6 deg = -6 deg in the model frame, so
% the two set points in 'set point selection' (0 and 2*pi) move by -UPRIGHT_TRIM.
% Deploy with: bash tools/deploy_models_to_pi.sh SwingHoldPendulumExtra
work = 'C:\Users\super\Documents\ED2';
cd(work);
mdl = 'SwingHoldPendulumExtraPiMod2';
trim = '0.1047';   % rad = 6.0 deg
bk = fullfile(work, 'backup_2026-11-30_before_fixes_12');
if ~exist(bk, 'dir'), mkdir(bk); end
copyfile([mdl '.slx'], bk);

load_system(mdl);
c0 = [mdl '/set point selection/0'];
c2 = [mdl '/set point selection/2*pi'];
assert(strcmp(get_param(c0, 'Value'), '0') && strcmp(get_param(c2, 'Value'), '2*pi'), 'set points already changed');
set_param(c0, 'Value', ['-' trim]);
set_param(c2, 'Value', ['2*pi-' trim]);
fprintf('set points now %s and %s\n', get_param(c0, 'Value'), get_param(c2, 'Value'));
save_system(mdl);

set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
disp('fix_models_12 done');
