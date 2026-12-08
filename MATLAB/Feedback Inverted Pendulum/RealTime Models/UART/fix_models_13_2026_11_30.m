% fix_models_13 (2026-11-30): SwingHoldPendulumExtra: correct the upright offset at the angle source.
%
% fix_models_12 moved only the balance set points by the 6 deg upright offset. The energy swing-up
% and the catch window still used the raw angle: the swing-up aimed 6 deg short of the true top,
% the pendulum entered the catch window 16 deg from upright and the balance slammed 2.5 V into
% the soft limit (run 2026-11-30 14:24). Instead, the set points go back to 0 / 2*pi and a Bias
% block adds UPRIGHT_TRIM to CartDataReader's angle before every block that uses it, so swing-up,
% catch window, balance and telemetry all see 0 at the true upright.
% (True upright reads -6 deg in the model frame = +6 deg in the ESP32 frame; SwingBal trims
% 5.5-6.4 deg on every run.)
% Deploy with: bash tools/deploy_models_to_pi.sh SwingHoldPendulumExtra
work = 'C:\Users\super\Documents\ED2';
cd(work);
mdl = 'SwingHoldPendulumExtraPiMod2';
trim = '0.1047';   % rad = 6.0 deg
bk = fullfile(work, 'backup_2026-11-30_before_fixes_13');
if ~exist(bk, 'dir'), mkdir(bk); end
copyfile([mdl '.slx'], bk);

load_system(mdl);
assert(isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'upright trim')), 'already applied');
set_param([mdl '/set point selection/0'], 'Value', '0');
set_param([mdl '/set point selection/2*pi'], 'Value', '2*pi');

rd = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem', 'ReferencedSubsystem', 'CartDataReader');
rd = rd{1}; rph = get_param(rd, 'PortHandles');
iAng = 2;   % reader outputs: 1 Position, 2 Angle (printed by fix_models_11)
l = get_param(rph.Outport(iAng), 'Line');
dst = get_param(l, 'DstPortHandle');
fprintf('angle feeds %d block inputs\n', numel(dst));
delete_line(l);
p = get_param(rd, 'Position');
b = add_block('simulink/Math Operations/Bias', [mdl '/upright trim'], 'Bias', trim, ...
    'Position', [p(3)+40 p(2)+40 p(3)+80 p(2)+70]);
bph = get_param(b, 'PortHandles');
add_line(mdl, rph.Outport(iAng), bph.Inport(1), 'autorouting', 'on');
for k = 1:numel(dst), add_line(mdl, bph.Outport(1), dst(k), 'autorouting', 'on'); end
save_system(mdl);

set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
disp('fix_models_13 done');
