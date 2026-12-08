% fix_models_11 (2026-11-30): energy swing-up for SwingHoldPendulumExtra.
%
% Replaces the swing-up input of '<Root>/stabilization // swingup  zone switch' (Feedback's fixed
% +-0.5 V push + weak centring PID) with energy_swingup.m in a MATLAB Function block, fed through
% 1 kHz Zero-Order Holds from CartDataReader's angle and position. The Feedback balance controller
% ("Inverted pendulum stabilization") and the switch logic are unchanged. The old swing-up blocks
% stay in the model, ending in a Terminator, so switching back is one line move.
% Deploy with: bash tools/deploy_models_to_pi.sh SwingHoldPendulumExtra
work = 'C:\Users\super\Documents\ED2';
uart = 'C:\Users\super\Documents\ED2\ED2-Repo\MATLAB\Feedback Inverted Pendulum\RealTime Models\UART';
cd(work);
mdl = 'SwingHoldPendulumExtraPiMod2';
bk = fullfile(work, 'backup_2026-11-30_before_fixes_11');
if ~exist(bk, 'dir'), mkdir(bk); end
copyfile([mdl '.slx'], bk);

load_system(mdl);
assert(isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'Energy swing-up')), 'already applied');

% --- reader outputs: angle and position --------------------------------------------------
rd = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem', 'ReferencedSubsystem', 'CartDataReader');
assert(numel(rd) == 1, 'expected one CartDataReader'); rd = rd{1};
rph = get_param(rd, 'PortHandles');
load_system('CartDataReader');
outs = find_system('CartDataReader', 'SearchDepth', 1, 'BlockType', 'Outport');
iAng = 0; iPos = 0;
for k = 1:numel(outs)
    n = lower(get_param(outs{k}, 'Name')); p = str2double(get_param(outs{k}, 'Port'));
    fprintf('reader out %d: %s\n', p, get_param(outs{k}, 'Name'));
    if contains(n, 'ang') || contains(n, 'pend'), iAng = p; end
    if contains(n, 'pos') || contains(n, 'cart') || contains(n, 'meter'), iPos = p; end
end
assert(iAng > 0 && iPos > 0 && iAng ~= iPos, 'could not tell the reader''s angle and position outputs apart');

% --- swing-up input of the zone switch ---------------------------------------------------
sw = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Switch');   % its name holds a '/' and a line break
assert(numel(sw) == 1, 'expected one top-level Switch'); sw = sw{1};
sph = get_param(sw, 'PortHandles');
fprintf('switch criteria: %s, threshold %s\n', get_param(sw, 'Criteria'), get_param(sw, 'Threshold'));
l3 = get_param(sph.Inport(3), 'Line');
oldSrc = get_param(l3, 'SrcPortHandle');
fprintf('old swing-up source: %s\n', get_param(get_param(oldSrc, 'Parent'), 'Name'));
delete_line(l3);
pos = get_param(sw, 'Position');

% --- new blocks ----------------------------------------------------------------------------
x0 = pos(1) - 420; y0 = pos(4) + 120;
zA = add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH angle'], 'SampleTime', '0.001', ...
    'Position', [x0 y0 x0+30 y0+30]);
zX = add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH position'], 'SampleTime', '0.001', ...
    'Position', [x0 y0+60 x0+30 y0+90]);
fb = add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Energy swing-up'], ...
    'Position', [x0+90 y0 x0+230 y0+90]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Energy swing-up']);
ch.Script = fileread(fullfile(uart, 'energy_swingup.m'));
tm = add_block('simulink/Sinks/Terminator', [mdl '/old swing-up (unused)'], ...
    'Position', [x0+300 y0+130 x0+320 y0+150]);

zph = get_param(zA, 'PortHandles'); xph = get_param(zX, 'PortHandles');
fph = get_param(fb, 'PortHandles'); tph = get_param(tm, 'PortHandles');
add_line(mdl, rph.Outport(iAng), zph.Inport(1), 'autorouting', 'on');
add_line(mdl, rph.Outport(iPos), xph.Inport(1), 'autorouting', 'on');
add_line(mdl, zph.Outport(1), fph.Inport(1), 'autorouting', 'on');
add_line(mdl, xph.Outport(1), fph.Inport(2), 'autorouting', 'on');
add_line(mdl, fph.Outport(1), sph.Inport(3), 'autorouting', 'on');
add_line(mdl, oldSrc, tph.Inport(1), 'autorouting', 'on');
save_system(mdl);

set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
c = fileread(fullfile([mdl '_ert_rtw'], [mdl '.c']));
fprintf('energy swing-up in generated code: %d\n', contains(c, 'E_TARGET') || contains(c, 'energyEnd'));
disp('fix_models_11 done');
