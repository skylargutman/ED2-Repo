% fix_models_16 (2026-11-30): CartIdent gets a weak pull back to centre.
%
% CartIdent drives the motor open loop with 4 sines + noise (about +-0.7 V). Any left/right
% imbalance adds up: run 2026-11-30 15:00 drifted to -0.40 m and hit the left limit switch at
% 16.6 s. This subtracts K_CENTRE * position (V per m) from the command before CartDataWriter.
% At 0.1 m off centre that is 0.2 V; it acts at low frequency, well below most of the excitation.
% Note for the identification: the cart is now (weakly) position-controlled.
% Deploy with: bash tools/deploy_models_to_pi.sh CartIdent
work = 'C:\Users\super\Documents\ED2';
cd(work);
mdl = 'CartIdentPiMod2';
K_CENTRE = '2.0';
copyfile([mdl '.slx'], fullfile(work, 'backup_2026-11-30_before_fixes_16_CartIdentPiMod2.slx'));
load_system(mdl);
assert(isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'centre pull')), 'already applied');
wr = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem', 'ReferencedSubsystem', 'CartDataWriter');
rd = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem', 'ReferencedSubsystem', 'CartDataReader');
assert(numel(wr) == 1 && numel(rd) == 1, 'expected one reader and one writer');
wph = get_param(wr{1}, 'PortHandles'); rph = get_param(rd{1}, 'PortHandles');
l = get_param(wph.Inport(1), 'Line'); src = get_param(l, 'SrcPortHandle');
fprintf('writer input was: %s\n', get_param(get_param(src, 'Parent'), 'Name'));
delete_line(l);
p = get_param(wr{1}, 'Position');
g = add_block('simulink/Math Operations/Gain', [mdl '/centre pull'], 'Gain', K_CENTRE, ...
    'Position', [p(1)-160 p(4)+40 p(1)-120 p(4)+70]);
s = add_block('simulink/Math Operations/Sum', [mdl '/command minus centre pull'], 'Inputs', '+-', ...
    'Position', [p(1)-60 p(2) p(1)-40 p(2)+30]);
gph = get_param(g, 'PortHandles'); sph = get_param(s, 'PortHandles');
add_line(mdl, src, sph.Inport(1), 'autorouting', 'on');
add_line(mdl, rph.Outport(1), gph.Inport(1), 'autorouting', 'on');    % reader out 1 = Position (m)
add_line(mdl, gph.Outport(1), sph.Inport(2), 'autorouting', 'on');
add_line(mdl, sph.Outport(1), wph.Inport(1), 'autorouting', 'on');
save_system(mdl);
set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
disp('fix_models_16 done');
