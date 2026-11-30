% fix_models_10 (2026-11-30): give PendulumTest a UART motor-command writer.
%
% On the UART rig the ESP32 answers each motor command with one measurement packet (lockstep).
% PendulumTest had no "Feedback DAC" block, so port_to_uart gave it a reader but no writer: it never
% sent a command, never got a packet, its angle stayed at the reader's initial value (website angle 0
% all run) and the ESP32 ended the Simulink run after SIM_FIRST_TIMEOUT_MS (30 s).
% This adds the shared CartDataWriter, driven by the model's own Constant (the "control" value it
% already reports in its telemetry), and regenerates the code. Deploy with
%   bash tools/deploy_models_to_pi.sh PendulumTest
work = 'C:\Users\super\Documents\ED2';
cd(work);
mdl = 'PendulumTestPiMod2';
bk = fullfile(work, 'backup_2026-11-30_before_fixes_10');
if ~exist(bk, 'dir'), mkdir(bk); end
copyfile([mdl '.slx'], bk);

load_system(mdl);
assert(isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'CartDataWriter')), 'PendulumTest already has a writer');
c = [mdl '/Constant'];
fprintf('Constant value (motor command, V): %s\n', get_param(c, 'Value'));
pos = get_param(c, 'Position');
w = add_block('simulink/Ports & Subsystems/Subsystem Reference', [mdl '/CartDataWriter'], ...
    'ReferencedSubsystem', 'CartDataWriter', 'Position', [pos(3)+150 pos(2)-10 pos(3)+290 pos(4)+30]);
cph = get_param(c, 'PortHandles'); wph = get_param(w, 'PortHandles');
add_line(mdl, cph.Outport(1), wph.Inport(1), 'autorouting', 'on');
for k = 1:numel(wph.Outport)          % u_sent etc.: not needed here
    t = add_block('simulink/Sinks/Terminator', sprintf('%s/writer out %d', mdl, k), ...
        'Position', [pos(3)+340 pos(2)+40*(k-1) pos(3)+360 pos(2)+40*(k-1)+20]);
    tph = get_param(t, 'PortHandles');
    add_line(mdl, wph.Outport(k), tph.Inport(1), 'autorouting', 'on');
end
save_system(mdl);

set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
n = numel(strfind(fileread(fullfile([mdl '_ert_rtw'], [mdl '.c'])), 'MW_SCI_Transmit('));
fprintf('MW_SCI_Transmit calls in generated code: %d\n', n);
disp('fix_models_10 done');
