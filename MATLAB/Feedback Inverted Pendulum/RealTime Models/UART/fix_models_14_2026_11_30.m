% fix_models_14 (2026-11-30): CartDataReader resynchronises on the packet header.
%
% Run 2026-11-30 14:33: the model's position stayed at 0.000 for the whole run while the ESP32 moved
% the cart into the soft limit: every 12-byte read was misaligned, and decode_packet only accepted a
% packet starting at byte 1, so it never recovered. decode_packet.m now searches a byte stream.
% Set `models` before running to regenerate only some (default: all 11 ported models).
% Deploy with: bash tools/deploy_models_to_pi.sh [Exp ...]
work = 'C:\Users\super\Documents\ED2';
uart = 'C:\Users\super\Documents\ED2\ED2-Repo\MATLAB\Feedback Inverted Pendulum\RealTime Models\UART';
cd(work);
if ~exist('models', 'var')
    models = {'SwingHoldPendulumExtraPiMod2','CartControlPiMod2','CartIdentPiMod2','CraneIdentPiMod2', ...
              'CraneStabPiMod2','InvPendIdentPiMod2','PendStabPDPiMod2','PendSwingUpPiMod2', ...
              'PendulumFrictionPiMod2','PendulumTestPiMod2','UpDownPendulumPiMod2'};
end

% --- self-test of the new decoder ---------------------------------------------------------
addpath(uart);
clear decode_packet
pk = @(c, p) [uint8([165 90]) typecast(int32(c), 'uint8') typecast(int32(p), 'uint8') uint8(3) ...
              bitxor_all([typecast(int32(c), 'uint8') typecast(int32(p), 'uint8') uint8(3)])];
s = [pk(10, 20) pk(11, 21)];
[c, p, ~, v] = decode_packet(s(1:12));  assert(v && c == 10 && p == 20, 'aligned packet');
[c, ~, ~, v] = decode_packet(s(13:24)); assert(v && c == 11, 'second aligned packet');
s = [uint8(7) pk(12, 22) pk(13, 23) pk(14, 24)];   % one stray byte in front
[c, ~, ~, v] = decode_packet(s(1:12));  assert(~v && c == 11, 'partial packet: keep last values');
[c, ~, ~, v] = decode_packet(s(13:24)); assert(v && c == 12, 'resynchronised');
[c, ~, ~, v] = decode_packet(s(25:36)); assert(v && c == 13, 'stays in sync');
clear decode_packet
disp('decode_packet self-test passed');

% --- reader -------------------------------------------------------------------------------
copyfile('CartDataReader.slx', fullfile(work, 'backup_2026-11-30_CartDataReader_before_fixes_14.slx'));
load_system('CartDataReader');
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', 'CartDataReader/Encoder_data/MATLAB Function');
ch.Script = fileread(fullfile(uart, 'decode_packet.m'));
save_system('CartDataReader'); close_system('CartDataReader', 0);
copyfile('CartDataReader.slx', fullfile(uart, 'CartDataReader.slx'));

% --- regenerate ---------------------------------------------------------------------------
for k = 1:numel(models)
    mdl = models{k};
    try
        load_system(mdl);
        set_param(mdl, 'GenCodeOnly', 'on');
        slbuild(mdl);
        bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
        packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
        close_system(mdl, 0);
        fprintf('RESULT %s OK\n', mdl);
    catch e
        fprintf('RESULT %s FAILED: %s\n', mdl, e.message); close_system(mdl, 0);
    end
end
disp('fix_models_14 done');

function x = bitxor_all(v)
x = uint8(0);
for i = 1:numel(v), x = bitxor(x, v(i)); end
end
