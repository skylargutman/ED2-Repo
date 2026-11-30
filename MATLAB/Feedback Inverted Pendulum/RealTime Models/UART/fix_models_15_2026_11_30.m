% fix_models_15 (2026-11-30): SwingHoldPendulumExtra balances with SwingBal's balance controller.
%
% Feedback's balance PIDs banged between +-2.5 V right after a clean catch at 0.0 deg (run 14:37)
% and threw the cart into the soft limit within 0.1 s. energy_swingup.m now also does SwingBal's
% catch / pole-placement balance / drop. Setting 'angle compare value' to -1 keeps the model's own
% "Inverted pendulum stabilization" from ever engaging (set it back to 0.2 to return to Feedback's).
% Before building, the function is run against a simple cart-pendulum simulation started near
% upright: it must hold the pendulum and bring the cart back toward centre.
% Deploy with: bash tools/deploy_models_to_pi.sh SwingHoldPendulumExtra
work = 'C:\Users\super\Documents\ED2';
uart = 'C:\Users\super\Documents\ED2\ED2-Repo\MATLAB\Feedback Inverted Pendulum\RealTime Models\UART';
cd(work); addpath(uart);

% --- simulation check (firmware frame th: 0 up, > 0 leans right; model angle thF = -th) -----
% Cart speed follows the command through a 30 ms lag (speed loop on the real motor is not modelled
% in volts; this checks signs and the balance law, not the exact motor).
clear energy_swingup
W0 = 5.61; l = 9.81 / W0^2; dt = 0.001;
th = 0.08; thd = 0; x = 0.05; v = 0;
for k = 1:6000
    u = energy_swingup(-th, x);
    % volts -> speed target (inverse of the speed-loop/PWM mapping, roughly v = u / 2.4 / 1.75)
    vt = sign(u) * max(abs(u) - 0.15, 0) / 2.4 / 1.75 * (abs(u) > 0);
    acc = (vt - v) / 0.03;
    v = v + acc * dt; x = x + v * dt;
    thdd = W0^2 * sin(th) - acc / l * cos(th);
    thd = thd + thdd * dt; th = th + thd * dt;
    if abs(th) > 1, break; end
end
clear energy_swingup
fprintf('sim after %.1f s: th %.1f deg, x %.0f mm\n', k * dt, th * 180/pi, x * 1000);
assert(abs(th) < 5*pi/180 && abs(x) < 0.15, 'balance does not hold in simulation: check signs');
disp('simulation check passed');

mdl = 'SwingHoldPendulumExtraPiMod2';
copyfile([mdl '.slx'], fullfile(work, 'backup_2026-11-30_before_fixes_15_SwingHoldPendulumExtraPiMod2.slx'));
load_system(mdl);
set_param([mdl '/angle compare value'], 'Value', '-1');
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Energy swing-up']);
ch.Script = fileread(fullfile(uart, 'energy_swingup.m'));
save_system(mdl);
set_param(mdl, 'GenCodeOnly', 'on');
slbuild(mdl);
bi = load(fullfile([mdl '_ert_rtw'], 'buildInfo.mat'));
packNGo(bi.buildInfo, 'packType', 'hierarchical', 'fileName', fullfile(work, [mdl '_pkg.zip']));
close_system(mdl, 0);
disp('fix_models_15 done');
