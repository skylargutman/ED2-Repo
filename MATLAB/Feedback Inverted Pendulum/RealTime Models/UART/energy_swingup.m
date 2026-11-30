function u = energy_swingup(thF, x)
%#codegen
% Energy swing-up for SwingHoldPendulumExtraPiMod2 (fix_models_11, 2026-11-30).
% A copy of the ESP32's own SwingBal swing-up (cart/cart_single/exp_swingbal.ino, swingV), which
% swings up and gets caught on this rig, with the same constants. Runs at 1 kHz (Zero-Order Hold
% on both inputs). Output: motor command in volts for CartDataWriter (> 0 = right).
%
% Feedback's swing-up pushed a fixed +-0.5 V every swing: it kept adding energy until the pendulum
% went over the top too fast to catch (3.5 rad/s at upright, 2026-11-30), and its weak centring
% let one push run the cart into the soft limit. Here the push scales with the energy still
% missing (none left = no push, too much = push the other way), and the cart is pulled back to
% centre and not pushed further out beyond 60 % of half-track.
%
% Balance (fix_models_15): Feedback's balance PIDs (25 V/rad) banged between +-2.5 V on this rig's
% motor and threw the cart into the soft limit within 0.1 s of a clean catch (run 14:37). So the
% balance is SwingBal's too: catch inside CATCH_DEG at under CATCH_RATE, pole-placement on the cart
% speed loop (all four poles at -BAL_POLE), slow self-trim, back to swing-up beyond DROP_DEG.
% The model's 'angle compare value' is -1 so its own stabilization subsystem never engages.
%
% Inputs: thF = model angle (Feedback frame: hanging = pi, upright = 0 / 2pi, continuous; already
%               corrected for the 6 deg upright offset by fix_models_13's Bias),
%         x   = cart position, m, > 0 = right.
% Firmware frame used inside: th = -wrap(thF): 0 = upright, > 0 = top leans right
% (matched against the ESP32's own data, 2026-11-30).

DT = 0.001;            % s, sample time
W0 = 5.61;             % rad/s, pendulum small-swing frequency (PEND_OMEGA0)
VEL_FILTER = 0.008;    % s, velocity low-pass (VEL_FILTER_S)
SWING_V = 0.4;         % m/s, pump speed
E_TARGET = 0.02;       % energy aim: just above upright at rest (0)
E_SLOW = 0.45;         % energy gap at which the pump starts to scale down (firmware 0.6: here
                       % it settled 35-45 deg short of the top for 40 s, run 14:26; 0.3 overshot, 14:47)
TOP_ZONE = 0.5;        % rad: running energy trusted inside this
END_W = 0.3;           % rad/s: |th'| above this sets the swing direction
PHASE = 15*pi/180;     % lead to cover the cart's reversal time
HYST = 0.03;           % bob-side hysteresis
KICK_S = 0.8;          % s without a crossing while barely swinging -> reverse
KICK_E = -1.9;
K_X = 1.0;             % m/s per m, pull back toward centre
X_LIM = 0.6 * 0.339;   % m: 60 % of half-track (soft limit 288 mm = 85 %)
V_MAX = 0.8;           % m/s speed command cap
V_FF = 0.25;           % speed loop: u per m/s
KV_P = 1.5;            % speed loop: u per m/s of error
CATCH = 14.3*pi/180;   % rad: switch to balance inside this ...
CATCH_RATE = 3.0;      % ... when slower than this, rad/s (firmware 2: arrivals here ran 3-4, 14:47)
DROP = 34.4*pi/180;    % rad: lost it, back to swing-up
BAL_POLE = 5.0;        % rad/s: all four balance poles at -BAL_POLE
TRIM_RATE = 0.04;      % rad/s per m: self-trim while the cart sits off centre
TRIM_DELAY = 2.0;      % s after a catch before trimming
TRIM_MAX = 0.17;       % rad
% Balance gains (exp_swingbal.ino balanceGains): a = kTh*th + kThd*th' + kX*x + kV*v, l = g/w0^2
w2 = W0^2; l = 9.81 / w2; p = BAL_POLE;
kX = p^4 / w2; kV = 4*p^3 / w2; kTh = l * (6*p^2 + kX + w2); kThd = l * (4*p + kV);

persistent init t thPrev xPrev thd xd swingDir energyEnd bobSide pumpDir lastFlip blocked
persistent balancing balV balStart trim
if isempty(init)
    init = 1; t = 0; thPrev = thF; xPrev = x; thd = 0; xd = 0;
    swingDir = 0; energyEnd = -2; bobSide = 0; pumpDir = 1; lastFlip = 0; blocked = false;
    balancing = false; balV = 0; balStart = 0; trim = 0;
end
t = t + DT;

% state (firmware frame)
th = -(mod(thF + pi, 2*pi) - pi);
a = DT / (VEL_FILTER + DT);
thd = thd + a * (-(thF - thPrev) / DT - thd);
xd  = xd  + a * ((x - xPrev) / DT - xd);
thPrev = thF; xPrev = x;
energy = 0.5 * (thd / W0)^2 + cos(th) - 1;

% mode (exp_swingbal.ino sbStep)
if ~balancing && abs(th) < CATCH && abs(thd) < CATCH_RATE
    balancing = true; balV = xd; balStart = t;     % start from the cart's speed: no jerk
elseif balancing && abs(th) > DROP
    balancing = false;
end

if balancing
    % balanceV: slow self-trim of the upright, then acceleration -> speed command
    if t - balStart > TRIM_DELAY
        trim = min(max(trim - TRIM_RATE * x * DT, -TRIM_MAX), TRIM_MAX);
    end
    acc = kTh * (th - trim) + kThd * thd + kX * x + kV * xd;
    balV = min(max(balV + acc * DT, -V_MAX), V_MAX);
    vRef = balV;
else
% swing energy, measured at each swing end
height = cos(th) - 1;
d = swingDir;
if thd > END_W, d = 1; elseif thd < -END_W, d = -1; end
if d ~= swingDir
    if swingDir ~= 0, energyEnd = height; end
    swingDir = d;
end
if abs(th) < TOP_ZONE, energyEnd = energy; end

% push direction: opposite to the (phase-led) bob side
lead = sin(th) * cos(PHASE) + cos(th) * thd / W0 * sin(PHASE);
side = bobSide;
if lead > HYST, side = 1; elseif lead < -HYST, side = -1; end
if side ~= bobSide
    bobSide = side; pumpDir = -side; lastFlip = t;
elseif energy < KICK_E && t - lastFlip > KICK_S
    pumpDir = -pumpDir; lastFlip = t;
end

% pump in proportion to the missing energy
eNow = max(energyEnd, height);
pump = pumpDir * SWING_V * min(max((E_TARGET - eNow) / E_SLOW, -1), 1);
if abs(x) > X_LIM, blocked = true; elseif abs(x) < 0.7 * X_LIM, blocked = false; end
if blocked && pump * x > 0, pump = 0; end
vRef = min(max(pump - K_X * x, -V_MAX), V_MAX);
end

% speed loop (firmware driveUCap: u in -1..1 -> PWM 30..180, +10 to the right)
u1 = min(max(V_FF * vRef + KV_P * (vRef - xd), -1), 1);
% same PWM through the ESP32's motorVolts() (FRIC_POS_V 0.39 / FRIC_NEG_V 0.30, PWM = 72 V)
if abs(u1) < 0.02
    u = 0;
elseif u1 > 0
    u = min(0.196 + 2.468 * u1, 2.5);
else
    u = -min(0.133 + 2.367 * -u1, 2.5);
end
end
