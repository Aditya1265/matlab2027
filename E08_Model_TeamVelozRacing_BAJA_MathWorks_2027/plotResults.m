function results = plotResults(out, cycleName)
% plotResults  Report figures and KPIs for Team Veloz Racing E08 (eATV.slx).
%
%   out = sim('eATV');                   % run the model (simulation output object)
%   results = plotResults(out);          % figures + KPI table, PNGs saved in ./results
%   results = plotResults(out, 'test');  % label used in file names (e.g. testDriveCycle)
%
% Uses the To Workspace signals added to eATV.slx and the Simscape log (simlog).
% If a Simscape variable is not found, the function prints the names that are
% available so the lookup list below can be adjusted.

if nargin < 2, cycleName = 'driveCycle'; end
outDir = fullfile(pwd, 'results'); if ~exist(outDir, 'dir'), mkdir(outDir); end
evalin('base', 'if ~exist(''motor'',''var''), run(''vehicleData''); end');
motor = evalin('base', 'motor'); battery = evalin('base', 'battery');
mcu = evalin('base', 'mcu'); drivetrain = evalin('base', 'drivetrain');
vehicle = evalin('base', 'vehicle');

%% Simulink signals (To Workspace blocks)
ref  = ts(out, 'refSpeed_kmh');      veh  = ts(out, 'vehSpeed_kmh');
tReq = ts(out, 'trqRequest_Nm');     tCmd = ts(out, 'trqCmdMCU_Nm');
nMot = ts(out, 'motorSpeed_rpm');    brk  = ts(out, 'brakeCmd');
t = veh.Time;  vVeh = veh.Data(:);
vRef = interp1(ref.Time, ref.Data(:), t, 'previous', 'extrap');

%% Simscape log
simlog = [];
try, simlog = out.get('simlog'); catch, end
haveLog = ~isempty(simlog);
if haveLog
    batNode = findNode(simlog, {'LEO_EIFER', 'Battery'}, {'SOC'});
    motNode = findNode(simlog, {'DATAI', 'Motor'}, {});
    [tb, vBat] = getVar(batNode, {'v'}, 'V');
    [~,  iBat] = getVar(batNode, {'i'}, 'A');
    [tm, tqDel] = getVar(motNode, {'trq', 'torque', 't', 'T'}, 'N*m');
    % Simscape through-variable sign: make discharge current positive
    if ~isempty(iBat) && trapz(tb, vBat(:).*iBat(:)) < 0, iBat = -iBat; end
    if ~isempty(tqDel) && mean(tqDel) < 0, tqDel = -tqDel; end
else
    warning('No Simscape log found: enable Simscape logging (Configuration > Simscape > Data Logging = All).');
    tb = []; vBat = []; iBat = []; tm = []; tqDel = [];
end

%% KPIs
err = vVeh - vRef;
moving = vRef > 1 | vVeh > 1;
k.rmsErr_kmh   = sqrt(mean(err(moving).^2));
k.maxAbsErr_kmh = max(abs(err(moving)));
k.within2kmh_pct = 100*mean(abs(err(moving)) <= 2);
k.maxSpeed_kmh = max(vVeh);
k.maxMotor_rpm = max(abs(nMot.Data(:)));
k.maxTrqCmd_Nm = max(tCmd.Data(:));
k.minTrqCmd_Nm = min(tCmd.Data(:));
k.distance_km  = trapz(t, vVeh/3.6)/1000;
if ~isempty(iBat)
    pBat = vBat(:).*iBat(:);                      % W, + = discharge
    k.maxBatCurrent_A = max(iBat);  k.minBatCurrent_A = min(iBat);
    k.minBatVoltage_V = min(vBat);  k.maxBatPower_kW = max(pBat)/1e3;
    k.energyOut_Wh   = trapz(tb, max(pBat, 0))/3600;
    k.energyRegen_Wh = trapz(tb, -min(pBat, 0))/3600;
    k.netEnergy_Wh   = k.energyOut_Wh - k.energyRegen_Wh;
    k.consumption_Wh_per_km = k.netEnergy_Wh/max(k.distance_km, eps);
    k.SOCuse_pct = 100*k.netEnergy_Wh/(battery.energy*1e3);
end
results.kpi = k;
disp(k);

%% Figure 1 - drive-cycle tracking
f1 = figure('Name', 'Drive-cycle tracking', 'Color', 'w');
subplot(2,1,1); plot(t, vRef, 'k--', t, vVeh, 'b', 'LineWidth', 1.2); grid on;
ylabel('Speed (km/h)'); legend('Reference', 'Vehicle', 'Location', 'best');
title(sprintf('Drive-cycle tracking (RMS error %.2f km/h, %.0f%% of time within \\pm2 km/h)', ...
    k.rmsErr_kmh, k.within2kmh_pct));
subplot(2,1,2); plot(t, err, 'r'); grid on; ylabel('Error (km/h)'); xlabel('Time (s)');
save1(f1, outDir, cycleName, '1_tracking');

%% Figure 2 - controller commands and torque
f2 = figure('Name', 'Torque', 'Color', 'w');
subplot(2,1,1);
plot(tReq.Time, tReq.Data(:), 'k', tCmd.Time, tCmd.Data(:), 'b', 'LineWidth', 1.1); hold on;
leg = {'Requested (speed controller)', 'Commanded to motor (MCU limits applied)'};
if ~isempty(tqDel), plot(tm, tqDel, 'r:', 'LineWidth', 1.1); leg{end+1} = 'Delivered (motor shaft)'; end
yline(motor.maxTorque, 'k:'); yline(-motor.maxTorque, 'k:'); grid on;
ylabel('Motor torque (N\cdotm)'); legend(leg, 'Location', 'best'); title('Requested vs delivered torque');
subplot(2,1,2); plot(brk.Time, brk.Data(:), 'm'); grid on;
ylabel('Brake command'); xlabel('Time (s)'); title('Friction brake command');
save1(f2, outDir, cycleName, '2_torque');

%% Figure 3 - motor operating points on the DATAI envelope
f3 = figure('Name', 'Motor envelope', 'Color', 'w');
n = linspace(0, motor.maxSpeed, 200);
Tenv = min(motor.maxTorque, motor.maxPower*1e3./max(n*2*pi/60, 1));
plot(n, Tenv, 'k', 'LineWidth', 1.5); hold on;
yline(motor.ratedTorque, 'g--', 'Rated torque');
xline(motor.maxSpeed, 'r--', 'Max speed');
nOp = interp1(nMot.Time, abs(nMot.Data(:)), tCmd.Time, 'linear', 'extrap');
scatter(nOp, tCmd.Data(:), 4, tCmd.Time, 'filled'); colorbar; grid on;
xlabel('Motor speed (rpm)'); ylabel('Torque (N\cdotm)');
title('Operating points vs DATAI peak envelope (colour = time, s)');
save1(f3, outDir, cycleName, '3_envelope');

%% Figure 4 - motor speed, battery voltage, current, power
f4 = figure('Name', 'Electrical', 'Color', 'w');
subplot(4,1,1); plot(nMot.Time, nMot.Data(:)); yline(motor.maxSpeed, 'r--'); grid on; ylabel('Motor (rpm)');
title('Motor speed, battery voltage, current and power');
if ~isempty(iBat)
    subplot(4,1,2); plot(tb, vBat); yline(mcu.underVoltage, 'r--', 'MCU under-voltage'); grid on; ylabel('V_{bat} (V)');
    subplot(4,1,3); plot(tb, iBat); yline(battery.contCurrent, 'm--', '1.5C cont.');
    yline(battery.peakCurrent, 'r--', '2C peak'); grid on; ylabel('I_{bat} (A)');
    subplot(4,1,4); plot(tb, pBat/1e3); yline(motor.maxPower, 'r--', 'Peak motor power'); grid on;
    ylabel('P_{bat} (kW)'); xlabel('Time (s)');
end
save1(f4, outDir, cycleName, '4_electrical');

%% Figure 5 - energy flow and losses
if ~isempty(iBat) && ~isempty(tqDel)
    w = interp1(nMot.Time, nMot.Data(:), tm, 'linear', 'extrap')*2*pi/60;
    pMech = tqDel(:).*w(:);
    eMechOut = trapz(tm, max(pMech, 0))/3600;            % Wh delivered to the gearbox
    eMechIn  = trapz(tm, -min(pMech, 0))/3600;           % Wh back from wheels (regen)
    eLossDrive = k.energyOut_Wh - eMechOut;              % motor + MCU loss, motoring
    effDrive = 100*eMechOut/max(k.energyOut_Wh, eps);
    f5 = figure('Name', 'Energy', 'Color', 'w');
    bar(categorical({'Battery out', 'Motor shaft out', 'Motor+MCU loss', 'Regen (shaft)', 'Regen (battery)'}), ...
        [k.energyOut_Wh, eMechOut, eLossDrive, eMechIn, k.energyRegen_Wh]);
    grid on; ylabel('Energy (Wh)');
    title(sprintf('Energy flow over the cycle (motor+MCU efficiency %.1f %%)', effDrive));
    save1(f5, outDir, cycleName, '5_energy');
    results.energy = struct('batteryOut_Wh', k.energyOut_Wh, 'shaftOut_Wh', eMechOut, ...
        'driveLoss_Wh', eLossDrive, 'shaftRegen_Wh', eMechIn, 'batteryRegen_Wh', k.energyRegen_Wh, ...
        'driveEfficiency_pct', effDrive);
end

%% Figure 6 - one compact panel for the 3-page report
f6 = figure('Name', 'Report panel', 'Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18 11]);
tl = tiledlayout(f6, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl); plot(t, vRef, 'k--', t, vVeh, 'b', 'LineWidth', 1); grid on;
ylabel('Speed (km/h)'); xlabel('Time (s)'); legend('Reference', 'Vehicle', 'Location', 'best');
title(sprintf('(a) Tracking: RMS error %.2f km/h', k.rmsErr_kmh));
nexttile(tl); plot(tReq.Time, tReq.Data(:), 'k', tCmd.Time, tCmd.Data(:), 'b'); hold on;
if ~isempty(tqDel), plot(tm, tqDel, 'r:'); end
yline(motor.maxTorque, 'k:'); grid on; ylabel('Torque (N\cdotm)'); xlabel('Time (s)');
legend([{'Requested', 'Commanded'}, repmat({'Delivered'}, 1, ~isempty(tqDel))], 'Location', 'best');
title('(b) Requested vs delivered torque');
nexttile(tl);
if ~isempty(iBat)
    yyaxis left; plot(tb, iBat); ylabel('I_{bat} (A)'); yline(battery.peakCurrent, 'r--');
    yyaxis right; plot(tb, vBat); ylabel('V_{bat} (V)');
end
grid on; xlabel('Time (s)'); title('(c) Pack current and voltage');
nexttile(tl); plot(n, Tenv, 'k', 'LineWidth', 1.2); hold on;
scatter(nOp, tCmd.Data(:), 3, 'b', 'filled'); xline(motor.maxSpeed, 'r--'); grid on;
xlabel('Motor speed (rpm)'); ylabel('Torque (N\cdotm)'); title('(d) Operating points vs DATAI envelope');
save1(f6, outDir, cycleName, '6_report_panel');

%% Limit compliance summary
fprintf('\nLimit check (%s):\n', cycleName);
fprintf('  motor speed   max %6.0f rpm   (limit %d rpm)\n', k.maxMotor_rpm, motor.maxSpeed);
fprintf('  motor torque  max %6.1f N*m   (limit %d N*m)\n', k.maxTrqCmd_Nm, motor.maxTorque);
if isfield(k, 'maxBatCurrent_A')
    fprintf('  battery curr. max %6.1f A     (MCU %d A, pack 2C %d A / 10 s, 1.5C %d A cont.)\n', ...
        k.maxBatCurrent_A, mcu.maxCurrentDC, battery.peakCurrent, battery.contCurrent);
    fprintf('  battery volt. min %6.1f V     (MCU under-voltage %.1f V)\n', k.minBatVoltage_V, mcu.underVoltage);
end
fprintf('  vehicle speed max %6.1f km/h  (geared top speed %.1f km/h)\n', k.maxSpeed_kmh, ...
    motor.maxSpeed*2*pi/60/drivetrain.overallRatio*vehicle.tireRollingRadius*3.6);
end

% ------------------------------------------------------------------ helpers
function s = ts(out, name)
s = out.get(name);
if isstruct(s) && isfield(s, 'time'), s = timeseries(s.signals.values, s.time); end
end

function save1(f, outDir, cycleName, tag)
exportgraphics(f, fullfile(outDir, sprintf('%s_%s.png', cycleName, tag)), 'Resolution', 200);
end

function node = findNode(root, mustContainAny, mustNotContain)
% depth-first search for the first node whose id contains one of the strings
node = [];
stack = {root};
while ~isempty(stack)
    n = stack{end}; stack(end) = [];
    id = n.id;
    if any(cellfun(@(p) contains(id, p, 'IgnoreCase', true), mustContainAny)) && ...
            ~any(cellfun(@(p) contains(id, p, 'IgnoreCase', true), mustNotContain)) && hasLeafVars(n)
        node = n; return;
    end
    ids = childIdsSafe(n);
    for j = numel(ids):-1:1, stack{end+1} = n.child(ids{j}); end %#ok<AGROW>
end
end

function tf = hasLeafVars(n)
ids = childIdsSafe(n); tf = false;
for j = 1:numel(ids)
    c = n.child(ids{j});
    if c.series.points > 0, tf = true; return; end
end
end

function ids = childIdsSafe(n)
try, ids = n.childIds; catch, ids = {}; end
end

function [t, v] = getVar(node, names, unit)
t = []; v = [];
if isempty(node), return; end
for j = 1:numel(names)
    if node.hasChild(names{j})
        c = node.child(names{j});
        t = c.series.time; v = c.series.values(unit); return;
    end
end
fprintf('Variable %s not found under "%s". Available: %s\n', strjoin(names, '/'), node.id, ...
    strjoin(childIdsSafe(node), ', '));
end
