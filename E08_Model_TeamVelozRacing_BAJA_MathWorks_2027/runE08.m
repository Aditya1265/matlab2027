% runE08.m - run eATV.slx on the supplied cycles and create the report figures.
% Team Veloz Racing E08, BAJA SAEINDIA: MathWorks Electric Powertrain Simulation Challenge 2027
%
% Run from the submission folder (the one holding eATV.slx).
clear; clc;
addpath(genpath(pwd));
run('vehicleData');
mdl = 'eATV';
load_system(mdl);
cycleBlock = [mdl '/Drive Cycle Source'];

% 1) Supplied drive cycle (200 s)
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StopTime', '200');
out1 = sim(in);
res1 = plotResults(out1, 'driveCycle');

% 2) Longer test cycle (600 s: launch, cruise, braking, crawl, flat-out)
try
    in2 = Simulink.SimulationInput(mdl);
    in2 = in2.setBlockParameter(cycleBlock, 'fileVar', 'testDriveCycle.mat');
    in2 = in2.setModelParameter('StopTime', '600');
    out2 = sim(in2);
    res2 = plotResults(out2, 'testDriveCycle');
catch ME
    warning('Test-cycle run skipped: %s', ME.message);
end

save(fullfile('results', 'E08_results.mat'), 'res1');
if exist('res2', 'var'), save(fullfile('results', 'E08_results.mat'), 'res2', '-append'); end
fprintf('\nFigures and KPIs saved in %s\n', fullfile(pwd, 'results'));
