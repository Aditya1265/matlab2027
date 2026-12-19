Team Veloz Racing - car E08
BAJA SAEINDIA: MathWorks Electric Powertrain Simulation Challenge 2027 - Stage 1 model

Files
  eATV.slx               supplied Generic Vehicle Template, now E08's 4WD DATAI PMSM powertrain
  vehicleData.m          every parameter, each tagged with its source or marked [ASSUMPTION]
                         (runs automatically when eATV.slx opens - PreLoadFcn)
  driveCycle.mat         supplied drive cycle (200 s)
  testDriveCycle.mat     supplied test cycle (600 s)
  runE08.m               runs both cycles and makes the report figures in ./results
  plotResults.m          figures + KPI and limit-check printout from one simulation output
  Images, Images for Git template icons (kept so the model opens as supplied)

How to run (MATLAB R2024a or later, Simscape, Simscape Driveline, Simscape Electrical, Simscape Battery)
  1. Open this folder in MATLAB, add "Images" and "Images for Git" to the path.
  2. Open eATV.slx and press Run, or run runE08 to simulate both cycles and save figures.

What was changed in the template
  Electric Powertrain    DC-DC stage removed (E08's 72 V pack feeds the DATAI controller directly);
                         Motor & Drive = DATAI PMSM + controller at system level (90 N*m, 9 kW, 4300 rpm);
                         controller over-speed taper; gearbox 10:1 to rear axle, 5:1 prop-shaft output,
                         2:1 front differential (front overall 10:1); FrontAxle port added.
  Longitudinal Vehicle   structure kept; front Rotational Free Ends replaced by a FrontAxle port (4WD);
  Dynamics               frontal area, drag, rolling resistance and wheel inertia now from vehicleData.m.
  Battery                supplied block kept; parameterized with LEO-EIFER 72 V 80 Ah NMC data.
  Controller             torque saturation = DATAI peak torque; regen fraction from vehicleData.m.
  Logging                To Workspace signals (refSpeed_kmh, vehSpeed_kmh, trqRequest_Nm, trqCmdMCU_Nm,
                         motorSpeed_rpm, brakeCmd) and Simscape logging (simlog) enabled.
