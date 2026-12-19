% vehicleData.m - Team Veloz Racing, car E08 (BAJA SAEINDIA 2027 eBAJA)
% Parameters for eATV.slx (BAJA SAEINDIA: MathWorks Electric Powertrain
% Simulation Challenge 2027). Run automatically by the model PreLoadFcn.
%
% Source key used in the comments below:
%   [DS-M]  DATAI 72V 5KW powertrain datasheet - PMSM motor page
%   [DS-C]  DATAI 72V 5KW powertrain datasheet - PMSM controller page
%   [DS-B]  LEO-EIFER 72V 80Ah NMC pack datasheet (E-BAJA)
%   [DS-S]  E-BAJA Smart BMS parameter sheet
%   [CAD]   Team design data (Lotus suspension model veloz_2027, CAD)
%   [CALC]  Derived by calculation, shown inline
%   [ASSUMPTION]  Engineering estimate - replace with a measurement when available
%
% Template base: MathWorks electric-all-terrain-vehicle / 1_Generic_Motor
% (Copyright 2022 The MathWorks, Inc.)

%% Vehicle body (Longitudinal Vehicle Dynamics subsystem)
vehicle.massNoDriver = 270;                 % kg   [CAD] kerb mass
vehicle.driverMass   = 75;                  % kg   [ASSUMPTION] driver with gear
vehicle.mass         = vehicle.massNoDriver + vehicle.driverMass;   % kg
vehicle.numAxle      = 2;                   % wheels per axle (Vehicle Body n_w)
vehicle.wheelbase    = 1.645;               % m    [CAD]
vehicle.frontLoadFraction = 0.40;           % -    [CAD] 40:60 front:rear static split
vehicle.cgFrontAxle  = (1 - vehicle.frontLoadFraction)*vehicle.wheelbase; % m [CALC] 0.987
vehicle.cgRearAxle   = vehicle.frontLoadFraction*vehicle.wheelbase;       % m [CALC] 0.658
vehicle.cgGround     = 0.54;                % m    [ASSUMPTION] CG height above ground:
                                            %      Lotus CG 0.25 m taken above wheel centre
                                            %      (0.29 m) - confirm with team
vehicle.frontalArea  = 1.10;                % m^2  [ASSUMPTION] ~1.5 m track x 1.45 m
                                            %      height x 0.5 fill factor (open frame)
vehicle.dragCoeff    = 0.90;                % -    [ASSUMPTION] open-frame off-road vehicle
vehicle.rollingCoeff = 0.03;                % -    [ASSUMPTION] knobby ATV tyre on packed dirt
vehicle.wheelInertia = 0.25;                % kg*m^2 per wheel+tyre [ASSUMPTION]

% Tyres: BKT 23x7-10 ATV tyres on all four corners [CAD]
vehicle.tireBCoeff = 10;                    % Magic Formula (template values,
vehicle.tireCCoeff = 1.9;                   % generic off-road longitudinal curve)
vehicle.tireDCoeff = 1;
vehicle.tireECoeff = 0.97;
vehicle.tireRollingRadius = 0.29;           % m    [CALC] 23 in OD/2 = 0.292 m, loaded ~0.29 m

%% Brake (Disc Brake block on the driven axle node)
% E08 uses dual Bosch tandem master cylinders, X-split, discs at all corners.
% The template lumps braking into one disc brake on the axle; because the axles
% are rigidly linked through the 4WD driveline, this torque reaches all wheels.
brake.padRadius    = 75;                    % mm   [ASSUMPTION] mean pad radius - measure
brake.cylinderBore = 25.4;                  % mm   [ASSUMPTION] caliper piston bore - check
brake.sf = 0.35;                            % -    static friction coefficient (template)
brake.cf = 0.30;                            % -    Coulomb friction coefficient (template)
brake.frictionVel = 0.1;                    % rad/s breakaway velocity (template)
brake.vfc = 0;

%% Drivetrain: 4WD, single motor
% Motor -> gearbox 10:1 -> rear axle (spool, CV half-shafts)
% Gearbox prop-shaft output 5:1 -> AISI 4130 prop shaft (1350 mm) -> front diff 2:1
% Front overall = 5 x 2 = 10:1 = rear overall, so both axles turn at the same speed.
drivetrain.gearboxRatio     = 10;           % -    [CAD] motor -> rear axle
drivetrain.propTakeoffRatio = 5;            % -    [CAD] motor -> prop shaft
drivetrain.frontDiffRatio   = 2;            % -    [CAD] prop shaft -> front axle
drivetrain.overallRatio     = drivetrain.gearboxRatio;                       % 10
drivetrain.frontOverallRatio = drivetrain.propTakeoffRatio*drivetrain.frontDiffRatio; % 10
% Meshing efficiencies (active when the gear blocks use "Constant efficiency")
drivetrain.gearboxEff     = 0.95;           % -    [ASSUMPTION] two-stage spur gearbox
drivetrain.propTakeoffEff = 0.97;           % -    [ASSUMPTION] single mesh
drivetrain.frontDiffEff   = 0.95;           % -    [ASSUMPTION] bevel differential
assert(abs(drivetrain.frontOverallRatio - drivetrain.overallRatio) < 1e-9, ...
    'Front and rear overall ratios must match on a rigid 4WD driveline');

%% Motor + controller: DATAI 72 V PMSM with DATAI PMSM controller (MCU)
motor.gear              = drivetrain.overallRatio;  % kept for template compatibility
motor.ratedPower        = 5;                % kW   [DS-M]
motor.maxPower          = 9;                % kW   [DS-M] peak power
motor.ratedTorque       = 15.5;             % N*m  [DS-M]
motor.maxTorque         = 90;               % N*m  [DS-M] peak torque
motor.ratedSpeed        = 4200;             % rpm  [DS-M]
motor.maxSpeed          = 4300;             % rpm  [DS-M] max/no-load speed 4100-4300
motor.speedDerateBand   = 200;              % rpm  MCU torque taper below max speed [ASSUMPTION]
motor.polePairs         = 5;                % -    [DS-M] "No. of poles 5"
motor.torqueTc          = 0.02;             % s    torque response time constant [ASSUMPTION]
motor.motorEfficiency   = 97;               % %    [DS-M]
motor.mcuEfficiency     = 95;               % %    [ASSUMPTION] MOSFET inverter at rated load
motor.overallEfficiency = motor.motorEfficiency*motor.mcuEfficiency/100; % % [CALC] 92.2
motor.speedatEff        = motor.ratedSpeed; % rpm  efficiency quoted at rated point
motor.torqueatEff       = motor.ratedTorque;% N*m
motor.cornerSpeed = motor.maxPower*1e3/motor.maxTorque*60/(2*pi);  % rpm [CALC] ~955

mcu.ratedCurrentDC   = 80;                  % A    [DS-C]
mcu.maxCurrentDC     = 180;                 % A    [DS-C]
mcu.underVoltage     = 63.5;                % V    [DS-C]
mcu.lowBatteryCutoff = 55;                  % V    [DS-C]
mcu.fullChargeCutoff = 84;                  % V    [DS-C]
mcu.regen            = true;                % -    [DS-C] regenerative braking supported

%% Battery: LEO-EIFER 72 V 80 Ah NMC (20S), Smart BMS
battery.nominalVoltage    = 72;             % V    [DS-B]
battery.fullChargeVoltage = 84;             % V    [DS-B] HVD 84 V = 20 x 4.2 V [DS-S]
battery.capacity          = 80;             % A*hr [DS-B]
battery.energy            = 5.76;           % kWh  [DS-B]
battery.V1  = 74;                           % V    [ASSUMPTION] OCV at 50 % SOC (3.7 V/cell)
battery.AH1 = 0.5*battery.capacity;         % A*hr charge at which OCV = V1
battery.inResistance      = 0.035;          % Ohm  [ASSUMPTION] pack DCIR - measure (dV/dI)
battery.initialSOC        = 0.90;           % -    [ASSUMPTION] start-of-event charge
battery.contCurrent       = 1.5*battery.capacity;  % A [DS-B] 1.5C = 120 A continuous
battery.peakCurrent       = 2.0*battery.capacity;  % A [DS-B] 2C = 160 A for 10 s
battery.lowVoltageDisconnect = 60;          % V    [DS-B]
batter.capacity = battery.capacity;         % template variable name kept for compatibility

%% Controller (driver model / speed controller)
controller.tireRadius          = vehicle.tireRollingRadius;
controller.reductionGearRatio  = drivetrain.overallRatio;
controller.accelTorqueGain     = 1;         % -    positive torque request passed 1:1
controller.regenTorqueFraction = 0.5;       % -    share of negative request applied as regen

%% Design checks printed at model load [CALC]
chk.topSpeed_kmh = motor.maxSpeed*2*pi/60/drivetrain.overallRatio*vehicle.tireRollingRadius*3.6;
chk.maxTractive_N = motor.maxTorque*drivetrain.overallRatio*drivetrain.gearboxEff/vehicle.tireRollingRadius;
chk.peakDCcurrent_A = motor.maxPower*1e3/(motor.overallEfficiency/100)/(battery.nominalVoltage-2);
fprintf(['E08 data loaded: m = %.0f kg, ratio %.0f:1 (front %.0f:1), top speed %.1f km/h,\n' ...
         '  max tractive force %.0f N, peak DC current %.0f A (MCU %d A, pack %d A for 10 s)\n'], ...
    vehicle.mass, drivetrain.overallRatio, drivetrain.frontOverallRatio, chk.topSpeed_kmh, ...
    chk.maxTractive_N, chk.peakDCcurrent_A, mcu.maxCurrentDC, battery.peakCurrent);

%% Motor cooling system (template structure, not used by this model)
cooling.n_tubes = 12; cooling.w_radiator = 0.136; cooling.h_tube = 0.27;
cooling.L_tube = 7*0.27; cooling.area_primary = 0.3; cooling.area_fins = 2;
cooling.cDrag = 2.5; cooling.denAir = 1.2; cooling.pumpFlowrate = 0.01;
cooling.pumpArea = 0.1; cooling.pipe1Length = 0.6; cooling.pipe1Dia = 0.01128;
cooling.pipe2Length = 0.5; cooling.pipe2Dia = cooling.pipe1Dia;
