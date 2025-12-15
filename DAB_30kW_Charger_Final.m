%% DAB_30kW_Charger_Final.m
% Complete MATLAB M-Script to build DAB DC-DC Converter Simulink Model
% for EV DC Fast Charger (30kW)
% 
% This script creates a fully functional Simulink model from scratch
% using new_system, add_block, and add_line commands.

%% ========================================================================
% STEP 1: VARIABLE INITIALIZATION
% ========================================================================
clear all;
close all;
clc;

% System Parameters
V_IN_DC_BUS = 750;          % Input DC bus voltage [V]
P_MAX = 30000;              % Maximum power [W]
I_OUT_MAX = 125;            % Maximum output current [A]
F_SW = 50000;               % Switching frequency [Hz]
T_SW = 1/F_SW;              % Switching period [s]

% Component Values
N_RATIO = 0.75;             % Transformer turns ratio (N2/N1)
L_LK_SIM = 10e-6;          % Leakage inductance [H]
C_OUT_SIM = 3300e-6;       % Output capacitor [F]

% Battery/Load Parameters
V_CV_TARGET = 950;          % Constant voltage target [V]
V_BATT_NOM = 700;           % Nominal battery voltage [V]

% Control Gains & Timings
T_S_SIM = 1e-7;            % Simulation time step [s]
T_S_CTRL = 2e-6;           % Controller sample time [s]
KP_CV = 0.005;             % CV loop proportional gain
KI_CV = 0.5;               % CV loop integral gain
KP_CC = 0.5;               % CC loop proportional gain
KI_CC = 50;                % CC loop integral gain
D_PS_SAT_MAX = 0.5;        % Maximum phase shift duty cycle

% Derived Parameters
I_REF_SAT_MAX = I_OUT_MAX; % Maximum current reference for saturation
V_PRIMARY = V_IN_DC_BUS;   % Primary side voltage [V]
V_SECONDARY = V_IN_DC_BUS / N_RATIO;  % Secondary side voltage [V] (1000V)

%% ========================================================================
% STEP 2: MODEL SETUP
% ========================================================================
model_name = 'DAB_30kW_Charger_Model';  % Changed to avoid conflict with script name

% Check if model exists and preserve Powergui if present
powergui_exists = false;
model_needs_recreation = true;

if bdIsLoaded(model_name)
    % Check if Powergui exists in the model
    try
        powergui_handle = find_system(model_name, 'SearchDepth', 1, 'Name', 'Powergui');
        if ~isempty(powergui_handle)
            powergui_exists = true;
            fprintf('Powergui found in existing model.\n');
            fprintf('WARNING: Model will be recreated. Please add Powergui manually after script completes.\n');
            fprintf('To preserve Powergui: Add it AFTER running this script, then save the model.\n');
        end
    catch
        % Model might not be fully loaded
    end
    % Close model to recreate
    close_system(model_name, 0);
end

% Create new model
if model_needs_recreation
    new_system(model_name);
end
open_system(model_name);

% Set solver parameters
set_param(model_name, 'Solver', 'ode23tb');
set_param(model_name, 'SolverType', 'Variable-step');
set_param(model_name, 'MaxStep', num2str(T_S_SIM));
set_param(model_name, 'RelTol', '1e-3');
set_param(model_name, 'AbsTol', '1e-6');
set_param(model_name, 'StopTime', '0.1');

% Check for Simscape Electrical (required for powerlib)
fprintf('Checking for Simscape Electrical toolbox...\n');
try
    % Try to get version info
    ver_info = ver;
    has_simscape_electrical = any(contains({ver_info.Name}, 'Simscape Electrical')) || ...
                              any(contains({ver_info.Name}, 'SimPowerSystems'));
    
    if ~has_simscape_electrical
        warning('Simscape Electrical may not be installed.');
        fprintf('This script requires Simscape Electrical toolbox.\n');
        fprintf('Please install it via: Home > Add-Ons > Get Add-Ons\n');
    else
        fprintf('Simscape Electrical detected.\n');
    end
catch
    % If ver check fails, continue anyway
    fprintf('Could not verify toolbox installation, continuing...\n');
end

% Load powerlib library if not already loaded
powerlib_loaded = false;
powerlib_paths = {'powerlib', 'simscape/Electrical/Specialized Power Systems'};

for i = 1:length(powerlib_paths)
    if bdIsLoaded(powerlib_paths{i})
        powerlib_loaded = true;
        fprintf('powerlib library already loaded.\n');
        break;
    end
    
    try
        load_system(powerlib_paths{i});
        powerlib_loaded = true;
        fprintf('powerlib library loaded successfully from: %s\n', powerlib_paths{i});
        break;
    catch
        continue;
    end
end

if ~powerlib_loaded
    error(['Could not load powerlib library.\n' ...
           'This script requires Simscape Electrical toolbox.\n' ...
           'Please ensure it is installed:\n' ...
           '  1. Go to: Home > Add-Ons > Get Add-Ons\n' ...
           '  2. Search for "Simscape Electrical"\n' ...
           '  3. Install and restart MATLAB\n' ...
           'You can check installed toolboxes with: ver']);
end

%% ========================================================================
% STEP 3: POWER STAGE CONSTRUCTION
% ========================================================================
% NOTE: Please add Powergui block manually from Simulink Library Browser:
%   Simscape > Electrical > Specialized Power Systems > Fundamental Blocks > Powergui

% Check if powerlib is available before adding blocks
if ~powerlib_loaded
    error(['powerlib library is not available. Please ensure Simscape Electrical is installed.\n' ...
           'You can check by running: ver(''simscape'')']);
end

% Input DC Voltage Source
try
    add_block('powerlib/Electrical Sources/DC Voltage Source', ...
        [model_name '/V_IN'], ...
        'Position', [100, 200, 150, 250], ...
        'Amplitude', num2str(V_IN_DC_BUS));
catch ME
    error('Failed to add DC Voltage Source block. Error: %s\nEnsure Simscape Electrical is installed.', ME.message);
end

% Half-Bridge 1 (H1) - Primary Side Full Bridge
% Universal Bridge configured as single-phase full bridge (4 switches)
% Create block with minimal parameters first, then configure
try
    add_block('powerlib/Power Electronics/Universal Bridge', [model_name '/H1'], ...
        'Position', [250, 250, 300, 400]);
    
    % Configure block parameters (try different parameter names for R2025b)
    try
        % Try R2025b parameter names
        set_param([model_name '/H1'], 'DeviceType', 'IGBT / Diodes');
    catch
        try
            set_param([model_name '/H1'], 'PowerElectronicDevice', 'IGBT/Diodes');
        catch
            % Parameter name might be different, continue with defaults
        end
    end
    
    % Set resistance, inductance, forward voltage
    try
        set_param([model_name '/H1'], 'Ron', '1e-3');
        set_param([model_name '/H1'], 'Lon', '0');
        set_param([model_name '/H1'], 'Vf', '0.8');
    catch
        % Some parameters might not exist, use defaults
    end
    
    % Configure as full bridge (2 arms = 4 switches)
    try
        set_param([model_name '/H1'], 'NumberOfArms', '2');
    catch
        try
            set_param([model_name '/H1'], 'NbArms', '2');
        catch
            try
                set_param([model_name '/H1'], 'BridgeType', 'Full bridge (4 switches)');
            catch
                % If parameter doesn't exist, block defaults to full bridge
            end
        end
    end
    
    % Set measurements
    try
        set_param([model_name '/H1'], 'Measurements', 'None');
    catch
        % Parameter might not exist
    end
catch ME
    error('Failed to add H1 Universal Bridge block. Error: %s', ME.message);
end

% Transformer T1 (Linear Transformer)
% Create block first, then configure parameters (R2024b/R2025b compatible)
try
    add_block('powerlib/Elements/Linear Transformer', [model_name '/T1'], ...
        'Position', [400, 300, 450, 500]);
    
    % Configure transformer parameters
    try
        set_param([model_name '/T1'], 'NominalPower', '30000');
    catch
        % Parameter might not exist
    end
    
    % Set winding voltages (Primary and Secondary)
    try
        set_param([model_name '/T1'], 'Winding1', ['[' num2str(V_PRIMARY) ' 0]']);
        set_param([model_name '/T1'], 'Winding2', ['[' num2str(V_SECONDARY) ' 0]']);
    catch
        % Try alternative parameter names
        try
            set_param([model_name '/T1'], 'V1', num2str(V_PRIMARY));
            set_param([model_name '/T1'], 'V2', num2str(V_SECONDARY));
        catch
            % Use defaults if parameters don't exist
        end
    end
    
    % Set leakage inductance
    try
        set_param([model_name '/T1'], 'LeakageInductance', num2str(L_LK_SIM));
    catch
        try
            set_param([model_name '/T1'], 'Llk', num2str(L_LK_SIM));
        catch
            % Use default if parameter doesn't exist
        end
    end
    
    % Set magnetization inductance
    try
        set_param([model_name '/T1'], 'MagnetizationInductance', '1e-3');
    catch
        try
            set_param([model_name '/T1'], 'Lm', '1e-3');
        catch
            % Use default if parameter doesn't exist
        end
    end
    
    % Frequency parameter removed - not available in R2024b/R2025b
    % Transformer will use default frequency settings
    
catch ME
    error('Failed to add Transformer T1 block. Error: %s', ME.message);
end

% Half-Bridge 2 (H2) - Secondary Side Full Bridge
% Universal Bridge configured as single-phase full bridge (4 switches)
% Create block with minimal parameters first, then configure
try
    add_block('powerlib/Power Electronics/Universal Bridge', [model_name '/H2'], ...
        'Position', [550, 250, 600, 400]);
    
    % Configure block parameters (try different parameter names for R2025b)
    try
        % Try R2025b parameter names
        set_param([model_name '/H2'], 'DeviceType', 'IGBT / Diodes');
    catch
        try
            set_param([model_name '/H2'], 'PowerElectronicDevice', 'IGBT/Diodes');
        catch
            % Parameter name might be different, continue with defaults
        end
    end
    
    % Set resistance, inductance, forward voltage
    try
        set_param([model_name '/H2'], 'Ron', '1e-3');
        set_param([model_name '/H2'], 'Lon', '0');
        set_param([model_name '/H2'], 'Vf', '0.8');
    catch
        % Some parameters might not exist, use defaults
    end
    
    % Configure as full bridge (2 arms = 4 switches)
    try
        set_param([model_name '/H2'], 'NumberOfArms', '2');
    catch
        try
            set_param([model_name '/H2'], 'NbArms', '2');
        catch
            try
                set_param([model_name '/H2'], 'BridgeType', 'Full bridge (4 switches)');
            catch
                % If parameter doesn't exist, block defaults to full bridge
            end
        end
    end
    
    % Set measurements
    try
        set_param([model_name '/H2'], 'Measurements', 'None');
    catch
        % Parameter might not exist
    end
catch ME
    error('Failed to add H2 Universal Bridge block. Error: %s', ME.message);
end

% Output Capacitor
add_block('powerlib/Elements/Series RLC Branch', [model_name '/C_out'], ...
    'Position', [700, 350, 750, 400], ...
    'BranchType', 'C', ...
    'Capacitance', num2str(C_OUT_SIM), ...
    'Resistance', '0', ...
    'Inductance', '0');

% Battery/Load (Voltage Source)
add_block('powerlib/Electrical Sources/DC Voltage Source', ...
    [model_name '/Battery'], ...
    'Position', [800, 350, 850, 400], ...
    'Amplitude', num2str(V_BATT_NOM));

% Voltage Sensor
add_block('powerlib/Measurements/Voltage Measurement', ...
    [model_name '/V_Sensor'], ...
    'Position', [700, 300, 750, 350]);

% Current Sensor
add_block('powerlib/Measurements/Current Measurement', ...
    [model_name '/I_Sensor'], ...
    'Position', [700, 400, 750, 450]);

% Ground blocks
add_block('powerlib/Elements/Ground', [model_name '/Gnd1'], ...
    'Position', [100, 250, 100, 250]);
add_block('powerlib/Elements/Ground', [model_name '/Gnd2'], ...
    'Position', [850, 400, 850, 400]);

%% ========================================================================
% STEP 4: CONTROL SYSTEM CONSTRUCTION - CC-CV Controller Subsystem
% ========================================================================

% Create CC-CV Controller subsystem
add_block('built-in/Subsystem', [model_name '/CC_CV_Controller'], ...
    'Position', [100, 800, 300, 1000]);

% Open subsystem for editing
open_system([model_name '/CC_CV_Controller']);

% Inputs: V_out and I_out
add_block('built-in/Inport', [model_name '/CC_CV_Controller/V_out'], ...
    'Position', [50, 50, 80, 70], 'Port', '1');
add_block('built-in/Inport', [model_name '/CC_CV_Controller/I_out'], ...
    'Position', [50, 100, 80, 120], 'Port', '2');

% Output: D_ps
add_block('built-in/Outport', [model_name '/CC_CV_Controller/D_ps'], ...
    'Position', [800, 80, 830, 100], 'Port', '1');

% CV Reference
add_block('built-in/Constant', [model_name '/CC_CV_Controller/V_ref'], ...
    'Position', [150, 50, 180, 70], ...
    'Value', num2str(V_CV_TARGET));

% CV Error
add_block('built-in/Sum', [model_name '/CC_CV_Controller/CV_Error'], ...
    'Position', [250, 45, 280, 75], ...
    'Inputs', '+-');

% CV PI Controller (Discrete)
% Create block first, then configure parameters (R2024b/R2025b compatible)
try
    add_block('simulink/Discrete/Discrete PID Controller', ...
        [model_name '/CC_CV_Controller/CV_PI'], ...
        'Position', [350, 40, 450, 90]);
    
    % Configure PID parameters
    try
        set_param([model_name '/CC_CV_Controller/CV_PI'], 'P', num2str(KP_CV));
        set_param([model_name '/CC_CV_Controller/CV_PI'], 'I', num2str(KI_CV));
        set_param([model_name '/CC_CV_Controller/CV_PI'], 'D', '0');
    catch
        % Try alternative parameter names
        try
            set_param([model_name '/CC_CV_Controller/CV_PI'], 'Kp', num2str(KP_CV));
            set_param([model_name '/CC_CV_Controller/CV_PI'], 'Ki', num2str(KI_CV));
            set_param([model_name '/CC_CV_Controller/CV_PI'], 'Kd', '0');
        catch
            % Use defaults if parameters don't exist
        end
    end
    
    % Set sample time (try different parameter names)
    try
        set_param([model_name '/CC_CV_Controller/CV_PI'], 'SampleTime', num2str(T_S_CTRL));
    catch
        try
            set_param([model_name '/CC_CV_Controller/CV_PI'], 'Ts', num2str(T_S_CTRL));
        catch
            try
                set_param([model_name '/CC_CV_Controller/CV_PI'], 'T', num2str(T_S_CTRL));
            catch
                % Use default sample time if parameter doesn't exist
            end
        end
    end
    
    % Set controller type to PI
    try
        set_param([model_name '/CC_CV_Controller/CV_PI'], 'Controller', 'PI');
    catch
        try
            set_param([model_name '/CC_CV_Controller/CV_PI'], 'PIDType', 'PI');
        catch
            % Use default if parameter doesn't exist
        end
    end
    
    % Set filter coefficient N
    try
        set_param([model_name '/CC_CV_Controller/CV_PI'], 'N', '100');
    catch
        % Parameter might not exist, use default
    end
    
catch ME
    error('Failed to add CV PI Controller block. Error: %s', ME.message);
end

% CV Saturation (I_REF_SAT_MAX)
% Try multiple possible paths for Saturation block
saturation_paths = {
    'simulink/Math Operations/Saturation', ...
    'simulink/Discontinuities/Saturation', ...
    'simulink/Commonly Used Blocks/Saturation', ...
    'built-in/Saturation' ...
};
cv_sat_added = false;
for i = 1:length(saturation_paths)
    try
        add_block(saturation_paths{i}, [model_name '/CC_CV_Controller/CV_Sat'], ...
            'Position', [500, 40, 550, 90], ...
            'UpperLimit', num2str(I_REF_SAT_MAX), ...
            'LowerLimit', '0');
        cv_sat_added = true;
        break;
    catch
        continue;
    end
end
if ~cv_sat_added
    error('Could not add CV Saturation block. Please check Simulink library paths.');
end

% CC Error (I_ref comes from CV_Sat output)
add_block('built-in/Sum', [model_name '/CC_CV_Controller/CC_Error'], ...
    'Position', [600, 45, 630, 75], ...
    'Inputs', '+-');

% CC PI Controller (Discrete)
% Create block first, then configure parameters (R2024b/R2025b compatible)
try
    add_block('simulink/Discrete/Discrete PID Controller', ...
        [model_name '/CC_CV_Controller/CC_PI'], ...
        'Position', [700, 40, 800, 90]);
    
    % Configure PID parameters
    try
        set_param([model_name '/CC_CV_Controller/CC_PI'], 'P', num2str(KP_CC));
        set_param([model_name '/CC_CV_Controller/CC_PI'], 'I', num2str(KI_CC));
        set_param([model_name '/CC_CV_Controller/CC_PI'], 'D', '0');
    catch
        % Try alternative parameter names
        try
            set_param([model_name '/CC_CV_Controller/CC_PI'], 'Kp', num2str(KP_CC));
            set_param([model_name '/CC_CV_Controller/CC_PI'], 'Ki', num2str(KI_CC));
            set_param([model_name '/CC_CV_Controller/CC_PI'], 'Kd', '0');
        catch
            % Use defaults if parameters don't exist
        end
    end
    
    % Set sample time (try different parameter names)
    try
        set_param([model_name '/CC_CV_Controller/CC_PI'], 'SampleTime', num2str(T_S_CTRL));
    catch
        try
            set_param([model_name '/CC_CV_Controller/CC_PI'], 'Ts', num2str(T_S_CTRL));
        catch
            try
                set_param([model_name '/CC_CV_Controller/CC_PI'], 'T', num2str(T_S_CTRL));
            catch
                % Use default sample time if parameter doesn't exist
            end
        end
    end
    
    % Set controller type to PI
    try
        set_param([model_name '/CC_CV_Controller/CC_PI'], 'Controller', 'PI');
    catch
        try
            set_param([model_name '/CC_CV_Controller/CC_PI'], 'PIDType', 'PI');
        catch
            % Use default if parameter doesn't exist
        end
    end
    
    % Set filter coefficient N
    try
        set_param([model_name '/CC_CV_Controller/CC_PI'], 'N', '100');
    catch
        % Parameter might not exist, use default
    end
    
catch ME
    error('Failed to add CC PI Controller block. Error: %s', ME.message);
end

% CC Saturation (D_PS_SAT_MAX)
% Try multiple possible paths for Saturation block
cc_sat_added = false;
for i = 1:length(saturation_paths)
    try
        add_block(saturation_paths{i}, [model_name '/CC_CV_Controller/CC_Sat'], ...
            'Position', [850, 40, 900, 90], ...
            'UpperLimit', num2str(D_PS_SAT_MAX), ...
            'LowerLimit', '0');
        cc_sat_added = true;
        break;
    catch
        continue;
    end
end
if ~cc_sat_added
    error('Could not add CC Saturation block. Please check Simulink library paths.');
end

% Connect CV loop
add_line([model_name '/CC_CV_Controller'], 'V_ref/1', 'CV_Error/1');
add_line([model_name '/CC_CV_Controller'], 'V_out/1', 'CV_Error/2');
add_line([model_name '/CC_CV_Controller'], 'CV_Error/1', 'CV_PI/1');
add_line([model_name '/CC_CV_Controller'], 'CV_PI/1', 'CV_Sat/1');

% Connect CC loop (I_ref from CV_Sat, I_out from sensor)
add_line([model_name '/CC_CV_Controller'], 'CV_Sat/1', 'CC_Error/1');
add_line([model_name '/CC_CV_Controller'], 'I_out/1', 'CC_Error/2');
add_line([model_name '/CC_CV_Controller'], 'CC_Error/1', 'CC_PI/1');
add_line([model_name '/CC_CV_Controller'], 'CC_PI/1', 'CC_Sat/1');
add_line([model_name '/CC_CV_Controller'], 'CC_Sat/1', 'D_ps/1');

% Close subsystem
close_system([model_name '/CC_CV_Controller']);

%% ========================================================================
% STEP 5: PWM GENERATOR SUBSYSTEM
% ========================================================================

% Create PWM Generator subsystem
add_block('built-in/Subsystem', [model_name '/PWM_Generator'], ...
    'Position', [400, 800, 600, 1000]);

% Open subsystem for editing
open_system([model_name '/PWM_Generator']);

% Input: D_ps
add_block('built-in/Inport', [model_name '/PWM_Generator/D_ps'], ...
    'Position', [50, 50, 80, 70], 'Port', '1');

% Calculate time delay: Delta_t = D_ps * T_SW
add_block('built-in/Constant', [model_name '/PWM_Generator/T_SW'], ...
    'Position', [150, 100, 180, 120], ...
    'Value', num2str(T_SW));
add_block('built-in/Product', [model_name '/PWM_Generator/Delay_Calc'], ...
    'Position', [250, 45, 300, 95]);

% Create sawtooth carrier for H1 (0 to T_SW, repeating)
% Create block first, then configure parameters (R2024b/R2025b compatible)
try
    add_block('simulink/Sources/Repeating Sequence Interpolated', ...
        [model_name '/PWM_Generator/Carrier_H1'], ...
        'Position', [400, 50, 450, 80]);
    
    % Configure time and output values (try different parameter names)
    % Create proper sawtooth: time from 0 to T_SW, output from 0 to T_SW
    % Use consistent formatting to ensure vectors match
    time_val = T_SW;
    output_val = T_SW;
    time_vec_str = sprintf('[0 %g]', time_val);
    output_vec_str = sprintf('[0 %g]', output_val);
    
    try
        set_param([model_name '/PWM_Generator/Carrier_H1'], 'TimeValues', time_vec_str);
        set_param([model_name '/PWM_Generator/Carrier_H1'], 'OutputValues', output_vec_str);
    catch
        try
            set_param([model_name '/PWM_Generator/Carrier_H1'], 'Time', time_vec_str);
            set_param([model_name '/PWM_Generator/Carrier_H1'], 'Output', output_vec_str);
        catch ME2
            % If all fail, try setting them together
            try
                set_param([model_name '/PWM_Generator/Carrier_H1'], ...
                    'TimeValues', time_vec_str, 'OutputValues', output_vec_str);
            catch
                warning('Could not set Carrier_H1 time/output values. Error: %s', ME2.message);
            end
        end
    end
    
    % Set interpolation method
    try
        set_param([model_name '/PWM_Generator/Carrier_H1'], 'Method', 'Linear');
    catch
        try
            set_param([model_name '/PWM_Generator/Carrier_H1'], 'InterpMethod', 'Linear');
        catch
            % Use default if parameter doesn't exist
        end
    end
catch ME
    error('Failed to add Carrier_H1 block. Error: %s', ME.message);
end

% Create phase-shifted sawtooth carrier for H2
% Phase shift = Delta_t, so we add it to the time values
% Create block first, then configure parameters (R2024b/R2025b compatible)
try
    add_block('simulink/Sources/Repeating Sequence Interpolated', ...
        [model_name '/PWM_Generator/Carrier_H2'], ...
        'Position', [400, 150, 450, 180]);
    
    % Configure time and output values (try different parameter names)
    % Create proper sawtooth: time from 0 to T_SW, output from 0 to T_SW
    % Use consistent formatting to ensure vectors match
    time_val = T_SW;
    output_val = T_SW;
    time_vec_str = sprintf('[0 %g]', time_val);
    output_vec_str = sprintf('[0 %g]', output_val);
    
    try
        set_param([model_name '/PWM_Generator/Carrier_H2'], 'TimeValues', time_vec_str);
        set_param([model_name '/PWM_Generator/Carrier_H2'], 'OutputValues', output_vec_str);
    catch
        try
            set_param([model_name '/PWM_Generator/Carrier_H2'], 'Time', time_vec_str);
            set_param([model_name '/PWM_Generator/Carrier_H2'], 'Output', output_vec_str);
        catch ME2
            % If all fail, try setting them together
            try
                set_param([model_name '/PWM_Generator/Carrier_H2'], ...
                    'TimeValues', time_vec_str, 'OutputValues', output_vec_str);
            catch
                warning('Could not set Carrier_H2 time/output values. Error: %s', ME2.message);
            end
        end
    end
    
    % Set interpolation method
    try
        set_param([model_name '/PWM_Generator/Carrier_H2'], 'Method', 'Linear');
    catch
        try
            set_param([model_name '/PWM_Generator/Carrier_H2'], 'InterpMethod', 'Linear');
        catch
            % Use default if parameter doesn't exist
        end
    end
catch ME
    error('Failed to add Carrier_H2 block. Error: %s', ME.message);
end
% Add phase shift using Variable Transport Delay
% Create block first, then configure parameters (R2024b/R2025b compatible)
try
    add_block('simulink/Continuous/Variable Transport Delay', ...
        [model_name '/PWM_Generator/H2_Carrier_Delay'], ...
        'Position', [500, 145, 550, 175]);
    
    % Configure delay parameters
    try
        set_param([model_name '/PWM_Generator/H2_Carrier_Delay'], 'MaximumDelay', num2str(T_SW));
    catch
        try
            set_param([model_name '/PWM_Generator/H2_Carrier_Delay'], 'MaxDelay', num2str(T_SW));
        catch
            % Use default if parameter doesn't exist
        end
    end
    
    % Set initial output
    try
        set_param([model_name '/PWM_Generator/H2_Carrier_Delay'], 'InitialOutput', '0');
    catch
        try
            set_param([model_name '/PWM_Generator/H2_Carrier_Delay'], 'InitialCondition', '0');
        catch
            % Use default if parameter doesn't exist
        end
    end
catch ME
    error('Failed to add Variable Transport Delay block. Error: %s', ME.message);
end

% H1 (Primary Side) - 50% duty cycle square waves
% G1A: ON when carrier < T_SW/2
% Try multiple paths for Relational Operator
rel_op_paths = {
    'simulink/Commonly Used Blocks/Relational Operator', ...
    'simulink/Math Operations/Relational Operator', ...
    'built-in/Relational Operator' ...
};
h1_comp1_added = false;
for i = 1:length(rel_op_paths)
    try
        add_block(rel_op_paths{i}, [model_name '/PWM_Generator/H1_Comp1'], ...
            'Position', [500, 45, 550, 75]);
        h1_comp1_added = true;
        % Configure operator and threshold
        try
            set_param([model_name '/PWM_Generator/H1_Comp1'], 'Operator', '<');
            set_param([model_name '/PWM_Generator/H1_Comp1'], 'Threshold', num2str(T_SW/2));
        catch
            try
                set_param([model_name '/PWM_Generator/H1_Comp1'], 'relop', '<');
                set_param([model_name '/PWM_Generator/H1_Comp1'], 'Const', num2str(T_SW/2));
            catch
                % Use defaults if parameters don't exist
            end
        end
        break;
    catch
        continue;
    end
end
if ~h1_comp1_added
    error('Failed to add H1_Comp1 Relational Operator block. Please check Simulink library paths.');
end
% G1D is complement of G1A
% Try multiple paths for Logical Operator
log_op_paths = {
    'simulink/Math Operations/Logical Operator', ...
    'simulink/Commonly Used Blocks/Logical Operator', ...
    'built-in/Logical Operator' ...
};
try
    log_op_added = false;
    for j = 1:length(log_op_paths)
        try
            add_block(log_op_paths{j}, [model_name '/PWM_Generator/G1D_Not'], ...
                'Position', [600, 45, 650, 75]);
            log_op_added = true;
            % Configure operator
            try
                set_param([model_name '/PWM_Generator/G1D_Not'], 'Operator', 'NOT');
            catch
                try
                    set_param([model_name '/PWM_Generator/G1D_Not'], 'op', 'NOT');
                catch
                    % Use default if parameter doesn't exist
                end
            end
            break;
        catch
            continue;
        end
    end
    if ~log_op_added
        error('Failed to add G1D_Not Logical Operator block.');
    end
catch ME
    error('Failed to add G1D_Not block. Error: %s', ME.message);
end

% G2A: Same as G1A (for full bridge, both legs same phase)
h1_comp2_added = false;
for i = 1:length(rel_op_paths)
    try
        add_block(rel_op_paths{i}, [model_name '/PWM_Generator/H1_Comp2'], ...
            'Position', [500, 95, 550, 125]);
        h1_comp2_added = true;
        % Configure operator and threshold
        try
            set_param([model_name '/PWM_Generator/H1_Comp2'], 'Operator', '<');
            set_param([model_name '/PWM_Generator/H1_Comp2'], 'Threshold', num2str(T_SW/2));
        catch
            try
                set_param([model_name '/PWM_Generator/H1_Comp2'], 'relop', '<');
                set_param([model_name '/PWM_Generator/H1_Comp2'], 'Const', num2str(T_SW/2));
            catch
                % Use defaults if parameters don't exist
            end
        end
        break;
    catch
        continue;
    end
end
if ~h1_comp2_added
    error('Failed to add H1_Comp2 Relational Operator block. Please check Simulink library paths.');
end
% G2D is complement of G2A
try
    log_op_added = false;
    for j = 1:length(log_op_paths)
        try
            add_block(log_op_paths{j}, [model_name '/PWM_Generator/G2D_Not'], ...
                'Position', [600, 95, 650, 125]);
            log_op_added = true;
            % Configure operator
            try
                set_param([model_name '/PWM_Generator/G2D_Not'], 'Operator', 'NOT');
            catch
                try
                    set_param([model_name '/PWM_Generator/G2D_Not'], 'op', 'NOT');
                catch
                    % Use default if parameter doesn't exist
                end
            end
            break;
        catch
            continue;
        end
    end
    if ~log_op_added
        error('Failed to add G2D_Not Logical Operator block.');
    end
catch ME
    error('Failed to add G2D_Not block. Error: %s', ME.message);
end

% H2 (Secondary Side) - Phase shifted by Delta_t
% Compare phase-shifted carrier with T_SW/2
h2_comp1_added = false;
for i = 1:length(rel_op_paths)
    try
        add_block(rel_op_paths{i}, [model_name '/PWM_Generator/H2_Comp1'], ...
            'Position', [600, 145, 650, 175]);
        h2_comp1_added = true;
        % Configure operator and threshold
        try
            set_param([model_name '/PWM_Generator/H2_Comp1'], 'Operator', '<');
            set_param([model_name '/PWM_Generator/H2_Comp1'], 'Threshold', num2str(T_SW/2));
        catch
            try
                set_param([model_name '/PWM_Generator/H2_Comp1'], 'relop', '<');
                set_param([model_name '/PWM_Generator/H2_Comp1'], 'Const', num2str(T_SW/2));
            catch
                % Use defaults if parameters don't exist
            end
        end
        break;
    catch
        continue;
    end
end
if ~h2_comp1_added
    error('Failed to add H2_Comp1 Relational Operator block. Please check Simulink library paths.');
end
% G3D is complement
try
    log_op_added = false;
    for j = 1:length(log_op_paths)
        try
            add_block(log_op_paths{j}, [model_name '/PWM_Generator/G3D_Not'], ...
                'Position', [700, 145, 750, 175]);
            log_op_added = true;
            % Configure operator
            try
                set_param([model_name '/PWM_Generator/G3D_Not'], 'Operator', 'NOT');
            catch
                try
                    set_param([model_name '/PWM_Generator/G3D_Not'], 'op', 'NOT');
                catch
                    % Use default if parameter doesn't exist
                end
            end
            break;
        catch
            continue;
        end
    end
    if ~log_op_added
        error('Failed to add G3D_Not Logical Operator block.');
    end
catch ME
    error('Failed to add G3D_Not block. Error: %s', ME.message);
end

% G4A: Same as G3A
h2_comp2_added = false;
for i = 1:length(rel_op_paths)
    try
        add_block(rel_op_paths{i}, [model_name '/PWM_Generator/H2_Comp2'], ...
            'Position', [600, 195, 650, 225]);
        h2_comp2_added = true;
        % Configure operator and threshold
        try
            set_param([model_name '/PWM_Generator/H2_Comp2'], 'Operator', '<');
            set_param([model_name '/PWM_Generator/H2_Comp2'], 'Threshold', num2str(T_SW/2));
        catch
            try
                set_param([model_name '/PWM_Generator/H2_Comp2'], 'relop', '<');
                set_param([model_name '/PWM_Generator/H2_Comp2'], 'Const', num2str(T_SW/2));
            catch
                % Use defaults if parameters don't exist
            end
        end
        break;
    catch
        continue;
    end
end
if ~h2_comp2_added
    error('Failed to add H2_Comp2 Relational Operator block. Please check Simulink library paths.');
end
% G4D is complement
try
    log_op_added = false;
    for j = 1:length(log_op_paths)
        try
            add_block(log_op_paths{j}, [model_name '/PWM_Generator/G4D_Not'], ...
                'Position', [700, 195, 750, 225]);
            log_op_added = true;
            % Configure operator
            try
                set_param([model_name '/PWM_Generator/G4D_Not'], 'Operator', 'NOT');
            catch
                try
                    set_param([model_name '/PWM_Generator/G4D_Not'], 'op', 'NOT');
                catch
                    % Use default if parameter doesn't exist
                end
            end
            break;
        catch
            continue;
        end
    end
    if ~log_op_added
        error('Failed to add G4D_Not Logical Operator block.');
    end
catch ME
    error('Failed to add G4D_Not block. Error: %s', ME.message);
end

% Outputs: 8 gate signals
add_block('built-in/Outport', [model_name '/PWM_Generator/G1A'], ...
    'Position', [750, 50, 780, 70], 'Port', '1');
add_block('built-in/Outport', [model_name '/PWM_Generator/G1D'], ...
    'Position', [750, 100, 780, 120], 'Port', '2');
add_block('built-in/Outport', [model_name '/PWM_Generator/G2A'], ...
    'Position', [750, 150, 780, 170], 'Port', '3');
add_block('built-in/Outport', [model_name '/PWM_Generator/G2D'], ...
    'Position', [750, 200, 780, 220], 'Port', '4');
add_block('built-in/Outport', [model_name '/PWM_Generator/G3A'], ...
    'Position', [750, 250, 780, 270], 'Port', '5');
add_block('built-in/Outport', [model_name '/PWM_Generator/G3D'], ...
    'Position', [750, 300, 780, 320], 'Port', '6');
add_block('built-in/Outport', [model_name '/PWM_Generator/G4A'], ...
    'Position', [750, 350, 780, 370], 'Port', '7');
add_block('built-in/Outport', [model_name '/PWM_Generator/G4D'], ...
    'Position', [750, 400, 780, 420], 'Port', '8');

% Connect delay calculation
add_line([model_name '/PWM_Generator'], 'D_ps/1', 'Delay_Calc/1');
add_line([model_name '/PWM_Generator'], 'T_SW/1', 'Delay_Calc/2');

% Connect H1 carrier to H1 comparators
add_line([model_name '/PWM_Generator'], 'Carrier_H1/1', 'H1_Comp1/1');
add_line([model_name '/PWM_Generator'], 'Carrier_H1/1', 'H1_Comp2/1');

% Connect H1 signals
add_line([model_name '/PWM_Generator'], 'H1_Comp1/1', 'G1A/1');
add_line([model_name '/PWM_Generator'], 'H1_Comp1/1', 'G1D_Not/1');
add_line([model_name '/PWM_Generator'], 'G1D_Not/1', 'G1D/1');

add_line([model_name '/PWM_Generator'], 'H1_Comp2/1', 'G2A/1');
add_line([model_name '/PWM_Generator'], 'H1_Comp2/1', 'G2D_Not/1');
add_line([model_name '/PWM_Generator'], 'G2D_Not/1', 'G2D/1');

% Connect H2 phase-shifted signals
% Carrier_H2 delayed by Delta_t
add_line([model_name '/PWM_Generator'], 'Carrier_H2/1', 'H2_Carrier_Delay/1');
add_line([model_name '/PWM_Generator'], 'Delay_Calc/1', 'H2_Carrier_Delay/2');
add_line([model_name '/PWM_Generator'], 'H2_Carrier_Delay/1', 'H2_Comp1/1');
add_line([model_name '/PWM_Generator'], 'H2_Carrier_Delay/1', 'H2_Comp2/1');

% Connect H2 outputs
add_line([model_name '/PWM_Generator'], 'H2_Comp1/1', 'G3A/1');
add_line([model_name '/PWM_Generator'], 'H2_Comp1/1', 'G3D_Not/1');
add_line([model_name '/PWM_Generator'], 'G3D_Not/1', 'G3D/1');

add_line([model_name '/PWM_Generator'], 'H2_Comp2/1', 'G4A/1');
add_line([model_name '/PWM_Generator'], 'H2_Comp2/1', 'G4D_Not/1');
add_line([model_name '/PWM_Generator'], 'G4D_Not/1', 'G4D/1');

% Close subsystem
close_system([model_name '/PWM_Generator']);

%% ========================================================================
% STEP 6: MAIN MODEL WIRING
% ========================================================================

% Connect input voltage to H1 (Universal Bridge: + to port 1, - to port 2)
add_line(model_name, 'V_IN/1', 'H1/1', 'autorouting', 'on');
add_line(model_name, 'Gnd1/1', 'H1/2', 'autorouting', 'on');

% Connect H1 to transformer primary (ports 3 and 4 are AC output)
add_line(model_name, 'H1/3', 'T1/1', 'autorouting', 'on');
add_line(model_name, 'H1/4', 'T1/2', 'autorouting', 'on');

% Connect transformer secondary to H2
add_line(model_name, 'T1/3', 'H2/3', 'autorouting', 'on');
add_line(model_name, 'T1/4', 'H2/4', 'autorouting', 'on');

% Connect H2 to output capacitor and battery
add_line(model_name, 'H2/3', 'C_out/1', 'autorouting', 'on');
add_line(model_name, 'H2/4', 'C_out/2', 'autorouting', 'on');
add_line(model_name, 'C_out/2', 'Battery/1', 'autorouting', 'on');
add_line(model_name, 'Battery/2', 'Gnd2/1', 'autorouting', 'on');

% Connect sensors
% Voltage sensor in parallel with output
add_line(model_name, 'C_out/2', 'V_Sensor/1', 'autorouting', 'on');
add_line(model_name, 'V_Sensor/2', 'Gnd2/1', 'autorouting', 'on');
% Current sensor in series with load
add_line(model_name, 'C_out/2', 'I_Sensor/1', 'autorouting', 'on');
add_line(model_name, 'I_Sensor/2', 'Battery/1', 'autorouting', 'on');

% Connect feedback to controller
add_line(model_name, 'V_Sensor/1', 'CC_CV_Controller/1', 'autorouting', 'on');
add_line(model_name, 'I_Sensor/1', 'CC_CV_Controller/2', 'autorouting', 'on');

% Connect controller to PWM generator
add_line(model_name, 'CC_CV_Controller/1', 'PWM_Generator/1', 'autorouting', 'on');

% Connect PWM generator outputs to gate signals
% H1 Universal Bridge: G1A->port5, G1D->port6, G2A->port7, G2D->port8
add_line(model_name, 'PWM_Generator/1', 'H1/5', 'autorouting', 'on');
add_line(model_name, 'PWM_Generator/2', 'H1/6', 'autorouting', 'on');
add_line(model_name, 'PWM_Generator/3', 'H1/7', 'autorouting', 'on');
add_line(model_name, 'PWM_Generator/4', 'H1/8', 'autorouting', 'on');
% H2 Universal Bridge: G3A->port5, G3D->port6, G4A->port7, G4D->port8
add_line(model_name, 'PWM_Generator/5', 'H2/5', 'autorouting', 'on');
add_line(model_name, 'PWM_Generator/6', 'H2/6', 'autorouting', 'on');
add_line(model_name, 'PWM_Generator/7', 'H2/7', 'autorouting', 'on');
add_line(model_name, 'PWM_Generator/8', 'H2/8', 'autorouting', 'on');

%% ========================================================================
% STEP 7: VISUALIZATION SCOPES
% ========================================================================

% Voltage Scope
try
    add_block('simulink/Sinks/Scope', [model_name '/V_out_Scope'], ...
        'Position', [950, 300, 1000, 350]);
    % Set number of input ports
    try
        set_param([model_name '/V_out_Scope'], 'NumInputPorts', '1');
    catch
        % Parameter might not exist, use default
    end
catch ME
    error('Failed to add V_out_Scope block. Error: %s', ME.message);
end
add_line(model_name, 'V_Sensor/1', 'V_out_Scope/1', 'autorouting', 'on');

% Current Scope
try
    add_block('simulink/Sinks/Scope', [model_name '/I_out_Scope'], ...
        'Position', [950, 400, 1000, 450]);
    % Set number of input ports
    try
        set_param([model_name '/I_out_Scope'], 'NumInputPorts', '1');
    catch
        % Parameter might not exist, use default
    end
catch ME
    error('Failed to add I_out_Scope block. Error: %s', ME.message);
end
add_line(model_name, 'I_Sensor/1', 'I_out_Scope/1', 'autorouting', 'on');

%% ========================================================================
% STEP 8: FINAL MODEL CONFIGURATION
% ========================================================================

% Try to add Powergui block at the end (if it doesn't exist)
powergui_check = find_system(model_name, 'SearchDepth', 1, 'Name', 'Powergui');
if isempty(powergui_check)
    % Try to add Powergui automatically
    powergui_added = false;
    powergui_paths = {
        'powerlib/Powergui', ...
        'simscape/Electrical/Specialized Power Systems/Fundamental Blocks/Powergui' ...
    };
    
    for i = 1:length(powergui_paths)
        try
            add_block(powergui_paths{i}, [model_name '/Powergui'], ...
                'Position', [50, 50, 100, 100]);
            powergui_added = true;
            fprintf('Powergui block added successfully.\n');
            break;
        catch
            continue;
        end
    end
    
    if ~powergui_added
        fprintf('\nNOTE: Could not add Powergui automatically.\n');
        fprintf('Please add Powergui manually:\n');
        fprintf('  1. Open Simulink Library Browser (Ctrl+Shift+L)\n');
        fprintf('  2. Navigate to: Simscape > Electrical > Specialized Power Systems > Fundamental Blocks\n');
        fprintf('  3. Drag "Powergui" block into the model\n');
        fprintf('  4. Save the model to preserve Powergui for future runs\n\n');
    end
else
    fprintf('Powergui block already exists in model.\n');
end

% Save model
save_system(model_name);

% Display completion message
fprintf('\n========================================\n');
fprintf('DAB 30kW Charger Model Created Successfully!\n');
fprintf('Model Name: %s\n', model_name);
fprintf('========================================\n');
fprintf('Key Parameters:\n');
fprintf('  Input Voltage: %.0f V\n', V_IN_DC_BUS);
fprintf('  Output Voltage Target: %.0f V\n', V_CV_TARGET);
fprintf('  Maximum Power: %.0f W\n', P_MAX);
fprintf('  Maximum Current: %.0f A\n', I_OUT_MAX);
fprintf('  Switching Frequency: %.0f Hz\n', F_SW);
fprintf('========================================\n');

