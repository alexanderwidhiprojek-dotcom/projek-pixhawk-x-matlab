function build_starter_simulink_model(model_name)
% BUILD_STARTER_SIMULINK_MODEL  Membangkitkan model Simulink (.slx) secara otomatis.
%   Kompatibel lintas versi: jalankan skrip .m ini di MATLAB R2025b, R2026a, atau R2026b
%   untuk menghasilkan file .slx bersih sesuai versi lokal tanpa konflik versi.
%
%   Arsitektur blok yang dibangun:
%     [Reference Waypoint / Mission] -> [AREA PESERTA: Student_Controller (Hijau)]
%     -> [AREA TERKUNCI: LOCKED_Safety_Envelope (Merah)]
%     -> [Plant_InnerLoop_or_MAVLink (Biru)] -> [Scope & ToWorkspace Log]

    if nargin < 1 || isempty(model_name)
        model_name = 'vtol_competition_starter';
    end

    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end
    if exist([model_name '.slx'], 'file')
        delete([model_name '.slx']);
    end

    new_system(model_name);
    open_system(model_name);

    % Konfigurasi solver fixed-step 20 Hz (identik dengan run_competition_flight.m)
    set_param(model_name, ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'ode4', ...
        'FixedStep', '0.05', ...
        'StopTime', '45');

    %% 1. Blok Referensi Waypoint (Step Input contoh 3-Axis NED)
    add_block('simulink/Sources/Constant', [model_name '/Mission_Target_NED'], ...
        'Position', [40 120 110 150], ...
        'Value', '[8; 8; -2.5]');

    %% 2. Blok Error Sum
    add_block('simulink/Math Operations/Sum', [model_name '/Pos_Error'], ...
        'Position', [170 125 190 145], ...
        'Inputs', '|+-');

    %% 3. AREA PESERTA ("KOTAK KOSONG") — Berwarna Hijau
    stu_sub = [model_name '/AREA_PESERTA_Controller'];
    add_block('simulink/Ports & Subsystems/Subsystem', stu_sub, ...
        'Position', [240 100 390 170], ...
        'BackgroundColor', 'green');
    delete_line(stu_sub, 'In1/1', 'Out1/1');
    set_param([stu_sub '/In1'],  'Position', [30 83 60 97]);
    set_param([stu_sub '/Out1'], 'Position', [340 83 370 97]);

    add_block('simulink/Continuous/PID Controller', [stu_sub '/OuterLoop_PID'], ...
        'Position', [150 70 230 110], ...
        'TimeDomain', 'Discrete-time', ...
        'SampleTime', '0.05', ...
        'P', '0.75', 'I', '0.08', 'D', '0.18', ...
        'LimitOutput', 'on', 'UpperSaturationLimit', '2.5', 'LowerSaturationLimit', '-2.5', ...
        'AntiWindupMode', 'clamping');
    add_line(stu_sub, 'In1/1', 'OuterLoop_PID/1');
    add_line(stu_sub, 'OuterLoop_PID/1', 'Out1/1');

    %% 4. AREA TERKUNCI PANITIA (SAFETY ENVELOPE) — Berwarna Merah Muda
    safe_sub = [model_name '/LOCKED_Safety_Envelope'];
    add_block('simulink/Ports & Subsystems/Subsystem', safe_sub, ...
        'Position', [450 100 610 170], ...
        'BackgroundColor', 'red');
    delete_line(safe_sub, 'In1/1', 'Out1/1');
    set_param([safe_sub '/In1'],  'Position', [30 83 60 97]);
    set_param([safe_sub '/Out1'], 'Position', [360 83 390 97]);

    add_block('simulink/Discontinuities/Saturation', [safe_sub '/Vel_Limiter_2mps'], ...
        'Position', [120 75 160 105], ...
        'UpperLimit', '[2.0; 2.0; 1.0]', ...
        'LowerLimit', '[-2.0; -2.0; -1.0]');
    add_block('simulink/Discontinuities/Rate Limiter', [safe_sub '/Accel_Limiter'], ...
        'Position', [220 75 260 105], ...
        'RisingSlewLimit', '3.0', ...
        'FallingSlewLimit', '-3.0');
    add_line(safe_sub, 'In1/1', 'Vel_Limiter_2mps/1');
    add_line(safe_sub, 'Vel_Limiter_2mps/1', 'Accel_Limiter/1');
    add_line(safe_sub, 'Accel_Limiter/1', 'Out1/1');

    %% 5. PLANT INNER-LOOP ARDUCOPTER / MAVLINK BRIDGE — Berwarna Biru Muda
    plant_sub = [model_name '/LOCKED_ArduCopter_Plant'];
    add_block('simulink/Ports & Subsystems/Subsystem', plant_sub, ...
        'Position', [670 100 830 170], ...
        'BackgroundColor', 'cyan');
    delete_line(plant_sub, 'In1/1', 'Out1/1');
    set_param([plant_sub '/In1'],  'Position', [30 83 60 97]);
    set_param([plant_sub '/Out1'], 'Position', [420 83 450 97]);

    add_block('simulink/Continuous/Transfer Fcn', [plant_sub '/InnerLoop_Vel_Lag'], ...
        'Position', [120 72 200 108], ...
        'Numerator', '[1]', ...
        'Denominator', '[0.35 1]');
    add_block('simulink/Continuous/Integrator', [plant_sub '/Kinematics_Pos'], ...
        'Position', [280 75 320 105], ...
        'InitialCondition', '[0; 0; 0]');
    add_line(plant_sub, 'In1/1', 'InnerLoop_Vel_Lag/1');
    add_line(plant_sub, 'InnerLoop_Vel_Lag/1', 'Kinematics_Pos/1');
    add_line(plant_sub, 'Kinematics_Pos/1', 'Out1/1');

    %% 6. Output Scope & Logger
    add_block('simulink/Sinks/Scope', [model_name '/Scope_Pos_NED'], ...
        'Position', [900 115 940 155]);
    add_block('simulink/Sinks/To Workspace', [model_name '/Log_Pos_NED'], ...
        'Position', [895 195 965 225], ...
        'VariableName', 'sim_pos_ned_out', ...
        'SaveFormat', 'Timeseries');

    %% 7. Pengkabelan Loop Tertutup
    add_line(model_name, 'Mission_Target_NED/1',       'Pos_Error/1', 'autorouting', 'on');
    add_line(model_name, 'Pos_Error/1',                'AREA_PESERTA_Controller/1', 'autorouting', 'on');
    add_line(model_name, 'AREA_PESERTA_Controller/1',  'LOCKED_Safety_Envelope/1', 'autorouting', 'on');
    add_line(model_name, 'LOCKED_Safety_Envelope/1',   'LOCKED_ArduCopter_Plant/1', 'autorouting', 'on');
    add_line(model_name, 'LOCKED_ArduCopter_Plant/1',  'Scope_Pos_NED/1', 'autorouting', 'on');
    add_line(model_name, 'LOCKED_ArduCopter_Plant/1',  'Log_Pos_NED/1', 'autorouting', 'on');
    add_line(model_name, 'LOCKED_ArduCopter_Plant/1',  'Pos_Error/2', 'autorouting', 'on');

    save_system(model_name);
    fprintf('[BUILDER] Model Simulink berhasil dibuat: %s.slx (MATLAB %s)\n', model_name, version('-release'));
end
