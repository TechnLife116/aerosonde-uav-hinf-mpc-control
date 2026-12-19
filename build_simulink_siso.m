clearvars; clc;

workspace_dir = fileparts(fileparts(mfilename('fullpath')));
models_dir = fullfile(workspace_dir,'models');
results_dir = fullfile(workspace_dir,'results');
controllers_dir = fullfile(workspace_dir,'controllers');
addpath(models_dir,controllers_dir,fullfile(workspace_dir,'params'));
load(fullfile(results_dir,'aerosonde_lon_siso.mat'), ...
    'P','x0','u0','delta_t0');
load(fullfile(controllers_dir,'hinf_siso.mat'),'K_hinf');
load(fullfile(controllers_dir,'mpc_siso.mat'),'mpc_siso','Ts');
theta0 = x0(4);
delta_e0 = u0;
P_sim = P;
K_hinf_d = c2d(K_hinf,Ts,'tustin');

model_names = {'aerosonde_siso_hinf','aerosonde_siso_mpc'};
for k = 1:numel(model_names)
    model_name = model_names{k};
    model_file = fullfile(models_dir,[model_name '.slx']);
    if bdIsLoaded(model_name)
        close_system(model_name,0);
    end
    if exist(model_file,'file')
        delete(model_file);
    end
    new_system(model_name);
    open_system(model_name);
    build_model(model_name,k==1);
    configure_model(model_name);
    Simulink.BlockDiagram.arrangeSystem(model_name);
    Simulink.BlockDiagram.arrangeSystem([model_name '/Plant']);
    save_system(model_name,model_file);
    print(['-s' model_name],'-dpng','-r300', ...
        fullfile(results_dir,['simulink_siso_' model_suffix(k) '.png']));
end
fprintf('Built and saved both synchronized SISO Simulink models.\n');

function build_model(model_name,use_hinf)
add_block('simulink/Sources/From Workspace',[model_name '/Reference'], ...
    'VariableName','ref_theta_ts','Interpolate','off', ...
    'OutputAfterFinalValue','Holding final value', ...
    'Position',[35,65,150,95]);
add_block('simulink/Sources/From Workspace',[model_name '/MeasurementNoise'], ...
    'VariableName','v_noise_ts','Interpolate','off', ...
    'OutputAfterFinalValue','Holding final value', ...
    'Position',[35,150,150,180]);
add_block('simulink/Sources/From Workspace',[model_name '/VerticalGust'], ...
    'VariableName','gust_ts','Interpolate','off', ...
    'OutputAfterFinalValue','Holding final value', ...
    'Position',[35,235,150,265]);

add_block('simulink/Ports & Subsystems/Subsystem',[model_name '/Plant'], ...
    'Position',[1130,115,1285,245]);
build_plant([model_name '/Plant']);
add_block('simulink/Signal Routing/Demux',[model_name '/StateDemux'], ...
    'Outputs','4','Position',[1315,115,1320,245]);
add_block('simulink/Sources/Constant',[model_name '/ThetaTrim'], ...
    'Value','theta0','Position',[205,90,300,120]);
add_block('simulink/Sources/Constant',[model_name '/ElevatorTrim'], ...
    'Value','delta_e0','Position',[890,260,985,290]);

add_block('simulink/Math Operations/Sum',[model_name '/ReferenceDeviation'], ...
    'Inputs','+-','Position',[350,65,380,105]);
add_block('simulink/Math Operations/Sum',[model_name '/AddNoise'], ...
    'Inputs','++','Position',[1380,145,1410,185]);
add_block('simulink/Math Operations/Sum',[model_name '/MeasurementDeviation'], ...
    'Inputs','+-','Position',[1450,145,1480,185]);
add_block('simulink/Math Operations/Sum',[model_name '/AddElevatorTrim'], ...
    'Inputs','++','Position',[860,105,890,145]);

if use_hinf
    add_block('simulink/Math Operations/Sum',[model_name '/TrackingError'], ...
        'Inputs','+-','Position',[470,105,500,145]);
    add_block('simulink/Discrete/Discrete State-Space', ...
        [model_name '/HinfController'], ...
        'A','K_hinf_d.A','B','K_hinf_d.B','C','K_hinf_d.C','D','K_hinf_d.D', ...
        'InitialCondition','zeros(size(K_hinf_d.A,1),1)', ...
        'SampleTime','Ts','Position',[550,95,680,155]);
else
    add_block('mpclib/MPC Controller',[model_name '/MpcController'], ...
        'mpcobj','mpc_siso','md_inport','off','return_qpstatus','on', ...
        'Position',[550,95,680,155]);
    add_block('simulink/Sinks/To Workspace',[model_name '/LogQpStatus'], ...
        'VariableName','sim_qp_status','SaveFormat','Timeseries', ...
        'Position',[750,185,875,215]);
end

add_block('simulink/Discontinuities/Rate Limiter', ...
    [model_name '/ElevatorRateLimit'], ...
    'RisingSlewLimit','deg2rad(60)', ...
    'FallingSlewLimit','-deg2rad(60)', ...
    'InitialCondition','delta_e0', ...
    'Position',[930,95,1010,145]);
add_block('simulink/Discontinuities/Saturation', ...
    [model_name '/ElevatorPositionLimit'], ...
    'LowerLimit','-deg2rad(25)','UpperLimit','deg2rad(25)', ...
    'Position',[1045,95,1110,145]);

add_block('simulink/Sinks/To Workspace',[model_name '/LogState'], ...
    'VariableName','sim_x','SaveFormat','Timeseries', ...
    'Position',[1370,265,1490,295]);
add_block('simulink/Sinks/To Workspace',[model_name '/LogCommand'], ...
    'VariableName','sim_u_cmd','SaveFormat','Timeseries', ...
    'Position',[1040,185,1160,215]);
add_block('simulink/Sinks/To Workspace',[model_name '/LogActuator'], ...
    'VariableName','sim_u_act','SaveFormat','Timeseries', ...
    'Position',[1145,65,1265,95]);
add_block('simulink/Sinks/To Workspace',[model_name '/LogMeasurement'], ...
    'VariableName','sim_y_meas','SaveFormat','Timeseries', ...
    'Position',[1510,145,1630,175]);
for k = 1:3
    add_block('simulink/Sinks/Terminator', ...
        [model_name '/UnusedState' num2str(k)], ...
        'Position',[1350,120+35*k,1370,140+35*k]);
    add_line(model_name,['StateDemux/' num2str(k)], ...
        ['UnusedState' num2str(k) '/1'],'autorouting','on');
end

add_line(model_name,'Reference/1','ReferenceDeviation/1','autorouting','on');
add_line(model_name,'ThetaTrim/1','ReferenceDeviation/2','autorouting','on');
add_line(model_name,'Plant/1','StateDemux/1','autorouting','on');
add_line(model_name,'StateDemux/4','AddNoise/1','autorouting','on');
add_line(model_name,'MeasurementNoise/1','AddNoise/2','autorouting','on');
add_line(model_name,'AddNoise/1','MeasurementDeviation/1','autorouting','on');
add_line(model_name,'ThetaTrim/1','MeasurementDeviation/2','autorouting','on');

if use_hinf
    add_line(model_name,'ReferenceDeviation/1','TrackingError/1','autorouting','on');
    add_line(model_name,'MeasurementDeviation/1','TrackingError/2','autorouting','on');
    add_line(model_name,'TrackingError/1','HinfController/1','autorouting','on');
    add_line(model_name,'HinfController/1','AddElevatorTrim/1','autorouting','on');
else
    add_line(model_name,'MeasurementDeviation/1','MpcController/1','autorouting','on');
    add_line(model_name,'ReferenceDeviation/1','MpcController/2','autorouting','on');
    add_line(model_name,'MpcController/1','AddElevatorTrim/1','autorouting','on');
    add_line(model_name,'MpcController/2','LogQpStatus/1','autorouting','on');
end

add_line(model_name,'ElevatorTrim/1','AddElevatorTrim/2','autorouting','on');
add_line(model_name,'AddElevatorTrim/1','ElevatorRateLimit/1','autorouting','on');
add_line(model_name,'AddElevatorTrim/1','LogCommand/1','autorouting','on');
add_line(model_name,'ElevatorRateLimit/1','ElevatorPositionLimit/1','autorouting','on');
add_line(model_name,'ElevatorPositionLimit/1','Plant/1','autorouting','on');
add_line(model_name,'ElevatorPositionLimit/1','LogActuator/1','autorouting','on');
add_line(model_name,'VerticalGust/1','Plant/2','autorouting','on');
add_line(model_name,'AddNoise/1','LogMeasurement/1','autorouting','on');
add_line(model_name,'Plant/1','LogState/1','autorouting','on');

line_handles = find_system(model_name,'FindAll','on','Type','line');
for k = 1:numel(line_handles)
    source = get_param(line_handles(k),'SrcBlockHandle');
    destination = get_param(line_handles(k),'DstBlockHandle');
    if source == -1 && destination == -1
        delete_line(line_handles(k));
    end
end
end

function build_plant(plant)
delete_block([plant '/In1']);
delete_block([plant '/Out1']);
add_block('simulink/Ports & Subsystems/In1',[plant '/ElevatorInput'], ...
    'Port','1','Position',[25,95,55,115]);
add_block('simulink/Ports & Subsystems/In1',[plant '/GustInput'], ...
    'Port','2','Position',[25,175,55,195]);
add_block('simulink/Continuous/Integrator',[plant '/StateIntegrator'], ...
    'InitialCondition','x0','Position',[430,95,460,125]);
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [plant '/LongitudinalDynamics'],'Position',[230,85,365,135]);
add_block('simulink/Ports & Subsystems/Out1',[plant '/StateOutput'], ...
    'Port','1','Position',[535,105,565,125]);

chart = sfroot().find('-isa','Stateflow.EMChart', ...
    'Path',[plant '/LongitudinalDynamics']);
chart.Script = sprintf([ ...
    'function xdot = fcn(x,u_c,d_gust)\n' ...
    'xdot = aerosonde_lon_nonlinear(x,u_c,d_gust,P_sim,delta_t0);\n' ...
    'end']);
pData = Stateflow.Data(chart);
pData.Name = 'P_sim';
pData.Scope = 'Parameter';
pData.Props.Type.Method = 'Inherited';
tData = Stateflow.Data(chart);
tData.Name = 'delta_t0';
tData.Scope = 'Parameter';
tData.Props.Type.Method = 'Inherited';

add_line(plant,'StateIntegrator/1','LongitudinalDynamics/1','autorouting','on');
add_line(plant,'ElevatorInput/1','LongitudinalDynamics/2','autorouting','on');
add_line(plant,'GustInput/1','LongitudinalDynamics/3','autorouting','on');
add_line(plant,'LongitudinalDynamics/1','StateIntegrator/1','autorouting','on');
add_line(plant,'StateIntegrator/1','StateOutput/1','autorouting','on');
end

function configure_model(model_name)
set_param(model_name, ...
    'SolverType','Fixed-step', ...
    'Solver','ode4', ...
    'FixedStep','0.005', ...
    'StopTime','20', ...
    'ZeroCrossControl','DisableAll');
end

function suffix = model_suffix(index)
if index == 1
    suffix = 'hinf';
else
    suffix = 'mpc';
end
end
