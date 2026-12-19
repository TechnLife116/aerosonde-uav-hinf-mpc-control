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
K_hinf_d = c2d(K_hinf,Ts,'tustin');

model_hinf = 'aerosonde_siso_hinf';
model_mpc = 'aerosonde_siso_mpc';
model_hinf_file = fullfile(models_dir,[model_hinf '.slx']);
model_mpc_file = fullfile(models_dir,[model_mpc '.slx']);
if ~exist(model_hinf_file,'file') || ~exist(model_mpc_file,'file')
    error('Build both SISO Simulink models before running the five cases.');
end

T_end = 20;
case_names = {'Case 1 - Nominal Tracking', ...
    'Case 2 - Disturbance Rejection', ...
    'Case 3 - Model Uncertainty', ...
    'Case 4 - Actuator Constraints', ...
    'Case 5 - Sensor Noise'};
results_hinf = cell(5,1);
results_mpc = cell(5,1);
metric_rows = struct([]);

for case_index = 1:5
    [ref_theta_ts,gust_ts,v_noise_ts] = make_case_signals( ...
        case_index,theta0,Ts,T_end);
    P_sim = P;
    if case_index == 3
        P_sim.C_m_alpha = 0.80*P.C_m_alpha;
        P_sim.C_L_alpha = 0.80*P.C_L_alpha;
        P_sim.Jy = 1.20*P.Jy;
    end

    in = Simulink.SimulationInput(model_hinf);
    in = configure_input(in,T_end,x0,P_sim,delta_t0,theta0, ...
        delta_e0,Ts,K_hinf_d,mpc_siso,ref_theta_ts,gust_ts,v_noise_ts);
    out = sim(in);
    result_hinf = collect_result(out,theta0,delta_e0,gust_ts,false);

    in = Simulink.SimulationInput(model_mpc);
    in = configure_input(in,T_end,x0,P_sim,delta_t0,theta0, ...
        delta_e0,Ts,K_hinf_d,mpc_siso,ref_theta_ts,gust_ts,v_noise_ts);
    out = sim(in);
    result_mpc = collect_result(out,theta0,delta_e0,gust_ts,true);

    results_hinf{case_index} = result_hinf;
    results_mpc{case_index} = result_mpc;
    plot_case(case_index,case_names{case_index}, ...
        result_hinf,result_mpc,ref_theta_ts,gust_ts,results_dir);

    hinf_row = calculate_metrics(case_names{case_index},'H-infinity', ...
        case_index,result_hinf,theta0,delta_e0);
    mpc_row = calculate_metrics(case_names{case_index},'MPC', ...
        case_index,result_mpc,theta0,delta_e0);
    metric_rows = [metric_rows;hinf_row;mpc_row]; %#ok<AGROW>

    fprintf('\n%s\n',case_names{case_index});
    print_safety('H-infinity',result_hinf);
    print_safety('MPC',result_mpc);
    if case_index == 2
        fprintf('Maximum disturbance-induced |pitch error|: H-infinity %.3f deg, MPC %.3f deg\n', ...
            max(abs(rad2deg(ref_theta_ts.Data(1)-result_hinf.theta))), ...
            max(abs(rad2deg(ref_theta_ts.Data(1)-result_mpc.theta))));
    elseif case_index == 4
        fprintf(['H-infinity actuator command/actual peak mismatch: %.3f deg ' ...
            '(no anti-windup; rate/position limiting may contribute).\n'], ...
            rad2deg(max(abs(result_hinf.u_cmd-result_hinf.u_act))));
    end
end

metrics_table = struct2table(metric_rows);
metrics_file = fullfile(results_dir,'summary_metrics.csv');
writetable(metrics_table,metrics_file);
fprintf('\nSummary metrics:\n');
disp(metrics_table);
fprintf('Wrote %s\n',metrics_file);

function in = configure_input(in,T_end,x0,P_sim,delta_t0,theta0, ...
        delta_e0,Ts,K_hinf_d,mpc_siso,ref_theta_ts,gust_ts,v_noise_ts)
in = in.setModelParameter('StopTime',num2str(T_end));
in = in.setVariable('x0',x0);
in = in.setVariable('P_sim',P_sim);
in = in.setVariable('delta_t0',delta_t0);
in = in.setVariable('theta0',theta0);
in = in.setVariable('delta_e0',delta_e0);
in = in.setVariable('Ts',Ts);
in = in.setVariable('K_hinf_d',K_hinf_d);
in = in.setVariable('mpc_siso',mpc_siso);
in = in.setVariable('ref_theta_ts',ref_theta_ts);
in = in.setVariable('gust_ts',gust_ts);
in = in.setVariable('v_noise_ts',v_noise_ts);
end

function [ref_theta_ts,gust_ts,v_noise_ts] = make_case_signals( ...
        case_index,theta0,Ts,T_end)
data_end = T_end+Ts;
switch case_index
    case {1,3,5}
        t_ref = [0;2;11;data_end];
        ref = theta0+[0;deg2rad(5);0;0];
    case 2
        t_ref = [0;data_end];
        ref = theta0+[0;0];
    case 4
        t_ref = [0;2;7;13;data_end];
        ref = theta0+[0;deg2rad(11.5);deg2rad(-8);0;0];
end
ref_theta_ts = timeseries(ref,t_ref);

if case_index == 2
    t_gust = [0;5;7;data_end];
    gust = [0;3;0;0];
else
    t_gust = [0;data_end];
    gust = [0;0];
end
gust_ts = timeseries(gust,t_gust);

if case_index == 5
    rng(42);
    t_noise = (0:Ts:T_end).';
    noise = deg2rad(0.2)*randn(size(t_noise));
    t_noise = [t_noise;data_end];
    noise = [noise;noise(end)];
else
    t_noise = [0;data_end];
    noise = [0;0];
end
v_noise_ts = timeseries(noise,t_noise);
end

function result = collect_result(out,theta0,delta_e0,gust_ts,is_mpc)
[t,x] = read_timeseries(out.sim_x);
[t_cmd,u_cmd] = read_timeseries(out.sim_u_cmd);
[t_act,u_act] = read_timeseries(out.sim_u_act);
[~,y_meas] = read_timeseries(out.sim_y_meas);
if size(x,2) ~= 4
    error('sim_x must contain the four plant states; received %d channels.',size(x,2));
end
if size(u_cmd,2) ~= 1 || size(u_act,2) ~= 1
    error('Elevator command and actuator logs must be scalar timeseries.');
end
gust = interp1(gust_ts.Time,gust_ts.Data,t,'previous','extrap');
Va = hypot(x(:,1),x(:,2)+gust);
alpha = atan2(x(:,2)+gust,x(:,1));
result = struct('t',t,'t_cmd',t_cmd,'t_act',t_act, ...
    'x',x,'theta',x(:,4),'q',x(:,3), ...
    'u_cmd',u_cmd(:,1),'u_act',u_act(:,1),'y_meas',y_meas(:,1), ...
    'Va',Va,'alpha',alpha,'gust',gust,'theta0',theta0, ...
    'delta_e0',delta_e0,'qp_status',[]);
if is_mpc
    [~,qp_status] = read_timeseries(out.sim_qp_status);
    result.qp_status = qp_status(:,1);
end
if any(~isfinite([result.t;result.x(:);result.u_cmd;result.u_act; ...
        result.y_meas;result.Va;result.alpha]))
    error('Simulation produced NaN or Inf values.');
end
end

function [t,data] = read_timeseries(signal)
t = signal.Time(:);
data = signal.Data;
if size(data,1) ~= numel(t)
    time_dimension = find(size(data)==numel(t),1,'last');
    if isempty(time_dimension)
        error('Timeseries data dimensions do not match its time vector.');
    end
    order = [time_dimension,setdiff(1:ndims(data),time_dimension,'stable')];
    data = permute(data,order);
end
data = reshape(data,numel(t),[]);
end

function plot_case(case_index,case_name,hinf,mpc,ref_theta_ts, ...
        gust_ts,results_dir)
blue = [0.00,0.35,0.75];
red = [0.80,0.12,0.12];
gray = [0.35,0.35,0.35];
ref_hinf = interp1(ref_theta_ts.Time,ref_theta_ts.Data, ...
    hinf.t,'previous','extrap');

fig = figure('Visible','off','Color','w','Position',[100,100,1200,820]);
subplot(2,2,1);
plot(hinf.t,rad2deg(ref_hinf),'k--','LineWidth',1.3); hold on;
plot(hinf.t,rad2deg(hinf.theta),'Color',blue,'LineWidth',1.2);
plot(mpc.t,rad2deg(mpc.theta),'Color',red,'LineWidth',1.2);
grid on; xlabel('Time (s)'); ylabel('Pitch angle (deg)');
title('Pitch reference and response');
legend('Reference','H-infinity','MPC','Location','best');

subplot(2,2,2);
plot(hinf.t,rad2deg(hinf.q),'Color',blue,'LineWidth',1.2); hold on;
plot(mpc.t,rad2deg(mpc.q),'Color',red,'LineWidth',1.2);
grid on; xlabel('Time (s)'); ylabel('Pitch rate q (deg/s)');
title('Pitch rate'); legend('H-infinity','MPC','Location','best');

subplot(2,2,3);
plot(hinf.t_cmd,rad2deg(hinf.u_cmd),'--','Color',blue,'LineWidth',1.0); hold on;
plot(hinf.t_act,rad2deg(hinf.u_act),'-','Color',blue,'LineWidth',1.3);
plot(mpc.t_cmd,rad2deg(mpc.u_cmd),'--','Color',red,'LineWidth',1.0);
plot(mpc.t_act,rad2deg(mpc.u_act),'-','Color',red,'LineWidth',1.3);
yline(25,'--','Color',gray); yline(-25,'--','Color',gray);
grid on; xlabel('Time (s)'); ylabel('Elevator deflection (deg)');
title('Commanded and actual elevator');
legend('H-infinity command','H-infinity actual', ...
    'MPC command','MPC actual','Position limit','Location','best');

subplot(2,2,4);
rate_hinf = [0;diff(hinf.u_act)./diff(hinf.t_act)];
rate_mpc = [0;diff(mpc.u_act)./diff(mpc.t_act)];
plot(hinf.t_act,rad2deg(rate_hinf),'Color',blue,'LineWidth',1.1); hold on;
plot(mpc.t_act,rad2deg(rate_mpc),'Color',red,'LineWidth',1.1);
yline(60,'--','Color',gray); yline(-60,'--','Color',gray);
grid on; xlabel('Time (s)'); ylabel('Actual elevator rate (deg/s)');
title('Elevator rate'); legend('H-infinity','MPC','Rate limit','Location','best');

if case_index == 2
    active_gust = find(gust_ts.Data~=0);
    gust_start = gust_ts.Time(active_gust(1));
    if active_gust(end)<numel(gust_ts.Time)
        gust_end = gust_ts.Time(active_gust(end)+1);
    else
        gust_end = gust_ts.Time(active_gust(end));
    end
    for ax = findall(fig,'Type','axes').'
        hold(ax,'on');
        yl = ylim(ax);
        patch(ax,[gust_start,gust_end,gust_end,gust_start], ...
            [yl(1),yl(1),yl(2),yl(2)], ...
            [0.88,0.88,0.88],'FaceAlpha',0.20,'EdgeColor','none', ...
            'HandleVisibility','off');
        uistack(findobj(ax,'Type','line'),'top');
    end
end
sgtitle(case_name);
exportgraphics(fig,fullfile(results_dir,sprintf('case%d_%s.png', ...
    case_index,case_suffix(case_index))),'Resolution',300);
close(fig);

if case_index == 1
    fig = figure('Visible','off','Color','w','Position',[100,100,1100,430]);
    subplot(1,2,1);
    plot(hinf.t,hinf.Va,'Color',blue,'LineWidth',1.2); hold on;
    plot(mpc.t,mpc.Va,'Color',red,'LineWidth',1.2);
    yline(15,'k--','Stall safety threshold');
    grid on; xlabel('Time (s)'); ylabel('Airspeed (m/s)');
    title('Airspeed safety check'); legend('H-infinity','MPC','Location','best');
    subplot(1,2,2);
    plot(hinf.t,rad2deg(hinf.alpha),'Color',blue,'LineWidth',1.2); hold on;
    plot(mpc.t,rad2deg(mpc.alpha),'Color',red,'LineWidth',1.2);
    yline(12,'k--'); yline(-12,'k--');
    grid on; xlabel('Time (s)'); ylabel('Angle of attack (deg)');
    title('Angle-of-attack safety check');
    legend('H-infinity','MPC','Limit','Location','best');
    sgtitle('Case 1 - Airspeed and Angle-of-Attack Validation');
    exportgraphics(fig,fullfile(results_dir,'case1_va_alpha.png'), ...
        'Resolution',300);
    close(fig);
end
end

function suffix = case_suffix(case_index)
suffixes = {'nominal','disturbance','uncertainty','actuator','noise'};
suffix = suffixes{case_index};
end

function row = calculate_metrics(case_name,controller,case_index, ...
        result,theta0,delta_e0)
t = result.t;
ref = theta0+zeros(size(t));
if case_index == 2
    t_gust_end = 7;
    error_deg = rad2deg(ref-result.theta);
    recovery = settling_time(t,error_deg,t_gust_end,20,0.2);
    overshoot = NaN;
    settling = recovery;
else
    if case_index == 4
        step_time = 2;
        next_time = 7;
        step_size = deg2rad(11.5);
    else
        step_time = 2;
        next_time = 11;
        step_size = deg2rad(5);
    end
    target = theta0+step_size;
    settling = settling_time(t,rad2deg(result.theta),step_time, ...
        next_time,0.02*abs(rad2deg(step_size)),rad2deg(target));
    step_mask = t>=step_time & t<next_time;
    overshoot = max(0,(max(result.theta(step_mask))-target)/ ...
        abs(step_size))*100;
    ref = interp1_case_reference(case_index,t,theta0);
end

tracking_error = rad2deg(ref-result.theta);
rate_cmd = [0;diff(result.u_cmd)./diff(result.t_cmd)];
rate_act = [0;diff(result.u_act)./diff(result.t_act)];
position_limit = deg2rad(25);
rate_limit = deg2rad(60);
if isempty(result.qp_status)
    qp_infeasibilities = 0;
else
    qp_infeasibilities = sum(result.qp_status<=0);
end
row = struct( ...
    'Case',case_name, ...
    'Controller',controller, ...
    'RMSE_deg',sqrt(mean(tracking_error.^2)), ...
    'SettlingTime_2pct_s',settling, ...
    'Overshoot_pct',overshoot, ...
    'Peak_u_cmd_deg',max(abs(rad2deg(result.u_cmd))), ...
    'Peak_u_act_deg',max(abs(rad2deg(result.u_act))), ...
    'Peak_rate_deg_s',max(abs(rad2deg(rate_act))), ...
    'ControlEffort_du2_rad2s',trapz(result.t_act, ...
        (result.u_act-delta_e0).^2), ...
    'Cmd_Mag_Violations',sum(abs(result.u_cmd)>position_limit), ...
    'Cmd_Rate_Violations',sum(abs(rate_cmd)>rate_limit), ...
    'Actuator_Rate_Violations',sum(abs(rate_act)>rate_limit+1e-6), ...
    'Actuator_Saturation_pct',100*mean(abs(result.u_act)>=position_limit-1e-6), ...
    'QP_Infeasibility_Count',qp_infeasibilities, ...
    'Min_Va_m_s',min(result.Va), ...
    'MaxAbsAlpha_deg',max(abs(rad2deg(result.alpha))), ...
    'SafetyPass',min(result.Va)>15 && max(abs(result.alpha))<deg2rad(12), ...
    'WindupGap_deg',max(abs(rad2deg(result.u_cmd-result.u_act))));
end

function settling = settling_time(t,y,start_time,end_time,band,target)
if nargin < 6
    target = 0;
end
window = find(t>=start_time & t<end_time);
if isempty(window)
    settling = NaN;
    return;
end
outside = abs(y(window)-target)>band;
last_outside = find(outside,1,'last');
if isempty(last_outside)
    settling = 0;
elseif last_outside < numel(window)
    settling = t(window(last_outside+1))-start_time;
else
    settling = NaN;
end
end

function ref = interp1_case_reference(case_index,t,theta0)
if case_index == 4
    event_time = [0;2;7;13;20];
    event_value = theta0+[0;deg2rad(11.5);deg2rad(-8);0;0];
else
    event_time = [0;2;11;20];
    event_value = theta0+[0;deg2rad(5);0;0];
end
ref = interp1(event_time,event_value,t,'previous','extrap');
end

function print_safety(controller,result)
safe = min(result.Va)>15 && max(abs(result.alpha))<deg2rad(12);
fprintf('%s: min Va = %.3f m/s, max |alpha| = %.3f deg, safety = %s\n', ...
    controller,min(result.Va),max(abs(rad2deg(result.alpha))), ...
    string(safe));
end
