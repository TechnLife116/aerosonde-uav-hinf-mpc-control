clearvars; clc;

workspace_dir = fileparts(fileparts(mfilename('fullpath')));
results_dir = fullfile(workspace_dir,'results');
controllers_dir = fullfile(workspace_dir,'controllers');
load(fullfile(results_dir,'aerosonde_lon_siso.mat'), ...
    'A','B','C','D','u0','delta_t0','P');
G = ss(A,B,C,D);
Ts = 0.05;
G_d = c2d(G,Ts,'zoh');
pitch_step = deg2rad(5);
delta_e0 = u0;

mpc_setting1 = create_controller(G_d,Ts,20,5,1.0,0.1, ...
    delta_e0);
mpc_setting2 = create_controller(G_d,Ts,35,8,1.5,0.35, ...
    delta_e0);

report_estimator(mpc_setting1,'Setting 1');
report_estimator(mpc_setting2,'Setting 2');

setting1 = simulate_mpc(mpc_setting1,G_d,Ts,delta_e0,pitch_step,15);
setting2 = simulate_mpc(mpc_setting2,G_d,Ts,delta_e0,pitch_step,15);
report_setting('Setting 1',setting1);
report_setting('Setting 2',setting2);

fig = figure('Visible','off','Color','w');
subplot(2,2,1);
plot(setting1.t,rad2deg(setting1.theta),'b','LineWidth',1.2); hold on;
plot(setting2.t,rad2deg(setting2.theta),'r','LineWidth',1.2);
yline(5,'k--');
grid on; xlabel('Time (s)'); ylabel('Pitch angle (deg)');
title('+5 deg pitch step response');
legend('Setting 1','Setting 2','Reference','Location','best');

subplot(2,2,2);
plot(setting1.t(1:end-1),rad2deg(setting1.delta_e),'b','LineWidth',1.2); hold on;
plot(setting2.t(1:end-1),rad2deg(setting2.delta_e),'r','LineWidth',1.2);
yline(25,'k--'); yline(-25,'k--');
grid on; xlabel('Time (s)'); ylabel('Elevator deflection (deg)');
title('Physical elevator deflection');
legend('Setting 1','Setting 2','Physical limits','Location','best');

subplot(2,2,3);
plot(setting1.t(1:end-1),rad2deg(setting1.delta_e_rate),'b','LineWidth',1.2); hold on;
plot(setting2.t(1:end-1),rad2deg(setting2.delta_e_rate),'r','LineWidth',1.2);
yline(60,'k--'); yline(-60,'k--');
grid on; xlabel('Time (s)'); ylabel('Elevator rate (deg/s)');
title('Elevator rate');
legend('Setting 1','Setting 2','Rate limits','Location','best');

subplot(2,2,4);
plot(setting1.t(1:end-1),setting1.solve_time_ms,'b','LineWidth',1.1); hold on;
plot(setting2.t(1:end-1),setting2.solve_time_ms,'r','LineWidth',1.1);
grid on; xlabel('Time (s)'); ylabel('Solver time (ms)');
title('MPC solve time per sample');
legend('Setting 1','Setting 2','Location','best');
sgtitle('SISO MPC Tuning Comparison');
exportgraphics(fig,fullfile(results_dir,'mpc_tuning_comparison.png'), ...
    'Resolution',300);
close(fig);

mpc_siso = mpc_setting2;
save(fullfile(controllers_dir,'mpc_siso.mat'), ...
    'mpc_siso','mpc_setting1','mpc_setting2','Ts','G_d', ...
    'setting1','setting2','pitch_step','delta_e0','delta_t0','P');
fprintf('Saved selected controller and both tuning settings to controllers/mpc_siso.mat\n');

function controller = create_controller(G_d,Ts,Np,Nc,weightOV,weightRate,delta_e0)
controller = mpc(G_d,Ts,Np,Nc);
controller.MV.Min = -deg2rad(25)-delta_e0;
controller.MV.Max = deg2rad(25)-delta_e0;
controller.MV.RateMin = -deg2rad(60)*Ts;
controller.MV.RateMax = deg2rad(60)*Ts;
controller.Weights.OutputVariables = weightOV;
controller.Weights.ManipulatedVariablesRate = weightRate;
controller.Weights.ManipulatedVariables = 0;
controller.Model.Nominal.U = 0;
controller.Model.Nominal.Y = 0;
setoutdist(controller,'integrators');
end

function report_estimator(controller,label)
[outdist,channels] = getoutdist(controller);
[L,M,Ae] = getEstimator(controller);
fprintf('%s default estimator: extended Kalman state [xPlant; xDisturbance; xNoise].\n',label);
fprintf('  Output disturbance model order=%d; integrated-disturbance channels=',order(outdist));
disp(channels);
fprintf('  Estimator matrices: L %dx%d, M %dx%d, A_augmented %dx%d.\n', ...
    size(L,1),size(L,2),size(M,1),size(M,2),size(Ae,1),size(Ae,2));
end

function result = simulate_mpc(controller,G_d,Ts,delta_e0,pitch_step,stop_time)
[Ad,Bd,Cd,Dd] = ssdata(G_d);
steps = round(stop_time/Ts);
t = (0:steps)'*Ts;
theta = zeros(steps+1,1);
delta_e_deviation = zeros(steps,1);
solve_time_ms = zeros(steps,1);
infeasible = false(steps,1);
unreliable = false(steps,1);
plant_state = zeros(size(Ad,1),1);
controller_state = mpcstate(controller);

for k = 1:steps
    timer = tic;
    [delta_e_deviation(k),info] = mpcmove( ...
        controller,controller_state,theta(k),pitch_step);
    solve_time_ms(k) = toc(timer)*1000;

    qp_code = info.QPCode;
    if isnumeric(qp_code)
        infeasible(k) = qp_code<=0;
    else
        qp_code = char(string(qp_code));
        infeasible(k) = strcmpi(qp_code,'infeasible');
        unreliable(k) = strcmpi(qp_code,'unreliable');
    end
    plant_state = Ad*plant_state+Bd*delta_e_deviation(k);
    theta(k+1) = Cd*plant_state+Dd*delta_e_deviation(k);
end

delta_e = delta_e0+delta_e_deviation;
delta_e_rate = [delta_e_deviation(1);diff(delta_e_deviation)]/Ts;
info = stepinfo(theta,t,pitch_step,0,'SettlingTimeThreshold',0.02);
result.t = t;
result.theta = theta;
result.delta_e = delta_e;
result.delta_e_deviation = delta_e_deviation;
result.delta_e_rate = delta_e_rate;
result.solve_time_ms = solve_time_ms;
result.overshoot_pct = info.Overshoot;
result.settling_time = info.SettlingTime;
result.max_abs_delta_e_deg = max(abs(rad2deg(delta_e)));
result.max_abs_rate_deg_s = max(abs(rad2deg(delta_e_rate)));
result.infeasibility_count = nnz(infeasible);
result.unreliable_count = nnz(unreliable);
result.average_solve_time_ms = mean(solve_time_ms);
result.maximum_solve_time_ms = max(solve_time_ms);
end

function report_setting(label,result)
fprintf(['%s +5 deg: overshoot %.3f%%, settling %.4f s, ' ...
    'max |delta_e| %.3f deg, max |rate| %.3f deg/s\n'], ...
    label,result.overshoot_pct,result.settling_time, ...
    result.max_abs_delta_e_deg,result.max_abs_rate_deg_s);
fprintf(['  Solver time: mean %.4f ms, max %.4f ms; ' ...
    'infeasible QPs %d, unreliable QPs %d\n'], ...
    result.average_solve_time_ms,result.maximum_solve_time_ms, ...
    result.infeasibility_count,result.unreliable_count);
end
