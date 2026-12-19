clearvars; clc;

workspace_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(workspace_dir,'models'),fullfile(workspace_dir,'params'));
results_dir = fullfile(workspace_dir,'results');
controllers_dir = fullfile(workspace_dir,'controllers');
load(fullfile(results_dir,'aerosonde_lon_siso.mat'), ...
    'A','B','C','D','x0','u0','delta_t0','P');
G = ss(A,B,C,D);

W_S_1 = makeweight(100,3.0,0.5);
W_U_1 = makeweight(0.1,15,2);
W_T_1 = makeweight(0.02,20,10);
[K_1,CL_1,gamma_1] = mixsyn(G,W_S_1,W_U_1,W_T_1);

W_S_2 = makeweight(100,1.5,0.5);
W_U_2 = makeweight(0.25,12,3);
W_T_2 = makeweight(0.02,18,10);
[K_2,CL_2,gamma_2] = mixsyn(G,W_S_2,W_U_2,W_T_2);

S_1 = feedback(1,G*K_1);
T_1 = feedback(G*K_1,1);
KS_1 = K_1*S_1;
S_2 = feedback(1,G*K_2);
T_2 = feedback(G*K_2,1);
KS_2 = K_2*S_2;
closed_loop_poles_1 = pole(T_1);
closed_loop_poles_2 = pole(T_2);
max_pole_1 = max(real(closed_loop_poles_1));
max_pole_2 = max(real(closed_loop_poles_2));

fprintf('H-infinity mixed-sensitivity tuning results (negative feedback):\n');
report_attempt('Attempt 1',K_1,gamma_1,T_1,closed_loop_poles_1,max_pole_1);
report_attempt('Attempt 2',K_2,gamma_2,T_2,closed_loop_poles_2,max_pole_2);
fprintf('Attempt 1 dcgain(T) = %.8g; Attempt 2 dcgain(T) = %.8g\n', ...
    dcgain(T_1),dcgain(T_2));

t = (0:0.01:15).';
pitch_step = deg2rad(5);
y_1 = squeeze(step(T_1,t))*pitch_step;
y_2 = squeeze(step(T_2,t))*pitch_step;
u_1 = squeeze(step(KS_1,t))*pitch_step;
u_2 = squeeze(step(KS_2,t))*pitch_step;
info_1 = stepinfo(y_1,t,pitch_step,0);
info_2 = stepinfo(y_2,t,pitch_step,0);
fprintf('Attempt 1 +5 deg: overshoot %.3f%%, settling %.4f s\n', ...
    info_1.Overshoot,info_1.SettlingTime);
fprintf('Attempt 2 +5 deg: overshoot %.3f%%, settling %.4f s\n', ...
    info_2.Overshoot,info_2.SettlingTime);

fig = figure('Visible','off','Color','w');
subplot(2,2,1);
plot(t,rad2deg(y_1),'b','LineWidth',1.2); hold on;
plot(t,rad2deg(y_2),'r','LineWidth',1.2);
yline(5,'k--');
grid on; xlabel('Time (s)'); ylabel('Pitch angle (deg)');
title('+5 deg pitch reference');
legend('Attempt 1','Attempt 2','Reference','Location','best');

subplot(2,2,2);
plot(t,rad2deg(u_1),'b','LineWidth',1.2); hold on;
plot(t,rad2deg(u_2),'r','LineWidth',1.2);
grid on; xlabel('Time (s)'); ylabel('Elevator deflection (deg)');
title('Elevator control effort');
legend('Attempt 1','Attempt 2','Location','best');

w = logspace(-2,2,600);
subplot(2,2,3);
plot_bode_magnitude(S_1,w,'b-'); hold on;
plot_bode_magnitude(1/W_S_1,w,'k--');
plot_bode_magnitude(S_2,w,'r-');
plot_bode_magnitude(1/W_S_2,w,'k:');
grid on; xlabel('Frequency (rad/s)'); ylabel('Magnitude (dB)');
title('Sensitivity S and 1/W_S');
legend('Attempt 1 S','Attempt 1 1/W_S','Attempt 2 S', ...
    'Attempt 2 1/W_S','Location','best');

subplot(2,2,4);
plot_bode_magnitude(T_2,w,'r-'); hold on;
plot_bode_magnitude(1/W_T_2,w,'k--');
plot_bode_magnitude(KS_2,w,'b-');
plot_bode_magnitude(1/W_U_2,w,'b:');
grid on; xlabel('Frequency (rad/s)'); ylabel('Magnitude (dB)');
title('T, 1/W_T, KS, and 1/W_U (Attempt 2)');
legend('T','1/W_T','KS','1/W_U','Location','best');
sgtitle('SISO H-infinity Tuning Comparison');
exportgraphics(fig,fullfile(results_dir,'hinf_tuning_comparison.png'), ...
    'Resolution',300);
close(fig);

K_hinf = K_2;
attempt1 = struct('K',K_1,'CL',CL_1,'gamma',gamma_1, ...
    'W_S',W_S_1,'W_U',W_U_1,'W_T',W_T_1,'S',S_1,'T',T_1, ...
    'KS',KS_1,'poles',closed_loop_poles_1,'maxRealPole',max_pole_1, ...
    'stepInfo',info_1);
attempt2 = struct('K',K_2,'CL',CL_2,'gamma',gamma_2, ...
    'W_S',W_S_2,'W_U',W_U_2,'W_T',W_T_2,'S',S_2,'T',T_2, ...
    'KS',KS_2,'poles',closed_loop_poles_2,'maxRealPole',max_pole_2, ...
    'stepInfo',info_2);
save(fullfile(controllers_dir,'hinf_siso.mat'), ...
    'K_hinf','G','attempt1','attempt2','W_S_1','W_U_1','W_T_1', ...
    'W_S_2','W_U_2','W_T_2','pitch_step','t','y_1','y_2','u_1','u_2', ...
    'x0','u0','delta_t0','P');
fprintf('Saved selected controller and both tuning attempts to controllers/hinf_siso.mat\n');

function report_attempt(label,K,gamma,T,poles,max_real_pole)
fprintf('%s: gamma=%.6g, order(K)=%d, max(real(pole(T)))=%.6g\n', ...
    label,gamma,order(K),max_real_pole);
fprintf('  Closed-loop poles:\n'); disp(poles);
fprintf('  dcgain(T)=%.8g\n',dcgain(T));
end

function plot_bode_magnitude(sys,w,line_spec)
response = squeeze(freqresp(sys,w));
semilogx(w,20*log10(max(abs(response),eps)),line_spec,'LineWidth',1.1);
end
