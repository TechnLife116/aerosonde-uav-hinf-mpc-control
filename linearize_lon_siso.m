clearvars; clc;

workspace_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(workspace_dir,'params'),fullfile(workspace_dir,'models'));
results_dir = fullfile(workspace_dir,'results');
P = aerosonde_params();
trim = load(fullfile(results_dir,'aerosonde_trim.mat'), ...
    'x_trim','u_trim','Va_trim','P');
if ~isequaln(P,trim.P)
    error('aerosonde_params.m does not match the parameter struct stored in trim.');
end
x0 = [trim.x_trim(4);trim.x_trim(6);trim.x_trim(11);trim.x_trim(8)];
u0 = trim.u_trim(1);
delta_t0 = trim.u_trim(4);
Va_star = 25;

trim_residual = aerosonde_lon_nonlinear(x0,u0,0,P,delta_t0);
if max(abs(trim_residual)) >= 1e-6
    z0 = [x0;u0];
    options = optimoptions('fsolve','Display','off', ...
        'FunctionTolerance',1e-12,'StepTolerance',1e-12, ...
        'OptimalityTolerance',1e-12,'MaxIterations',1000);
    z = fsolve(@(z) trim_equations(z,P,delta_t0,Va_star),z0,options);
    x0 = z(1:4);
    u0 = z(5);
    trim_residual = aerosonde_lon_nonlinear(x0,u0,0,P,delta_t0);
end
if max(abs(trim_residual)) >= 1e-6
    error('Longitudinal trim residual is not below 1e-6.');
end

step_size = 1e-6;
A = zeros(4,4);
for k = 1:4
    dx = zeros(4,1);
    dx(k) = step_size;
    A(:,k) = (aerosonde_lon_nonlinear(x0+dx,u0,0,P,delta_t0) ...
        -aerosonde_lon_nonlinear(x0-dx,u0,0,P,delta_t0))/(2*step_size);
end
B = (aerosonde_lon_nonlinear(x0,u0+step_size,0,P,delta_t0) ...
    -aerosonde_lon_nonlinear(x0,u0-step_size,0,P,delta_t0))/(2*step_size);
E = (aerosonde_lon_nonlinear(x0,u0,step_size,P,delta_t0) ...
    -aerosonde_lon_nonlinear(x0,u0,-step_size,P,delta_t0))/(2*step_size);
C = [0,0,0,1];
D = 0;

fprintf('Trim state x0 = [u_b; w_b; q; theta] =\n');
disp(x0);
fprintf('Trim elevator u0 = %.12g rad (%.8f deg)\n',u0,rad2deg(u0));
fprintf('Fixed trim throttle delta_t0 = %.12g\n',delta_t0);
fprintf('Trim residual [u_dot; w_dot; q_dot; theta_dot] (state-rate units) =\n');
disp(trim_residual);
fprintf('max(abs(trim residual)) = %.3e\n',max(abs(trim_residual)));
fprintf('State units: u_b,w_b [m/s], q [rad/s], theta [rad].\n');
fprintf('A units: state-rate per state; B: state-rate/rad; E: state-rate/(m/s).\n');
fprintf('C is dimensionless (theta output per theta state); D = 0.\n');
fprintf('A =\n'); disp(A);
fprintf('B =\n'); disp(B);
fprintf('E =\n'); disp(E);
fprintf('C =\n'); disp(C);
fprintf('D =\n'); disp(D);

eigenvalues = eig(A);
fprintf('Eigenvalues of A [1/s]:\n'); disp(eigenvalues);
mode_system = ss(A,eye(4),eye(4),zeros(4));
[wn,zeta,poles] = damp(mode_system);
complex_modes = find(imag(poles)>1e-8);
[~,mode_order] = sort(wn(complex_modes));
complex_modes = complex_modes(mode_order);
fprintf('Damping/frequency data from damp(ss(A,I,I,0)):\n');
disp(table(poles(:),wn(:),zeta(:), ...
    'VariableNames',{'Pole_per_s','NaturalFrequency_rad_per_s','DampingRatio'}));
if numel(complex_modes)>=2
    fprintf('Phugoid: wn = %.6g rad/s, zeta = %.6g\n', ...
        wn(complex_modes(1)),zeta(complex_modes(1)));
    fprintf('Short period: wn = %.6g rad/s, zeta = %.6g\n', ...
        wn(complex_modes(end)),zeta(complex_modes(end)));
elseif numel(complex_modes)==1
    fprintf('Complex mode: wn = %.6g rad/s, zeta = %.6g\n', ...
        wn(complex_modes),zeta(complex_modes));
end
fprintf('rank(ctrb(A,B)) = %d / 4\n',rank(ctrb(A,B)));
fprintf('rank(obsv(A,C)) = %d / 4\n',rank(obsv(A,C)));

delta_e_step = deg2rad(1);
t_validation = (0:0.01:15).';
ode_options = odeset('RelTol',1e-9,'AbsTol',1e-11);
[~,x_nonlinear] = ode45(@(t,x) aerosonde_lon_nonlinear( ...
    x,u0+delta_e_step,0,P,delta_t0),t_validation,x0,ode_options);
[~,delta_x_linear] = ode45(@(t,dx) A*dx+B*delta_e_step, ...
    t_validation,zeros(4,1),ode_options);
x_linear = delta_x_linear+repmat(x0.',numel(t_validation),1);

fig = figure('Visible','off','Color','w');
state_labels = {'u_b (m/s)','w_b (m/s)','q (rad/s)','\theta (deg)'};
for k = 1:4
    subplot(2,2,k);
    if k==4
        y_nonlinear = rad2deg(x_nonlinear(:,k));
        y_linear = rad2deg(x_linear(:,k));
    else
        y_nonlinear = x_nonlinear(:,k);
        y_linear = x_linear(:,k);
    end
    plot(t_validation,y_nonlinear,'b','LineWidth',1.2); hold on;
    plot(t_validation,y_linear,'r--','LineWidth',1.2);
    grid on; xlabel('Time (s)'); ylabel(state_labels{k});
    title(state_labels{k});
    if k==1
        legend('Nonlinear','Linear','Location','best');
    end
end
sgtitle('Longitudinal SISO: +1 deg Elevator Validation');
exportgraphics(fig,fullfile(results_dir,'lon_siso_validation.png'), ...
    'Resolution',300);
close(fig);

G = ss(A,B,C,D);
save(fullfile(results_dir,'aerosonde_lon_siso.mat'), ...
    'P','x0','u0','delta_t0','trim_residual','Va_star', ...
    'step_size','A','B','E','C','D','G','eigenvalues','wn','zeta','poles', ...
    't_validation','x_nonlinear','x_linear','delta_e_step');
fprintf('Saved linearized model and validation data to results/aerosonde_lon_siso.mat\n');

function residual = trim_equations(z,P,delta_t0,Va_star)
x = z(1:4);
u = z(5);
xdot = aerosonde_lon_nonlinear(x,u,0,P,delta_t0);
residual = [xdot;sqrt(x(1)^2+x(2)^2)-Va_star];
end
