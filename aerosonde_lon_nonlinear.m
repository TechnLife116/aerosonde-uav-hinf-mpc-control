function xdot = aerosonde_lon_nonlinear(x, u_c, d, P, delta_t0)
%AEROSONDE_LON_NONLINEAR Four-state longitudinal Aerosonde dynamics.
% x = [u_b; w_b; q; theta], u_c = delta_e, d = upward body-axis gust.

u_b = x(1);
w_b = x(2);
q = x(3);
theta = x(4);
delta_e = u_c;

u_r = u_b;
w_r = w_b + d;
Va = sqrt(u_r^2+w_r^2);
if Va > eps
    alpha = atan2(w_r,u_r);
else
    alpha = 0;
end

if Va > eps
    sigma = 1/(1+exp(-P.M*(alpha-P.alpha0))+exp(P.M*(alpha+P.alpha0)));
    C_L_linear = P.C_L_0+P.C_L_alpha*alpha;
    C_L_stall = 2*sign(alpha)*sin(alpha)^2*cos(alpha);
    C_L = (1-sigma)*C_L_linear+sigma*C_L_stall;
    C_L = C_L+P.C_L_q*(P.c*q)/(2*Va)+P.C_L_delta_e*delta_e;

    C_D_linear = P.C_D_0+P.C_D_alpha*abs(alpha);
    C_D_stall = 2*sin(alpha)^2;
    C_D = (1-sigma)*C_D_linear+sigma*C_D_stall;
    C_D = C_D+P.C_D_q*(P.c*q)/(2*Va)+P.C_D_delta_e*delta_e;

    C_m = P.C_m_0+P.C_m_alpha*alpha ...
        +P.C_m_q*(P.c*q)/(2*Va)+P.C_m_delta_e*delta_e;
    q_bar = 0.5*P.rho*Va^2;
    lift = q_bar*P.S*C_L;
    drag = q_bar*P.S*C_D;
    F_aero_x = -drag*cos(alpha)+lift*sin(alpha);
    F_aero_z = -drag*sin(alpha)-lift*cos(alpha);
    M_aero_y = q_bar*P.S*P.c*C_m;
else
    F_aero_x = 0;
    F_aero_z = 0;
    M_aero_y = 0;
end

Omega_motor = P.k_motor*max(min(delta_t0,P.delta_t_max),P.delta_t_min);
thrust = 0.5*P.rho*P.S_prop*P.C_prop*(Omega_motor^2-Va^2);
thrust = max(thrust,0);

u_dot = -q*w_b+(F_aero_x+thrust)/P.m-P.g*sin(theta);
w_dot = q*u_b+F_aero_z/P.m+P.g*cos(theta);
q_dot = M_aero_y/P.Jy;
theta_dot = q;
xdot = [u_dot;w_dot;q_dot;theta_dot];
end
