function P = aerosonde_params()
%AERSONDE_PARAMS Returns standard Aerosonde UAV parameters.

P = struct( ...
    'm',0,'Jx',0,'Jy',0,'Jz',0,'Jxz',0,'S',0,'b',0,'c',0,'rho',0,'g',0, ...
    'S_prop',0,'C_prop',0,'k_motor',0,'k_T_p',0,'k_Omega',0, ...
    'C_L_0',0,'C_L_alpha',0,'C_L_q',0,'C_L_delta_e',0, ...
    'C_D_0',0,'C_D_alpha',0,'C_D_p',0,'C_D_q',0,'C_D_delta_e',0, ...
    'C_m_0',0,'C_m_alpha',0,'C_m_q',0,'C_m_delta_e',0, ...
    'M',0,'alpha0',0,'epsilon',0,'e',0, ...
    'C_Y_0',0,'C_Y_beta',0,'C_Y_p',0,'C_Y_r',0,'C_Y_delta_a',0,'C_Y_delta_r',0, ...
    'C_ell_0',0,'C_ell_beta',0,'C_ell_p',0,'C_ell_r',0, ...
    'C_ell_delta_a',0,'C_ell_delta_r',0, ...
    'C_n_0',0,'C_n_beta',0,'C_n_p',0,'C_n_r',0,'C_n_delta_a',0,'C_n_delta_r',0, ...
    'delta_e',zeros(1,2),'delta_a',zeros(1,2),'delta_r',zeros(1,2), ...
    'delta_t',zeros(1,2), ...
    'delta_e_min',0,'delta_e_max',0,'delta_a_min',0,'delta_a_max',0, ...
    'delta_r_min',0,'delta_r_max',0,'delta_t_min',0,'delta_t_max',0, ...
    'Gamma',0,'Gamma1',0,'Gamma2',0,'Gamma3',0,'Gamma4',0, ...
    'Gamma5',0,'Gamma6',0,'Gamma7',0,'Gamma8',0);

% Physical parameters
P.m = 13.5;
P.Jx = 0.8244;
P.Jy = 1.135;
P.Jz = 1.759;
P.Jxz = 0.1204;
P.S = 0.55;
P.b = 2.8956;
P.c = 0.18994;
P.rho = 1.2682;
P.g = 9.81;

% Propulsion parameters
P.S_prop = 0.2027;
P.C_prop = 1.0;
P.k_motor = 80;
P.k_T_p = 0.0;
P.k_Omega = 0.0;

% Longitudinal aerodynamic coefficients
P.C_L_0 = 0.28;
P.C_L_alpha = 3.45;
P.C_L_q = 0.0;
P.C_L_delta_e = -0.36;

P.C_D_0 = 0.04359;
P.C_D_alpha = 0.2958;
P.C_D_p = 0.0;
P.C_D_q = 0.0;
P.C_D_delta_e = 0.0;

P.C_m_0 = -0.02338;
P.C_m_alpha = -0.38;
P.C_m_q = -3.6;
P.C_m_delta_e = -0.5;

P.M = 50;
P.alpha0 = 0.4712;
P.epsilon = 0.1592;
P.e = 0.9;

% Lateral-directional aerodynamic coefficients
P.C_Y_0 = 0.0;
P.C_Y_beta = -0.98;
P.C_Y_p = 0.0;
P.C_Y_r = 0.0;
P.C_Y_delta_a = 0.0;
P.C_Y_delta_r = -0.17;

P.C_ell_0 = 0.0;
P.C_ell_beta = -0.13;
P.C_ell_p = -0.51;
P.C_ell_r = 0.25;
P.C_ell_delta_a = 0.075;
P.C_ell_delta_r = 0.019;

P.C_n_0 = 0.0;
P.C_n_beta = 0.25;
P.C_n_p = 0.022;
P.C_n_r = -0.35;
P.C_n_delta_a = 0.060;
P.C_n_delta_r = -0.032;

% Control surface limits (radians)
P.delta_e = deg2rad([-25, 25]);
P.delta_a = deg2rad([-25, 25]);
P.delta_r = deg2rad([-25, 25]);
P.delta_t = [0, 1];

P.delta_e_min = P.delta_e(1);
P.delta_e_max = P.delta_e(2);
P.delta_a_min = P.delta_a(1);
P.delta_a_max = P.delta_a(2);
P.delta_r_min = P.delta_r(1);
P.delta_r_max = P.delta_r(2);
P.delta_t_min = P.delta_t(1);
P.delta_t_max = P.delta_t(2);

% Inertia derivative constants
P.Gamma = P.Jx*P.Jz - P.Jxz^2;
P.Gamma1 = P.Jxz*(P.Jx-P.Jy+P.Jz)/P.Gamma;
P.Gamma2 = (P.Jz*(P.Jz-P.Jy)+P.Jxz^2)/P.Gamma;
P.Gamma3 = P.Jz/P.Gamma;
P.Gamma4 = P.Jxz/P.Gamma;
P.Gamma5 = (P.Jz-P.Jx)/P.Jy;
P.Gamma6 = P.Jxz/P.Jy;
P.Gamma7 = ((P.Jx-P.Jy)*P.Jx+P.Jxz^2)/P.Gamma;
P.Gamma8 = P.Jx/P.Gamma;
end
