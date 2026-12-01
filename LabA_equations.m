%% 3.1 Derive the Equations of Motion
disp('3.1 Deriving the Equations of Motion')

% Dynamic symbols for later input
syms x_w(t) theta_b(t) v_m(t)

% velocity of wheel
theta_w_dot = diff(x_w, t)/l_w;
% velocity of body
theta_b_dot = diff(theta_b, t);
% velocity of motor
theta_m_dot = theta_w_dot - theta_b_dot;
% horizontal acceleration of wheel
x_w_ddot    = diff(x_w, t, 2);
% acceleration of body
theta_b_ddot = diff(theta_b, t, 2);

% Task 3.1.4: Motor Torque (T_m) and Friction Torque (T_f)
T_f = (b_f * ((diff(x_w,t) / l_w) - diff(theta_b, t)));
T_m = (K_t / R_m) * v_m - (K_e * K_t / R_m) * ((diff(x_w,t) / l_w) - diff(theta_b, t)); 

% Non-Linear EOM of Wheel Dynamics

eq1_left  = ((I_w / l_w) + l_w * m_b + l_w * m_w) * x_w_ddot;
eq1_right = - m_b * l_b * l_w * theta_b_ddot * cos(theta_b) + m_b * l_b * l_w * (theta_b_dot^2) * sin(theta_b) - T_f + T_m;
eq1 = eq1_left == eq1_right;

% Non-Linear EOM of Body Dynamics
eq2_left  = (I_b + m_b * l_b^2) * theta_b_ddot;
eq2_right = m_b * l_b * g * sin(theta_b) - m_b * l_b * x_w_ddot * cos(theta_b) - T_m + T_f;
eq2 = eq2_left == eq2_right;

%% 3.2 Linearize the Equations of Motion
disp('3.2 Linearizing the Equations of Motion')

% Choosing the Linearization points (all zero to keep the fella uppright)

% Linearized of Wheel Dynamics
eq1_lin = eq1_left == - m_b * l_b * l_w * theta_b_ddot(1) - T_f + T_m;
% Linearized EOM of Body Dynamics
eq2_lin = eq2_left == m_b * l_b * g * theta_b(t) - m_b * l_b * x_w_ddot(1) - T_m + T_f;

%% 3.3 Write the linearized Equations of Motion in State-Space form
disp('3.3 Linearizing the Equations of Motion in State-Space form')

k = K_e * K_t / R_m + b_f;
q = K_t / R_m;

gamma_11 = m_b * l_b;
gamma_12 = I_b + m_b * l_b^2;

gamma_21 = I_w / l_w + l_w * m_b + l_w * m_w;
gamma_22 = m_b * l_b * l_w;

a_11 = 0;
a_12 = k / l_w; 
a_13 = m_b * l_b * g;
a_14 = -k;

a_21 = 0; 
a_22 = -k / l_w;
a_23 = 0;
a_24 = k;

beta_1 = -q;
beta_2 = q;

u = v_m;

% Matrix for gamma
T = [gamma_11, gamma_12;
    gamma_21, gamma_22];

Alpha = [a_11, a_12, a_13, a_14;
         a_21, a_22, a_23, a_24];

Beta = [beta_1;
        beta_2];

A_acc = T \ Alpha;

A = [0, 1, 0, 0;
    A_acc(1, :);
    0, 0, 0, 1;
    A_acc(2, :)];

B_acc = T \ Beta;

B = [0;
    B_acc(1);
    0; 
    B_acc(2)];

% Define C and D matrix
C = [0, 0, 1, 0];
D = 0;

B_sim = [B, zeros(4, 1)];
C_sim = eye(4);
D_sim = zeros(4, 2);

%% 3.4 Determine the transfer function relative to system
disp('3.4 Computing the transfer function')

% State-Space System
sys = ss(A, B, C, D);

% State-Space to Transfer Function G(s)
syms s
[num, den] = ss2tf(A, B, C, D);
G = tf(num, den);
G = sys;
% Poles of the system (roots of the denominator)
system_poles = pole(G);
pole(G)

% Zeros of the system (roots of the numerator)
system_zeros = zero(G);

% check it
disp('Transfer Function G(s):');


Co = ctrb(A, B);
uncontrollable_states = length(A) - rank(Co)

%% 3.5 Design a PID controller stabilizing the TF
disp('3.5 Designing the PID controller stabilizing the TF')

G_min = minreal(G);


[num_g, den_g] = tfdata(G_min, 'v');

% Koefficienter i G_min(s) = (b1*s) / (s^3 + a2*s^2 + a1*s + a0)
% DETTA PLOCKAR BARA UT NUMMER FRÅN G
b1 = num_g(3); % -90.03
a2 = den_g(2); % 475
a1 = den_g(3); % -62.02
a0 = den_g(4); % -1.537e4

%väljer roliga poler typ


%what rise time we want
tr_risetime = 0.25;

%Zeta = undampened rise time should be between 0 < Zeta < 1 (KOLLA BOKEN)
Zeta = 0.8;
%Omega_n = Undampened natural frequency
Omega_n = (pi - acos(Zeta)) / (tr_risetime * sqrt(1 - Zeta^2));

p1 = -Zeta*Omega_n + 1j*Omega_n*sqrt(1 - Zeta^2);
p2 = -Zeta*Omega_n - 1j*Omega_n*sqrt(1 - Zeta^2);
p3 = -475.0690;



%Bilda vårat ROLIGA tredje grads polynom av polerna som vi valt
%s^3 + alpha2*s^2 + alpha1*s + alpha0
P_des = poly([p1, p2, p3]); %bildar (s-p1)(s-p2)(s-p3)
alpha2 = P_des(2);
alpha1 = P_des(3);
alpha0 = P_des(4);

% 3. Lös ut Kp, Ki och Kd
Kd_val = (alpha2 - a2) / b1;
Kp_val = (alpha1 - a1) / b1;
Ki_val = (alpha0 - a0) / b1;

%% 3.6 Model the effect of disturbing the robot
disp('3.6 Modelling the effect of disturbing the robot')

Beta_d = [Beta(:,1), [l_b; l_w]];
Bd_sub = T \ Beta_d;
Bd = [0,           0;
    Bd_sub(1,1), Bd_sub(1,2);
    0,           0;
    Bd_sub(2,1), Bd_sub(2,2)];

Cf = eye(4);
D_bd = zeros(4, 2);

%% 3.7 Check if everything is working as it should be
disp('3.7 Checking if everything is working as it should be')

% Simulate LabA_LinearizedBot
%simOut = sim('LabA_LinearizedBot');

% % Closed-loop step/impulse check
% figure('Name', '3.7 Closed-Loop Check');
% subplot(2,1,1);
% step(T_closed);
% title('Closed-Loop Step Response (T\_closed)');
% grid on;

% subplot(2,1,2);
% impulse(feedback(G, C_pid));
% title('Disturbance-to-Output Impulse Response');
% grid on;

%% 3.8 Convert the controller to the discrete domain
disp('3.8 Converting the controller to the discrete domain')

C_cont = pid(Kp_val, Ki_val, Kd_val);
T_cl = feedback(C_cont * G_min, 1);
T_cl_stepinfo = feedback(C_cont * G(1), 1);
%stepinfo(T_cl_stepinfo)
%step(T_cl_stepinfo)
wb = bandwidth(T_cl); % Bandwidth in rad/s

samplingstime = 2*pi / (20 * wb);

% Automate plots for figures (adapted from Section 9.3)
%close all;

%open_system('LabA_LinearizedBotVsSimulator');
%saveas(get_param('LabA_LinearizedBotVsSimulator', 'Handle'), 'LabA_LinearizedBotVsSimulator_Simulink_diagram.eps');


%print('-sLabA_LinearizedBotVsSimulator', '-depsc2', '-r300', 'LabA_LinearizedBotVsSimulator_Simulink_diagram.eps');

%sim('LabA_LinearizedBotVsSimulator');
%close_system('LabA_LinearizedBotVsSimulator', 0);

% Replace figure(1) .. figure(4) with this single combined figure:
%figCombined = figure('Name', 'LabA_LinearizedBot_All');
%tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

%nexttile;
%plot(theta_b.time, theta_b.signals.values * 180 / pi);
%title('\theta_b'); xlabel('time'); ylabel('degrees');
%legend('Balancing Robot Simulation', 'Linearized Balancing Robot', 'Location', 'northeast')
%grid on;


%nexttile;
%plot(v_m.time, v_m.signals.values);
%title('v_m'); xlabel('time'); ylabel('Volt');
%legend('Balancing Robot Simulation', 'Linearized Balancing Robot', 'Location', 'northeast')
%grid on;

%set(figCombined, 'Units', 'centimeters', 'Position', [1 1 20 12]);
%set(figCombined, 'PaperPositionMode', 'auto');
%print(figCombined, '-depsc2', '-r300', 'LabA_LinearizedBotVsSimulator_Descrete_Simulink_all.eps');


