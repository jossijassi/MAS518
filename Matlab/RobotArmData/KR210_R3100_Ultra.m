%% ========================================================================
%  ROBOT ARM DATA: KUKA KR210 R3100 Ultra
%  ========================================================================
%  Template for robot data scripts used by RobotArm_model.
%  Run from the MAS518/Matlab folder (called from the model workspace).
%
%  To make a new robot:
%    1. Copy this file to RobotArmData/<RobotName>.m
%    2. Change CAD_FOLDER to the robot's folder in CAD/RobotArms
%    3. Fill in the numbers for each link
%    4. Keep struct names and field names unchanged (the model uses them)
%
%  Units:
%    Position vectors  [mm]      Cartesian vector, local origin -> connection
%    Rotations         [deg]     XYZ rotation, local origin -> connection
%    Mass              [g]
%    Mass center       [mm]
%    Inertia           [g*mm^2]  Primary = [Ixx Iyy Izz], Secondary = [Iyz Izx Ixy]
%  ========================================================================

%% CAD location
CAD_FOLDER = 'KR210_R3100_Ultra_CAD';
vis = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'CAD', 'RobotArms', CAD_FOLDER, '3D_visuals');

%% ------------------------------------------------------------------------
%  Mass property estimation
%  ------------------------------------------------------------------------
m_tot = 1154;%kg total mass of robot
m_rate = 210;%kg rated payload
m_max = 260;%kg maximum payload
g = 9.81;%m/s^2


m_B2A1 = 72.9;%kg
m_B1B2 = m_B2A1;%kg
m_A1A2 = m_B2A1;%kg
m_A3A4 = 8.8;%kg
m_A2A3 = m_A3A4;%kg
m_A4TP = m_A3A4/2;%kg
m_remain = m_tot - m_B1B2 - m_B2A1 - m_A1A2-m_A2A3-m_A3A4-m_A4TP;%kg

B2_m_percent = 40;%
A1_m_percent = 20;%
A2_m_percent = A1_m_percent/2;
A3_m_percent = 5;%
A4_m_percent = A3_m_percent/2;
TA_m_percent = A4_m_percent/2;
B1_m_percent = 100 - (B2_m_percent + A1_m_percent + A2_m_percent + A3_m_percent + A4_m_percent + TA_m_percent);
massPercentages = [B1_m_percent, B2_m_percent, A1_m_percent, A2_m_percent, A3_m_percent, A4_m_percent, TA_m_percent];
componentMasses = m_remain * massPercentages / 100;

componentNames = {'B1','B2','A1','A2','A3','A4','TA'};
massTable = table(componentNames', massPercentages', componentMasses', ...
    'VariableNames', {'Component','Percentage','MassKg'});
disp(massTable)

%% ------------------------------------------------------------------------
%  Base1
%  ------------------------------------------------------------------------
Base1.Filepath          = fullfile(vis, 'Base1.STL');

Base1.B1_B2_C           = [0, 0, 255.600];      % [mm]  -> Base2 connection
Base1.B1_B2_R           = [0, 0, 0];            % [deg] -> Base2 connection

Base1.Mass              = componentMasses(1)*1000;            % [g]
Base1.Mass_center       = [-165.66, 0.63, 150.61];                          % [mm]
Base1.Primary_inertia   = [3776108904.02, 7732300973.47, 10005317084.34];   % [g*mm^2]
Base1.Secondary_inertia = [29487923.00, 763143957.09, -8671059.56];         % [g*mm^2]


%% ------------------------------------------------------------------------
%  Base2
%  ------------------------------------------------------------------------
Base2.Filepath          = fullfile(vis, 'Base2.STL');

Base2.B2_A1_C           = [350.000, 10.000, 449.400];     % [mm]  -> Arm1 connection
Base2.B2_A1_R           = [90, 0, 0];                     % [deg] -> Arm1 connection

Base2.B2_DH_C           = [-446.956, -220.000, 379.675];  % [mm]  -> DH connection
Base2.B2_DH_R           = [90, 0, 0];                     % [deg] -> DH connection

Base2.Mass              = componentMasses(2)*1000;             % [g]
Base2.Mass_center       = [-4.68, 20.14, 262.77];                           % [mm]
Base2.Primary_inertia   = [3339830756.77, 6933272125.92, 5844096120.01];    % [g*mm^2]
Base2.Secondary_inertia = [-737464825.54, -548811313.48, -293257320.78];    % [g*mm^2]

Base2.MCMB1B2            = [-175.000, 0, 376.250];                        % [mm]
Base2.MCMB2A1            = [350.000, 127.750, 449.400];                        % [mm]


%% ------------------------------------------------------------------------
%  Arm1
%  ------------------------------------------------------------------------
Arm1.Filepath           = fullfile(vis, 'Arm1.STL');

Arm1.A1_A2_C            = [1350.000, 0, 188.000];   % [mm]  -> Arm2 connection
Arm1.A1_A2_R            = [0, 0, 0];                % [deg] -> Arm2 connection

Arm1.A1_SR           = 100;                      % [mm] -> Arm1 stick figure raduis

Arm1.A1_DR_C            = [0, 200.000, 219.500];    % [mm]  -> DR connection
Arm1.A1_DR_R            = [0, 0, 0];                % [deg] -> DR connection

Arm1.Mass               = componentMasses(3)*1000;            % [g]
Arm1.Mass_center        = [525.27, -5.87, 256.75];                          % [mm]
Arm1.Primary_inertia    = [2057199189.00, 24259381593.21, 24012127353.86];  % [g*mm^2]
Arm1.Secondary_inertia  = [45239706.22, -2243632326.00, 11402481.22];       % [g*mm^2]


%% ------------------------------------------------------------------------
%  Arm2
%  ------------------------------------------------------------------------
Arm2.Filepath           = fullfile(vis, 'Arm2.STL');

Arm2.A2_A3_C            = [962.000, -41.000, -178.000];  % [mm]  -> Arm3 connection
Arm2.A2_A3_R            = [0, 90, 0];                    % [deg] -> Arm3 connection

Arm2.A2_SR           = 100;                      % [mm] -> Arm2 stick figure raduis

Arm2.Mass               = componentMasses(4)*1000;             % [g]
Arm2.Mass_center        = [231.36, -24.38, -181.24];                        % [mm]
Arm2.Primary_inertia    = [1163525493.35, 11222627805.56, 11070859731.05];  % [g*mm^2]
Arm2.Secondary_inertia  = [219258203.45, -188217770.39, 3439758.85];        % [g*mm^2]

Arm2.MCMA3A4            = [-318.75, 44, -178];                        % [mm]
Arm2.MCMA2A3            = [-318.75, -123.5, -178];                        % [mm]
Arm2.MCMA1A2            = [0, 0, -353.750];                        % [mm]


%% ------------------------------------------------------------------------
%  Arm3
%  ------------------------------------------------------------------------
Arm3.Filepath           = fullfile(vis, 'Arm3.STL');

Arm3.A3_A4_C            = [44.500, 0, 438.000];  % [mm]  -> Arm4 connection
Arm3.A3_A4_R            = [0, -90, 0];           % [deg] -> Arm4 connection

Arm3.A3_SR           = 50;                      % [mm] -> Arm3 stick figure raduis

Arm3.Mass               = componentMasses(5)*1000;             % [g]
Arm3.Mass_center        = [0.40, -0.02, 155.73];                            % [mm]
Arm3.Primary_inertia    = [216022238.96, 215518787.78, 67004350.56];        % [g*mm^2]
Arm3.Secondary_inertia  = [-112.11, -1554280.33, -17878.70];                % [g*mm^2]


%% ------------------------------------------------------------------------
%  Arm4
%  ------------------------------------------------------------------------
Arm4.Filepath           = fullfile(vis, 'Arm4.STL');

Arm4.A4_TA_C            = [213.000, 0, 44.500];  % [mm]  -> ToolArm connection
Arm4.A4_TA_R            = [0, 90, 0];            % [deg] -> ToolArm connection

Arm4.A4_SR           = 50;                      % [mm] -> Arm4 stick figure raduis

Arm4.Mass               = componentMasses(6)*1000;             % [g]
Arm4.Mass_center        = [54.31, -0.02, 6.66];                             % [mm]
Arm4.Primary_inertia    = [119562728.24, 175956808.52, 118759976.55];       % [g*mm^2]
Arm4.Secondary_inertia  = [18828.03, -27147617.91, -14688.22];              % [g*mm^2]

Arm4.MCMA4TA            = [0, 0, -67.500];                        % [mm]



%% ------------------------------------------------------------------------
%  ToolArm
%  ------------------------------------------------------------------------
ToolArm.Filepath          = fullfile(vis, 'ToolArm.STL');

ToolArm.TA_T_C            = [0, 0, 27.000];     % [mm]  -> Tool connection
ToolArm.TA_T_R            = [0, 0, 0];          % [deg] -> Tool connection

ToolArm.TA_SR           = 70;                      % [mm] -> ToolArm stick figure raduis

ToolArm.Mass              = componentMasses(7)*1000;             % [g]
ToolArm.Mass_center       = [-0.03, 0.04, 12.43];                           % [mm]
ToolArm.Primary_inertia   = [1842980.25, 1839897.67, 3601270.42];           % [g*mm^2]
ToolArm.Secondary_inertia = [32.25, -163.28, 79.70];                        % [g*mm^2]

%% ------------------------------------------------------------------------
%  Revolute Joint Base1-Base2
%  ------------------------------------------------------------------------
R_B1B2.tau_c              = 1; %[s]
R_B1B2.theta_Kp           = 1e4; %[1/s]
R_B1B2.theta_Ki           = 0; %[1/s]
R_B1B2.theta_Kd           = 0; %[1/s]
R_B1B2.omega_Kp           = 1e3; %[N*m*s/rad]
R_B1B2.omega_Ki           = 1e3; %[N*m*s/rad]
R_B1B2.omega_Kd           = 0; %[N*m*s/rad]
R_B1B2.omega_max          = deg2rad(105); %[rad/s]
%% ------------------------------------------------------------------------
%  Revolute Joint Base2-Arm1
%  ------------------------------------------------------------------------
R_B2A1.tau_c              = 1; %[s]
R_B2A1.E_max              = 1; %[N*m]
R_B2A1.theta_Kp           = 1; %[1/s]
R_B2A1.theta_Ki           = 1; %[1/s]
R_B2A1.theta_Kd           = 1; %[1/s]
R_B2A1.omega_Kp           = 1; %[N*m*s/rad]
R_B2A1.omega_Ki           = 1; %[N*m*s/rad]
R_B2A1.omega_Kd           = 1; %[N*m*s/rad]
R_B2A1.omega_max          = deg2rad(101); %[rad/s]
%% ------------------------------------------------------------------------
%  Revolute Joint Arm1-Arm2
%  ------------------------------------------------------------------------
R_A1A2.tau_c              = 1; %[s]
R_A1A2.E_max            = 1; %[N*m]
R_A1A2.theta_Kp           = 1; %[1/s]
R_A1A2.theta_Ki           = 1; %[1/s]
R_A1A2.theta_Kd           = 1; %[1/s]
R_A1A2.omega_Kp           = 1; %[N*m*s/rad]
R_A1A2.omega_Ki           = 1; %[N*m*s/rad]
R_A1A2.omega_Kd           = 1; %[N*m*s/rad]
R_A1A2.omega_max          = deg2rad(107); %[rad/s]
%% ------------------------------------------------------------------------
%  Revolute Joint Arm2-Arm3
%  ------------------------------------------------------------------------
R_A2A3.tau_c              = 1; %[s]
R_A2A3.E_max            = 1; %[N*m]
R_A2A3.theta_Kp           = 1; %[1/s]
R_A2A3.theta_Ki           = 1; %[1/s]
R_A2A3.theta_Kd           = 1; %[1/s]
R_A2A3.omega_Kp           = 1; %[N*m*s/rad]
R_A2A3.omega_Ki           = 1; %[N*m*s/rad]
R_A2A3.omega_Kd           = 1; %[N*m*s/rad]
R_A2A3.omega_max          = deg2rad(136); %[rad/s]
%% ------------------------------------------------------------------------
%  Revolute Joint Arm3-Arm4
%  ------------------------------------------------------------------------
R_A3A4.tau_c              = 1; %[s]
R_A3A4.tau_max            = 1; %[N*m]
R_A3A4.theta_Kp           = 1; %[1/s]
R_A3A4.theta_Ki           = 1; %[1/s]
R_A3A4.theta_Kd           = 1; %[1/s]
R_A3A4.omega_Kp           = 1; %[N*m*s/rad]
R_A3A4.omega_Ki           = 1; %[N*m*s/rad]
R_A3A4.omega_Kd           = 1; %[N*m*s/rad]
R_A3A4.omega_max          = deg2rad(129); %[rad/s]
%% ------------------------------------------------------------------------
%  Revolute Joint Arm4-ToolArm
%  ------------------------------------------------------------------------
R_A4TA.tau_c              = 1; %[s]
R_A4TA.tau_max            = 1; %[N*m]
R_A4TA.theta_Kp           = 1; %[1/s]
R_A4TA.theta_Ki           = 1; %[1/s]
R_A4TA.theta_Kd           = 1; %[1/s]
R_A4TA.omega_Kp           = 1; %[N*m*s/rad]
R_A4TA.omega_Ki           = 1; %[N*m*s/rad]
R_A4TA.omega_Kd           = 1; %[N*m*s/rad]
R_A4TA.omega_max          = deg2rad(206); %[rad/s]

%% Check that all geometry files exist
links = {Base1, Base2, Arm1, Arm2, Arm3, Arm4, ToolArm};
for k = 1:numel(links)
    assert(isfile(links{k}.Filepath), 'Missing geometry file: %s', links{k}.Filepath);
end
clear links k

% A4_Torque = Arm4.A4_TA_C(1)/1e3 *(m_rate+componentMasses(7))*g;%Nm
% A2_Torque = (((Arm2.A2_A3_C(1)+Arm3.A3_A4_C(3)+Arm4.A4_TA_C(1))/1e3 *(m_rate+componentMasses(7)+componentMasses(6))*g)+((Arm2.A2_A3_C(1)+Arm3.A3_A4_C(3)/2)/1e3 *componentMasses(5)*g) +((Arm2.A2_A3_C(1)/2)/1e3 *componentMasses(4)*g));%Nm
% A1_Torque = (((Arm1.A1_A2_C(1)+Arm2.A2_A3_C(1)+Arm3.A3_A4_C(3)+Arm4.A4_TA_C(1))/1e3 *(m_rate+componentMasses(7)+componentMasses(6))*g)+ ((Arm1.A1_A2_C(1)+Arm2.A2_A3_C(1)+Arm3.A3_A4_C(3)/2)/1e3 *componentMasses(5)*g)+((Arm1.A1_A2_C(1)+Arm2.A2_A3_C(1)/2)/1e3 *componentMasses(4)*g)+((Arm1.A1_A2_C(1)/2)/1e3 *componentMasses(3)*g))+((Arm1.A1_A2_C(1)+Arm2.A2_A3_C(1)+Arm3.A3_A4_C(3))/1e3*m)                                  ;%Nm
l1 = Arm4.A4_TA_C(1)/1e3;
l2 = Arm3.A3_A4_C(3)/1e3;
l3 = Arm2.A2_A3_C(1)/1e3;
l4 = Arm1.A1_A2_C(1)/1e3;
l5 = l1+l2+l3;
l6 = l1/2+l2+l3;
l7 = l2/2+l3;
Fl = m_rate*g;
G_A5 = componentMasses(7)*g;
G_A4 = componentMasses(6)*g;
G_A3 = componentMasses(5)*g;
G_A2 = componentMasses(4)*g;
G_A1 = componentMasses(3)*g;
G_A4TA = m_A4TP*g;
G_A3A4 = m_A3A4*g;
G_A2A3 = m_A2A3*g;
G_A1A2 = m_A1A2*g;
FE = Fl+G_A5+G_A4TA;
G_A2Motor = G_A3A4+G_A2A3+G_A1A2;

A4_Torque = FE*l1+G_A4*l1/2;
A2_Torque = FE*l5+G_A4*l6+G_A3*l7+G_A2*l3/2;
A1_Torque = FE*(l5+l4)+G_A4*(l6+l4)+G_A3*(l7+l4)+G_A2*(l3/2+l4)+G_A1*l4/2+G_A2Motor*l4;



A4_Effect = A4_Torque * R_A3A4.omega_max /1e3;%KW 
A2_Effect = A2_Torque * R_A1A2.omega_max /1e3;%KW
A1_Effect = A1_Torque * R_B2A1.omega_max /1e3;%KW

jointNames = {'B2A1', 'A1A2', 'A3A4'};
jointTorque = [A1_Torque, A2_Torque, A4_Torque];
jointEffects = [A1_Effect, A2_Effect, A4_Effect];
MotorEstimateTable = table(jointNames', jointEffects',jointTorque','VariableNames', {'Joint','Effect[KW]','Torque[Nm]'});
disp(MotorEstimateTable)

Fl_max = m_max*g;
FE_max = Fl_max+G_A5+G_A4TA;
A4_max_Torque = FE_max*l1+G_A4*l1/2;
A2_max_Torque = FE_max*l5+G_A4*l6+G_A3*l7+G_A2*l3/2;
A1_max_Torque = FE_max*(l5+l4)+G_A4*(l6+l4)+G_A3*(l7+l4)+G_A2*(l3/2+l4)+G_A1*l4/2+G_A2Motor*l4;
jointMaxTorque = [A1_max_Torque, A2_max_Torque, A4_max_Torque];
R_B2A1.T_max            = A1_max_Torque; %[Nm]
R_A1A2.T_max            = A1_max_Torque; %[Nm]
R_B1B2.T_max            = A1_max_Torque; %[Nm]
R_A2A3.T_max            = A4_max_Torque; %[Nm]
R_A3A4.T_max            = A4_max_Torque; %[Nm]
R_A4TA.T_max            = A4_max_Torque/2; %[Nm]

R_B1B2.E_max              = A1_Torque*R_B1B2.omega_max; %[w]
R_B2A1.E_max              = A1_Torque*R_B2A1.omega_max; %[w]
R_A1A2.E_max              = A1_Torque*R_A1A2.omega_max; %[w]
R_A2A3.E_max              = A4_Torque*R_A2A3.omega_max; %[w]
R_A3A4.E_max              = A4_Torque*R_A3A4.omega_max; %[w]
R_A4TA.E_max              = A4_Torque*R_A4TA.omega_max/2; %[w]