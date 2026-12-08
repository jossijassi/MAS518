%% ========================================================================
%  ROBOT ARM DATA: KUKA KR210 R3100 Ultra
%  ========================================================================
%  Robot data script used by RobotArm_model.
%  Run from the MAS518/Matlab folder (called from the model workspace).
%
%  To make a new robot:
%    1. Copy this file to RobotArmData/<RobotName>.m
%    2. Fill in section 1 (datasheet inputs) and section 2 (CAD data)
%    3. Sections 3-5 are computed - normally no edits needed
%    4. Keep struct names and field names unchanged (the model uses them)
%
%  Units:
%    Position vectors  [mm]      Cartesian vector, local origin -> connection
%    Rotations         [deg]     XYZ rotation, local origin -> connection
%    Mass              [g]
%    Mass center       [mm]
%    Inertia           [g*mm^2]  Primary = [Ixx Iyy Izz], Secondary = [Iyz Izx Ixy]
%  ========================================================================


%% ========================================================================
%  1. DATASHEET INPUTS  (fill in)
%  ========================================================================

% --- CAD location ---------------------------------------------------------
CAD_FOLDER = 'KR210_R3100_Ultra_CAD';

% --- Robot masses ---------------------------------------------------------
m_tot  = 1154;      % [kg]   total robot mass
m_rate = 210;       % [kg]   rated payload
m_max  = 260;       % [kg]   maximum payload
g      = 9.81;      % [m/s^2]

% --- Motor mass estimates [kg] -------------------------------------------
m_B1B2 = 72.9;        % axis 1 motor
m_B2A1 = m_B1B2;      % axis 2 motor
m_A1A2 = m_B1B2;      % axis 3 motor
m_A2A3 = 8.8;         % axis 4 motor
m_A3A4 = m_A2A3;      % axis 5 motor
m_A4TP = m_A2A3/2;    % axis 6 motor

% --- Structure mass distribution [%] (remaining mass after motors) -------
%     B1 gets whatever is left so the sum is 100 %
pct.B2 = 40;
pct.A1 = 20;
pct.A2 = pct.A1/2;
pct.A3 = 5;
pct.A4 = pct.A3/2;
pct.TA = pct.A4/2;

% --- Joint max speeds [deg/s] --------------------------------------------
omega_max_deg.B1B2 = 105;   % axis 1
omega_max_deg.B2A1 = 101;   % axis 2
omega_max_deg.A1A2 = 107;   % axis 3
omega_max_deg.A2A3 = 136;   % axis 4
omega_max_deg.A3A4 = 129;   % axis 5
omega_max_deg.A4TA = 206;   % axis 6

% --- Joint controller parameters (shared by all joints) ------------------
%     Override per joint in section 4 if needed
jointCtrl.tau_c    = 1;     % [s]
jointCtrl.theta_Kp = 1e4;   % [1/s]
jointCtrl.theta_Ki = 0;     % [1/s]
jointCtrl.theta_Kd = 0;     % [1/s]
jointCtrl.omega_Kp = 1e3;   % [N*m*s/rad]
jointCtrl.omega_Ki = 1e3;   % [N*m*s/rad]
jointCtrl.omega_Kd = 0;     % [N*m*s/rad]


%% ========================================================================
%  Link mass distribution  (computed - needed by section 2)
%  ========================================================================
m_motors = m_B1B2 + m_B2A1 + m_A1A2 + m_A2A3 + m_A3A4 + m_A4TP;   % [kg]
m_remain = m_tot - m_motors;                                         % [kg]

pct.B1 = 100 - (pct.B2 + pct.A1 + pct.A2 + pct.A3 + pct.A4 + pct.TA);

componentNames  = {'B1','B2','A1','A2','A3','A4','TA'};
massPercentages = [pct.B1, pct.B2, pct.A1, pct.A2, pct.A3, pct.A4, pct.TA];
componentMasses = m_remain * massPercentages / 100;                  % [kg]
linkMass = cell2struct(num2cell(componentMasses), componentNames, 2); % [kg] e.g. linkMass.A1

disp(table(componentNames', massPercentages', componentMasses', ...
    'VariableNames', {'Component','Percentage','MassKg'}))


%% ========================================================================
%  2. LINK DATA FROM CAD  (fill in)
%  ========================================================================
vis = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'CAD', 'RobotArms', CAD_FOLDER, '3D_visuals');

% --- Base1 ----------------------------------------------------------------
Base1.Filepath          = fullfile(vis, 'Base1.STL');
Base1.B1_B2_C           = [0, 0, 255.600];                                  % [mm]  -> Base2
Base1.B1_B2_R           = [0, 0, 0];                                        % [deg] -> Base2
Base1.Mass              = linkMass.B1*1000;                                 % [g]
Base1.Mass_center       = [-165.66, 0.63, 150.61];                          % [mm]
Base1.Primary_inertia   = [3776108904.02, 7732300973.47, 10005317084.34];   % [g*mm^2]
Base1.Secondary_inertia = [29487923.00, 763143957.09, -8671059.56];         % [g*mm^2]

% --- Base2 ----------------------------------------------------------------
Base2.Filepath          = fullfile(vis, 'Base2.STL');
Base2.B2_A1_C           = [350.000, 10.000, 449.400];                       % [mm]  -> Arm1
Base2.B2_A1_R           = [90, 0, 0];                                       % [deg] -> Arm1
Base2.B2_DH_C           = [-446.956, -220.000, 379.675];                    % [mm]  -> DH
Base2.B2_DH_R           = [90, 0, 0];                                       % [deg] -> DH
Base2.MCMB1B2           = [-175.000, 0, 376.250];                           % [mm]  motor B1B2 mass center
Base2.MCMB2A1           = [350.000, 127.750, 449.400];                      % [mm]  motor B2A1 mass center
Base2.Mass              = linkMass.B2*1000;                                 % [g]
Base2.Mass_center       = [-4.68, 20.14, 262.77];                           % [mm]
Base2.Primary_inertia   = [3339830756.77, 6933272125.92, 5844096120.01];    % [g*mm^2]
Base2.Secondary_inertia = [-737464825.54, -548811313.48, -293257320.78];    % [g*mm^2]

% --- Arm1 -----------------------------------------------------------------
Arm1.Filepath           = fullfile(vis, 'Arm1.STL');
Arm1.A1_A2_C            = [1350.000, 0, 188.000];                           % [mm]  -> Arm2
Arm1.A1_A2_R            = [0, 0, 0];                                        % [deg] -> Arm2
Arm1.A1_DR_C            = [0, 200.000, 219.500];                            % [mm]  -> DR
Arm1.A1_DR_R            = [0, 0, 0];                                        % [deg] -> DR
Arm1.A1_SR              = 100;                                              % [mm]  stick figure radius
Arm1.Mass               = linkMass.A1*1000;                                 % [g]
Arm1.Mass_center        = [525.27, -5.87, 256.75];                          % [mm]
Arm1.Primary_inertia    = [2057199189.00, 24259381593.21, 24012127353.86];  % [g*mm^2]
Arm1.Secondary_inertia  = [45239706.22, -2243632326.00, 11402481.22];       % [g*mm^2]

% --- Arm2 -----------------------------------------------------------------
Arm2.Filepath           = fullfile(vis, 'Arm2.STL');
Arm2.A2_A3_C            = [962.000, -41.000, -178.000];                     % [mm]  -> Arm3
Arm2.A2_A3_R            = [0, 90, 0];                                       % [deg] -> Arm3
Arm2.A2_SR              = 100;                                              % [mm]  stick figure radius
Arm2.MCMA1A2            = [0, 0, -353.750];                                 % [mm]  motor A1A2 mass center
Arm2.MCMA2A3            = [-318.75, -123.5, -178];                          % [mm]  motor A2A3 mass center
Arm2.MCMA3A4            = [-318.75, 44, -178];                              % [mm]  motor A3A4 mass center
Arm2.Mass               = linkMass.A2*1000;                                 % [g]
Arm2.Mass_center        = [231.36, -24.38, -181.24];                        % [mm]
Arm2.Primary_inertia    = [1163525493.35, 11222627805.56, 11070859731.05];  % [g*mm^2]
Arm2.Secondary_inertia  = [219258203.45, -188217770.39, 3439758.85];        % [g*mm^2]

% --- Arm3 -----------------------------------------------------------------
Arm3.Filepath           = fullfile(vis, 'Arm3.STL');
Arm3.A3_A4_C            = [44.500, 0, 438.000];                             % [mm]  -> Arm4
Arm3.A3_A4_R            = [0, -90, 0];                                      % [deg] -> Arm4
Arm3.A3_SR              = 50;                                               % [mm]  stick figure radius
Arm3.Mass               = linkMass.A3*1000;                                 % [g]
Arm3.Mass_center        = [0.40, -0.02, 155.73];                            % [mm]
Arm3.Primary_inertia    = [216022238.96, 215518787.78, 67004350.56];        % [g*mm^2]
Arm3.Secondary_inertia  = [-112.11, -1554280.33, -17878.70];                % [g*mm^2]

% --- Arm4 -----------------------------------------------------------------
Arm4.Filepath           = fullfile(vis, 'Arm4.STL');
Arm4.A4_TA_C            = [213.000, 0, 44.500];                             % [mm]  -> ToolArm
Arm4.A4_TA_R            = [0, 90, 0];                                       % [deg] -> ToolArm
Arm4.A4_SR              = 50;                                               % [mm]  stick figure radius
Arm4.MCMA4TA            = [0, 0, -67.500];                                  % [mm]  motor A4TA mass center
Arm4.Mass               = linkMass.A4*1000;                                 % [g]
Arm4.Mass_center        = [54.31, -0.02, 6.66];                             % [mm]
Arm4.Primary_inertia    = [119562728.24, 175956808.52, 118759976.55];       % [g*mm^2]
Arm4.Secondary_inertia  = [18828.03, -27147617.91, -14688.22];              % [g*mm^2]

% --- ToolArm --------------------------------------------------------------
ToolArm.Filepath          = fullfile(vis, 'ToolArm.STL');
ToolArm.TA_T_C            = [0, 0, 27.000];                                 % [mm]  -> Tool
ToolArm.TA_T_R            = [0, 0, 0];                                      % [deg] -> Tool
ToolArm.TA_SR             = 70;                                             % [mm]  stick figure radius
ToolArm.Mass              = linkMass.TA*1000;                               % [g]
ToolArm.Mass_center       = [-0.03, 0.04, 12.43];                           % [mm]
ToolArm.Primary_inertia   = [1842980.25, 1839897.67, 3601270.42];           % [g*mm^2]
ToolArm.Secondary_inertia = [32.25, -163.28, 79.70];                        % [g*mm^2]


%% ========================================================================
%  3. STATIC TORQUE / POWER ESTIMATE  (computed)
%  ========================================================================
%  Worst case: arm stretched out horizontally. Column 1 = rated payload,
%  column 2 = max payload.

% Lever arms [m]
l_A4   = Arm4.A4_TA_C(1)/1e3;      % axis 5 -> tool flange
l_A3   = Arm3.A3_A4_C(3)/1e3;
l_A2   = Arm2.A2_A3_C(1)/1e3;
l_A1   = Arm1.A1_A2_C(1)/1e3;      % axis 2 -> axis 3
l_tool = l_A4 + l_A3 + l_A2;       % axis 3 -> tool flange
l_cA4  = l_A4/2 + l_A3 + l_A2;     % axis 3 -> Arm4 CoM
l_cA3  = l_A3/2 + l_A2;            % axis 3 -> Arm3 CoM

% Weights [N]
G_A4      = linkMass.A4*g;
G_A3      = linkMass.A3*g;
G_A2      = linkMass.A2*g;
G_A1      = linkMass.A1*g;
G_motorA2 = (m_A3A4 + m_A2A3 + m_A1A2)*g;    % motors carried at axis 3
F_end     = ([m_rate, m_max] + linkMass.TA + m_A4TP)*g;   % load at flange

% Torques [Nm]
T_A4 = F_end*l_A4 + G_A4*l_A4/2;
T_A2 = F_end*l_tool + G_A4*l_cA4 + G_A3*l_cA3 + G_A2*l_A2/2;
T_A1 = F_end*(l_tool+l_A1) + G_A4*(l_cA4+l_A1) + G_A3*(l_cA3+l_A1) ...
     + G_A2*(l_A2/2+l_A1) + G_A1*l_A1/2 + G_motorA2*l_A1;


%% ========================================================================
%  4. REVOLUTE JOINTS  (computed from sections 1 and 3)
%  ========================================================================
R_B1B2 = jointCtrl;   R_B1B2.omega_max = deg2rad(omega_max_deg.B1B2);   % [rad/s]
R_B2A1 = jointCtrl;   R_B2A1.omega_max = deg2rad(omega_max_deg.B2A1);   % [rad/s]
R_A1A2 = jointCtrl;   R_A1A2.omega_max = deg2rad(omega_max_deg.A1A2);   % [rad/s]
R_A2A3 = jointCtrl;   R_A2A3.omega_max = deg2rad(omega_max_deg.A2A3);   % [rad/s]
R_A3A4 = jointCtrl;   R_A3A4.omega_max = deg2rad(omega_max_deg.A3A4);   % [rad/s]
R_A4TA = jointCtrl;   R_A4TA.omega_max = deg2rad(omega_max_deg.A4TA);   % [rad/s]

% Max torque [Nm] (max payload)
R_B1B2.T_max = T_A1(2);
R_B2A1.T_max = T_A1(2);
R_A1A2.T_max = T_A1(2);
R_A2A3.T_max = T_A4(2);
R_A3A4.T_max = T_A4(2);
R_A4TA.T_max = T_A4(2)/2;

% Max power [W] (rated payload)
R_B1B2.E_max = T_A1(1)*R_B1B2.omega_max;
R_B2A1.E_max = T_A1(1)*R_B2A1.omega_max;
R_A1A2.E_max = T_A1(1)*R_A1A2.omega_max;
R_A2A3.E_max = T_A4(1)*R_A2A3.omega_max;
R_A3A4.E_max = T_A4(1)*R_A3A4.omega_max;
R_A4TA.E_max = T_A4(1)*R_A4TA.omega_max/2;

% Motor estimate summary
jointNames  = {'B2A1'; 'A1A2'; 'A3A4'};
torqueRated = [T_A1(1); T_A2(1); T_A4(1)];
torqueMax   = [T_A1(2); T_A2(2); T_A4(2)];
omegaJoint  = [R_B2A1.omega_max; R_A1A2.omega_max; R_A3A4.omega_max];
powerRated  = torqueRated .* omegaJoint / 1e3;
disp(table(jointNames, powerRated, torqueRated, torqueMax, ...
    'VariableNames', {'Joint','Power_kW','Torque_rated_Nm','Torque_max_Nm'}))


%% ========================================================================
%  5. CHECKS
%  ========================================================================
links = {Base1, Base2, Arm1, Arm2, Arm3, Arm4, ToolArm};
for k = 1:numel(links)
    assert(isfile(links{k}.Filepath), 'Missing geometry file: %s', links{k}.Filepath);
end
assert(pct.B1 > 0, 'Mass percentages exceed 100 %%');
assert(m_remain > 0, 'Motor masses exceed total robot mass');
clear links k