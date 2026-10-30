clc; clear; close all;

m_tot = 1145;%kg total mass of robot
m_rate = 210;%kg rated payload

B2_m_percent = 40;%
A1_m_percent = 25;%
A2_m_percent = A1_m_percent/2;
A3_m_percent = 5;%
A4_m_percent = A3_m_percent/2;
TA_m_percent = A4_m_percent/2;
B1_m_percent = 100 - (B2_m_percent + A1_m_percent + A2_m_percent + A3_m_percent + A4_m_percent + TA_m_percent);
massPercentages = [B1_m_percent, B2_m_percent, A1_m_percent, A2_m_percent, A3_m_percent, A4_m_percent, TA_m_percent];
componentMasses = m_tot * massPercentages / 100;

componentNames = {'B1','B2','A1','A2','A3','A4','TA'};
massTable = table(componentNames', massPercentages', componentMasses', ...
    'VariableNames', {'Component','Percentage','MassKg'});
disp(massTable)

A4_Effect = A4_load_l*