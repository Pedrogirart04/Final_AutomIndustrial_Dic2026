%% ========================================================================
%  TP FINAL AUTOMACIÓN INDUSTRIAL - PARTE 1
%  Modelo cinemático del DOBOT Magician E6 (parámetros DH modificados, Craig)
%
%  Toolboxes necesarios:
%    - Robotics Toolbox for MATLAB (Peter Corke, RTB 10.x)  -> SerialLink, RevoluteMDH
%    - (más adelante) Symbolic Math Toolbox (MathWorks)    -> modelo simbólico
%
%  Unidades: metros y radianes (lo que espera el toolbox de Corke).
%  Medidas tomadas del manual de usuario, Fig. 5.1 (pág. 16).
%  ========================================================================
clear; clc; close all;

%% 0) Chequeo rápido del toolbox -----------------------------------------
% Si tenés también el Robotics System Toolbox de MathWorks, algunas funciones
% (rotx, roty, transl...) tienen el mismo nombre. Verificá que gane la de Corke:
if ~exist('SerialLink', 'class') && ~exist('SerialLink', 'file')
    error('No encuentro SerialLink: instalá/agregá al path el Robotics Toolbox de Corke.');
end
% which rotx -all   % <- descomentá si querés ver qué versión de rotx se usa

%% 1) Medidas geométricas del robot [m] -----------------------------------
L0 = 0.167;   % base (piso de la base) -> eje de J2 (hombro)
L1 = 0.189;   % brazo superior: eje J2 -> eje J3
L2 = 0.160;   % antebrazo:      eje J3 -> eje J4
D4 = 0.086;   % desplazamiento lateral total a lo largo de los ejes J2/J3/J4
D5 = 0.101;   % eje J4 -> eje J6 (medido sobre el eje J5)
D6 = 0.065;   % eje J5 -> cara de la brida (medido sobre el eje J6)
LV = 0.000;   % largo de la ventosa de vacío  <-- COMPLETAR cuando la midamos

%% 2) Tabla DH modificada (convención de Craig, como pide la cátedra) ----
%  Fila i:  alpha_{i-1}   a_{i-1}   d_i   offset de theta_i
%  Los offsets hacen que q = [0 0 0 0 0 0] sea la postura HOME del manual
%  (brazo vertical, Fig. 4.4).
%
%   i | alpha_{i-1} | a_{i-1} | d_i | theta offset
%   1 |     0       |   0     |  0  |    0
%   2 |   -90°      |   0     |  0  |  -90°
%   3 |     0       |   L1    |  0  |    0
%   4 |     0       |   L2    |  D4 |  +90°
%   5 |   +90°      |   0     |  D5 |    0
%   6 |   -90°      |   0     |  0  |    0
%
%  La altura L0 va en la transformación de BASE (convención d1 = 0)
%  y D6 + LV van en la transformación de TOOL (convención d6 = 0).

% Límites articulares del manual (Apéndice, especificaciones técnicas)
qlim_deg = [-360 360;   % J1
            -135 135;   % J2
            -154 154;   % J3
            -160 160;   % J4
            -173 173;   % J5
            -360 360];  % J6
qlim = deg2rad(qlim_deg);

L(1) = RevoluteMDH('alpha', 0,     'a', 0,  'd', 0,  'offset', 0,     'qlim', qlim(1,:));
L(2) = RevoluteMDH('alpha', -pi/2, 'a', 0,  'd', 0,  'offset', -pi/2, 'qlim', qlim(2,:));
L(3) = RevoluteMDH('alpha', 0,     'a', L1, 'd', 0,  'offset', 0,     'qlim', qlim(3,:));
L(4) = RevoluteMDH('alpha', 0,     'a', L2, 'd', D4, 'offset', pi/2,  'qlim', qlim(4,:));
L(5) = RevoluteMDH('alpha', pi/2,  'a', 0,  'd', D5, 'offset', 0,     'qlim', qlim(5,:));
L(6) = RevoluteMDH('alpha', -pi/2, 'a', 0,  'd', 0,  'offset', 0,     'qlim', qlim(6,:));

%% 3) Armado del robot -----------------------------------------------------
E6 = SerialLink(L, 'name', 'Dobot E6');
E6.base = transl(0, 0, L0);          % sistema {0} a la altura del hombro
E6.tool = transl(0, 0, D6 + LV);     % brida + ventosa sobre el eje z6

%% 4) Verificaciones del modelo -------------------------------------------
q_home = zeros(1,6);

% (a) HOME: brazo vertical. Esperado (con LV = 0):
%     TCP en (0, D4+D6, L0+L1+L2+D5) = (0, 0.151, 0.617) m
%     y la ventosa apuntando "de costado" (z del tool = +Y)
T_home = E6.fkine(q_home);
fprintf('HOME -> TCP = [%.3f  %.3f  %.3f] m\n', T_home.t);
disp('HOME -> orientación del tool (R):'); disp(round(T_home.R, 3));

% (b) Brazo horizontal (J2 = 90°): el alcance en X debe dar L1+L2+D5 = 0.450 m,
%     que coincide con el radio máximo de trabajo del manual (R450).
q_horiz = [0 pi/2 0 0 0 0];
T_horiz = E6.fkine(q_horiz);
fprintf('J2=90° -> TCP = [%.3f  %.3f  %.3f] m  (esperado X = 0.450)\n', T_horiz.t);

%% 5) Visualización --------------------------------------------------------
E6.display();                                          % imprime la tabla DH
figure;
E6.plot(q_home, 'workspace', [-0.6 0.6 -0.6 0.6 0 0.9], 'jointdiam', 1.5);
title('Dobot Magician E6 - postura HOME');

% Para mover las articulaciones con sliders y ver cómo responde el modelo:
E6.teach(q_home);