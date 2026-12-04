%% ========================================================================
%  TP FINAL AUTOMACIÓN INDUSTRIAL - PARTE 1 (paso 4)
%  Modelo SIMBÓLICO del Dobot Magician E6 y análisis de sensibilidad
%  a errores en las medidas.
%
%  Toolboxes necesarios:
%    - Symbolic Math Toolbox (MathWorks) -> syms, jacobian, matlabFunction
%    - Robotics Toolbox de Corke         -> solo para validar contra E6.fkine
%
%  Requiere haber corrido antes dobot_e6_modelo.m (usa el objeto E6).
%  Unidades: metros y radianes.
%  ========================================================================
clc;
if ~exist('E6', 'var')
    run('dobot_e6_modelo.m');          % arma el modelo numérico si no está
end

%% 1) Variables simbólicas -----------------------------------------------
syms q1 q2 q3 q4 q5 q6 real            % variables articulares
syms L0 L1 L2 D4 D5 D6 LV real         % medidas genéricas del robot
q = [q1 q2 q3 q4 q5 q6];
P = [L0 L1 L2 D4 D5 D6 LV];            % vector de parámetros geométricos
nombresP = {'L0','L1','L2','D4','D5','D6','LV'};

% Valores nominales (los mismos del modelo numérico)
Pnom = [0.167 0.189 0.160 0.086 0.101 0.065 0.015];

%% 2) Misma tabla DH modificada, pero con medidas simbólicas -------------
%      alpha_{i-1}   a_{i-1}   d_i    offset theta_i
DH = [  0            0         0      0;
       -sym(pi)/2    0         0     -sym(pi)/2;
        0            L1        0      0;
        0            L2        D4     sym(pi)/2;
        sym(pi)/2    0         D5     0;
       -sym(pi)/2    0         0      0 ];

% Transformación homogénea total: base * A1 * ... * A6 * tool
T = [eye(3) [0;0;L0]; 0 0 0 1];                    % base
for i = 1:6
    T = T * mdh_sym(DH(i,1), DH(i,2), DH(i,3), q(i) + DH(i,4));
end
T = T * [eye(3) [0;0;D6+LV]; 0 0 0 1];              % tool (brida + ventosa)

p = simplify(T(1:3,4));      % posición del TCP: p = f(q, medidas)
disp('Posición simbólica del TCP:'); disp(p);

%% 3) Matrices de sensibilidad (derivadas parciales) ----------------------
% Jp = dp/dP  (3x7): cuánto se mueve el TCP por cada metro de error en una medida
% Jq = dp/dq  (3x6): cuánto se mueve el TCP por cada radián de error en un ángulo
%                    (es la parte de posición del Jacobiano del robot)
Jp = simplify(jacobian(p, P));
Jq = jacobian(p, q);

% Las paso a funciones numéricas rápidas para evaluarlas en muchas posturas
p_fun  = matlabFunction(p,  'Vars', {q, P});
Jp_fun = matlabFunction(Jp, 'Vars', {q, P});
Jq_fun = matlabFunction(Jq, 'Vars', {q, P});

%% 4) Validación: el modelo simbólico tiene que dar igual que E6.fkine ---
rng(1);
err_max = 0;
for k = 1:20
    qr = E6.qlim(:,1)' + rand(1,6) .* diff(E6.qlim,1,2)';   % postura al azar
    err_max = max(err_max, norm(p_fun(qr, Pnom) - E6.fkine(qr).t));
end
fprintf('\nDiferencia máx. simbólico vs numérico (20 posturas): %.2e m\n', err_max);

%% 5) Sensibilidad en una postura típica de PICK -------------------------
% Ventosa apuntando hacia abajo, TCP en (0.30, 0, 0.035) m respecto de la base
% (con LV = 15 mm; la brida queda a 0.05 m).
q_pick = deg2rad([-16.66 56.15 113.24 -79.40 -90.00 -106.66]);
fprintf('Postura de pick -> TCP = [%.3f %.3f %.3f] m\n', E6.fkine(q_pick).t);

dL  = 1e-3;              % error supuesto en cada medida: 1 mm
dTh = deg2rad(0.1);      % error supuesto en cada ángulo: 0.1°

Jp_pick = Jp_fun(q_pick, Pnom);
Jq_pick = Jq_fun(q_pick, Pnom);

fprintf('\nError del TCP en la postura de pick por 1 mm de error en cada medida:\n');
fprintf('  %-4s   dx[mm]   dy[mm]   dz[mm]   |dp|[mm]\n', '');
for j = 1:numel(P)
    d = Jp_pick(:,j) * dL * 1e3;
    fprintf('  %-4s  %7.3f  %7.3f  %7.3f   %7.3f\n', nombresP{j}, d, norm(d));
end

fprintf('\nError del TCP en la postura de pick por 0.1° de error en cada articulación:\n');
for j = 1:6
    d = Jq_pick(:,j) * dTh * 1e3;
    fprintf('  J%d    %7.3f  %7.3f  %7.3f   %7.3f\n', j, d, norm(d));
end

%% 6) Peor caso en todo el espacio articular -----------------------------
% Si TODAS las medidas tienen error de ±1 mm con el signo más desfavorable,
% el error por eje está acotado por sum(|Jp|)*dL. Lo evaluamos en muchas
% posturas aleatorias para ver dónde el robot es más sensible.
N = 3000;
eL  = zeros(N,1);   eTh = zeros(N,1);
eLxy = zeros(N,1);  eThxy = zeros(N,1);     % solo la parte horizontal (plano de la mesa)
for k = 1:N
    qr = E6.qlim(:,1)' + rand(1,6) .* diff(E6.qlim,1,2)';
    cotaL  = sum(abs(Jp_fun(qr, Pnom)), 2) * dL;    % peor caso por eje [x;y;z]
    cotaTh = sum(abs(Jq_fun(qr, Pnom)), 2) * dTh;
    eL(k)  = norm(cotaL);      eLxy(k)  = norm(cotaL(1:2));
    eTh(k) = norm(cotaTh);     eThxy(k) = norm(cotaTh(1:2));
end
fprintf('\nPeor caso (±1 mm en todas las medidas):  media %.2f mm, máx %.2f mm  (en XY máx %.2f mm)\n', ...
        1e3*mean(eL), 1e3*max(eL), 1e3*max(eLxy));
fprintf('Peor caso (±0.1° en todos los ángulos):  media %.2f mm, máx %.2f mm  (en XY máx %.2f mm)\n', ...
        1e3*mean(eTh), 1e3*max(eTh), 1e3*max(eThxy));

%% 6b) Tamaño mínimo del objeto a agarrar ----------------------------------
% La ventosa (diámetro d_v) tiene que apoyar ENTERA sobre la cara superior.
% Si el TCP puede caer hasta e_xy del centro, el lado mínimo es:
%       lado_min = d_v + 2 * e_xy
% Solo cuenta el error del MODELO; el de la visión se suma aparte.
d_v   = 0.035;                          % diámetro de la ventosa [m]
e_xy  = max(eLxy) + max(eThxy);         % peor caso medidas + ángulos, en el plano
fprintf('\nTamaño mínimo de la cara superior del objeto (ventosa %.0f mm):\n', 1e3*d_v);
fprintf('  solo error de medidas (±1 mm):       %.1f mm\n', 1e3*(d_v + 2*max(eLxy)));
fprintf('  medidas ±1 mm + ángulos ±0.1°:       %.1f mm\n', 1e3*(d_v + 2*e_xy));
e_vis = 0.005;                          % error supuesto de la visión [m] <-- ajustar Parte 3
fprintf('  + visión (±%.0f mm, supuesto):        %.1f mm\n', 1e3*e_vis, 1e3*(d_v + 2*(e_xy + e_vis)));

%% 7) Gráfico para el informe/presentación --------------------------------
figure;
subplot(1,2,1);
bar(categorical(nombresP, nombresP), vecnorm(Jp_pick) * dL * 1e3);
ylabel('|\Deltap| del TCP [mm]'); title('1 mm de error en cada medida (pick)');
grid on;
subplot(1,2,2);
bar(categorical({'J1','J2','J3','J4','J5','J6'}), vecnorm(Jq_pick) * dTh * 1e3);
ylabel('|\Deltap| del TCP [mm]'); title('0.1° de error en cada articulación (pick)');
grid on;

%% ------------------------------------------------------------------------
function A = mdh_sym(alpha, a, d, theta)
% Transformación de un eslabón con DH MODIFICADO (Craig):
% A = Rx(alpha_{i-1}) * Tx(a_{i-1}) * Rz(theta_i) * Tz(d_i)
ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);
A = [ ct      -st      0     a;
      st*ca    ct*ca  -sa   -sa*d;
      st*sa    ct*sa   ca    ca*d;
      0        0       0     1 ];
end