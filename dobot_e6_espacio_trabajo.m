%% ========================================================================
%  TP FINAL AUTOMACIÓN INDUSTRIAL - PARTE 1 (paso 5)
%  Límites de operación seguros y espacio de trabajo del Dobot Magician E6
%
%  Toolboxes necesarios:
%    - Symbolic Math Toolbox (MathWorks) -> genera funciones vectorizadas
%    - Robotics Toolbox de Corke         -> modelo E6 (dobot_e6_modelo.m)
%
%  Salida: figuras del espacio de trabajo + archivo limites_E6.mat con la
%  estructura "lim", que pueden usar los compañeros de la Parte 2 junto con
%  la función es_config_segura.m para chequear sus trayectorias.
%  Unidades: metros y radianes.
%  ========================================================================
clc;
if ~exist('E6', 'var')
    run('dobot_e6_modelo.m');
end

%% 1) DEFINICIÓN DE LÍMITES SEGUROS (editar acá) --------------------------
% (a) Límites articulares: los del manual con 5° de margen. J1 y J6 se
%     acotan a ±170° porque la tarea no necesita más de media vuelta y así
%     se evita enroscar cables.
lim.qmin = deg2rad([-170 -130 -149 -155 -168 -170]);
lim.qmax = deg2rad([ 170  130  149  155  168  170]);

% (b) Mesa: el robot está apoyado sobre la mesa, que es el plano z = 0.
lim.z_min_tcp   = 0.005;   % el TCP nunca más bajo que 5 mm sobre la mesa
lim.z_min_links = 0.040;   % codo y muñeca a más de 40 mm (espesor de eslabón + margen)

% (c) Alcance radial del TCP (distancia horizontal al eje de J1)
lim.r_min = 0.10;   % no entrar al cilindro sobre la base (manual 5.1) ni
                    % acercarse a la singularidad de hombro
lim.r_max = 0.42;   % alcance máx. 0.45 m: margen para no estirar el brazo
                    % del todo (singularidad de codo)

% (d) Distancia mínima a singularidades
lim.q3_sing = deg2rad(10);   % codo: brazo y antebrazo alineados si q3 = 0
lim.q5_sing = deg2rad(10);   % muñeca: ejes J4 y J6 paralelos si q5 = 0

% (e) Objetos a apilar: la altura real depende de lo que usen del taller.
%     Se deja como parámetro; el análisis se hace para 3 objetos apilados.
h_obj = 0.030;               % altura de cada objeto [m]  <-- ajustar

% (f) Mesa de corte 60 x 45 cm. El robot está al costado de uno de los
%     lados de 60 cm, a la altura de una de las esquinas (ver foto del labo).
%     Convención adoptada (verificar con DobotStudio):
%       +X: perpendicular al lado de 60 cm, desde el robot hacia la mesa
%       +Y: a lo largo del lado de 60 cm, hacia el extremo lejano de la mesa
mesa.largo = 0.60;           % a lo largo de Y [m]
mesa.ancho = 0.45;           % a lo largo de X [m]
mesa.dx    = 0.12;           % eje J1 -> borde largo (60 cm) de la mesa [m]   <-- MEDIR
mesa.dy    = 0.10;           % eje J1 -> borde corto cercano, medido en Y [m] <-- MEDIR
mesa.x = mesa.dx + [0 mesa.ancho];
mesa.y = [-mesa.dy, mesa.largo - mesa.dy];

% (g) Ventosa
lim.d_ventosa = 0.035;       % diámetro de la ventosa [m]

%% 2) Funciones vectorizadas del modelo -----------------------------------
% Se arma la cadena DH con las medidas numéricas y se guardan las alturas
% de los orígenes intermedios (codo, muñeca) para chequear choques con la mesa.
syms q1 q2 q3 q4 q5 q6 real
qs = [q1 q2 q3 q4 q5 q6];
Lg = struct('L0',0.167,'L1',0.189,'L2',0.160,'D4',0.086,'D5',0.101,'D6',0.065,'LV',0.015);
DH = [  0          0      0       0;
       -sym(pi)/2  0      0      -sym(pi)/2;
        0          Lg.L1  0       0;
        0          Lg.L2  Lg.D4   sym(pi)/2;
        sym(pi)/2  0      Lg.D5   0;
       -sym(pi)/2  0      0       0 ];
T  = [eye(3) [0;0;Lg.L0]; 0 0 0 1];
Oz = sym(zeros(1,6));
for i = 1:6
    T = T * mdh_sym(DH(i,1), DH(i,2), DH(i,3), qs(i) + DH(i,4));
    Oz(i) = T(3,4);                                  % altura del origen {i}
end
zBrida = T(3,:) * [0; 0; Lg.D6; 1];                  % altura de la brida
Ttcp   = T * [eye(3) [0;0;Lg.D6+Lg.LV]; 0 0 0 1];

vars  = {q1,q2,q3,q4,q5,q6};
f_tcp = matlabFunction(Ttcp(1:3,4).', 'Vars', vars);  % devuelve N x 3
f_z3  = matlabFunction(Oz(3),  'Vars', vars);         % codo
f_z4  = matlabFunction(Oz(4),  'Vars', vars);         % J4
f_z5  = matlabFunction(Oz(5),  'Vars', vars);         % centro de muñeca
f_zB  = matlabFunction(zBrida, 'Vars', vars);         % brida

evalua = @(Q) deal( f_tcp(Q(:,1),Q(:,2),Q(:,3),Q(:,4),Q(:,5),Q(:,6)), ...
                   [f_z3(Q(:,1),Q(:,2),Q(:,3),Q(:,4),Q(:,5),Q(:,6)), ...
                    f_z4(Q(:,1),Q(:,2),Q(:,3),Q(:,4),Q(:,5),Q(:,6)), ...
                    f_z5(Q(:,1),Q(:,2),Q(:,3),Q(:,4),Q(:,5),Q(:,6)), ...
                    f_zB(Q(:,1),Q(:,2),Q(:,3),Q(:,4),Q(:,5),Q(:,6))] );

%% 3) Espacio de trabajo SEGURO general (Monte Carlo) ---------------------
% Se generan muchas posturas al azar dentro de los límites articulares y se
% quedan solo las que cumplen todos los criterios de seguridad.
rng(0);
N = 2e5;
Q = lim.qmin + rand(N,6) .* (lim.qmax - lim.qmin);
[P, Zl] = evalua(Q);
ok = filtro_seguro(Q, P, Zl, lim);
fprintf('Espacio general: %d de %d posturas al azar son seguras (%.1f %%)\n', ...
        sum(ok), N, 100*mean(ok));

Ps = P(ok,:);
idx = randperm(size(Ps,1), min(2e4, size(Ps,1)));   % submuestra para graficar
r_s = hypot(Ps(:,1), Ps(:,2));

figure('Name','Espacio de trabajo seguro');
subplot(1,3,1);
scatter3(Ps(idx,1), Ps(idx,2), Ps(idx,3), 2, Ps(idx,3), 'filled');
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
title('Vista 3D (color = altura)'); view(35,25); colorbar;
subplot(1,3,2);
plot(Ps(idx,1), Ps(idx,2), '.', 'MarkerSize', 2); hold on;
circulo(lim.r_min, 'r--'); circulo(lim.r_max, 'r--');
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]'); title('Vista superior');
subplot(1,3,3);
plot(r_s(idx), Ps(idx,3), '.', 'MarkerSize', 2); hold on;
yline(0, 'k', 'mesa'); xline([lim.r_min lim.r_max], 'r--');
axis equal; grid on; xlabel('r = \surd(x^2+y^2) [m]'); ylabel('Z [m]');
title('Corte lateral (r vs z)');

%% 4) Espacio de trabajo de la TAREA: ventosa vertical hacia abajo ---------
% Con esta arquitectura, la ventosa apunta hacia abajo si
%     q4 = 90° - q2 - q3   y   q5 = -90°
% (el giro de la ventosa lo da q6, que no mueve el TCP).
% Interesa saber hasta dónde llega a la altura de agarre y de apilado.
N2 = 4e5;
Qt = lim.qmin + rand(N2,6) .* (lim.qmax - lim.qmin);
Qt(:,4) = pi/2 - Qt(:,2) - Qt(:,3);
Qt(:,5) = -pi/2;
Qt(:,6) = 0;
[Pt, Zlt] = evalua(Qt);
okt = filtro_seguro(Qt, Pt, Zlt, lim);

niveles = h_obj * [1 2 3];         % TCP sobre la cara superior del objeto 1, 2 y 3
banda   = 0.004;                   % tolerancia en z para "cortar" a esa altura
colores = lines(numel(niveles));
rlim    = zeros(numel(niveles), 2);  % [r_min r_max] alcanzable a cada altura

figure('Name','Espacio de trabajo de la tarea (ventosa hacia abajo)'); hold on;
fprintf('\nAlcance con ventosa vertical (objetos de %.0f mm):\n', 1e3*h_obj);
for k = 1:numel(niveles)
    sel = okt & abs(Pt(:,3) - niveles(k)) < banda;
    r   = hypot(Pt(sel,1), Pt(sel,2));
    rlim(k,:) = [min(r) max(r)];
    plot(Pt(sel,1), Pt(sel,2), '.', 'Color', colores(k,:), 'MarkerSize', 3, ...
         'DisplayName', sprintf('z = %.0f mm (objeto %d)', 1e3*niveles(k), k));
    fprintf('  z = %3.0f mm -> r entre %.0f y %.0f mm\n', 1e3*niveles(k), 1e3*rlim(k,:));
end
circulo(lim.r_min, 'r--'); circulo(lim.r_max, 'r--');
plot(0, 0, 'k^', 'MarkerFaceColor', 'k', 'DisplayName', 'base (eje J1)');
rectangle('Position', [mesa.x(1) mesa.y(1) mesa.ancho mesa.largo], ...
          'EdgeColor', 'k', 'LineWidth', 1.5);
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
title('Mesa de corte y puntos alcanzables con la ventosa vertical');
legend('Location','bestoutside');

%% 4b) ¿Qué parte de la mesa sirve para PICK y qué esquina para APILAR? ----
% Zona de pick: puntos de la mesa alcanzables a la altura del 1er objeto.
[XX, YY] = meshgrid(linspace(mesa.x(1), mesa.x(2), 300), ...
                    linspace(mesa.y(1), mesa.y(2), 400));
RR = hypot(XX, YY);
zona_pick = RR >= rlim(1,1) & RR <= rlim(1,2);
fprintf('\nFracción de la mesa alcanzable para pick: %.0f %%\n', 100*mean(zona_pick(:)));
contour(XX, YY, double(zona_pick), [0.5 0.5], 'k--', 'LineWidth', 1.2, ...
        'DisplayName', 'límite zona de pick');

% Esquinas: la pila tiene que ser alcanzable a las 3 alturas. El punto de
% apilado se mete hacia adentro de cada esquina medio objeto (se toma un
% objeto de lado 2*m) para que entre entero en la mesa.
m = 0.035;
esquinas = [mesa.x(1)+m mesa.y(1)+m;  mesa.x(1)+m mesa.y(2)-m;
            mesa.x(2)-m mesa.y(1)+m;  mesa.x(2)-m mesa.y(2)-m];
nombres  = ["junto robot", "lado robot lejos", "opuesta cerca", "opuesta lejos"];
fprintf('Esquinas para apilar (punto a %.1f cm de cada borde):\n', 100*m);
for e = 1:4
    r = hypot(esquinas(e,1), esquinas(e,2));
    sirve = all(r >= rlim(:,1) & r <= rlim(:,2));
    fprintf('  %-17s r = %3.0f mm -> %s\n', nombres(e), 1e3*r, ...
            string(ifelse(sirve, 'ALCANZABLE a las 3 alturas', 'NO alcanzable')));
    plot(esquinas(e,1), esquinas(e,2), 'p', 'MarkerSize', 12, ...
         'MarkerFaceColor', ifelse(sirve, 'g', 'r'), 'MarkerEdgeColor', 'k', ...
         'HandleVisibility', 'off');
end

% Zona donde SÍ se puede apilar: alcanzable a las 3 alturas y con el objeto
% entero dentro de la mesa. Se busca el punto de esa zona más cercano a la
% esquina junto al robot (candidato a "esquina" de apilado).
zona_apilado = RR >= max(rlim(:,1)) & RR <= min(rlim(:,2)) ...
             & XX >= mesa.x(1)+m & XX <= mesa.x(2)-m ...
             & YY >= mesa.y(1)+m & YY <= mesa.y(2)-m;
dist = hypot(XX - esquinas(1,1), YY - esquinas(1,2));
dist(~zona_apilado) = inf;
[dmin, iMin] = min(dist(:));
if isinf(dmin)
    error('No hay ningún punto de la mesa donde se pueda apilar con estos límites.');
end
p_apilado = [XX(iMin) YY(iMin)];
fprintf('Punto de apilado alcanzable más cercano a la esquina junto al robot:\n');
fprintf('  (x, y) = (%.0f, %.0f) mm, a %.0f mm de esa esquina\n', 1e3*p_apilado, 1e3*dmin);
plot(p_apilado(1), p_apilado(2), 'gs', 'MarkerSize', 12, 'MarkerFaceColor', 'g', ...
     'DisplayName', 'punto de apilado propuesto');

%% 5) Guardar límites para el resto del grupo ------------------------------
save('limites_E6.mat', 'lim', 'mesa', 'rlim', 'h_obj', 'p_apilado');
fprintf('\nLímites guardados en limites_E6.mat\n');

%% 6) Ejemplo de uso de es_config_segura (lo que usaría la Parte 2) --------
q_pick = deg2rad([-16.66 56.15 113.24 -79.40 -90.00 -106.66]);
[seg, motivo] = es_config_segura(E6, [zeros(1,6); q_pick; deg2rad([0 120 30 0 -90 0])], lim);
disp(table(seg, motivo, 'RowNames', {'home','pick','brazo bajo'}));

%% ------------------------------------------------------------------------
function ok = filtro_seguro(Q, P, Zlinks, lim)
% Aplica todos los criterios de seguridad a N posturas a la vez.
% Q: N x 6 ángulos, P: N x 3 posición TCP, Zlinks: N x 4 alturas de eslabones
r  = hypot(P(:,1), P(:,2));
ok = all(Q >= lim.qmin & Q <= lim.qmax, 2) ...        % límites articulares
   & P(:,3) >= lim.z_min_tcp ...                       % TCP sobre la mesa
   & all(Zlinks >= lim.z_min_links, 2) ...             % codo/muñeca sobre la mesa
   & r >= lim.r_min & r <= lim.r_max ...               % alcance radial
   & abs(Q(:,3)) >= lim.q3_sing ...                    % lejos de sing. de codo
   & abs(sin(Q(:,5))) >= sin(lim.q5_sing);             % lejos de sing. de muñeca
end

function out = ifelse(cond, a, b)
% Operador ternario simple: devuelve a si cond es verdadero, b si no.
if cond, out = a; else, out = b; end
end

function circulo(r, estilo)
t = linspace(0, 2*pi, 200);
plot(r*cos(t), r*sin(t), estilo, 'HandleVisibility', 'off');
end

function A = mdh_sym(alpha, a, d, theta)
% Transformación de un eslabón con DH modificado (Craig)
ca = cos(alpha); sa = sin(alpha); ct = cos(theta); st = sin(theta);
A = [ ct -st 0 a; st*ca ct*ca -sa -sa*d; st*sa ct*sa ca ca*d; 0 0 0 1 ];
end