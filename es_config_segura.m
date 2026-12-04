function [ok, motivo] = es_config_segura(robot, Q, lim)
% ES_CONFIG_SEGURA  Verifica si una o varias posturas del Dobot E6 cumplen
% los límites de operación seguros definidos en la Parte 1.
%
%   [ok, motivo] = es_config_segura(robot, Q, lim)
%
%   robot : modelo SerialLink del E6 (dobot_e6_modelo.m)
%   Q     : N x 6 ángulos articulares [rad] (una fila por postura; sirve
%           para chequear una trayectoria completa, p. ej. la salida de jtraj)
%   lim   : estructura de límites (load('limites_E6.mat'))
%
%   ok     : N x 1 lógico, true si la postura es segura
%   motivo : N x 1 string con la primera condición que falla ("" si ok)
%
%   Toolbox: Robotics Toolbox de Peter Corke (fkine, A).

N = size(Q,1);
ok = true(N,1);
motivo = strings(N,1);

for k = 1:N
    q = Q(k,:);

    % 1) Límites articulares
    if any(q < lim.qmin | q > lim.qmax)
        ok(k) = false; motivo(k) = "fuera de límite articular"; continue
    end
    % 2) Singularidades
    if abs(q(3)) < lim.q3_sing
        ok(k) = false; motivo(k) = "cerca de singularidad de codo"; continue
    end
    if abs(sin(q(5))) < sin(lim.q5_sing)
        ok(k) = false; motivo(k) = "cerca de singularidad de muñeca"; continue
    end
    % 3) Posición del TCP
    p = robot.fkine(q).t;
    r = hypot(p(1), p(2));
    if p(3) < lim.z_min_tcp
        ok(k) = false; motivo(k) = "TCP demasiado cerca de la mesa"; continue
    end
    if r < lim.r_min
        ok(k) = false; motivo(k) = "TCP sobre la base"; continue
    end
    if r > lim.r_max
        ok(k) = false; motivo(k) = "fuera del alcance seguro"; continue
    end
    % 4) Codo y muñeca por encima de la mesa (orígenes de los sistemas 3 a 5)
    for j = 3:5
        Tj = robot.base * robot.A(1:j, q);
        if Tj.t(3) < lim.z_min_links
            ok(k) = false; motivo(k) = sprintf("eslabón %d cerca de la mesa", j); break
        end
    end
end
end