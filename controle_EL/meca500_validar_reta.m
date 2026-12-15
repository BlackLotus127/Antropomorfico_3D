function [ok, msg, info] = meca500_validar_reta(uv)
% MECA500_VALIDAR_RETA  Confere se a reta da tarefa 5 entre o ponto 1 e o
% ponto 2 (uv = [u1 v1 u2 v2] em metros, coordenadas do plano) pode ser
% executada: roda o mesmo planejamento e a mesma cinematica inversa do
% Simulink ao longo de toda a trajetoria e verifica alcance, limites das
% juntas, distancia a singularidade do punho (q5 = 0) e altura da mesa.
P = meca500_parametros(5, 1, struct('retaUV', uv));
S = P.tarefa;
info.comprimento = 2*S.reta.meioComprimento;
info.q5min = inf;  info.dqmax = zeros(6,1);
ok = false;
if info.comprimento < 0.020
    msg = 'Reta muito curta (minimo 20 mm).';
    return
end
zMesa = S.ciclo.mesaCentroW(3) + S.ciclo.mesaDim(3)/2 - P.T_W0(3,4);
tt = linspace(0, S.tInicio + S.duracao + S.tFinal, 300);
qref = P.qref0;  qant = [];
for k = 1:numel(tt)
    T = meca500_tarefa(tt(k), P);
    if T(3,4) < zMesa + 0.005
        msg = sprintf('A reta passa abaixo do tampo da mesa (t = %.2f s).', tt(k));
        return
    end
    [q, okk] = meca500_ci(T, P, qref);
    if ~okk
        msg = sprintf(['Fora do alcance ou dos limites das juntas em t = %.2f s ' ...
            '(ponto [%.0f %.0f %.0f] mm em {0}).'], tt(k), 1000*T(1:3,4));
        return
    end
    info.q5min = min(info.q5min, abs(q(5)));
    if ~isempty(qant)
        info.dqmax = max(info.dqmax, abs(q - qant)/(tt(k) - tt(k-1)));
    end
    qant = q;  qref = q;
end
if info.q5min < deg2rad(10)
    msg = sprintf('Passa perto da singularidade do punho (|q5| minimo = %.1f graus).', rad2deg(info.q5min));
    return
end
ok = true;
msg = sprintf('Reta valida: %.0f mm, |q5| minimo = %.0f graus, junta mais rapida = %.0f graus/s.', ...
    1000*info.comprimento, rad2deg(info.q5min), rad2deg(max(info.dqmax)));
end
