function R = meca500_singularidade_dls(mostrar, opcoes)
% MECA500_SINGULARIDADE_DLS  Trajetoria que passa perto da singularidade do
% punho (q5 = 0), resolvida pela cinematica diferencial de duas formas:
%   1) inversa exata:       dq = J^-1 * b
%   2) DLS (meca500_dls):   dq = argmin ||J dq - b||^2 + mu^2 ||dq||^2
% com b = [V_d; Omega_d] + K*[e_p; e_R] (velocidade desejada mais correcao
% do erro de pose, para a ponta nao se afastar da trajetoria).
%
%   R = meca500_singularidade_dls()             % calcula, desenha e salva a figura
%   R = meca500_singularidade_dls(false)        % so calcula
%
% A tarefa: a ponta fica parada e a ferramenta gira 'giro' graus em torno
% de um eixo perpendicular ao antebraco. Antes, ela e inclinada 'desvio'
% graus (padrao -1: o lado em que q4 passa por zero e fica nos limites),
% de modo que o eixo da ferramenta passa perto do eixo do antebraco (q5 = 0)
% sem coincidir com ele. Perto dali, so a soma q4 + q6 e bem
% definida: para seguir a orientacao, a inversa exata manda q4 e q6 girarem
% quase 180 graus em sentidos opostos num instante (velocidades enormes).
% O DLS limita essas velocidades e aceita um pequeno erro de orientacao
% passageiro, que a correcao K*e desfaz depois da singularidade.
%
% Saida R: t, q e dq dos dois metodos, sigma_min, mu, erros de posicao e de
% orientacao, e um resumo (R.resumo) com os maximos.
if nargin < 1, mostrar = true; end
if nargin < 2, opcoes = struct(); end
op = struct('desvio', -1, 'giro', 50, 'duracao', 2, 'dt', 1e-3, 'K', 20);
campos = fieldnames(opcoes);
for k = 1:numel(campos), op.(campos{k}) = opcoes.(campos{k}); end

P = meca500_parametros(1);
% Pose de referencia com q5 = 0: eixo da ferramenta alinhado ao antebraco.
qs = [0; deg2rad(10); deg2rad(20); 0; 0; 0];
[Ts, T0i] = meca500_cd(qs, P);
z4 = T0i(1:3,3,5);                                   % eixo do antebraco
nPlano = [-sin(qs(1)); cos(qs(1)); 0];               % normal ao plano do braco
dPlano = cross(nPlano, z4);  dPlano = dPlano/norm(dPlano);   % no plano do braco, perpendicular ao antebraco
% A ferramenta gira em torno de dPlano (o eixo dela sai do plano do braco);
% antes, ela e inclinada 'desvio' graus em torno de nPlano, para o eixo da
% ferramenta passar perto do antebraco sem coincidir com ele.
eixo = dPlano;
pd = Ts(1:3,4);                                      % a ponta fica parada
giro = deg2rad(op.giro);

t = (0:op.dt:op.duracao).';  N = numel(t);
tau = t/op.duracao;
s   = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;              % lei de 5a ordem
ds  = (30*tau.^2 - 60*tau.^3 + 30*tau.^4)/op.duracao;
ang = giro*(s - 0.5);                                % de -giro/2 a +giro/2
Rd0 = rot_eixo(nPlano, deg2rad(op.desvio))*Ts(1:3,1:3);
Rdk = @(k) rot_eixo(eixo, ang(k))*Rd0;

% Solucao inicial: o ramo do punho com q4 mais perto de zero.
Pi = P;  melhor = inf;
for ramo5 = [1 -1]
    Pr = P;  Pr.ramo(3) = ramo5;
    [qr, okr] = meca500_ci([Rdk(1) pd; 0 0 0 1], Pr, qs);
    if okr && abs(qr(4)) < melhor, melhor = abs(qr(4)); q0 = qr; Pi = Pr; end
end
metodos = {'exata', 'dls'};
for m = 1:2
    q = q0;
    Q = zeros(N, 6); DQ = zeros(N, 6); eP = zeros(N, 1); eR = zeros(N, 1);
    sig = zeros(N, 1); mu = zeros(N, 1);
    for k = 1:N
        Rd = Rdk(k);
        Wd = giro*ds(k)*eixo;                        % velocidade angular desejada
        T = meca500_cd(q, P);
        ep = pd - T(1:3,4);
        er = 0.5*(cross(T(1:3,1), Rd(:,1)) + cross(T(1:3,2), Rd(:,2)) + cross(T(1:3,3), Rd(:,3)));
        b = [zeros(3,1); Wd] + op.K*[ep; er];
        J = meca500_jacobiano(q, zeros(6,1), P);
        [dqD, info] = meca500_dls(J, b);
        if m == 1
            avisos = warning('off', 'all');
            dq = J\b;
            warning(avisos);
        else
            dq = dqD;
        end
        Q(k,:) = q.';  DQ(k,:) = dq.';  eP(k) = norm(ep);  eR(k) = norm(er);
        sig(k) = info.sigmaMin;  mu(k) = info.mu;
        q = q + op.dt*dq;                    % Euler: passo de 1 ms
    end
    R.(metodos{m}) = struct('q', Q, 'dq', DQ, 'erroPos', eP, 'erroOri', eR, ...
        'sigmaMin', sig, 'mu', mu);
end
R.t = t;  R.opcoes = op;

ex = R.exata;  dl = R.dls;
R.resumo = struct( ...
    'q5min',      rad2deg(min(abs(ex.q(:,5)))),       % caminho exato: q5 nunca troca de sinal ...
    'dqMaxExata', max(max(abs(ex.dq(:,4:6)))), ...
    'dqMaxDLS',   max(max(abs(dl.dq(:,4:6)))), ...
    'ePosMaxDLS', max(dl.erroPos), ...
    'eOriMaxDLS', rad2deg(max(dl.erroOri)), ...
    'eOriFinalDLS', rad2deg(dl.erroOri(end)), ...
    'ePosMaxExata', max(ex.erroPos), ...
    'limitesExata', dentro_limites(ex.q, P), ...
    'limitesDLS',   dentro_limites(dl.q, P));

if mostrar
    r = R.resumo;
    fprintf(['Singularidade do punho: menor |q5| na trajetoria = %.2f graus\n' ...
        '  inversa exata: maior |dq| do punho = %.1f rad/s (%.0f graus/s)\n' ...
        '  DLS          : maior |dq| do punho = %.2f rad/s (%.0f graus/s)\n' ...
        '  DLS          : erro max de posicao = %.2f mm, de orientacao = %.1f graus (no fim: %.3f graus)\n'], ...
        r.q5min, r.dqMaxExata, rad2deg(r.dqMaxExata), r.dqMaxDLS, rad2deg(r.dqMaxDLS), ...
        1000*r.ePosMaxDLS, r.eOriMaxDLS, r.eOriFinalDLS);
    if ~r.limitesExata || ~r.limitesDLS
        fprintf('  (aviso: limites das juntas excedidos - exata: %d, DLS: %d)\n', ~r.limitesExata, ~r.limitesDLS);
    end
    desenhar(R);
end
end

function ok = dentro_limites(Q, P)
ok = all(all(Q >= P.qmin.' - 1e-9 & Q <= P.qmax.' + 1e-9));
end

function R = rot_eixo(u, a)
% Rodrigues: rotacao de a radianos em torno do eixo unitario u
K = [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
R = eye(3) + sin(a)*K + (1 - cos(a))*K*K;
end

function desenhar(R)
t = R.t;  ex = R.exata;  dl = R.dls;
f = meca500_figura('Singularidade do punho: inversa exata x DLS', [1100 820]);
cE = [0.85 0.20 0.15];  cD = [0.10 0.45 0.80];

subplot(2,2,1);
plot(t, rad2deg(ex.q(:,5)), '-', 'Color', cE, 'LineWidth', 1.4); hold on;
plot(t, rad2deg(dl.q(:,5)), '--', 'Color', cD, 'LineWidth', 1.4); grid on;
ylabel('q_5 [graus]'); xlabel('t [s]');
title('q_5 passa perto de zero'); legend('inversa exata', 'DLS', 'Location', 'best');

subplot(2,2,2);
semilogy(t, max(abs(ex.dq(:,[4 6])), [], 2) + 1e-6, '-', 'Color', cE, 'LineWidth', 1.4); hold on;
semilogy(t, max(abs(dl.dq(:,[4 6])), [], 2) + 1e-6, '-', 'Color', cD, 'LineWidth', 1.4); grid on;
ylabel('max(|dq_4|, |dq_6|) [rad/s]'); xlabel('t [s]');
title('Velocidade das juntas 4 e 6'); legend('inversa exata', 'DLS', 'Location', 'best');

subplot(2,2,3);
plot(t, ex.sigmaMin, '-', 'Color', cE, 'LineWidth', 1.4); hold on;
plot(t, dl.mu, '-', 'Color', [0.55 0.30 0.70], 'LineWidth', 1.6); grid on;
xlabel('t [s]');
legend('\sigma_{min} de J (escalado), caminho exato', '\mu do DLS', 'Location', 'best');
title('Menor valor singular de J e amortecimento \mu');

subplot(2,2,4);
plot(t, 1000*dl.erroPos, 'Color', cD, 'LineWidth', 1.4); hold on;
plot(t, rad2deg(dl.erroOri), '--', 'Color', [0.30 0.60 0.20], 'LineWidth', 1.4); grid on;
xlabel('t [s]'); ylabel('erro');
legend('posicao [mm]', 'orientacao [graus]', 'Location', 'best');
title('Erro da ponta com DLS (passageiro)');

pasta = fullfile(fileparts(mfilename('fullpath')), 'figuras');
if ~exist(pasta, 'dir'), mkdir(pasta); end
meca500_salvar_png(f, fullfile(pasta, 'singularidade_dls.png'));
end
