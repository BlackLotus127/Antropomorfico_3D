function meca500_testes()
% MECA500_TESTES  Verificacoes numericas de cinematica, dinamica e tarefa.
% Rode antes de abrir o Simulink. Cada teste imprime o erro maximo obtido.
rng(7);
P = meca500_parametros(1);
fprintf('\n=== Meca500: verificacoes ===\n');

%% 1) Cinematica inversa: q -> CD -> CI -> q
errQ = 0;
for k = 1:300
    q = P.qmin(1:6) + (P.qmax - P.qmin).*rand(6,1);
    q(6) = wrapPi(q(6)); q(4) = wrapPi(q(4));
    if abs(sin(q(5))) < 0.05, continue; end
    Pk = P;
    Pk.ramo = [sign1(cos(0)); sign1(cos(q(3) - atan2(-2*0.135*0.120,2*0.135*0.038)) ); sign1(q(5))];
    % ramo do cotovelo: lado de q3 em relacao a atan2(B,A)
    Pk.ramo(2) = sign1(wrapPi(q(3) - atan2(-2*0.135*0.120, 2*0.135*0.038)));
    T = meca500_cd(q, Pk);
    [qi, ok] = meca500_ci(T, Pk, q);
    Ti = meca500_cd(qi, Pk);
    if ok, errQ = max(errQ, max(max(abs(Ti - T)))); end
end
fprintf('CI (pose reconstruida)                 erro max = %.2e\n', errQ);

%% 2) Jacobiano e derivada do Jacobiano por diferencas finitas
q = [0.3; -0.4; 0.5; 0.7; -0.6; 1.1]; dq = [0.5; -0.3; 0.8; 1; -0.7; 0.4];
[J, Jp] = meca500_jacobiano(q, dq, P);
h = 1e-6;
[Jm] = meca500_jacobiano(q - h*dq, dq, P);
[Jpl] = meca500_jacobiano(q + h*dq, dq, P);
T1 = meca500_cd(q - h*dq, P); T2 = meca500_cd(q + h*dq, P); T0 = meca500_cd(q, P);
v  = (T2(1:3,4) - T1(1:3,4))/(2*h);
Wx = (T2(1:3,1:3) - T1(1:3,1:3))/(2*h)*T0(1:3,1:3).';
w  = [Wx(3,2); Wx(1,3); Wx(2,1)];
fprintf('Jacobiano  [V;W] = J*dq                erro max = %.2e\n', max(abs([v; w] - J*dq)));
fprintf('Derivada do Jacobiano                  erro max = %.2e\n', max(max(abs((Jpl - Jm)/(2*h) - Jp))));

%% 3) Dinamica: Lagrange via energia.  d/dt(dL/ddq) - dL/dq = tau
% Conservacao de energia com tau = 0, sem atrito: Ec + Ep constante.
Pc = P; Pc.B = zeros(6,1);
x = [q; dq]; dt = 1e-4; E0 = energia(x, Pc); Emax = 0;
for k = 1:5000      % 0.5 s, Runge-Kutta 4
    k1 = f(x, Pc); k2 = f(x + dt/2*k1, Pc); k3 = f(x + dt/2*k2, Pc); k4 = f(x + dt*k3, Pc);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    Emax = max(Emax, abs(energia(x, Pc) - E0));
end
fprintf('Conservacao de energia (0.5 s livre)   |dE|max  = %.2e J (E0 = %.3f J)\n', Emax, E0);

% H1 + H2 iguais aos simbolos de Christoffel de M (derivada numerica)
[M, H1, H2] = meca500_dinamica(q, dq, P);
dM = zeros(6,6,6);
for k = 1:6
    e = zeros(6,1); e(k) = 1e-6;
    dM(:,:,k) = (meca500_dinamica(q + e, 0*dq, P) - meca500_dinamica(q - e, 0*dq, P))/2e-6;
end
hc = zeros(6,1);
for i = 1:6, for j = 1:6, for k = 1:6
    hc(i) = hc(i) + 0.5*(dM(i,j,k) + dM(i,k,j) - dM(j,k,i))*dq(j)*dq(k);
end, end, end
fprintf('H1+H2 x Christoffel                    erro max = %.2e\n', max(abs(H1 + H2 - hc)));
fprintf('M simetrica e definida positiva        min eig  = %.2e\n', min(eig(M)));

% Comparacao com o metodo do professor (Jacobianos do CM: Ec = 1/2 m v'v + 1/2 w'Iw)
[Mj, Gj] = dinamica_jacobianos(q, P);
[~, ~, ~, ~, G] = meca500_dinamica(q, dq, P);
fprintf('Pseudoinercia x Jacobianos do CM: M    erro max = %.2e\n', max(max(abs(M - Mj))));
fprintf('Pseudoinercia x Jacobianos do CM: G    erro max = %.2e\n', max(abs(G - Gj)));

%% 4) Tarefas nas tres superficies: alcance, limites e derivadas
nomes = {'plano inclinado', 'elipsoide', 'superficie qualquer', '', 'reta no plano'};
for tipo = [1 2 3 5]
    Pt = meca500_parametros(tipo);
    S = Pt.tarefa; tt = linspace(0, S.tInicio + S.duracao + S.tFinal, 400);
    qref = Pt.qref0; okTodos = true; eV = 0; eW = 0; qmn = inf(6,1); qmx = -inf(6,1);
    for k = 1:numel(tt)
        [T, V, W] = meca500_tarefa(tt(k), Pt);
        [qd, ok] = meca500_ci(T, Pt, qref); okTodos = okTodos && ok; qref = qd;
        qmn = min(qmn, qd); qmx = max(qmx, qd);
        hh = 1e-5;
        Ta = meca500_tarefa(tt(k) - hh, Pt); Tb = meca500_tarefa(tt(k) + hh, Pt);
        eV = max(eV, norm((Tb(1:3,4) - Ta(1:3,4))/(2*hh) - V));
        Wx = (Tb(1:3,1:3) - Ta(1:3,1:3))/(2*hh)*T(1:3,1:3).';
        eW = max(eW, norm([Wx(3,2); Wx(1,3); Wx(2,1)] - W));
    end
    fprintf('Tarefa %d (%s): alcancavel=%d, erro V=%.1e, erro W=%.1e\n', ...
        tipo, nomes{tipo}, okTodos, eV, eW);
    fprintf('   faixa q (graus): %s\n', mat2str(round(rad2deg([qmn qmx]')), 4));
end

%% 5) Singularidades: det J = -a2 * r * (d4*cos q3 + a3*sin q3) * sin q5
% (r = distancia do centro do punho ao eixo da junta 1, com sinal)
a2 = P.dh(2,2); a3 = P.dh(3,2); d4 = P.dh(4,1); d6 = P.dh(6,1);
q3sing = atan2(-d4, a3);                  % cotovelo: antebraco alinhado ao braco
eDet = 0;
for k = 1:200
    q = P.qmin + (P.qmax - P.qmin).*rand(6,1);
    [rc, ~] = centro_punho(q, P, d6);
    prev = -a2*rc*(d4*cos(q(3)) + a3*sin(q(3)))*sin(q(5));
    eDet = max(eDet, abs(det(meca500_jacobiano(q, zeros(6,1), P)) - prev));
end
fprintf('det J = -a2 r (d4 c3 + a3 s3) s5       erro max = %.2e\n', eDet);
fprintf('Singularidade do cotovelo em q3 = %.1f graus (outra raiz %.1f, fora dos limites)\n', ...
    rad2deg(q3sing), rad2deg(wrapPi(q3sing + pi)));
nomes4 = {'plano inclinado', 'elipsoide', 'superficie qualquer', 'esfera A->B', 'reta no plano'};
fprintf('Distancia as singularidades na trajetoria desejada:\n');
for tipo = 1:5
    Pt = meca500_parametros(tipo);
    S = Pt.tarefa; tt = 0:0.02:(S.tInicio + S.duracao + S.tFinal);
    qref = Pt.qref0; rMin = inf; cMin = inf; q5Min = inf;
    for k = 1:numel(tt)
        qd = meca500_ci(meca500_tarefa(tt(k), Pt), Pt, qref); qref = qd;
        [~, rh] = centro_punho(qd, Pt, d6);
        rMin = min(rMin, rh);
        cMin = min(cMin, abs(wrapPi(qd(3) - q3sing)));
        q5Min = min(q5Min, abs(wrapPi(qd(5))));
    end
    fprintf('   tarefa %d (%-19s): min r = %3.0f mm, min |q3 - q3sing| = %5.1f graus, min |q5| = %5.1f graus\n', ...
        tipo, nomes4{tipo}, 1000*rMin, rad2deg(cMin), rad2deg(q5Min));
end

%% 6) Estrutura da dinamica do braco antropomorfico (poses aleatorias)
N = 5000; R = zeros(N, 10);
for k = 1:N
    q = P.qmin + (P.qmax - P.qmin).*rand(6,1);
    [M, ~, ~, ~, G] = meca500_dinamica(q, zeros(6,1), P);
    R(k,:) = [M(1,1) M(2,2) M(3,3) M(2,3) max(abs(M(1,2:3))) G(1) G(2) G(3) max(abs(G(4:6))) max(eig(M))];
end
fprintf('Dinamica em %d poses aleatorias:\n', N);
fprintf('   M11 de %.4f a %.4f kg.m2 (razao %.1f)\n', min(R(:,1)), max(R(:,1)), max(R(:,1))/min(R(:,1)));
fprintf('   M22 de %.4f a %.4f, M33 de %.4f a %.4f, M23 de %.4f a %.4f, max |M12|,|M13| = %.4f\n', ...
    min(R(:,2)), max(R(:,2)), min(R(:,3)), max(R(:,3)), min(R(:,4)), max(R(:,4)), max(R(:,5)));
fprintf('   max |G1| = %.1e, max |G2| = %.2f, max |G3| = %.2f, max |G4..6| = %.2f N.m; max eig(M) = %.3f\n', ...
    max(abs(R(:,6))), max(abs(R(:,7))), max(abs(R(:,8))), max(R(:,9)), max(R(:,10)));

% dM/dt - 2C antissimetrica  <=>  dq'*dM/dt*dq = 2*dq'*(H1 + H2)
q = [0.3; -0.4; 0.5; 0.7; -0.6; 1.1]; dq = [0.5; -0.3; 0.8; 1; -0.7; 0.4];
[~, H1, H2] = meca500_dinamica(q, dq, P);
Mp = (meca500_dinamica(q + 1e-6*dq, 0*dq, P) - meca500_dinamica(q - 1e-6*dq, 0*dq, P))/2e-6;
fprintf('dq''(dM/dt - 2C)dq = 0 (antissimetria)  erro    = %.2e\n', abs(dq.'*Mp*dq - 2*dq.'*(H1 + H2)));

%% 7) Alcance radial maximo exato (otimizacao dentro dos limites)
lim = @(u) P.qmin + (P.qmax - P.qmin).*(1 + sin(u))/2;
alc = @(u) -norm(subsref(meca500_cd(lim(u), P), struct('type', '()', 'subs', {{1:2, 4}})));
melhor = 0;
for k = 1:20
    u = fminsearch(alc, 2*pi*rand(6,1), optimset('Display', 'off', 'MaxFunEvals', 4000, 'MaxIter', 4000));
    melhor = max(melhor, -alc(u));
end
fprintf('Alcance radial maximo da ponta (exato)  = %.0f mm\n', 1000*melhor);

%% 8) Ida e volta da dinamica: inversa -> torque -> direta
% tau = M ddq + H1 + H2 + D + G - Qext;  depois ddq = M \ (tau + Qext - H1 - H2 - D - G)
eIV = 0;
for k = 1:200
    q = P.qmin + (P.qmax - P.qmin).*rand(6,1);
    dq = 2*randn(6,1); ddq = 5*randn(6,1);
    [M, H1, H2, D, G] = meca500_dinamica(q, dq, P);
    Qext = meca500_jacobiano(q, dq, P).'*[randn(3,1); 0.1*randn(3,1)];   % forca e momento na ponta
    tau = M*ddq + H1 + H2 + D + G - Qext;
    ddqDir = M\(tau + Qext - H1 - H2 - D - G);
    eIV = max(eIV, max(abs(ddqDir - ddq)));
end
fprintf('Dinamica inversa -> direta (200 casos)  erro max ddq = %.2e rad/s2\n', eIV);

%% 9) DLS perto da singularidade do punho (meca500_dls)
q = [0.3; -0.4; 0.5; 0.7; -0.6; 1.1];
J = meca500_jacobiano(q, zeros(6,1), P); b = [0.02; 0; 0; 0; 0; 0.5];
dqD = meca500_dls(J, b);
fprintf('DLS longe da singularidade = J\\b       erro max = %.2e\n', max(abs(dqD - J\b)));
avisos = warning('off', 'all');     % J\b quase singular: o aviso do MATLAB e o proprio ponto do teste
fprintf('DLS ao aproximar q5 de 0 (pedido: V = 20 mm/s em x0, Omega = 0.5 rad/s em z0):\n');
for q5 = deg2rad([17 5.7 1.7 0.6 0.06])
    q(5) = q5;
    J = meca500_jacobiano(q, zeros(6,1), P);
    [dqD, info] = meca500_dls(J, b);
    fprintf('   q5 = %5.2f graus: sigma_min = %.4f, mu = %.3f, max|dq| DLS = %5.2f rad/s, J\\b = %8.1f rad/s\n', ...
        rad2deg(q5), info.sigmaMin, info.mu, max(abs(dqD)), max(abs(J\b)));
end
warning(avisos);
fprintf('(trajetoria completa passando perto da singularidade: meca500_singularidade_dls)\n');

%% 10) Lei temporal s(tau): polinomios de 3a, 5a (padrao) e 7a ordem
% Para cada ordem: V e A do planejamento x derivada numerica da pose, e o
% torque desejado tau_d = M qdd_d + H1 + H2 + D + G (qd_d, qdd_d pelo
% Jacobiano, como no Simulink). Nas pontas do movimento a 3a ordem tem
% aceleracao descontinua, por isso V e A nao sao comparados ali. "salto" = |tau_d| logo depois menos logo
% antes do inicio do movimento (t = tInicio): so a 3a ordem tem salto,
% porque nela a aceleracao nao e nula nas pontas.
fprintf('Lei temporal (picos teoricos: ds*T = 1.5 / 1.875 / 2.1875; |dds|*T^2 = 6 / 5.77 / 7.51):\n');
for tipo = [1 4]
    for ordem = [3 5 7]
        Pt = meca500_parametros(tipo, 1, struct('ordem', ordem));
        S = Pt.tarefa;  tf = S.tInicio + S.duracao + S.tFinal;
        tt = [0:0.01:tf, S.tInicio + [-1 1]*1e-7];
        qref = Pt.qref0;  eV = 0;  eA = 0;  tauMax = 0;  ddqMax = 0;  dqMax = 0;
        tauSalto = zeros(6, 2);
        for k = 1:numel(tt)
            [T, V, W, A, Al] = meca500_tarefa(tt(k), Pt);
            hh = 1e-5;
            [Ta, Va] = meca500_tarefa(tt(k) - hh, Pt);  [Tb, Vb] = meca500_tarefa(tt(k) + hh, Pt);
            if tt(k) > hh && min(abs(tt(k) - S.tInicio - [0 S.duracao])) > 1e-4
                eV = max(eV, norm((Tb(1:3,4) - Ta(1:3,4))/(2*hh) - V));
                eA = max(eA, norm((Vb - Va)/(2*hh) - A));
            end
            qd = meca500_ci(T, Pt, qref);  qref = qd;
            J = meca500_jacobiano(qd, zeros(6,1), Pt);
            dqd = J\[V; W];
            [~, Jp] = meca500_jacobiano(qd, dqd, Pt);
            ddqd = J\([A; Al] - Jp*dqd);
            [M, H1, H2, D, G] = meca500_dinamica(qd, dqd, Pt);
            tau = M*ddqd + H1 + H2 + D + G;
            if k > numel(tt) - 2
                tauSalto(:, k - numel(tt) + 2) = tau;   % logo antes / logo depois de tInicio
            else
                tauMax = max(tauMax, max(abs(tau)));  ddqMax = max(ddqMax, max(abs(ddqd)));
                dqMax = max(dqMax, max(abs(dqd)));
            end
        end
        fprintf('   tarefa %d, %da ordem: erro V = %.1e, erro A = %.1e | max|dq| = %5.2f rad/s, max|ddq| = %6.2f rad/s2, max|tau| = %.3f N.m, salto de tau no inicio = %.4f N.m\n', ...
            tipo, ordem, eV, eA, dqMax, ddqMax, tauMax, max(abs(tauSalto(:,2) - tauSalto(:,1))));
    end
end
fprintf('=== fim ===\n');
end

function [r, rh] = centro_punho(q, P, d6)
% r : distancia do centro do punho ao eixo 1, com sinal (no plano do braco)
% rh: a mesma distancia, sem sinal
[~, T0i] = meca500_cd(q, P);
T06 = T0i(:,:,7);
pc = T06(1:3,4) - d6*T06(1:3,3);
r  = cos(q(1))*pc(1) + sin(q(1))*pc(2);
rh = hypot(pc(1), pc(2));
end

function dx = f(x, P)
q = x(1:6); dq = x(7:12);
[M, H1, H2, D, G] = meca500_dinamica(q, dq, P);
dx = [dq; M\(-H1 - H2 - D - G)];
end

function E = energia(x, P)
[~, ~, ~, ~, ~, Ec, Ep] = meca500_dinamica(x(1:6), x(7:12), P);
E = Ec + Ep;
end

function [M, G] = dinamica_jacobianos(q, P)
% Formulacao do quadro (09/11): Ec_i = 1/2 m v_cm'v_cm + 1/2 w' (0R_i I 0R_i') w,
% v_cm = JL_cm*dq, w = JA*dq, Ep_i = -m g' p_cm.
[~, T0i] = meca500_cd(q, P);
M = zeros(6); G = zeros(6,1);
for i = 1:6
    Ti = T0i(:,:,i+1); R = Ti(1:3,1:3);
    pcm = Ti(1:3,4) + R*P.cm(:,i);
    JL = zeros(3,6); JA = zeros(3,6);
    for j = 1:i
        z = T0i(1:3,3,j); o = T0i(1:3,4,j);
        JL(:,j) = cross(z, pcm - o); JA(:,j) = z;
    end
    M = M + P.massa(i)*(JL.'*JL) + JA.'*(R*P.Icm(:,:,i)*R.')*JA;
    G = G - P.massa(i)*JL.'*P.g;
end
M = M + diag(P.Iact);
end

function a = wrapPi(a)
a = atan2(sin(a), cos(a));
end

function s = sign1(x)
if x >= 0, s = 1; else, s = -1; end
end
