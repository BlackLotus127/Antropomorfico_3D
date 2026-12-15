function d = meca500_workspace(superficie, nAmostras, mostrar, opcoes)
% MECA500_WORKSPACE  Espaco de trabalho do Meca500 calculado a partir da
% geometria D-H e dos limites das juntas, mostrado ANTES de definir a
% trajetoria (plano v2, secao 4), com a trajetoria escolhida por cima.
%
%   meca500_workspace(1)    % 1 plano, 2 elipsoide, 3 superficie qualquer, 4 ciclo A -> B
%   d = meca500_workspace(1, 40000, false)  % so grava o PNG e devolve os dados
%                                           % (usado pela janela interativa
%                                           %  meca500_workspace_janela)
%
% Paineis:
%   (a) corte radial r-z: pontos alcancaveis, fronteira, mesa e o braco na
%       pose inicial; trajetoria colorida pela margem aos limites
%   (b) vista de cima: alcance maximo e trajetoria
%   (c) 3D: superficie (ou mesa e bercos), trajetoria e o referencial da
%       ferramenta em alguns pontos (x = -normal, y = tangente, z = x x y)
%   (d) margem de cada junta aos seus limites ao longo do tempo
if nargin < 1, superficie = 1; end
if nargin < 2 || isempty(nAmostras), nAmostras = 40000; end
if nargin < 3, mostrar = true; end
if nargin < 4, opcoes = struct(); end
P = meca500_parametros(superficie, 1, opcoes);   % opcoes: pontos da reta (tarefa 5)
S = P.tarefa;
zMesa = S.ciclo.mesaCentroW(3) + S.ciclo.mesaDim(3)/2;   % tampo (mesmo z em {W} e {0})

%% 1) Espaco de trabalho (Monte Carlo nas 6 juntas, ponta da ferramenta)
rng(3);
Q = P.qmin + (P.qmax - P.qmin).*rand(6, nAmostras);
pts = zeros(3, nAmostras);
for k = 1:nAmostras
    T = meca500_cd(Q(:,k), P);
    pts(:,k) = T(1:3,4);
end
r = sqrt(pts(1,:).^2 + pts(2,:).^2);
acima = pts(3,:) >= zMesa;

%% 2) Trajetoria planejada e margem aos limites
tt = linspace(0, S.tInicio + S.duracao + S.tFinal, 400);
traj = zeros(3, numel(tt));  margemJ = zeros(6, numel(tt));  qref = P.qref0;
Rs = zeros(3, 3, numel(tt));  alcancou = true;
for k = 1:numel(tt)
    T = meca500_tarefa(tt(k), P);
    [q, ok] = meca500_ci(T, P, qref);  qref = q;
    alcancou = alcancou && ok;
    traj(:,k) = T(1:3,4);  Rs(:,:,k) = T(1:3,1:3);
    margemJ(:,k) = rad2deg(min(q - P.qmin, P.qmax - q));
end
margem = min(margemJ, [], 1);
rt = sqrt(traj(1,:).^2 + traj(2,:).^2);
[Tf, Ti] = meca500_cd(P.qref0, P);                 % braco na pose inicial
esq = [squeeze(Ti(1:3,4,:)), Tf(1:3,4)];
escala = [0 max(30, max(margem))];

fig = meca500_figura(sprintf('Espaco de trabalho do Meca500 - tarefa %d', S.tipo), [1300 820]);
if ~mostrar, set(fig, 'Visible', 'off'); end
azulClaro = [0.78 0.85 0.96];  cinza = [0.55 0.55 0.6];

%% (a) corte radial
subplot(2, 2, 1); hold on; grid on; axis equal;
plot(r(acima), pts(3,acima), '.', 'Color', azulClaro, 'MarkerSize', 3);
plot(r(~acima), pts(3,~acima), '.', 'Color', [0.95 0.80 0.80], 'MarkerSize', 3);
b = fronteira(r, pts(3,:));
plot(r(b), pts(3,b), 'b-', 'LineWidth', 2);
plot([0 max(r)*1.05], [zMesa zMesa], '-', 'Color', cinza, 'LineWidth', 3);
plot(sqrt(esq(1,:).^2 + esq(2,:).^2), esq(3,:), 'k-o', 'LineWidth', 2.5, 'MarkerSize', 4, ...
    'MarkerFaceColor', 'k');
scatter(rt, traj(3,:), 14, margem, 'filled');
xlabel('r = sqrt(x_0^2 + y_0^2) [m]'); ylabel('z_0 [m]');
title('(a) Corte radial (simetria em J1)');
xlim([-0.45, 1.1*max(r)]);   % espaco vazio a esquerda para a legenda
lg = legend({'alcancavel', 'abaixo do tampo (colidiria)', 'fronteira', 'tampo da mesa', ...
    'braco na pose inicial', 'trajetoria'}, 'Location', 'northwest', 'FontSize', 7);
% canto vazio do corte (r < 0): nao cobre os pontos nem o grafico de baixo
colormap(gca, mapa());  caxis(escala);
cb = colorbar; ylabel(cb, 'margem aos limites [graus]');

%% (b) vista de cima
subplot(2, 2, 2); hold on; grid on; axis equal;
sel = 1:4:nAmostras;
plot(pts(1,sel), pts(2,sel), '.', 'Color', azulClaro, 'MarkerSize', 2);
th = linspace(0, 2*pi, 200);
plot(max(r)*cos(th), max(r)*sin(th), 'b-', 'LineWidth', 1.5);
desenhar_mesa_topo(S, P, cinza);
scatter(traj(1,:), traj(2,:), 14, margem, 'filled');
plot(0, 0, 'k^', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
xlabel('x_0 [m]'); ylabel('y_0 [m]');
title(sprintf('(b) Vista de cima (alcance maximo %.0f mm, base no triangulo)', 1000*max(r)));
colormap(gca, mapa());  caxis(escala);

%% (c) 3D com o referencial da ferramenta
subplot(2, 2, 3); hold on; grid on; axis equal; view(40, 25);
desenhar_superficie(S, P);
plot3(esq(1,:), esq(2,:), esq(3,:), 'k-o', 'LineWidth', 2.5, 'MarkerSize', 4, 'MarkerFaceColor', 'k');
scatter3(traj(1,:), traj(2,:), traj(3,:), 12, margem, 'filled');
L = 0.02;
for k = round(linspace(1, numel(tt), 10))
    p = traj(:,k);  R = Rs(:,:,k);
    quiver3(p(1), p(2), p(3), L*R(1,1), L*R(2,1), L*R(3,1), 0, 'r', 'LineWidth', 1.5);
    quiver3(p(1), p(2), p(3), L*R(1,2), L*R(2,2), L*R(3,2), 0, 'g', 'LineWidth', 1.5);
    quiver3(p(1), p(2), p(3), L*R(1,3), L*R(2,3), L*R(3,3), 0, 'b', 'LineWidth', 1.5);
end
% Zoom na regiao do braco e da trajetoria
todos = [esq, traj];
lim = [min(todos, [], 2) - 0.05, max(todos, [], 2) + 0.05];
lim(3,1) = min(lim(3,1), zMesa - 0.01);
axis([lim(1,:) lim(2,:) lim(3,:)]);
xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]');
title({'(c) Trajetoria e referencial da ferramenta', ...
    'x_T = -normal, fura o plano (vermelho), y_T = tangente (verde), z_T = x_T x y_T (azul)'});
colormap(gca, mapa());  caxis(escala);

%% (d) margem por junta
subplot(2, 2, 4); hold on; grid on;
cores = lines(6);
for j = 1:6
    plot(tt, margemJ(j,:), 'LineWidth', 1.5, 'Color', cores(j,:));
end
plot(tt([1 end]), [0 0], 'r--', 'LineWidth', 1.5);
[mMin, kMin] = min(margem);
plot(tt(kMin), mMin, 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
ylim([-5, max(60, min(150, 1.15*max(max(margemJ(1:5,:)))))]);
xlabel('t [s]'); ylabel('distancia ao limite mais proximo [graus]');
legend({'J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'limite', sprintf('minimo: %.1f graus', mMin)}, ...
    'Location', 'eastoutside', 'FontSize', 8);
title('(d) Margem de cada junta aos seus limites');

nomes = {'plano inclinado', 'elipsoide', 'superficie qualquer', 'ciclo A -> B', 'reta no plano'};
if alcancou && mMin > 0
    situacao = 'toda a trajetoria e alcancavel';
else
    situacao = 'ATENCAO: parte da trajetoria fora do alcance';
end
if exist('sgtitle', 'file')
    sgtitle(sprintf('Espaco de trabalho do Meca500 e tarefa %d (%s): %s', S.tipo, nomes{S.tipo}, situacao));
end
pasta = fullfile(fileparts(mfilename('fullpath')), 'figuras', sprintf('tarefa%d', S.tipo));
if ~exist(pasta, 'dir'), mkdir(pasta); end
meca500_salvar_png(fig, fullfile(pasta, '00_workspace.png'));
fprintf('Alcance maximo da ponta: %.0f mm. Margem minima da trajetoria: %.1f graus (t = %.2f s): %s.\n', ...
    1000*max(r), mMin, tt(kMin), situacao);
if ~mostrar, close(fig); end

% Dados para a janela interativa (casca 3D e cortes)
% margem posicional de cada amostra: juntas 1 a 3 (as do punho mudam pouco a posicao)
mAmostra = rad2deg(min(min(Q(1:3,:) - P.qmin(1:3), P.qmax(1:3) - Q(1:3,:)), [], 1));
d = struct('P', P, 'pts', pts, 'margemAmostra', mAmostra, 'acima', acima, ...
    'zMesa', zMesa, 'traj', traj, 'margemTraj', margem, 'tt', tt, 'esq', esq, ...
    'alcance', max(r), 'margemMin', mMin, 'situacao', situacao, 'nome', nomes{S.tipo});
end

function b = fronteira(x, y)
% Fronteira "limpa" do conjunto de pontos (borda externa).
if exist('boundary', 'file')
    b = boundary(x(:), y(:), 0.8);
else
    b = convhull(x(:), y(:));
end
end

function desenhar_mesa_topo(S, P, cor)
C = S.ciclo;  R = P.T_W0(1:3,1:3).';  o = -R*P.T_W0(1:3,4);
c = C.mesaCentroW;  d = C.mesaDim/2;
cantos = [c(1)-d(1) c(1)+d(1) c(1)+d(1) c(1)-d(1) c(1)-d(1);
          c(2)-d(2) c(2)-d(2) c(2)+d(2) c(2)+d(2) c(2)-d(2); zeros(1,5)];
c0 = R*cantos + o;
plot(c0(1,:), c0(2,:), '-', 'Color', cor, 'LineWidth', 1.5);
if S.tipo == 4
    th = linspace(0, 2*pi, 60);
    for cb = [C.bercoAW, C.bercoBW]
        p = R*cb + o;
        plot(p(1) + 0.03*cos(th), p(2) + 0.03*sin(th), 'g-', 'LineWidth', 2);
    end
end
end

function desenhar_superficie(S, P)
[u, v] = meshgrid(linspace(-1, 1, 30));
C = S.ciclo;  R = P.T_W0(1:3,1:3).';  o = -R*P.T_W0(1:3,4);
% Tampo da mesa (todas as tarefas)
[a, b] = meshgrid(linspace(-0.5, 0.5, 2));
XW = C.mesaCentroW(1) + C.mesaDim(1)*a;  YW = C.mesaCentroW(2) + C.mesaDim(2)*b;
ztopo = C.mesaCentroW(3) + C.mesaDim(3)/2;
surf(R(1,1)*XW + R(1,2)*YW + o(1), R(2,1)*XW + R(2,2)*YW + o(2), ztopo + 0*XW, ...
    'FaceAlpha', 0.25, 'EdgeColor', 'none', 'FaceColor', [0.6 0.6 0.65]);
switch S.tipo
    case {1, 5}
        Rn = [cos(S.plano.inclinacao) 0 sin(S.plano.inclinacao); 0 1 0; ...
             -sin(S.plano.inclinacao) 0 cos(S.plano.inclinacao)] * ...
            [1 0 0; 0 cos(S.plano.rolagem) -sin(S.plano.rolagem); 0 sin(S.plano.rolagem) cos(S.plano.rolagem)];
        L = 1.5*S.raio;
        X = S.centro(1) + L*(Rn(1,1)*u + Rn(1,2)*v);
        Y = S.centro(2) + L*(Rn(2,1)*u + Rn(2,2)*v);
        Z = S.centro(3) + L*(Rn(3,1)*u + Rn(3,2)*v);
    case 2
        [X, Y, Z] = ellipsoid(S.centro(1), S.centro(2), S.centro(3), ...
            S.elipsoide.semieixos(1), S.elipsoide.semieixos(2), S.elipsoide.semieixos(3), 30);
    case 3
        L = 1.5*S.raio; k = 2*pi/S.ondulada.L;
        X = S.centro(1) + L*u; Y = S.centro(2) + L*v;
        Z = S.centro(3) + S.ondulada.amplitude*sin(k*(X - S.centro(1))).*cos(k*(Y - S.centro(2)));
    otherwise
        th = linspace(0, 2*pi, 60);
        for cb = [C.bercoAW, C.bercoBW]
            c0 = R*cb + o;
            plot3(c0(1) + 0.03*cos(th), c0(2) + 0.03*sin(th), c0(3) + 0.015 + 0*th, 'g', 'LineWidth', 2);
            [xs, ys, zs] = sphere(16);  c = c0 + [0; 0; C.alturaCentro];
            surf(c(1) + C.raioBola*xs, c(2) + C.raioBola*ys, c(3) + C.raioBola*zs, ...
                'FaceAlpha', 0.35, 'EdgeColor', 'none', 'FaceColor', [0.1 0.35 0.5]);
        end
        return
end
surf(X, Y, Z, 'FaceAlpha', 0.35, 'EdgeColor', 'none', 'FaceColor', [0.9 0.6 0.3]);
end

function m = mapa()
% Mapa de cores da margem (parula no MATLAB; viridis no Octave)
if exist('parula', 'file') || exist('parula', 'builtin'), m = parula(64); else, m = viridis(64); end
end
