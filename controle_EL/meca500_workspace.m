function meca500_workspace(superficie, nAmostras)
% MECA500_WORKSPACE  Espaco de trabalho calculado a partir da geometria D-H e
% dos limites articulares, exibido ANTES de se definir a trajetoria
% (exigencia do plano v2, secao 4). Depois sobrepoe a superficie e a
% trajetoria escolhida, colorida pela margem aos limites das juntas.
%
%   meca500_workspace(1)    % 1 plano, 2 elipsoide, 3 superficie qualquer
%   meca500_workspace(4)    % ciclo A -> B (mesa, bercos e trajetoria)
if nargin < 1, superficie = 1; end
if nargin < 2, nAmostras = 60000; end
P = meca500_parametros(superficie);

%% 1) Espaco de trabalho (Monte Carlo nas 6 juntas, ponta da ferramenta)
rng(3);
Q = P.qmin + (P.qmax - P.qmin).*rand(6, nAmostras);
pts = zeros(3, nAmostras);
for k = 1:nAmostras
    T = meca500_cd(Q(:,k), P);
    pts(:,k) = T(1:3,4);
end
% Corte no plano vertical do braco (|y| pequeno) para uma fronteira limpa
r  = sign(pts(1,:)).*sqrt(pts(1,:).^2 + pts(2,:).^2);
fig = figure('Name', 'Espaco de trabalho do Meca500', 'Color', 'w', 'Position', [60 60 1250 560]);
subplot(1, 2, 1); hold on; grid on; axis equal;
plot(r, pts(3,:), '.', 'Color', [0.75 0.82 0.95], 'MarkerSize', 3);
if exist('boundary', 'file')
    b = boundary(r(:), pts(3,:).', 0.85);
else
    b = convhull(r(:), pts(3,:).');
end
plot(r(b), pts(3,b), 'b-', 'LineWidth', 2);
xlabel('r = \pm sqrt(x_0^2 + y_0^2) [m]'); ylabel('z_0 [m]');
title('Corte radial do espaco de trabalho (ponta da ferramenta)');

%% 2) Trajetoria planejada sobre a superficie, com margem aos limites
S = P.tarefa;
tt = linspace(S.tInicio, S.tInicio + S.duracao, 300);
traj = zeros(3, numel(tt)); margem = zeros(1, numel(tt)); qref = P.qref0;
for k = 1:numel(tt)
    T = meca500_tarefa(tt(k), P);
    [q, ok] = meca500_ci(T, P, qref); qref = q;
    traj(:,k) = T(1:3,4);
    margem(k) = rad2deg(min(min(q - P.qmin, P.qmax - q)));
    if ~ok, margem(k) = -1; end
end
rt = sign(traj(1,:)).*sqrt(traj(1,:).^2 + traj(2,:).^2);
scatter(rt, traj(3,:), 12, margem, 'filled');
cb = colorbar; ylabel(cb, 'margem aos limites articulares [graus]');
legend({'pontos alcancaveis', 'fronteira do espaco de trabalho', ...
    'trajetoria (cor = margem)'}, 'Location', 'southoutside');

subplot(1, 2, 2); hold on; grid on; axis equal; view(35, 25);
plot3(pts(1,1:4:end), pts(2,1:4:end), pts(3,1:4:end), '.', 'Color', [0.8 0.85 0.95], 'MarkerSize', 2);
desenhar_superficie(S, P);
scatter3(traj(1,:), traj(2,:), traj(3,:), 14, margem, 'filled');
xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]');
title(sprintf('Tarefa %d e trajetoria (margem minima %.1f graus)', S.tipo, min(margem)));
try, print(fig, fullfile(fileparts(mfilename('fullpath')), 'figuras', ...
        sprintf('00_workspace_sup%d.png', S.tipo)), '-dpng', '-r110'); catch, end
if any(margem < 0)
    warning('Parte da trajetoria esta fora do alcance ou dos limites: ajuste P.tarefa.');
end
end

function desenhar_superficie(S, P)
[u, v] = meshgrid(linspace(-1, 1, 30));
if S.tipo == 4
    % Tampo da mesa e bercos A/B (convertidos de {W} para {0})
    C = S.ciclo;  R = P.T_W0(1:3,1:3).';  o = -R*P.T_W0(1:3,4);
    ztopo = C.mesaCentroW(3) + C.mesaDim(3)/2;
    [a, b] = meshgrid(linspace(-0.5, 0.5, 2));
    cw = C.mesaCentroW;
    XW = cw(1) + C.mesaDim(1)*a;  YW = cw(2) + C.mesaDim(2)*b;
    X = R(1,1)*XW + R(1,2)*YW + o(1);  Y = R(2,1)*XW + R(2,2)*YW + o(2);
    surf(X, Y, ztopo + 0*X, 'FaceAlpha', 0.25, 'EdgeColor', 'none', 'FaceColor', [0.6 0.6 0.65]);
    th = linspace(0, 2*pi, 60);
    nomes = {'A', 'B'};  bercos = [C.bercoAW, C.bercoBW];
    for k = 1:2
        c0 = R*bercos(:,k) + o;
        plot3(c0(1) + 0.030*cos(th), c0(2) + 0.030*sin(th), c0(3) + 0.015 + 0*th, 'g', 'LineWidth', 2);
        [xs, ys, zs] = sphere(16);  cb = c0 + [0; 0; C.alturaCentro];
        surf(cb(1) + C.raioBola*xs, cb(2) + C.raioBola*ys, cb(3) + C.raioBola*zs, ...
            'FaceAlpha', 0.3, 'EdgeColor', 'none', 'FaceColor', [0.1 0.35 0.5]);
        text(c0(1), c0(2), c0(3) + 0.09, ['berco ' nomes{k}]);
    end
    return
end
switch S.tipo
    case 1
        R = [cos(S.plano.inclinacao) 0 sin(S.plano.inclinacao); 0 1 0; ...
             -sin(S.plano.inclinacao) 0 cos(S.plano.inclinacao)] * ...
            [1 0 0; 0 cos(S.plano.rolagem) -sin(S.plano.rolagem); 0 sin(S.plano.rolagem) cos(S.plano.rolagem)];
        L = 1.5*S.raio;
        X = S.centro(1) + L*(R(1,1)*u + R(1,2)*v);
        Y = S.centro(2) + L*(R(2,1)*u + R(2,2)*v);
        Z = S.centro(3) + L*(R(3,1)*u + R(3,2)*v);
    case 2
        [X, Y, Z] = ellipsoid(S.centro(1), S.centro(2), S.centro(3), ...
            S.elipsoide.semieixos(1), S.elipsoide.semieixos(2), S.elipsoide.semieixos(3), 30);
    otherwise
        L = 1.5*S.raio; k = 2*pi/S.ondulada.L;
        X = S.centro(1) + L*u; Y = S.centro(2) + L*v;
        Z = S.centro(3) + S.ondulada.amplitude*sin(k*(X - S.centro(1))).*cos(k*(Y - S.centro(2)));
end
surf(X, Y, Z, 'FaceAlpha', 0.35, 'EdgeColor', 'none', 'FaceColor', [0.9 0.6 0.3]);
end
