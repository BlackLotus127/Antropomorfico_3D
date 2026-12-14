function fig = meca500_workspace_janela(d)
% MECA500_WORKSPACE_JANELA  Janela interativa do espaco de trabalho, no mesmo
% estilo do app de cinematica: casca 3D e corte/projecao 2D por um plano.
%
%   d = meca500_workspace(1, 40000, false);  meca500_workspace_janela(d)
%
% Esquerda: casca (envoltoria) 3D dos pontos alcancaveis pela ponta da
% ferramenta, com a mesa, a superficie/bercos, o braco na pose inicial e a
% trajetoria. Direita: corte da casca por um plano XY, XZ ou YZ no nivel
% escolhido (ou a projecao de tudo no plano). As amostras sao classificadas
% pela margem posicional (juntas 1 a 3) e pela mesa:
%   boa margem (>= 15 graus) | margem baixa (< 15 graus) | abaixo do tampo
% A casca e amostrada (Monte Carlo + boundary), nao uma fronteira analitica.
P = d.P;  S = P.tarefa;  pts = d.pts.';
limiar = 15;
classe = 1 + (d.margemAmostra < limiar);
classe(~d.acima) = 3;
nomesClasse = {sprintf('Boa margem posicional (>= %d graus)', limiar), ...
    sprintf('Margem posicional baixa (< %d graus)', limiar), 'Abaixo do tampo da mesa (colidiria)'};
cores = [.10 .70 .72; 1 .55 .05; .90 .15 .15];

% Casca 3D (subamostra para ficar rapido)
sel = 1:max(1, ceil(size(pts,1)/6000)):size(pts,1);   % no maximo ~6000 pontos (rapido)
try
    Fc = boundary(pts(sel,1), pts(sel,2), pts(sel,3), 0.8);
catch
    Fc = convhull(pts(sel,1), pts(sel,2), pts(sel,3));
end
[iv, ~, novo] = unique(Fc(:));
Vc = pts(sel(iv), :);  Fc = reshape(novo, size(Fc));

%% Janela
area = meca500_tela();
w = min(1250, area(3) - 40);  h = min(820, area(4) - 90);
fig = uifigure('Name', sprintf('Espaco de trabalho - Meca500 (tarefa %d)', S.tipo), ...
    'Position', [area(1) + (area(3) - w)/2, area(2) + max(10, (area(4) - h)/2 - 15), w, h], ...
    'Color', [.10 .11 .13]);
fs = 12 - (h < 700);
g = uigridlayout(fig, [4 1]);
g.RowHeight = {54, 80, '1x', 70};  g.Padding = [12 8 12 8];  g.BackgroundColor = [.10 .11 .13];
try, g.Scrollable = 'on'; catch, end
uilabel(g, 'Text', {sprintf('Espaco de trabalho - Meca500 (6 GL), tarefa %d: %s', S.tipo, d.nome); ...
    sprintf('Ponta da ferramenta; %d amostras nas 6 juntas dentro dos limites. Alcance maximo %.0f mm. Trajetoria: %s (margem minima %.1f graus).', ...
    size(pts,1), 1000*d.alcance, d.situacao, d.margemMin)}, ...
    'FontSize', fs + 1, 'FontWeight', 'bold', 'FontColor', [.92 .94 .97], 'WordWrap', 'on');

barra = uigridlayout(g, [2 6]);  barra.Padding = [0 0 0 0];  barra.BackgroundColor = [.10 .11 .13];
barra.ColumnWidth = {70, 150, '1x', 130, 100, 90};  barra.RowHeight = {'1x', '1x'};
rotulo(barra, 'Plano 2D');
plano = uidropdown(barra, 'Items', {'XY - superior', 'XZ - frontal', 'YZ - lateral'}, ...
    'ItemsData', [3 2 1], 'Value', 3, 'FontSize', fs);
modo = uidropdown(barra, 'Items', {'Corte por plano', 'Projecao 2D'}, ...
    'ItemsData', {'corte', 'projecao'}, 'Value', 'corte', 'FontSize', fs);
rotulo(barra, 'Nivel do corte [m]');
centro = mean(d.traj, 2);
nivel = uieditfield(barra, 'numeric', 'Value', round(1e4*centro(3))/1e4, 'FontSize', fs);
bCentro = uibutton(barra, 'Text', 'Centro', 'FontSize', fs);
casca = uicheckbox(barra, 'Text', 'Mostrar casca', 'Value', true, 'FontSize', fs);
amostras = uicheckbox(barra, 'Text', 'Mostrar amostras', 'Value', false, 'FontSize', fs);
cena = uicheckbox(barra, 'Text', 'Mostrar robo / trajetoria / mesa', 'Value', true, 'FontSize', fs);
bEnq = uibutton(barra, 'Text', 'Enquadrar', 'FontSize', fs);
casca.Layout.Row = 2;     casca.Layout.Column = [1 2];
amostras.Layout.Row = 2;  amostras.Layout.Column = 3;
cena.Layout.Row = 2;      cena.Layout.Column = [4 5];
bEnq.Layout.Row = 2;      bEnq.Layout.Column = 6;
for hc = [casca amostras cena], hc.FontColor = [.92 .94 .97]; end

areaG = uigridlayout(g, [1 2]);  areaG.ColumnWidth = {'6x', '5x'};
areaG.Padding = [0 0 0 0];  areaG.BackgroundColor = [.10 .11 .13];
a3 = uiaxes(areaG);  a2 = uiaxes(areaG);
hold(a3, 'on');  hold(a2, 'on');

% 3D
hCasca = patch(a3, 'Faces', Fc, 'Vertices', Vc, 'FaceColor', [.12 .55 .95], ...
    'FaceAlpha', .15, 'EdgeColor', 'none');
% amostras no 3D: so desenhadas quando "Mostrar amostras" for marcado (e no
% maximo 6000, para a janela nao travar)
hAm = [];
mostra3d = 1:max(1, ceil(size(pts,1)/6000)):size(pts,1);
hCena = desenhar_cena(a3, d);
hPlano = patch(a3, 'Faces', [1 2 3; 1 3 4], 'Vertices', zeros(4, 3), 'FaceColor', [.95 .67 .15], ...
    'FaceAlpha', .12, 'EdgeColor', [.95 .67 .15]);
title(a3, 'Casca / envoltoria 3D');  view(a3, 35, 22);  axis(a3, 'equal');  grid(a3, 'on');
xlabel(a3, 'x_0 [m]');  ylabel(a3, 'y_0 [m]');  zlabel(a3, 'z_0 [m]');

% 2D
hCorte = plot(a2, NaN, NaN, 'Color', [.15 .65 1], 'LineWidth', 1.8);
hProj = patch(a2, NaN, NaN, [.12 .55 .95], 'FaceAlpha', .05, 'EdgeColor', 'none');
hAm2 = gobjects(3, 1);
for j = 1:3
    hAm2(j) = plot(a2, NaN, NaN, '.', 'Color', cores(j,:), 'MarkerSize', 6);
end
hMesa2 = plot(a2, NaN, NaN, '-', 'Color', [.6 .6 .65], 'LineWidth', 2);
hTraj2 = plot(a2, NaN, NaN, 'Color', [.95 .25 .25], 'LineWidth', 2.2);
hEsq2 = plot(a2, NaN, NaN, '-o', 'Color', [.92 .94 .97], 'LineWidth', 2, 'MarkerSize', 4, ...
    'MarkerFaceColor', [.92 .94 .97]);
axis(a2, 'equal');  grid(a2, 'on');

% Rodape: legenda das classes e nota
rod = uigridlayout(g, [2 3]);  rod.Padding = [0 0 0 0];  rod.BackgroundColor = [.10 .11 .13];
rod.RowHeight = {'1x', '1x'};
for j = 1:3
    uilabel(rod, 'Text', sprintf('%s %s (%d)', char(9679), nomesClasse{j}, sum(classe == j)), ...
        'FontColor', cores(j,:), 'FontSize', fs, 'WordWrap', 'on');
end
nota = uilabel(rod, 'FontSize', fs - 1, 'FontColor', [.70 .72 .76], 'WordWrap', 'on', 'Text', ...
    ['Casca amostrada (boundary dos pontos), nao fronteira analitica. Vermelho = trajetoria desejada da ponta; ' ...
     'branco = braco na pose inicial; cinza = tampo da mesa. Corte = interseccao da casca com o plano; ' ...
     'projecao = todos os pontos achatados no plano.']);
nota.Layout.Column = [1 3];

% Tema escuro dos eixos
for a = [a3 a2]
    set(a, 'Color', [.055 .065 .085], 'XColor', [.88 .90 .94], 'YColor', [.88 .90 .94], ...
        'ZColor', [.88 .90 .94], 'GridColor', [.55 .58 .64]);
    try, set(a, 'GridAlpha', .3); set(get(a, 'Title'), 'Color', [.92 .94 .97]); catch, end
end
rotacao = 'on';
try, rotate3d(a3, rotacao); catch, end

plano.ValueChangedFcn = @(~,~) atualizar();
modo.ValueChangedFcn = @(~,~) atualizar();
nivel.ValueChangedFcn = @(~,~) atualizar();
casca.ValueChangedFcn = @(~,~) atualizar();
amostras.ValueChangedFcn = @(~,~) atualizar();
cena.ValueChangedFcn = @(~,~) atualizar();
bCentro.ButtonPushedFcn = @(~,~) centralizar();
bEnq.ButtonPushedFcn = @(~,~) enquadrar();
atualizar();
enquadrar();

    function centralizar()
        nivel.Value = round(1e4*centro(plano.Value))/1e4;
        atualizar();
    end

    function enquadrar()
        lo = min(pts, [], 1);  hi = max(pts, [], 1);  m = 0.03;
        axis(a3, [lo(1)-m hi(1)+m lo(2)-m hi(2)+m min(lo(3), d.zMesa)-m hi(3)+m]);
        [i1, i2] = eixos2d(plano.Value);
        axis(a2, [lo(i1)-m hi(i1)+m lo(i2)-m hi(i2)+m]);
    end

    function atualizar()
        k = plano.Value;  [i1, i2] = eixos2d(k);  nomes = 'xyz';
        set(hCasca, 'Visible', onoff(casca.Value));
        if amostras.Value && isempty(hAm)
            hAm = gobjects(3, 1);
            for j = 1:3
                k = mostra3d(classe(mostra3d) == j);
                hAm(j) = plot3(a3, pts(k,1), pts(k,2), pts(k,3), '.', 'Color', cores(j,:), 'MarkerSize', 4);
            end
        end
        if ~isempty(hAm), set(hAm, 'Visible', onoff(amostras.Value)); end
        set(hCena, 'Visible', onoff(cena.Value));
        % plano de corte no 3D
        lo = min(pts, [], 1);  hi = max(pts, [], 1);
        c = [lo; hi];  q = zeros(4, 3);
        q(:, i1) = c([1 2 2 1], i1);  q(:, i2) = c([1 1 2 2], i2);  q(:, k) = nivel.Value;
        set(hPlano, 'Vertices', q, ...
            'Visible', onoff(strcmp(modo.Value, 'corte')));
        if strcmp(modo.Value, 'corte')
            [xc, yc] = corte_malha(Vc, Fc, k, nivel.Value, i1, i2);
            set(hCorte, 'XData', xc, 'YData', yc, 'Visible', onoff(casca.Value));
            set(hProj, 'Visible', 'off');
            faixa = abs(pts(:,k) - nivel.Value) < 0.01;     % amostras perto do plano
            title(a2, sprintf('Corte %s%s em %s_0 = %.3f m', upper(nomes(i1)), upper(nomes(i2)), ...
                nomes(k), nivel.Value));
        else
            set(hCorte, 'Visible', 'off');
            set(hProj, 'Faces', Fc, 'Vertices', Vc(:, [i1 i2]), 'Visible', onoff(casca.Value));
            faixa = true(size(pts, 1), 1);
            title(a2, sprintf('Projecao no plano %s%s', upper(nomes(i1)), upper(nomes(i2))));
        end
        for j = 1:3
            m = faixa & (classe(:) == j);
            set(hAm2(j), 'XData', pts(m, i1), 'YData', pts(m, i2), ...
                'Visible', onoff(amostras.Value || strcmp(modo.Value, 'corte')));
        end
        mesa = cantos_mesa(d);
        set(hMesa2, 'XData', mesa(i1,:), 'YData', mesa(i2,:), 'Visible', onoff(cena.Value));
        set(hTraj2, 'XData', d.traj(i1,:), 'YData', d.traj(i2,:), 'Visible', onoff(cena.Value));
        set(hEsq2, 'XData', d.esq(i1,:), 'YData', d.esq(i2,:), 'Visible', onoff(cena.Value));
        xlabel(a2, sprintf('%s_0 [m]', nomes(i1)));  ylabel(a2, sprintf('%s_0 [m]', nomes(i2)));
    end
end

function rotulo(pai, texto)
uilabel(pai, 'Text', texto, 'FontColor', [.92 .94 .97]);
end

function s = onoff(v)
if v, s = 'on'; else, s = 'off'; end
end

function [i1, i2] = eixos2d(k)
outros = setdiff(1:3, k);  i1 = outros(1);  i2 = outros(2);
end

function c0 = cantos_mesa(d)
C = d.P.tarefa.ciclo;  R = d.P.T_W0(1:3,1:3).';  o = -R*d.P.T_W0(1:3,4);
c = C.mesaCentroW;  h = C.mesaDim/2;  z = c(3) + h(3);
cW = [c(1)-h(1) c(1)+h(1) c(1)+h(1) c(1)-h(1) c(1)-h(1);
      c(2)-h(2) c(2)-h(2) c(2)+h(2) c(2)+h(2) c(2)-h(2); z*ones(1,5)];
c0 = R*cW + o;
end

function h = desenhar_cena(a, d)
% Mesa, superficie (ou bercos e bolinha), braco e trajetoria no eixo 3D.
P = d.P;  S = P.tarefa;  C = S.ciclo;
m = cantos_mesa(d);
h = gobjects(0);
h(end+1) = patch(a, 'Faces', [1 2 3; 1 3 4], 'Vertices', m(:,1:4).', 'FaceColor', [.6 .6 .65], ...
    'FaceAlpha', .35, 'EdgeColor', 'none');
[u, v] = meshgrid(linspace(-1, 1, 30));
switch S.tipo
    case {1, 5}
        a1 = S.plano.inclinacao;  a2 = S.plano.rolagem;
        Rn = [cos(a1) 0 sin(a1); 0 1 0; -sin(a1) 0 cos(a1)]*[1 0 0; 0 cos(a2) -sin(a2); 0 sin(a2) cos(a2)];
        L = 2.2*S.raio;
        X = S.centro(1) + L*(Rn(1,1)*u + Rn(1,2)*v);
        Y = S.centro(2) + L*(Rn(2,1)*u + Rn(2,2)*v);
        Z = S.centro(3) + L*(Rn(3,1)*u + Rn(3,2)*v);
    case 2
        [X, Y, Z] = ellipsoid(S.centro(1), S.centro(2), S.centro(3), ...
            S.elipsoide.semieixos(1), S.elipsoide.semieixos(2), S.elipsoide.semieixos(3), 30);
    case 3
        L = 2.2*S.raio;  k = 2*pi/S.ondulada.L;
        X = S.centro(1) + L*u;  Y = S.centro(2) + L*v;
        Z = S.centro(3) + S.ondulada.amplitude*sin(k*(X - S.centro(1))).*cos(k*(Y - S.centro(2)));
    otherwise
        X = [];
end
if ~isempty(X)
    h(end+1) = surf(a, X, Y, Z, 'FaceAlpha', .45, 'EdgeColor', 'none', 'FaceColor', [.95 .70 .30]); %#ok<AGROW>
else
    R = P.T_W0(1:3,1:3).';  o = -R*P.T_W0(1:3,4);  th = linspace(0, 2*pi, 60);
    for cb = [C.bercoAW, C.bercoBW]
        c0 = R*cb + o;
        h(end+1) = plot3(a, c0(1) + .03*cos(th), c0(2) + .03*sin(th), c0(3) + .015 + 0*th, ...
            'Color', [.15 .75 .35], 'LineWidth', 2); %#ok<AGROW>
    end
end
h(end+1) = plot3(a, d.esq(1,:), d.esq(2,:), d.esq(3,:), '-o', 'Color', [.92 .94 .97], ...
    'LineWidth', 2.5, 'MarkerSize', 4, 'MarkerFaceColor', [.92 .94 .97]);
h(end+1) = plot3(a, d.traj(1,:), d.traj(2,:), d.traj(3,:), 'Color', [.95 .25 .25], 'LineWidth', 2.5);
end

function [xs, ys] = corte_malha(V, F, k, nivel, i1, i2)
% Interseccao da malha triangular com o plano coordenada(k) = nivel:
% cada triangulo que cruza o plano gera um segmento (separados por NaN).
s = V(:, k) - nivel;
arestas = [1 2; 2 3; 3 1];
X = nan(size(F, 1), 3);  Y = X;
for e = 1:3
    a = F(:, arestas(e,1));  b = F(:, arestas(e,2));
    cruza = s(a).*s(b) < 0;
    t = s(a(cruza))./(s(a(cruza)) - s(b(cruza)));
    X(cruza, e) = V(a(cruza), i1) + t.*(V(b(cruza), i1) - V(a(cruza), i1));
    Y(cruza, e) = V(a(cruza), i2) + t.*(V(b(cruza), i2) - V(a(cruza), i2));
end
ok = sum(~isnan(X), 2) == 2;
X = X(ok, :);  Y = Y(ok, :);
xs = zeros(3, size(X, 1));  ys = xs;
for r = 1:size(X, 1)
    v = ~isnan(X(r, :));
    xs(:, r) = [X(r, v).'; NaN];  ys(:, r) = [Y(r, v).'; NaN];
end
xs = xs(:);  ys = ys(:);
end
