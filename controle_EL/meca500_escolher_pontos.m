function uv = meca500_escolher_pontos(uvAtual)
% MECA500_ESCOLHER_PONTOS  Escolha do ponto 1 e do ponto 2 da reta (tarefa 5)
% clicando no plano inclinado, dentro da regiao que o robo alcanca.
%
%   uv = meca500_escolher_pontos()           % abre a janela
%   uv = meca500_escolher_pontos(uvAtual)    % mostra a reta escolhida antes
%
% A janela mostra o plano da tarefa 5 "de frente" (coordenadas do proprio
% plano: u ao longo da linha de maior declive e1, v ao longo de e2, origem
% no centro do plano). Cada ponto do plano e pintado de verde se a ponta
% consegue chegar nele com a ferramenta perpendicular ao plano (cinematica
% inversa dentro dos limites das juntas, longe da singularidade do punho e
% acima da mesa) e de vermelho se nao consegue. Ou seja: o espaco de
% trabalho aparece primeiro, e os pontos sao escolhidos dentro dele.
%
% Depois dos dois cliques, a reta inteira e conferida com a trajetoria de
% verdade (mesmo planejamento e mesma cinematica inversa do Simulink).
% Saida: uv = [u1 v1 u2 v2] em metros, ou [] se a janela for fechada sem
% confirmar. A reta entra na tarefa por meca500_parametros(5, 1,
% struct('retaUV', uv)).
if nargin < 1, uvAtual = []; end
mapa = mapa_alcance();

fig = figure('Name', 'Tarefa 5 - escolha o ponto 1 e o ponto 2 da reta', ...
    'NumberTitle', 'off', 'MenuBar', 'none', 'ToolBar', 'none', 'Color', 'w', ...
    'Units', 'normalized', 'Position', [0.15 0.12 0.70 0.75]);
ax = axes('Parent', fig, 'Position', [0.07 0.12 0.58 0.80]);
im = imagesc(ax, 1000*mapa.g, 1000*mapa.g, double(mapa.ok));
set(ax, 'YDir', 'normal');  axis(ax, 'equal', 'tight');  hold(ax, 'on');  grid(ax, 'on');
colormap(ax, [0.96 0.78 0.78; 0.72 0.92 0.72]);
set(ax, 'CLim', [0 1]);
xlabel(ax, 'u [mm]  (ao longo da maior inclinacao do plano)');
ylabel(ax, 'v [mm]');
title(ax, {'Clique no PONTO 1 e depois no PONTO 2 (dentro da regiao verde)', ...
    'verde: a ponta alcanca com a ferramenta perpendicular ao plano;  vermelho: nao alcanca'});
% projecao da base do robo e reta padrao, como referencia
hb = plot(ax, 1000*mapa.base(1), 1000*mapa.base(2), 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 9);
hb(2) = text(ax, 1000*mapa.base(1) + 6, 1000*mapa.base(2), 'base do robo (projecao)', 'FontSize', 9);
hb(3) = plot(ax, 1000*mapa.padrao([1 3]), 1000*mapa.padrao([2 4]), 'k:', 'LineWidth', 1);
set(hb, 'PickableParts', 'none');

info = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.68 0.40 0.30 0.50], 'BackgroundColor', 'w', ...
    'HorizontalAlignment', 'left', 'FontSize', 11, 'String', '');
bOk = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.68 0.28 0.30 0.08], 'String', 'Confirmar esta reta', ...
    'FontSize', 11, 'Enable', 'off');
uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.68 0.18 0.30 0.08], 'String', 'Recomecar (apagar os pontos)', ...
    'FontSize', 11, 'Callback', @(~, ~) recomecar(fig));
uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.68 0.08 0.30 0.08], 'String', 'Cancelar', ...
    'FontSize', 11, 'Callback', @(~, ~) uiresume(fig));
set(bOk, 'Callback', @(~, ~) confirmar(fig));
set(fig, 'CloseRequestFcn', @(~, ~) uiresume(fig));

estado = struct('ax', ax, 'info', info, 'bOk', bOk, 'pontos', zeros(0, 2), ...
    'graficos', [], 'valida', false, 'resultado', []);
setappdata(fig, 'estado', estado);
set(im, 'ButtonDownFcn', @(~, ~) clique(fig));
set(ax, 'ButtonDownFcn', @(~, ~) clique(fig));

if numel(uvAtual) == 4
    meca500_escolher_pontos_registrar(fig, uvAtual(1), uvAtual(2));
    meca500_escolher_pontos_registrar(fig, uvAtual(3), uvAtual(4));
else
    set(info, 'String', sprintf(['Reta padrao (pontilhada): 100 mm.\n\n' ...
        'Clique no ponto 1.']));
end

uiwait(fig);
uv = [];
if ishghandle(fig)
    estado = getappdata(fig, 'estado');
    uv = estado.resultado;
    delete(fig);
end
end

%% ---------------------------------------------------------------------
function clique(fig)
estado = getappdata(fig, 'estado');
cp = get(estado.ax, 'CurrentPoint');
meca500_escolher_pontos_registrar(fig, cp(1,1)/1000, cp(1,2)/1000);
end

function recomecar(fig)
estado = getappdata(fig, 'estado');
for h = estado.graficos(:).'
    if ishghandle(h), delete(h); end
end
estado.pontos = zeros(0, 2);  estado.graficos = [];  estado.valida = false;
set(estado.bOk, 'Enable', 'off');
set(estado.info, 'String', 'Clique no ponto 1.');
setappdata(fig, 'estado', estado);
end

function confirmar(fig)
estado = getappdata(fig, 'estado');
if ~estado.valida, return, end
estado.resultado = reshape(estado.pontos.', 1, 4);
setappdata(fig, 'estado', estado);
uiresume(fig);
end

function mapa = mapa_alcance()
% Regiao do plano da tarefa 5 que a ponta alcanca com a ferramenta
% perpendicular ao plano (x_T = -n), em uma grade de 5 mm.
P = meca500_parametros(5);
S = P.tarefa;
Rn = rot_y(S.plano.inclinacao)*rot_x(S.plano.rolagem);
e1 = Rn(:,1);  e2 = Rn(:,2);  n = Rn(:,3);  c0 = S.centro;
zMesa = S.ciclo.mesaCentroW(3) + S.ciclo.mesaDim(3)/2 - P.T_W0(3,4);
mapa.g = -0.15:0.005:0.15;
[U, V] = meshgrid(mapa.g, mapa.g);
mapa.ok = false(size(U));
R = [-n, e1, cross(-n, e1)];          % x_T = -n (fura o plano), y_T = e1, z_T = x_T x y_T
for k = 1:numel(U)
    p = c0 + U(k)*e1 + V(k)*e2;
    if p(3) < zMesa + 0.005, continue, end
    [q, ok] = meca500_ci([R p; 0 0 0 1], P, P.qref0);
    mapa.ok(k) = ok && abs(sin(q(5))) > sin(deg2rad(10));
end
b = -c0;                               % base {0} na origem
mapa.base = [b.'*e1, b.'*e2];
d = cos(S.reta.direcao)*[1 0] + sin(S.reta.direcao)*[0 1];
L = S.reta.meioComprimento;
mapa.padrao = [-L*d, L*d];
end

function R = rot_x(a)
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rot_y(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end
