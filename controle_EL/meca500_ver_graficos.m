function fig = meca500_ver_graficos(pastas, titulo)
% MECA500_VER_GRAFICOS  Uma unica janela para ver os graficos ja salvos (PNG),
% um por vez, em vez de abrir dezenas de figuras.
%
%   meca500_ver_graficos('controle_EL/figuras/tarefa1')
%   meca500_ver_graficos({pastaTarefa, pastaWorkspace}, 'Tarefa 1')
%
% Lista a esquerda (clique para ver), botoes Anterior/Proximo e Abrir pasta.
if ischar(pastas), pastas = {pastas}; end
if nargin < 2, titulo = 'Graficos do Meca500'; end
arqs = {};  nomes = {};
for k = 1:numel(pastas)
    if ~isfolder(pastas{k}), continue, end
    lst = dir(fullfile(pastas{k}, '*.png'));
    for j = 1:numel(lst)
        arqs{end+1} = fullfile(pastas{k}, lst(j).name); %#ok<AGROW>
        nomes{end+1} = legivel(lst(j).name); %#ok<AGROW>
    end
end
if isempty(arqs)
    error(['Ainda nao ha graficos salvos. Gere primeiro (botao "4. Gerar os graficos" ' ...
        'ou "FAZER TUDO").']);
end
[nomes, ordem] = sort(nomes);  arqs = arqs(ordem);

area = meca500_tela();
w = min(1250, area(3) - 40);  h = min(800, area(4) - 90);
fig = uifigure('Name', titulo, 'Color', [.10 .11 .13], ...
    'Position', [area(1) + (area(3) - w)/2, area(2) + max(10, (area(4) - h)/2 - 15), w, h]);
g = uigridlayout(fig, [2 2]);
g.ColumnWidth = {260, '1x'};  g.RowHeight = {'1x', 40};
g.BackgroundColor = [.10 .11 .13];  g.Padding = [10 10 10 10];
lista = uilistbox(g, 'Items', nomes, 'ItemsData', 1:numel(arqs), 'Value', 1, ...
    'FontSize', 12, 'BackgroundColor', [.14 .15 .18], 'FontColor', [.92 .94 .97]);
lista.Layout.Row = 1;  lista.Layout.Column = 1;
img = uiimage(g, 'ScaleMethod', 'fit');
img.Layout.Row = 1;  img.Layout.Column = 2;
nav = uigridlayout(g, [1 4]);  nav.Padding = [0 0 0 0];  nav.BackgroundColor = [.10 .11 .13];
nav.Layout.Row = 2;  nav.Layout.Column = [1 2];
nav.ColumnWidth = {120, 120, '1x', 150};
uibutton(nav, 'Text', '< Anterior', 'ButtonPushedFcn', @(~,~) mudar(-1));
uibutton(nav, 'Text', 'Proximo >', 'ButtonPushedFcn', @(~,~) mudar(+1));
rotulo = uilabel(nav, 'Text', '', 'FontColor', [.70 .72 .76]);
uibutton(nav, 'Text', 'Abrir pasta', 'ButtonPushedFcn', @(~,~) abrir_pasta());
lista.ValueChangedFcn = @(~,~) mostrar();
mostrar();

    function mostrar()
        k = lista.Value;
        img.ImageSource = arqs{k};
        rotulo.Text = sprintf('%d de %d   %s', k, numel(arqs), arqs{k});
    end

    function mudar(passo)
        lista.Value = 1 + mod(lista.Value - 1 + passo, numel(arqs));
        mostrar();
    end

    function abrir_pasta()
        p = fileparts(arqs{lista.Value});
        if ispc, winopen(p); elseif ismac, system(['open "' p '"']); else, disp(p); end
    end
end

function s = legivel(arq)
% '04_erro_q.png' -> '04  erro q'
[~, s] = fileparts(arq);
s = regexprep(strrep(s, '_', ' '), '^(\d+) ', '$1  ');
end
