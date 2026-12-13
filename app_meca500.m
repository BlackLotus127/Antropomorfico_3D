function fig = app_meca500()
% APP_MECA500  Central do robo antropomorfico (Meca500, 6 GL).
%
% Rode este arquivo (botao Run ou "app_meca500" na Command Window). A janela
% faz, com um clique em cada botao, tudo o que antes era digitado:
%   1) espaco de trabalho  2) montar o Simulink  3) simular (braco no 3D)
%   4) graficos do relatorio   ou   "Fazer tudo" (2 -> 3 -> 4).
%
% PAPEL DESTE ARQUIVO: so organiza a navegacao. As contas (cinematica direta
% e inversa, Euler-Lagrange, controle) estao nos blocos do Simulink, montados
% por controle_EL/meca500_montar_simulink.m.
raiz = fileparts(mfilename('fullpath'));
pasta = fullfile(raiz, 'controle_EL');
addpath(pasta, raiz);

% Rodar de novo traz a janela existente para frente.
persistent central
if isscalar(central) && isgraphics(central, 'figure')
    fig = central;
    figure(fig);
    return
end

%% Tamanho da janela pela resolucao do monitor (telas pequenas/notebooks)
[pos, compacta] = posicao_janela([1120 720]);
fs = 13 - 2*compacta;                       % fonte base
cor.fundo  = [.10 .11 .13];  cor.painel = [.14 .15 .18];
cor.texto  = [.92 .92 .92];  cor.suave  = [.70 .72 .76];  cor.azul = [.35 .75 1];

fig = uifigure('Name', 'Meca500 - Central do antropomorfico (6 GL)', ...
    'Position', pos, 'Color', cor.fundo, 'Resize', 'on');
central = fig;

g = grade(fig, [3 1], cor.fundo);
g.RowHeight = {70, '1x', 150 - 30*compacta};
g.Padding = [14 14 14 14];  g.RowSpacing = 10;
try, g.Scrollable = 'on'; catch, end

% Cabecalho
cab = grade(g, [2 1], cor.fundo);  cab.RowHeight = {34, 24};
cab.Padding = [0 0 0 0];  cab.RowSpacing = 2;  lugar(cab, 1, 1);
lugar(uilabel(cab, 'Text', 'Meca500 - robo antropomorfico (6 GL) no Simulink', ...
    'FontSize', fs + 9, 'FontWeight', 'bold', 'FontColor', cor.texto), 1, 1);
lugar(uilabel(cab, 'Text', ['Planejamento -> Cinematica Inversa -> Controlador (dinamica inversa) -> ' ...
    'Planta (dinamica direta, Euler-Lagrange) -> Integradores -> modelo 3D (CAD) e Cinematica Direta'], ...
    'FontSize', fs - 1, 'FontColor', cor.azul), 2, 1);

% Corpo: escolha (esquerda) e execucao (direita)
corpo = grade(g, [1 2], cor.fundo);  corpo.ColumnWidth = {'1x', '1x'};
corpo.Padding = [0 0 0 0];  corpo.ColumnSpacing = 14;  lugar(corpo, 2, 1);

% ---- Painel 1: escolha da movimentacao e dos ganhos
p1 = uipanel(corpo, 'Title', '1) ESCOLHA A MOVIMENTACAO', 'ForegroundColor', cor.azul, ...
    'BackgroundColor', cor.painel, 'FontWeight', 'bold', 'FontSize', fs);
lugar(p1, 1, 1);
e = grade(p1, [9 2], cor.painel);
e.RowHeight = {30, '1x', 22, 30, 30, 30, 30, 26, 4};
e.ColumnWidth = {'1x', '1x'};  e.Padding = [14 10 14 10];  e.RowSpacing = 6;

tarefas = {'1 - Plano inclinado', '2 - Elipsoide', '3 - Superficie qualquer (ondulada)', ...
    '4 - Levar a bolinha do berco A ao berco B'};
ddTarefa = uidropdown(e, 'Items', tarefas, 'ItemsData', 1:4, 'Value', 1, ...
    'FontSize', fs + 1, 'FontWeight', 'bold', 'ValueChangedFcn', @(~,~) atualizar_descricao());
lugar(ddTarefa, 1, [1 2]);
lbDesc = uilabel(e, 'Text', '', 'WordWrap', 'on', 'VerticalAlignment', 'top', ...
    'FontSize', fs - 1, 'FontColor', cor.texto);
lugar(lbDesc, 2, [1 2]);

t = uilabel(e, 'Text', 'Ganhos automaticos do controlador (Kp = wn^2, Kd = 2 zeta wn)', ...
    'FontWeight', 'bold', 'FontSize', fs - 1, 'FontColor', cor.azul);
lugar(t, 3, [1 2]);
rotulo(e, 'Tempo de acomodacao ts [s]', 4);
spTs = uispinner(e, 'Limits', [0.1 5], 'Step', 0.1, 'Value', 0.5, ...
    'ValueDisplayFormat', '%.2f', 'ValueChangedFcn', @(~,~) atualizar_ganhos());
lugar(spTs, 4, 2);
rotulo(e, 'Criterio de erro', 5);
ddCrit = uidropdown(e, 'Items', {'2 %', '5 %'}, 'ItemsData', [0.02 0.05], 'Value', 0.02, ...
    'ValueChangedFcn', @(~,~) atualizar_ganhos());
lugar(ddCrit, 5, 2);
rotulo(e, 'Amortecimento zeta', 6);
spZeta = uispinner(e, 'Limits', [0.3 3], 'Step', 0.1, 'Value', 1.0, ...
    'ValueDisplayFormat', '%.2f', 'ValueChangedFcn', @(~,~) atualizar_ganhos());
lugar(spZeta, 6, 2);
rotulo(e, 'Incerteza do modelo no controlador [%]', 7);
spInc = uispinner(e, 'Limits', [-50 50], 'Step', 5, 'Value', 0, ...
    'ValueDisplayFormat', '%.0f', 'ValueChangedFcn', @(~,~) atualizar_ganhos());
lugar(spInc, 7, 2);
lbGanhos = uilabel(e, 'Text', '', 'FontSize', fs - 1, 'FontColor', [.55 .90 .60]);
lugar(lbGanhos, 8, [1 2]);

% ---- Painel 2: botoes na ordem da apresentacao
p2 = uipanel(corpo, 'Title', '2) EXECUTE NA ORDEM', 'ForegroundColor', [1 .72 .25], ...
    'BackgroundColor', cor.painel, 'FontWeight', 'bold', 'FontSize', fs);
lugar(p2, 1, 2);
b = grade(p2, [6 1], cor.painel);
b.RowHeight = {'1x', '1x', '1x', '1x', '1.2x', 34};
b.Padding = [14 10 14 10];  b.RowSpacing = 8;

bWs   = botao(b, '1. Ver espaco de trabalho (antes da trajetoria)', [.08 .36 .63], @(~,~) executar('workspace'), 1, 1);
bMont = botao(b, '2. Montar o Simulink (abre o diagrama)',        [.08 .48 .72], @(~,~) executar('montar'), 2, 1);
bSim  = botao(b, '3. Simular (o braco se move no 3D)',             [.16 .52 .36], @(~,~) executar('simular'), 3, 1);
bGraf = botao(b, '4. Gerar os graficos do relatorio',              [.45 .30 .62], @(~,~) executar('graficos'), 4, 1);
bTudo = botao(b, 'FAZER TUDO (2 -> 3 -> 4)', [.70 .40 .06], @(~,~) executar('tudo'), 5, 1);
bTudo.FontSize = fs + 3;
r = grade(b, [1 4], cor.painel);  r.Padding = [0 0 0 0];  r.ColumnSpacing = 6;
lugar(r, 6, 1);
bAbrir = botao(r, 'Abrir diagrama', [.18 .24 .34], @(~,~) executar('abrir'), 1, 1);
bFig   = botao(r, 'Pasta das figuras', [.18 .24 .34], @(~,~) executar('figuras'), 1, 2);
bTest  = botao(r, 'Verificar calculos', [.16 .36 .28], @(~,~) executar('testes'), 1, 3);
bConf  = botao(r, 'Conferir sem Simulink', [.18 .24 .34], @(~,~) executar('conferir'), 1, 4);
for h = [bAbrir bFig bTest bConf], h.FontSize = fs - 2; h.FontWeight = 'normal'; end
botoes = [bWs bMont bSim bGraf bTudo bAbrir bFig bTest bConf];

% ---- Registro (o que esta acontecendo)
registro = uitextarea(g, 'Editable', 'off', 'FontName', 'Monospaced', 'FontSize', fs - 2, ...
    'BackgroundColor', [.06 .07 .08], 'FontColor', [.80 .85 .80], ...
    'Value', {'Pronto. Escolha a movimentacao e clique nos botoes de cima para baixo.'});
lugar(registro, 3, 1);

montado = [];        % tarefa/ganhos com que o Simulink foi montado
atualizar_descricao();
atualizar_ganhos();

%% ======================== funcoes da interface ==========================
    function rotulo(pai, texto, linha)
        lugar(uilabel(pai, 'Text', texto, 'FontColor', cor.suave, 'FontSize', fs - 1), linha, 1);
    end

    function h = botao(pai, texto, fundo, acao, linha, coluna)
        h = uibutton(pai, 'Text', texto, 'FontWeight', 'bold', 'FontSize', fs, ...
            'BackgroundColor', fundo, 'FontColor', [1 1 1], 'ButtonPushedFcn', acao);
        try, h.WordWrap = 'on'; catch, end
        lugar(h, linha, coluna);
    end

    function o = opcoes()
        o = struct('ts', spTs.Value, 'criterio', ddCrit.Value, 'zeta', spZeta.Value, ...
            'incerteza', spInc.Value/100);
    end

    function atualizar_ganhos()
        [Kp, Kd, wn] = meca500_ganhos(spTs.Value, ddCrit.Value, spZeta.Value);
        lbGanhos.Text = sprintf('wn = %.2f rad/s     Kp = %.1f     Kd = %.2f   (iguais nas 6 juntas)', ...
            wn, Kp(1), Kd(1));
    end

    function atualizar_descricao()
        textos = {
            ['Volta circular (raio 40 mm) sobre um plano inclinado 20 graus. A ferramenta ' ...
             'segue o referencial da trajetoria: z = -normal do plano, x = tangente, y = z x x.']
            ['Volta na latitude de 25 graus de um elipsoide (80 x 60 x 50 mm). A normal muda ' ...
             'ao longo do caminho, entao a ferramenta inclina para continuar perpendicular.']
            ['Volta sobre uma superficie ondulada z = z0 + A sen(2 pi x/L) cos(2 pi y/L). ' ...
             'Mostra a ferramenta acompanhando uma superficie qualquer (normal pelo gradiente).']
            ['Tarefa extra: pega a bolinha no berco A, leva em arco e solta no berco B. ' ...
             'Trajetoria cartesiana por trechos (5a ordem), ferramenta vertical, e a bolinha ' ...
             'entra na dinamica como carga: F = m(g - a), Qext = J''[F; M].']};
        lbDesc.Text = textos{ddTarefa.Value};
    end

    function escrever(txt)
        linhas = splitlines(string(txt));
        linhas = linhas(strlength(strtrim(linhas)) > 0);
        if isempty(linhas), return, end
        v = [string(registro.Value(:)); linhas(:)];
        registro.Value = cellstr(v(max(1, end-300):end));
        try, scroll(registro, 'bottom'); catch, end
        drawnow limitrate;
    end

    function executar(acao)
        set(botoes, 'Enable', 'off');
        liberar = onCleanup(@() set(botoes(isvalid(botoes)), 'Enable', 'on'));
        tarefa = ddTarefa.Value;  o = opcoes();
        nomes = {'plano inclinado', 'elipsoide', 'superficie qualquer', 'ciclo A -> B'};
        try
            switch acao
                case 'workspace'
                    escrever(sprintf('> Espaco de trabalho - tarefa %d (%s)...', tarefa, nomes{tarefa}));
                    escrever(evalc('meca500_workspace(tarefa, 30000)'));
                    escrever('  Figura aberta: fronteira do espaco de trabalho e trajetoria colorida pela margem.');
                case 'montar'
                    montar(tarefa, o);
                case 'simular'
                    simular(tarefa, o);
                case 'graficos'
                    graficos(tarefa, o);
                case 'tudo'
                    montar(tarefa, o);  simular(tarefa, o);  graficos(tarefa, o);
                    escrever('> Pronto: diagrama, animacao 3D e graficos gerados.');
                case 'abrir'
                    if ~isfile(fullfile(pasta, 'Meca500_EL_controle.slx')), montar(tarefa, o); end
                    open_system(fullfile(pasta, 'Meca500_EL_controle.slx'));
                case 'figuras'
                    p = fullfile(pasta, 'figuras');
                    if ~isfolder(p), mkdir(p); end
                    escrever(['> Figuras em: ' p]);
                    if ispc, winopen(p); elseif ismac, system(['open "' p '"']); end
                case 'testes'
                    escrever('> Verificando as contas (CI, Jacobiano, energia, Christoffel)...');
                    escrever(evalc('meca500_testes'));
                case 'conferir'
                    escrever('> Mesma cadeia em MATLAB puro (Runge-Kutta 4), sem Simulink...');
                    d = meca500_simular_sem_simulink(tarefa, [], o);
                    escrever(evalc('meca500_graficos(d)'));
                    assignin('base', 'd', d);
            end
        catch ME
            escrever(['ERRO: ' ME.message]);
            uialert(fig, sprintf('%s\n\n(copie esta mensagem se precisar de ajuda)', ME.message), ...
                'Algo deu errado');
        end
    end

    function montar(tarefa, o)
        escrever(sprintf('> Montando o Simulink da tarefa %d (na 1a vez extrai o CAD, demora)...', tarefa));
        escrever(evalc('meca500_montar_simulink(tarefa, o)'));
        montado = struct('tarefa', tarefa, 'o', o);
    end

    function simular(tarefa, o)
        if isempty(montado) || montado.tarefa ~= tarefa || ~isequal(montado.o, o) || ...
                ~isfile(fullfile(pasta, 'Meca500_EL_controle.slx'))
            escrever('  (a escolha mudou desde a ultima montagem: montando de novo)');
            montar(tarefa, o);
        end
        escrever('> Simulando... a janela 3D (Mechanics Explorer) mostra o braco se movendo.');
        tic;
        out = sim('Meca500_EL_controle');
        assignin('base', 'out', out);
        escrever(sprintf('  Simulacao concluida em %.1f s. Resultado salvo em "out" no workspace.', toc));
    end

    function graficos(tarefa, o)
        temOut = evalin('base', 'exist(''out'', ''var'')') == 1;
        if ~temOut || isempty(montado) || montado.tarefa ~= tarefa || ~isequal(montado.o, o)
            simular(tarefa, o);
        end
        out = evalin('base', 'out'); %#ok<NASGU>
        escrever('> Gerando os graficos (desejado x obtido, erros, torques, termos da dinamica)...');
        escrever(evalc('meca500_graficos(out)'));
    end
end

function h = grade(pai, tam, fundo)
h = uigridlayout(pai, tam);
try, h.BackgroundColor = fundo; catch, end
end

function lugar(h, linha, coluna)
% Posicao explicita na grade (evita sobreposicao).
h.Layout.Row = linha;
h.Layout.Column = coluna;
end

function [pos, compacta] = posicao_janela(tamanho)
% Le a resolucao do monitor (pixels) e ajusta/centraliza a janela, para que
% nada fique escondido em telas pequenas (pedido do plano v2).
raiz = groot;  unidade = raiz.Units;  raiz.Units = 'pixels';
mon = raiz.MonitorPositions;  raiz.Units = unidade;
if isempty(mon), mon = get(0, 'ScreenSize'); end
area = mon(1,:);
w = min(tamanho(1), area(3) - 60);
h = min(tamanho(2), area(4) - 110);
pos = [area(1) + (area(3) - w)/2, area(2) + (area(4) - h)/2 + 20, w, h];
compacta = area(4) < 820 || area(3) < 1280;
end
