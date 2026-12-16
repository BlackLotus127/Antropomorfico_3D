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
meca500_ambiente();   % temporarios do Simulink fora do projeto (essencial no MATLAB Drive)

% A central usa uigridlayout (MATLAB R2018b ou mais novo). Em versao antiga,
% avisa em vez de quebrar.
try, velho = verLessThan('matlab', '9.5'); catch, velho = false; end
if velho
    error(['Esta central precisa do MATLAB R2018b ou mais novo (este e o %s). ' ...
        'Use o MATLAB Online ou rode os passos pela Command Window (ver README).'], version('-release'));
end

% Rodar de novo traz a janela existente para frente.
persistent central
if isscalar(central) && isgraphics(central, 'figure')
    fig = central;
    figure(fig);
    return
end

%% Tamanho da janela pela resolucao do monitor (telas pequenas/notebooks)
% A central e uma "pagina" de tamanho fixo (1120 x 660 em fonte 13): nada
% encolhe nem some ao diminuir a janela; se a janela ficar menor que a
% pagina, aparecem barras de rolagem. Em telas pequenas a pagina inteira
% (fonte e alturas) e reduzida para caber.
[pos, fs] = posicao_janela();
px = @(v) round(v*fs/13);
cor.fundo  = [.10 .11 .13];  cor.painel = [.14 .15 .18];
cor.texto  = [.92 .92 .92];  cor.suave  = [.70 .72 .76];  cor.azul = [.35 .75 1];

fig = uifigure('Name', 'Meca500 - Central do antropomorfico (6 GL)', ...
    'Position', pos, 'Color', cor.fundo, 'Resize', 'on');
central = fig;

g = grade(fig, [3 1], cor.fundo);
g.RowHeight = {px(66), px(410), px(130)};
g.Padding = [14 14 14 14];  g.RowSpacing = 10;
try, g.Scrollable = 'on'; catch, end

% Cabecalho
cab = grade(g, [2 1], cor.fundo);  cab.RowHeight = {px(36), px(22)};
cab.Padding = [0 0 0 0];  cab.RowSpacing = 2;  lugar(cab, 1, 1);
lugar(uilabel(cab, 'Text', 'Meca500 - robo antropomorfico (6 GL) no Simulink', ...
    'FontSize', fs + 9, 'FontWeight', 'bold', 'FontColor', cor.texto), 1, 1);
lugar(uilabel(cab, 'Text', ['Planejamento -> Cinematica Inversa -> Controlador (dinamica inversa) -> ' ...
    'Planta (dinamica direta, Euler-Lagrange) -> Integradores -> modelo 3D (CAD) e Cinematica Direta'], ...
    'FontSize', fs - 1, 'FontColor', cor.azul), 2, 1);

% Corpo: escolha (esquerda) e execucao (direita)
corpo = grade(g, [1 2], cor.fundo);  corpo.ColumnWidth = {px(530), px(548)};
corpo.Padding = [0 0 0 0];  corpo.ColumnSpacing = 14;  lugar(corpo, 2, 1);

% ---- Painel 1: escolha da movimentacao e dos ganhos
p1 = uipanel(corpo, 'Title', '1) ESCOLHA A MOVIMENTACAO', 'ForegroundColor', cor.azul, ...
    'BackgroundColor', cor.painel, 'FontWeight', 'bold', 'FontSize', fs);
lugar(p1, 1, 1);
e = grade(p1, [10 2], cor.painel);
e.RowHeight = {px(30), px(48), px(22), px(30), px(30), px(30), px(30), px(30), px(26), px(24)};
e.ColumnWidth = {'1x', '1x'};  e.Padding = [14 10 14 10];  e.RowSpacing = 6;

tarefas = {'1 - Plano inclinado', '2 - Elipsoide', '3 - Superficie qualquer (ondulada)', ...
    '4 - Levar a bolinha do berco A ao berco B', '5 - Reta no plano inclinado'};
ddTarefa = uidropdown(e, 'Items', tarefas, 'ItemsData', 1:5, 'Value', 1, ...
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
rotulo(e, 'Lei temporal s(tau) (polinomio)', 8);
ddOrdem = uidropdown(e, 'Items', {'3a ordem', '5a ordem (padrao)', '7a ordem'}, ...
    'ItemsData', [3 5 7], 'Value', 5);
lugar(ddOrdem, 8, 2);
lbGanhos = uilabel(e, 'Text', '', 'FontSize', fs - 1, 'FontColor', [.55 .90 .60]);
lugar(lbGanhos, 9, [1 2]);
cbRefDH = uicheckbox(e, 'Text', 'Mostrar no 3D os referenciais {1}..{6} dos elos (so {0} e {T} se desmarcado)', ...
    'Value', false, 'FontSize', fs - 2, 'FontColor', cor.texto);
lugar(cbRefDH, 10, [1 2]);

% ---- Painel 2: botoes na ordem da apresentacao
p2 = uipanel(corpo, 'Title', '2) EXECUTE NA ORDEM', 'ForegroundColor', [1 .72 .25], ...
    'BackgroundColor', cor.painel, 'FontWeight', 'bold', 'FontSize', fs);
lugar(p2, 1, 2);
b = grade(p2, [8 1], cor.painel);
b.RowHeight = {px(40), px(40), px(40), px(40), px(46), px(22), px(34), px(34)};
b.Padding = [14 10 14 10];  b.RowSpacing = 8;

bWs   = botao(b, '1. Ver espaco de trabalho (antes da trajetoria)', [.08 .36 .63], @(~,~) executar('workspace'), 1, 1);
bMont = botao(b, '2. Montar o Simulink (abre o diagrama)',        [.08 .48 .72], @(~,~) executar('montar'), 2, 1);
bSim  = botao(b, '3. Simular (o braco se move no 3D)',             [.16 .52 .36], @(~,~) executar('simular'), 3, 1);
bGraf = botao(b, '4. Gerar os graficos do relatorio',              [.45 .30 .62], @(~,~) executar('graficos'), 4, 1);
bTudo = botao(b, 'FAZER TUDO (2 -> 3 -> 4)', [.70 .40 .06], @(~,~) executar('tudo'), 5, 1);
bTudo.FontSize = fs + 3;
lbPronto = uilabel(b, 'Text', '', 'FontSize', fs - 2, 'FontColor', [.55 .90 .60]);
lugar(lbPronto, 6, 1);
r1 = grade(b, [1 3], cor.painel);  r1.Padding = [0 0 0 0];  r1.ColumnSpacing = 6;
lugar(r1, 7, 1);
bPronto = botao(r1, 'Abrir modelo pronto', [.10 .45 .30], @(~,~) executar('abrir_pronto'), 1, 1);
bSalvar = botao(r1, 'Salvar como modelo pronto', [.10 .45 .30], @(~,~) executar('salvar_pronto'), 1, 2);
bAbrir  = botao(r1, 'Abrir diagrama montado', [.18 .24 .34], @(~,~) executar('abrir'), 1, 3);
r2 = grade(b, [1 6], cor.painel);  r2.Padding = [0 0 0 0];  r2.ColumnSpacing = 6;
lugar(r2, 8, 1);
bFig   = botao(r2, 'Ver graficos', [.45 .30 .62], @(~,~) executar('ver_graficos'), 1, 1);
bTest  = botao(r2, 'Verificar calculos', [.16 .36 .28], @(~,~) executar('testes'), 1, 2);
bConf  = botao(r2, 'Conferir sem Simulink', [.18 .24 .34], @(~,~) executar('conferir'), 1, 3);
bDiag  = botao(r2, 'Diagnosticar', [.30 .22 .16], @(~,~) executar('diagnosticar'), 1, 4);
bPts   = botao(r2, 'Pontos da reta (5)', [.08 .36 .63], @(~,~) executar('pontos'), 1, 5);
bDls   = botao(r2, 'Singularidade (DLS)', [.45 .20 .45], @(~,~) executar('dls'), 1, 6);
for h = [bPronto bSalvar bAbrir bFig bTest bConf bDiag bPts bDls], h.FontSize = fs - 2; h.FontWeight = 'normal'; end
botoes = [bWs bMont bSim bGraf bTudo bPronto bSalvar bAbrir bFig bTest bConf bDiag bPts bDls];

% ---- Registro (o que esta acontecendo)
registro = uitextarea(g, 'Editable', 'off', 'FontName', 'Monospaced', 'FontSize', fs - 2, ...
    'BackgroundColor', [.06 .07 .08], 'FontColor', [.80 .85 .80], ...
    'Value', {'Pronto. Escolha a movimentacao e clique nos botoes de cima para baixo.'});
lugar(registro, 3, 1);

% Modelo pronto para simular: nome, tarefa e ganhos com que foi montado.
atual = [];
retaUV = [];         % ponto 1 e ponto 2 da reta (tarefa 5), escolhidos por clique
simulouOk = false;   % a ultima simulacao do modelo montado terminou sem erro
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
            'incerteza', spInc.Value/100, 'ordem', ddOrdem.Value, ...
            'referenciaisDH', cbRefDH.Value);
        if ddTarefa.Value == 5 && numel(retaUV) == 4
            o.retaUV = retaUV;     % reta entre os pontos escolhidos no plano
        end
    end

    function atualizar_ganhos()
        [Kp, Kd, wn] = meca500_ganhos(spTs.Value, ddCrit.Value, spZeta.Value);
        lbGanhos.Text = sprintf('wn = %.2f rad/s     Kp = %.1f     Kd = %.2f   (iguais nas 6 juntas)', ...
            wn, Kp(1), Kd(1));
    end

    function atualizar_descricao()
        textos = {
            ['Volta circular (raio 40 mm) sobre um plano inclinado 20 graus. A ferramenta ' ...
             'segue o referencial da trajetoria: x = -normal (fura o plano), y = tangente, z = x x y.']
            ['Volta na latitude de 25 graus de um elipsoide (80 x 60 x 50 mm). A normal muda ' ...
             'ao longo do caminho, entao a ferramenta inclina para continuar perpendicular.']
            ['Volta sobre uma superficie ondulada z = z0 + A sen(2 pi x/L) cos(2 pi y/L). ' ...
             'Mostra a ferramenta acompanhando uma superficie qualquer (normal pelo gradiente).']
            ['Tarefa extra: pega a bolinha no berco A, leva em arco e solta no berco B. ' ...
             'Trajetoria cartesiana por trechos (5a ordem), ferramenta vertical, e a bolinha ' ...
             'entra na dinamica como carga: F = m(g - a), Qext = J''[F; M].']
            ['Reta de 100 mm sobre o mesmo plano inclinado da tarefa 1, de uma ponta a outra ' ...
             '(perfil de 5a ordem). Como a reta nao curva, a ferramenta nao gira: x = -normal, ' ...
             'y = direcao da reta, z = x x y, constantes. Use "Pontos da reta (5)" para escolher ' ...
             'o ponto 1 e o ponto 2 com o mouse.']};
        lbDesc.Text = textos{ddTarefa.Value};
        atualizar_pronto();
    end

    function arq = arquivo_pronto(tarefa)
        arq = fullfile(pasta, sprintf('Meca500_pronto_tarefa%d.slx', tarefa));
    end

    function atualizar_pronto()
        arq = arquivo_pronto(ddTarefa.Value);
        if isfile(arq)
            lbPronto.Text = sprintf('Modelo pronto salvo para a tarefa %d: use "Abrir modelo pronto".', ddTarefa.Value);
        else
            lbPronto.Text = sprintf(['Ainda nao ha modelo pronto da tarefa %d: monte, simule e, se ' ...
                'estiver certo, clique em "Salvar como modelo pronto".'], ddTarefa.Value);
        end
    end

    function escrever(txt)
        if iscell(txt), txt = strjoin(txt, newline); end
        if ~isvalid(registro)   % janela fechada: escreve na Command Window
            fprintf('%s\n', char(strjoin(string(txt), newline)));
            return
        end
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
        nomes = {'plano inclinado', 'elipsoide', 'superficie qualquer', 'ciclo A -> B', 'reta no plano'};
        try
            tarefa = ddTarefa.Value;  o = opcoes();
            switch acao
                case 'workspace'
                    escrever(sprintf('> Espaco de trabalho - tarefa %d (%s)...', tarefa, nomes{tarefa}));
                    dW = meca500_workspace(tarefa, 15000, false, o);   % 15 mil amostras: rapido e com borda limpa
                    escrever(sprintf('  Alcance maximo da ponta: %.0f mm. Margem minima da trajetoria: %.1f graus: %s.', ...
                        1000*dW.alcance, dW.margemMin, dW.situacao));
                    try
                        meca500_workspace_janela(dW);
                        escrever(['  Janela aberta: casca 3D e corte por plano (XY/XZ/YZ), como no app de ' ...
                            'cinematica. Figura do relatorio salva em controle_EL/figuras/tarefaK/00_workspace.png.']);
                    catch erroJanela
                        % versao antiga do MATLAB: mostra a figura estatica do relatorio
                        escrever(['  (janela interativa indisponivel: ' erroJanela.message ')']);
                        meca500_workspace(tarefa, [], true, o);
                    end
                    if tarefa == 5
                        escrever(['  Tarefa 5: para escolher o ponto 1 e o ponto 2 da reta dentro da regiao ' ...
                            'alcancavel, use o botao "Pontos da reta (5)".']);
                    end
                case 'pontos'
                    if tarefa ~= 5
                        escrever('  Escolha primeiro a movimentacao "5 - Reta no plano inclinado".');
                        return
                    end
                    escrever('> Escolha do ponto 1 e do ponto 2 da reta: clique no plano, dentro da regiao verde...');
                    uv = meca500_escolher_pontos(retaUV);
                    if isempty(uv)
                        escrever('  Nada mudou (janela fechada sem confirmar).');
                    else
                        retaUV = uv;
                        [~, msg] = meca500_validar_reta(uv);
                        escrever(sprintf(['  Ponto 1 = (%.0f, %.0f) mm e ponto 2 = (%.0f, %.0f) mm no plano. %s\n' ...
                            '  Agora monte (2) e simule (3): o modelo sera montado com esta reta.'], 1000*uv, msg));
                    end
                case 'montar'
                    montar(tarefa, o);
                case 'simular'
                    simular(tarefa, o);
                case 'graficos'
                    graficos(tarefa, o);
                    ver_graficos(tarefa);
                case 'tudo'
                    if ~pronto_para(tarefa, o), montar(tarefa, o); end
                    simular(tarefa, o);  graficos(tarefa, o);
                    escrever('> Pronto: diagrama, animacao 3D e graficos salvos. Para ver os graficos: botao "Ver graficos".');
                case 'abrir_pronto'
                    abrir_pronto(tarefa);
                case 'salvar_pronto'
                    salvar_pronto(tarefa);
                case 'abrir'
                    if ~isfile(fullfile(pasta, 'Meca500_EL_controle.slx')), montar(tarefa, o); end
                    open_system(fullfile(pasta, 'Meca500_EL_controle.slx'));
                case 'ver_graficos'
                    ver_graficos(tarefa);
                case 'dls'
                    escrever(['> Singularidade do punho: a ferramenta gira com a ponta parada e o eixo dela ' ...
                        'passa perto do antebraco (q5 perto de 0). Comparando inversa exata e DLS...']);
                    texto = evalc('meca500_singularidade_dls(true);');
                    escrever(texto);
                    escrever('  Figura salva em controle_EL/figuras/singularidade_dls.png.');
                case 'testes'
                    escrever('> Verificando as contas (CI, Jacobiano, energia, Christoffel)...');
                    escrever(evalc('meca500_testes'));
                case 'conferir'
                    escrever('> Mesma cadeia em MATLAB puro (Runge-Kutta 4), sem Simulink...');
                    d = meca500_simular_sem_simulink(tarefa, [], o);
                    pf = fullfile(pasta, 'figuras', sprintf('tarefa%d_sem_simulink', tarefa)); %#ok<NASGU>
                    rodar_graficos(d, pf);
                    escrever('  Graficos salvos (sem abrir janelas) em figuras/tarefa*_sem_simulink.');
                    assignin('base', 'd', d);
                case 'diagnosticar'
                    diagnosticar();
            end
        catch ME
            % O Simulink junta varios erros em "The following errors were found";
            % o motivo de verdade fica nas causas (ME.cause). Mostra todas e
            % grava em controle_EL/ultimo_erro.txt para facilitar mandar.
            txt = texto_erro(ME, '');
            escrever(['ERRO: ' txt]);
            try
                fid = fopen(fullfile(pasta, 'ultimo_erro.txt'), 'w');
                fprintf(fid, '%s\n', txt);  fclose(fid);
            catch
            end
            try
                if ~isvalid(fig), error('central fechada'); end
                uialert(fig, sprintf(['%s\n\n(texto completo na caixa de registro e em ' ...
                    'controle_EL/ultimo_erro.txt)'], txt), 'Algo deu errado');
            catch
            end
        end
        atualizar_pronto();
    end

    function pronto = pronto_para(tarefa, o)
        pronto = ~isempty(atual) && atual.tarefa == tarefa && isequal(atual.o, o) && ...
            bdIsLoaded(atual.nome);
    end

    function montar(tarefa, o)
        meca500_ambiente();   % tira copias soltas do modelo que o sombreiam
        escrever(sprintf('> Montando o Simulink da tarefa %d (na 1a vez extrai o CAD, demora)...', tarefa));
        escrever(evalc('meca500_montar_simulink(tarefa, o);'));
        atual = struct('nome', 'Meca500_EL_controle', 'tarefa', tarefa, 'o', o);
        simulouOk = false;
    end

    function abrir_pronto(tarefa)
        arq = arquivo_pronto(tarefa);
        if ~isfile(arq)
            escrever(sprintf(['  Nao ha modelo pronto da tarefa %d. Monte (botao 2), simule (botao 3) e, ' ...
                'se estiver certo, clique em "Salvar como modelo pronto".'], tarefa));
            return
        end
        [~, nome] = fileparts(arq);
        load_system(arq);
        [~, linhas] = meca500_arquivos_cad(nome);   % caminhos do CAD na pasta atual
        escrever(linhas);
        dados = load(strrep(arq, '.slx', '.mat'), 'o');
        assignin('base', 'P', meca500_parametros(tarefa, 1, dados.o));
        open_system(nome);
        atual = struct('nome', nome, 'tarefa', tarefa, 'o', dados.o);
        simulouOk = true;
        % mostra na interface os ganhos com que o modelo pronto foi salvo
        spTs.Value = dados.o.ts;  ddCrit.Value = dados.o.criterio;
        spZeta.Value = dados.o.zeta;  spInc.Value = 100*dados.o.incerteza;
        if isfield(dados.o, 'ordem'), ddOrdem.Value = dados.o.ordem; else, ddOrdem.Value = 5; end
        cbRefDH.Value = isfield(dados.o, 'referenciaisDH') && dados.o.referenciaisDH;
        atualizar_ganhos();
        escrever(sprintf('> Modelo pronto da tarefa %d aberto (%s). Clique em Simular.', tarefa, nome));
    end

    function salvar_pronto(tarefa)
        if isempty(atual) || ~strcmp(atual.nome, 'Meca500_EL_controle') || atual.tarefa ~= tarefa
            escrever('  Primeiro monte (botao 2) e simule (botao 3) a tarefa escolhida.');
            return
        end
        if ~simulouOk
            escrever('  Simule (botao 3) antes de salvar: so salvo um modelo que rodou sem erro.');
            return
        end
        arq = arquivo_pronto(tarefa);
        [~, nome] = fileparts(arq);
        if bdIsLoaded(nome), close_system(nome, 0); end
        save_system('Meca500_EL_controle');
        copyfile(fullfile(pasta, 'Meca500_EL_controle.slx'), arq, 'f');
        o = atual.o; %#ok<NASGU>
        save(strrep(arq, '.slx', '.mat'), 'o');
        escrever(sprintf(['> Modelo salvo como pronto: %s\n  Da proxima vez use "Abrir modelo pronto" ' ...
            '(nao precisa montar de novo). Para guardar no GitHub, envie este .slx e o .mat.'], arq));
    end

    function simular(tarefa, o)
        if ~pronto_para(tarefa, o)
            arq = arquivo_pronto(tarefa);
            if isfile(arq)
                dados = load(strrep(arq, '.slx', '.mat'), 'o');
                if isequal(dados.o, o)
                    escrever('  Usando o modelo pronto salvo desta tarefa.');
                    abrir_pronto(tarefa);
                end
            end
        end
        if ~pronto_para(tarefa, o)
            escrever('  (nenhum modelo com esta escolha esta aberto: montando)');
            montar(tarefa, o);
        end
        [okCAD, linhas] = meca500_arquivos_cad(atual.nome);
        if ~okCAD
            escrever(linhas);
            if startsWith(raiz, '/MATLAB Drive')
                escrever(['  No MATLAB Online isso costuma ser a pasta do Drive com problema (os arquivos ' ...
                    'aparecem, mas o conteudo nao e entregue). Solucao: baixe o projeto de novo com ' ...
                    'gitclone em uma pasta com NOME NOVO (nao reutilize um nome de pasta apagada) e rode de la.']);
            end
            resp = uiconfirm(fig, ['Alguns arquivos do CAD estao faltando ou nao puderam ser lidos ' ...
                '(o braco nao apareceria no 3D). Recriar os arquivos do CAD agora?'], 'CAD', ...
                'Options', {'Recriar e montar de novo', 'Simular assim mesmo'});
            if startsWith(resp, 'Recriar')
                recriar_cad();
                montar(tarefa, o);
            end
        end
        meca500_ambiente();
        escrever('> Simulando... a janela 3D (Mechanics Explorer) mostra o braco se movendo.');
        simulouOk = false;
        tic;
        out = sim(atual.nome);
        assignin('base', 'out', out);
        simulouOk = true;
        escrever(sprintf('  Simulacao concluida em %.1f s. Resultado salvo em "out" no workspace.', toc));
    end

    function recriar_cad()
        escrever('> Recriando os arquivos do CAD a partir de meca500_projeto.m...');
        for m = {'Meca500_EL_controle', 'Meca500_braco_6GL'}
            if bdIsLoaded(m{1}), close_system(m{1}, 0); end
        end
        pastaCAD = fullfile(raiz, 'Meca500_braco_limpo');
        if isfolder(pastaCAD)
            movefile(pastaCAD, [pastaCAD '_antigo_' datestr(now, 'yyyymmdd_HHMMSS')]);
        end
        escrever(evalc('meca500_projeto(0);'));
        if bdIsLoaded('Meca500_braco_6GL'), close_system('Meca500_braco_6GL', 0); end
        [~, linhas] = meca500_arquivos_cad();
        escrever(linhas);
    end

    function diagnosticar()
        escrever('> Diagnostico');
        v = ver;
        nomesTb = {v.Name};
        for tb = {'MATLAB', 'Simulink', 'Simscape', 'Simscape Multibody'}
            k = find(strcmp(nomesTb, tb{1}), 1);
            if isempty(k)
                escrever(sprintf('  %-20s NAO INSTALADO', tb{1}));
            else
                escrever(sprintf('  %-20s %s %s', tb{1}, v(k).Version, v(k).Release));
            end
        end
        if isempty(atual)
            [~, linhas] = meca500_arquivos_cad();
        else
            [~, linhas] = meca500_arquivos_cad(atual.nome);
        end
        escrever(linhas);
        for k = 1:5
            if isfile(arquivo_pronto(k)), escrever(sprintf('  modelo pronto da tarefa %d: sim', k)); end
        end
    end

    function graficos(tarefa, o)
        temOut = evalin('base', 'exist(''out'', ''var'')') == 1;
        if ~temOut || ~pronto_para(tarefa, o) || ~simulouOk
            simular(tarefa, o);
        end
        out = evalin('base', 'out'); %#ok<NASGU>
        escrever('> Gerando os graficos (desejado x obtido, erros, torques, termos da dinamica)...');
        pf = fullfile(pasta, 'figuras', sprintf('tarefa%d', tarefa)); %#ok<NASGU>
        rodar_graficos(out, pf);
        escrever(sprintf('  Graficos salvos em figuras/tarefa%d (sem abrir janelas).', tarefa));
    end

    function rodar_graficos(dd, pf) %#ok<INUSD>
        % No MATLAB Online (MATLAB Drive), logo depois de trocar os arquivos da
        % pasta, o MATLAB as vezes guarda a versao antiga e da "Can't open file".
        % Nesse caso: recarrega a lista de arquivos e tenta mais uma vez.
        try
            escrever(evalc('meca500_graficos(dd, pf, false);'));
        catch ME
            if isempty(strfind(lower(ME.message), 'open file')), rethrow(ME); end
            escrever('  O MATLAB nao abriu meca500_graficos.m; recarregando a pasta e tentando de novo...');
            evalin('base', 'clear meca500_graficos; rehash;');
            escrever(evalc('meca500_graficos(dd, pf, false);'));
        end
    end

    function ver_graficos(tarefa)
        pf = fullfile(pasta, 'figuras', sprintf('tarefa%d', tarefa));
        escrever(sprintf('> Abrindo os graficos da tarefa %d numa so janela (%s).', tarefa, pf));
        meca500_ver_graficos(pf, sprintf('Graficos do Meca500 - tarefa %d', tarefa));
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

function txt = texto_erro(ME, recuo)
% Mensagem do erro e de todas as suas causas, em arvore.
txt = [recuo ME.message];
try
    for k = 1:numel(ME.cause)
        txt = [txt newline texto_erro(ME.cause{k}, [recuo '  -> '])]; %#ok<AGROW>
    end
catch
end
end

function [pos, fs] = posicao_janela()
% Le o monitor (pixels) e escolhe a fonte: 13 em telas normais, 11 em telas
% pequenas (a pagina toda encolhe junto). A janela abre do tamanho da pagina,
% centralizada, sem passar da tela.
area = meca500_tela();
fs = 13;
if area(3) < 1180 || area(4) < 760, fs = 11; end
w = min(round(1120*fs/13), area(3) - 40);
h = min(round(660*fs/13), area(4) - 90);
pos = [area(1) + (area(3) - w)/2, area(2) + max(10, (area(4) - h)/2 - 15), w, h];
end
