function montar_meca500_completo(juntaTeste)
% Cria Meca500_6GL ou seleciona o eixo de teste no modelo existente.
if nargin < 1, juntaTeste = 6; end
validateattributes(juntaTeste, {'numeric'}, {'scalar','integer','>=',1,'<=',6});
if bdIsLoaded('Meca500_6GL')
    configurar_teste('Meca500_6GL', juntaTeste);
    return
end
origem = which('Meca500_J1.slx');
if isempty(origem)
    origem = fullfile(fileparts(mfilename('fullpath')), 'Meca500_J1.slx');
end
assert(isfile(origem), 'Coloque o script na pasta de Meca500_J1.slx.');
pasta = fileparts(origem);
modelo = 'Meca500_6GL';
saida = fullfile(pasta, [modelo '.slx']);
assert(~isfile(saida) && ~bdIsLoaded(modelo), ...
    'Ja existe Meca500_6GL. Renomeie a copia existente antes de executar.');
[ok, mensagem] = copyfile(origem, saida);
assert(ok, '%s', mensagem);

try
    load_system(saida);
    pastaCAD = fileparts(get_param([modelo '/Origem R do link 1'], 'ExtGeomFileName'));
    if ~isfolder(pastaCAD), pastaCAD = pasta; end
    arquivos = {'Link 0 (Base).stp', 'Link 1.stp', 'Link 2.stp', 'Link 3.stp', ...
        'Link 4.stp', 'Link 5.stp', 'Link 6 (Flange).stp'};
    caminhos = cell(size(arquivos));
    for k = 1:numel(arquivos)
        caminhos{k} = fullfile(pastaCAD, arquivos{k});
        if ~isfile(caminhos{k}), caminhos{k} = fullfile(pasta, arquivos{k}); end
        assert(isfile(caminhos{k}), 'Arquivo necessario: %s', arquivos{k});
    end
    % [massa, CM em mm, momentos diagonais, Iyz Izx Ixy], inercia em kg*m^2.
    fisica = [
    1.45300582 -15.5742105 -45.8728353 -10.4960795 0.0021732642 0.00202880096 0.00171065145 -0.000192238245 -2.93614401e-06 -1.16564088e-07;
    0.471444969 0.000671104923 1.25889993 -21.2883387 0.000823247962 0.000418884947 0.000741337802 -1.11070335e-05 -3.81880975e-09 2.06187886e-08;
    1.32372974 -15.361188 100.065578 -5.8744239 0.00331303616 0.001479612 0.0039872661 6.64446971e-05 -3.93571734e-07 -4.07870349e-05;
    0.765694291 -16.0153539 197.449535 8.63473852 0.000931036913 0.000568196243 0.000755537782 -0.000140599305 -3.2840741e-06 -1.0588046e-05;
    0.239269262 0.00190217695 1.2503369 -29.7137497 0.000227324622 0.000140057038 0.000159193389 -5.58920313e-06 1.38337859e-08 7.18437533e-09;
    0.340269247 -16.0502602 222.377118 140.510944 0.000239735529 0.000247394737 0.00011416546 1.71885731e-08 -7.20471354e-06 -6.5316622e-09;
    0.00658666973 76.3536108 -51.5461835 163.747345 2.33444404e-07 2.27798217e-07 3.38070405e-07 -9.28179224e-11 1.48984236e-13 -2.54141626e-13
    ];
    % Translacao/rotacao antes e depois de cada junta de J2 a J6.
    ajustes = {
    '[0 0 0]', '[-1 0 0]', '90', '[0 49.37016255 15.54307093]', '[0.7071067812 0 0.7071067812]', '180';
    '[-15.54307093 184.3701625 0]', '[0 1 0]', '90', '[0 -184.3701625 15.54307093]', '[0 -1 0]', '90';
    '[-15.54307093 222.3745625 119.9986]', '[0 0 1]', '2.050507937e-10', '[0 0 0]', '[0 0 1]', '90';
    '[0 0 0]', '[0.5773502692 0.5773502692 -0.5773502692]', '120', '[120 -222.3745625 15.54307093]', '[0 -1 0]', '90';
    '[-15.54307093 222.3745625 120]', '[0 0 1]', '2.33885535e-13', '[76.35361581 -51.54482829 -99.59359775]', '[0 0 -1]', '180'
    };
    definir_solido([modelo '/Origem R do link 0'], caminhos{1}, fisica(1,:));
    definir_solido([modelo '/Origem R do link 1'], caminhos{2}, fisica(2,:));
    anterior = get_param([modelo '/Segundo ajuste'], 'PortHandles');
    for k = 2:6
        x = 230 + (k-2)*400;
        antes = copiar(modelo, 'Primeiro ajuste', sprintf('Link %d para J%d', k-1,k), [x 280 x+40 320]);
        junta = copiar(modelo, 'J1', sprintf('J%d',k), [x+100 280 x+140 320]);
        depois = copiar(modelo, 'Segundo ajuste', sprintf('J%d para Link %d',k,k), [x+200 280 x+240 320]);
        elo = copiar(modelo, 'Origem R do link 1', sprintf('Origem R do link %d',k), [x+315 280 x+355 320]);
        definir_ajuste(antes, ajustes{k-1,1:3});
        definir_ajuste(depois, ajustes{k-1,4:6});
        definir_solido(elo, caminhos{k+1}, fisica(k+1,:));

        sinal = copiar(modelo, 'Sine Wave', sprintf('Comando J%d',k), [x 385 x+30 415]);
        entrada = copiar(modelo, sprintf('Simulink-PS\nConverter'), sprintf('Entrada J%d em rad',k), [x+70 392 x+85 408]);
        medicao = copiar(modelo, sprintf('PS-Simulink\nConverter'), sprintf('Medicao J%d em rad',k), [x+200 407 x+215 423]);
        grafico = copiar(modelo, 'Scope', sprintf('Angulo J%d',k), [x+270 399 x+300 431]);

        a = get_param(antes, 'PortHandles');
        j = get_param(junta, 'PortHandles');
        d = get_param(depois, 'PortHandles');
        l = get_param(elo, 'PortHandles');
        s = get_param(sinal, 'PortHandles');
        e = get_param(entrada, 'PortHandles');
        m = get_param(medicao, 'PortHandles');
        g = get_param(grafico, 'PortHandles');
        ligar(modelo, anterior.RConn(1), a.LConn(1));
        ligar(modelo, a.RConn(1), j.LConn(1));
        ligar(modelo, j.RConn(1), d.LConn(1));
        ligar(modelo, d.RConn(1), l.RConn(1));
        ligar(modelo, s.Outport(1), e.Inport(1));
        ligar(modelo, e.RConn(1), j.LConn(2));
        ligar(modelo, j.RConn(2), m.LConn(1));
        ligar(modelo, m.Outport(1), g.Inport(1));
        anterior = d;
    end
    configurar_teste(modelo, juntaTeste);
    set_param(modelo, 'SimulationCommand', 'update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo), close_system(modelo, 0); end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
end

function configurar_teste(modelo, ativa)
for k = 1:6
    if k == 1
        sinal = [modelo '/Sine Wave'];
    else
        sinal = sprintf('%s/Comando J%d', modelo, k);
    end
    amplitude = num2str(0.1 * (ativa == k));
    set_param(sinal, 'Amplitude', amplitude, 'Bias', amplitude, ...
        'Frequency', '1', 'Phase', '-pi/2', 'SampleTime', '0');
end
set_param(modelo, 'StopTime', '7');
fprintf('Teste selecionado: J%d. Clique em Run.\n', ativa);
end

function definir_ajuste(bloco, translacao, eixo, angulo)
set_param(bloco, 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', translacao, 'TranslationCartesianOffsetUnits', 'mm');
if abs(str2double(angulo)) < 1e-7
    set_param(bloco, 'RotationMethod', 'None');
else
    set_param(bloco, 'RotationMethod', 'ArbitraryAxis', ...
        'RotationArbitraryAxis', eixo, 'RotationAngle', angulo, 'RotationAngleUnits', 'deg');
end
end

function definir_solido(bloco, arquivo, v)
set_param(bloco, 'ExtGeomFileName', arquivo, 'InertiaType', 'Custom', ...
    'Mass', num2str(v(1), 10), 'MassUnits', 'kg', ...
    'CenterOfMass', mat2str(v(2:4),10), 'CenterOfMassUnits', 'mm', ...
    'MomentsOfInertia', mat2str(v(5:7),10), 'MomentsOfInertiaUnits', 'kg*m^2', ...
    'ProductsOfInertia', mat2str(v(8:10),10), 'ProductsOfInertiaUnits', 'kg*m^2');
end

function bloco = copiar(modelo, original, novo, posicao)
bloco = [modelo '/' novo];
add_block([modelo '/' original], bloco, 'Position', posicao);
end

function ligar(modelo, origem, destino)
add_line(modelo, origem, destino, 'autorouting', 'on');
end
