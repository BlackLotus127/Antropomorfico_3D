function montar_meca500_j2()
% Cria e atualiza Meca500_J2 a partir do arquivo Meca500_J1 anexado.
% Execute na pasta do modelo ou coloque este script na mesma pasta dele.
origem = which('Meca500_J1.slx');
if isempty(origem)
    origem = fullfile(fileparts(mfilename('fullpath')), 'Meca500_J1.slx');
end
assert(isfile(origem), 'Coloque o script na pasta de Meca500_J1.slx.');
pasta = fileparts(origem);
modelo = 'Meca500_J2';
saida = fullfile(pasta, [modelo '.slx']);
assert(~isfile(saida) && ~bdIsLoaded(modelo), ...
    'Ja existe Meca500_J2. Renomeie a copia existente antes de executar.');
[ok, mensagem] = copyfile(origem, saida);
assert(ok, '%s', mensagem);

try
    load_system(saida);
    link1 = [modelo '/Origem R do link 1'];
    pastaCAD = fileparts(get_param(link1, 'ExtGeomFileName'));
    geometria = fullfile(pastaCAD, 'Link 2.stp');
    if ~isfile(geometria)
        geometria = fullfile(pasta, 'Link 2.stp');
    end
    assert(isfile(geometria), 'Envie Link 2.stp para a pasta do modelo.');

    antes = copiar(modelo, 'Primeiro ajuste', 'Link 1 para J2', [230 280 270 320]);
    depois = copiar(modelo, 'Segundo ajuste', 'J2 para Link 2', [430 280 470 320]);
    junta = copiar(modelo, 'J1', 'J2', [330 280 370 320]);
    link2 = copiar(modelo, 'Origem R do link 1', 'Origem R do link 2', [545 280 585 320]);

    set_param(antes, 'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', ...
        'RotationAngle', '-90', 'RotationAngleUnits', 'deg', ...
        'TranslationCartesianOffset', '[0 0 0]', 'TranslationCartesianOffsetUnits', 'mm');
    set_param(depois, 'RotationMethod', 'ArbitraryAxis', ...
        'RotationArbitraryAxis', '[1 0 1]/sqrt(2)', 'RotationAngle', '180', ...
        'RotationAngleUnits', 'deg', 'TranslationCartesianOffset', ...
        '[0 49.370163 15.543071]', 'TranslationCartesianOffsetUnits', 'mm');

    set_param(link2, 'ExtGeomFileName', geometria, 'InertiaType', 'Custom', ...
        'Mass', '1.32372974', 'MassUnits', 'kg', ...
        'CenterOfMass', '[-15.361188 100.065578 -5.874424]', 'CenterOfMassUnits', 'mm', ...
        'MomentsOfInertia', '[0.00331303616 0.001479612 0.0039872661]', ...
        'MomentsOfInertiaUnits', 'kg*m^2', ...
        'ProductsOfInertia', '[6.64446971e-5 -3.93571734e-7 -4.07870349e-5]', ...
        'ProductsOfInertiaUnits', 'kg*m^2');

    sinal = copiar(modelo, 'Sine Wave', 'Comando da J2', [230 385 260 415]);
    entrada = copiar(modelo, sprintf('Simulink-PS\nConverter'), 'Entrada J2 em rad', [300 392 315 408]);
    medicao = copiar(modelo, sprintf('PS-Simulink\nConverter'), 'Medicao J2 em rad', [430 407 445 423]);
    grafico = copiar(modelo, 'Scope', 'Angulo da J2', [500 399 530 431]);

    set_param(sinal, 'Amplitude', '0.1', 'Bias', '0.1', ...
        'Frequency', '1', 'Phase', '-pi/2', 'SampleTime', '0');
    set_param([modelo '/Sine Wave'], 'Amplitude', '0', 'Bias', '0');
    set_param(modelo, 'StopTime', '7');

    anterior = get_param([modelo '/Segundo ajuste'], 'PortHandles');
    a = get_param(antes, 'PortHandles');
    j = get_param(junta, 'PortHandles');
    d = get_param(depois, 'PortHandles');
    l = get_param(link2, 'PortHandles');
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

    set_param(modelo, 'SimulationCommand', 'update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo)
        close_system(modelo, 0);
    end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
fprintf('Meca500_J2 salvo e atualizado. Clique em Run e abra Angulo da J2.\n');
end

function bloco = copiar(modelo, original, novo, posicao)
bloco = [modelo '/' novo];
add_block([modelo '/' original], bloco, 'Position', posicao);
end

function ligar(modelo, origem, destino)
add_line(modelo, origem, destino, 'autorouting', 'on');
end
