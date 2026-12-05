function montar_placa_meca500()
% Acrescenta a placa STAP01 a uma copia do modelo com o percurso A-B.
origem = 'Meca500_percurso_AB';
modelo = 'Meca500_AB_com_placa';
load_system(origem);
arquivo = get_param(origem, 'FileName');
pasta = fileparts(arquivo);
nomeSTEP = 'M500 STAP01 adapter.stp';
step = fullfile(pasta, nomeSTEP);
if ~isfile(step)
    pastaCAD = fileparts(get_param([origem '/Origem R do link 6'], 'ExtGeomFileName'));
    step = fullfile(pastaCAD, nomeSTEP);
end
assert(isfile(step), 'Envie M500 STAP01 adapter.stp para a pasta do modelo.');
saida = fullfile(pasta, [modelo '.slx']);
assert(~bdIsLoaded(modelo) && ~isfile(saida), ...
    'Ja existe Meca500_AB_com_placa. Abra a copia existente para simular.');
[ok, detalhe] = copyfile(arquivo, saida);
assert(ok, '%s', detalhe);

try
    load_system(saida);
    flange = [modelo '/Origem R do link 6'];
    ajusteOriginal = [modelo '/J6 para Link 6'];
    pos = get_param(flange, 'Position');
    ajuste = [modelo '/Flange para placa STAP01'];
    placa = [modelo '/Placa STAP01'];

    add_block(ajusteOriginal, ajuste, 'Position', pos + [135 0 135 0]);
    set_param(ajuste, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', '[76.3536 -51.5490 169.5923]', ...
        'TranslationCartesianOffsetUnits', 'mm');
    add_block(flange, placa, 'Position', pos + [270 0 270 0]);
    set_param(placa, 'ExtGeomFileName', step, 'UnitType', 'FromFile', ...
        'InertiaType', 'Custom', 'Mass', '0.008545632', 'MassUnits', 'kg', ...
        'CenterOfMass', '[0 0.0200794 2.4921152]', 'CenterOfMassUnits', 'mm', ...
        'MomentsOfInertia', '[4.338846e-7 5.452430e-7 9.390757e-7]', ...
        'MomentsOfInertiaUnits', 'kg*m^2', ...
        'ProductsOfInertia', '[-1.199609e-9 0 0]', 'ProductsOfInertiaUnits', 'kg*m^2');

    terminal = get_param(ajusteOriginal, 'PortHandles');
    portasAjuste = get_param(ajuste, 'PortHandles');
    portasPlaca = get_param(placa, 'PortHandles');
    % O frame F do ajuste anterior coincide com o frame R da flange.
    add_line(modelo, terminal.RConn(1), portasAjuste.LConn(1), 'autorouting', 'on');
    add_line(modelo, portasAjuste.RConn(1), portasPlaca.RConn(1), 'autorouting', 'on');
    set_param(modelo, 'SimulationCommand', 'update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo), close_system(modelo, 0); end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
fprintf('Placa STAP01 instalada na copia. Clique em Run para testar.\n');
end
