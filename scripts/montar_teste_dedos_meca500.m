function montar_teste_dedos_meca500()
% Testa o fechamento simetrico da MEGP 25LS com uma caixa fixa.
origem = 'Meca500_AB_com_garra';
modelo = 'Meca500_teste_dedos';
load_system(origem);
arquivo = get_param(origem, 'FileName');
pasta = fileparts(mfilename('fullpath'));
pastaOrganizada = fullfile(fileparts(pasta),'cad','teste');
if isfolder(pastaOrganizada), pasta = pastaOrganizada; end
nomes = {'Dedo_D.stp','Dedo_E.stp','Caixa_teste.stp'};
for k = 1:numel(nomes)
    assert(isfile(fullfile(pasta,nomes{k})), 'Arquivo STEP ausente: %s', nomes{k});
end
saida = fullfile(fileparts(arquivo),[modelo '.slx']);
assert(~bdIsLoaded(modelo) && ~isfile(saida), 'Ja existe Meca500_teste_dedos.');
[ok,mensagem] = copyfile(arquivo,saida);
assert(ok,'%s',mensagem);
try
    load_system(saida);
    load_system('sm_lib');
    mw = get_param(modelo,'ModelWorkspace');
    for k = 1:6
        % A copia fica na pose zero para testar apenas a garra.
        assignin(mw,sprintf('trajJ%d',k),[0 0; 7 0]);
    end
    fonte = [modelo '/Placa para garra'];
    g = get_param(fonte,'PortHandles');
    xyz = [391.32889 126 9.004995; 349.32889 126 9.004995];
    pos = get_param([modelo '/Garra MEGP 25LS'],'Position');
    inercia = '[2.60312331e-7 5.24286393e-8 2.45690970e-7]';
    for k = 1:2
        lado = 3-2*k;
        desloc = [170 115*k 170 115*k];
        antes = copiar(modelo,'Placa para garra',sprintf('Guia dedo %d',k),pos+desloc);
        depois = copiar(modelo,'Placa para garra',sprintf('Orientacao dedo %d',k),pos+desloc+[190 0 190 0]);
        set_param(antes,'RotationMethod','StandardAxis','RotationStandardAxis','+Y', ...
            'RotationAngle',num2str(-90*lado),'RotationAngleUnits','deg', ...
            'TranslationCartesianOffset',mat2str(xyz(k,:)));
        set_param(depois,'RotationMethod','StandardAxis','RotationStandardAxis','+Y', ...
            'RotationAngle',num2str(90*lado),'RotationAngleUnits','deg','TranslationCartesianOffset','[0 0 0]');
        junta = [modelo sprintf('/Prisma dedo %d',k)];
        add_block('sm_lib/Joints/Prismatic Joint',junta,'Position',pos+desloc+[95 0 95 0]);
        configurar_junta_prismatica(junta);
        dedo = copiar(modelo,'Garra MEGP 25LS',sprintf('Dedo %d',k),pos+desloc+[285 0 285 0]);
        definir_solido(dedo,fullfile(pasta,nomes{k}),'0.004023', ...
            mat2str([lado*3.2248322 10.9697987 0]),inercia,mat2str([0 0 lado*2.32399329e-8]));
        sinal = [modelo sprintf('/Comando dedo %d',k)];
        add_block('simulink/Sources/Sine Wave',sinal,'Position',pos+desloc+[5 55 5 55], ...
            'Amplitude','0.003','Bias','0.003','Frequency','1','Phase','-pi/2','SampleTime','0');
        conv = copiar(modelo,'Entrada J2 em rad',sprintf('Entrada dedo %d em m',k),pos+desloc+[65 55 45 40]);
        set_param(conv,'Unit','m');
        a = get_param(antes,'PortHandles'); j = get_param(junta,'PortHandles');
        b = get_param(depois,'PortHandles'); d = get_param(dedo,'PortHandles');
        s = get_param(sinal,'PortHandles'); c = get_param(conv,'PortHandles');
        ligar(modelo,g.RConn(1),a.LConn(1));
        ligar(modelo,a.RConn(1),j.LConn(1));
        ligar(modelo,j.RConn(1),b.LConn(1));
        ligar(modelo,b.RConn(1),d.RConn(1));
        ligar(modelo,s.Outport(1),c.Inport(1));
        ligar(modelo,c.RConn(1),j.LConn(2));
    end
    pos = get_param([modelo '/World Frame'],'Position');
    suporte = copiar(modelo,'Placa para garra','Pose fixa da caixa',pos+[130 -115 130 -115]);
    set_param(suporte,'RotationMethod','ArbitraryAxis','RotationArbitraryAxis','[0 1 -1]/sqrt(2)', ...
        'RotationAngle','180','RotationAngleUnits','deg', ...
        'TranslationCartesianOffset','[-15.54306 -206.397315 184.21015]');
    caixa = copiar(modelo,'Garra MEGP 25LS','Caixa teste 50 g',pos+[290 -115 290 -115]);
    definir_solido(caixa,fullfile(pasta,nomes{3}),'0.05','[0 0 0]', ...
        '[2.133333333e-6 4.816666667e-6 4.816666667e-6]','[0 0 0]');
    mundo = get_param([modelo '/World Frame'],'PortHandles');
    b = get_param(suporte,'PortHandles'); c = get_param(caixa,'PortHandles');
    ligar(modelo,mundo.RConn(1),b.LConn(1));
    ligar(modelo,b.RConn(1),c.RConn(1));
    set_param(modelo,'StopTime','7');
    set_param(modelo,'SimulationCommand','update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo), close_system(modelo,0); end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
end

function configurar_junta_prismatica(bloco)
% Localiza as opcoes da mascara em vez de supor o nome de Force.
mascara = Simulink.Mask.get(bloco);
parametros = mascara.Parameters;
selecionar_opcao(bloco,parametros,{'Automatically Computed','ComputedForce','ComputedTorque','Computed'}, 'force');
selecionar_opcao(bloco,parametros,{'Provided by Input','InputMotion'}, 'motion');
end

function selecionar_opcao(bloco,parametros,opcoes,tipo)
for k = 1:numel(parametros)
    p = parametros(k);
    chave = lower(string(p.Name) + " " + string(p.Prompt));
    if ~contains(chave,'actuation') && ~strcmpi(strtrim(p.Prompt),tipo)
        continue
    end
    if strcmp(tipo,'motion')
        corresponde = contains(chave,'motion');
    else
        corresponde = contains(chave,'force') || contains(chave,'torque');
    end
    if ~corresponde, continue, end
    valores = string(p.TypeOptions);
    for i = 1:numel(opcoes)
        escolha = find(strcmpi(valores,opcoes{i}),1);
        if ~isempty(escolha)
            set_param(bloco,p.Name,char(valores(escolha)));
            return
        end
    end
end
% O nome generico TorqueActuationMode tambem pode aparecer em juntas lineares.
dialogo = get_param(bloco,'DialogParameters');
if strcmp(tipo,'motion')
    nomes = {'MotionActuationMode'};
    valores = {'InputMotion'};
else
    nomes = {'TorqueActuationMode','ForceActuationMode'};
    valores = {'ComputedForce','ComputedTorque','Automatically Computed'};
end
for k = 1:numel(nomes)
    if ~isfield(dialogo,nomes{k}), continue, end
    for i = 1:numel(valores)
        try
            set_param(bloco,nomes{k},valores{i});
            return
        catch
            % Tenta o proximo valor aceito pela versao instalada.
        end
    end
end
error('Nao consegui configurar %s em %s. Parametros: %s', ...
    tipo,bloco,strjoin(fieldnames(dialogo),', '));
end

function bloco = copiar(modelo,original,novo,pos)
bloco = [modelo '/' novo];
add_block([modelo '/' original],bloco,'Position',pos);
end

function definir_solido(bloco,step,massa,cm,mi,pi)
set_param(bloco,'ExtGeomFileName',step,'UnitType','FromFile','InertiaType','Custom', ...
    'Mass',massa,'MassUnits','kg','CenterOfMass',cm,'CenterOfMassUnits','mm', ...
    'MomentsOfInertia',mi,'MomentsOfInertiaUnits','kg*m^2', ...
    'ProductsOfInertia',pi,'ProductsOfInertiaUnits','kg*m^2');
end

function ligar(modelo,origem,destino)
add_line(modelo,origem,destino,'autorouting','on');
end
