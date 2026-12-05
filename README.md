# Meca500 R4 antropomórfico no Simulink

Modelo de seis eixos do Meca500 R4 com a garra MEGP 25LS. O projeto inclui um percurso A–B com movimento prescrito e um ensaio separado de fechamento dos dedos em torno de uma caixa fixa.

## Abrir no MATLAB Online

Coloque o repositório no MATLAB Drive com a estrutura de pastas preservada. Abra a raiz do projeto no MATLAB Online com Simulink e Simscape Multibody.

- [modelos](modelos) contém o SLX inicial e recebe os modelos gerados pelos scripts.
- [scripts](scripts) contém as etapas de montagem e os ensaios.
- [cad](cad) contém os STEP do braço e da garra, os [STEP de teste](cad/teste) e os [ZIPs originais](cad/originais).
- [docs](docs) contém o guia e a tabela de inércias.
- [pacotes](pacotes) contém o ZIP independente para testar os dedos.

Na raiz do projeto, adicione as pastas ao caminho do MATLAB e aponte o modelo inicial para os STEP locais:

```matlab
addpath(fullfile(pwd, 'scripts'), fullfile(pwd, 'modelos'))
load_system(fullfile(pwd, 'modelos', 'Meca500_J1.slx'))
set_param('Meca500_J1/Origem R do link 0', 'ExtGeomFileName', ...
    fullfile(pwd, 'cad', 'Link 0 (Base).stp'))
set_param('Meca500_J1/Origem R do link 1', 'ExtGeomFileName', ...
    fullfile(pwd, 'cad', 'Link 1.stp'))
save_system('Meca500_J1')
```

Na mesma pasta, execute os comandos na ordem abaixo. Cada comando cria um novo arquivo SLX a partir da etapa anterior.

```matlab
montar_meca500_completo
testar_percurso_meca500
montar_placa_meca500
montar_garra_meca500
montar_teste_dedos_meca500
```

O script `montar_meca500_j2` permite testar somente a montagem até a J2. Ele pode ser executado separadamente a partir do modelo inicial.

Abra o modelo da etapa desejada e clique em **Run**. No Multibody Explorer, use o botão de reprodução na barra inferior. O ensaio dos dedos mantém a caixa de 50 g fixa para verificar a abertura e o encaixe. O transporte da caixa com contato físico ainda precisa ser implementado. A versão mais recente do script dos dedos ajusta a configuração da junta prismática e ainda precisa de teste no MATLAB Online.

## Arquivos de referência

- [Guia das seis juntas](docs/Meca500_6GL_guia.md)
- [Propriedades inerciais estimadas pelo CAD](docs/meca500_inercia_estimada.csv)
- [ZIPs originais do fabricante](cad/originais)
- [Página oficial de CAD do Meca500 e da MEGP 25LS](https://resources.mecademic.com/en/files/meca500.html)
