# Meca500 R4 no Simulink

## Abrir o braço de seis eixos

1. Envie `montar_meca500_completo.m` para a pasta do `Meca500_J1.slx` no MATLAB Online. Mantenha os STEP de Link 0 a Link 6 na mesma pasta, ou na pasta já usada pelo Link 1.
2. Execute `montar_meca500_completo` na Command Window. O script cria `Meca500_6GL.slx` como cópia do modelo J1. Ao abrir, a J6 recebe o comando de teste e as outras ficam em zero.
3. Clique em **Run**. Compare a posição inicial com a montagem oficial no SolidWorks. Para testar outro eixo, execute `montar_meca500_completo(3)`, por exemplo, com o modelo completo aberto. Pode usar qualquer número de 1 a 6. O teste selecionado é aplicado só ao modelo aberto e pode ser salvo pelo menu **Save**.

## Ajustes geométricos para a posição zero

A base usa +90° em torno de +X com translação zero. Para cada junta, use dois blocos Rigid Transform. A coluna **Antes** vai do referencial anterior à porta B da junta. A coluna **Depois** vai da porta F ao referencial R do elo. Use **Cartesian** em mm para as translações e **Arbitrary Axis** em graus para as rotações. Com ângulo zero, pode usar **None**. As translações estão expressas nos eixos da porta B de cada Rigid Transform.

| Junta | Antes, translação (mm) | Antes, eixo / ângulo | Depois, translação (mm) | Depois, eixo / ângulo |
|---|---|---|---|---|
| J1 | `[-15.54307093 0 0]` | `[0 0 1]` / 0° | `[0 0 49.37816255]` | `[0 0 -1]` / 90° |
| J2 | `[0 0 0]` | `[-1 0 0]` / 90° | `[0 49.37016255 15.54307093]` | `[0.7071067812 0 0.7071067812]` / 180° |
| J3 | `[-15.54307093 184.3701625 0]` | `[0 1 0]` / 90° | `[0 -184.3701625 15.54307093]` | `[0 -1 0]` / 90° |
| J4 | `[-15.54307093 222.3745625 119.9986]` | `[0 0 1]` / 2.050507937e-10° | `[0 0 0]` | `[0 0 1]` / 90° |
| J5 | `[0 0 0]` | `[0.5773502692 0.5773502692 -0.5773502692]` / 120° | `[120 -222.3745625 15.54307093]` | `[0 -1 0]` / 90° |
| J6 | `[-15.54307093 222.3745625 120]` | `[0 0 1]` / 2.33885535e-13° | `[76.35361581 -51.54482829 -99.59359775]` | `[0 0 -1]` / 180° |

Os ajustes reproduzem a posição zero do CAD. Os eixos seguem a geometria do braço e a convenção adotada no teste J1/J2. Confira o sentido positivo de J3 a J6 com as indicações A3–A6 do CAD antes de aplicar trajetórias do controlador real.

## Limites oficiais

| Junta | Faixa (°) | Velocidade máxima R4 (°/s) |
|---|---|---:|
| J1 | −175 a 175 | 225 |
| J2 | −70 a 90 | 225 |
| J3 | −135 a 70 | 225 |
| J4 | −170 a 170 | 350 |
| J5 | −115 a 115 | 350 |
| J6 | −36.000 a 36.000 | 500 |

[Manual técnico da Mecademic](https://resources.mecademic.com/en/doc/MC-UM-MECA500/2026.B/manual/technical-specifications.html) · [Referenciais e posição zero](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/basic-theory-and-definitions.html) · [CAD do fabricante](https://resources.mecademic.com/en/files/meca500.html)

## Propriedades físicas

O CSV `meca500_inercia_estimada.csv` apresenta as propriedades dos sete sólidos. O script incorpora esses valores. A estimativa usa densidade efetiva uniforme de 2.070,24 kg/m³ para reproduzir a massa total publicada de 4,6 kg. Os centros de massa usam a origem R do STEP. Os momentos e produtos usam eixos paralelos a R com origem no centro de massa. Os produtos seguem a ordem [Iyz Izx Ixy]. A distribuição real de massa e os torques físicos ainda precisam de validação.

O primeiro teste com movimento prescrito verifica o encaixe e o eixo de cada junta. A garra e a caixa ainda precisam entrar no modelo.
