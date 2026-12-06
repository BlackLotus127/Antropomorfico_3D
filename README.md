# Meca500 no Simscape Multibody

Modelo do braço Mecademic Meca500 com seis juntas rotativas e flange livre. O script contém os arquivos CAD usados para montar o braço e os cálculos de cinemática e dinâmica.

## Como abrir no MATLAB Online

1. Baixe `meca500_projeto.m` deste repositório e envie o arquivo para uma pasta do MATLAB Drive.
2. Abra essa pasta no MATLAB Online e execute na Command Window:

   ```matlab
   meca500_projeto
   ```

O script gera o modelo `Meca500_braco_limpo/Meca500_braco_6GL.slx`. Você precisa ter acesso ao Simulink, Simscape e Simscape Multibody.

## Testar e calcular

```matlab
meca500_projeto(0)                     % Posição zero
meca500_projeto(2)                     % Testa a J2 (use 1 a 6)
q = zeros(6,1);
dq = zeros(6,1);
ddq = zeros(6,1);
dados = meca500_projeto('calculos', q, dq, ddq);
```

Use radianos, rad/s e rad/s². Os cálculos retornam a pose da flange, o Jacobiano e os termos dinâmicos. As propriedades inerciais são estimativas a partir do CAD.
