# Rotas autônomas BIOBUZZ

Abra index.html para ver as 12 configurações RED e BLUE no campo nominal de 3,6576 × 3,6576 m. Cada mapa usa o traçado emitido pelo Routes.java com odometria simulada. Os quadrados mostram o chassi de 44 × 44 cm com a frente indicada por setas. O magenta liga a pose de tiro ao centro da abertura em planta. Os mapas mostram a execução nominal com a câmera desconectada.

| Estratégia RED | Centro no disparo (X, Y) | Frente / disparo traseiro | Distância horizontal à abertura | Folga à parede |
|---|---|---|---:|---:|
| SCORE_FIRST 1/2 · Audience Side | (+1,5344 m, −0,3240 m) | 0° / 180° | 1,1340 m | 7,44 cm |
| SCORE_SECOND 1/2 · Scoring Side | (−1,4001 m, −0,0747 m) | 166° / 346° | 1,0303 m | 16,20 cm |

BLUE gira as posições e orientações em 180°. A folga é medida do canto mais próximo da parede. Em FIRST, ela passou de 14,88 para 7,44 cm. Em SECOND, passou de 32,40 para 16,20 cm. A traseira de SECOND aponta à abertura por uma reta a 14° de X em planta. A nova posição deixa 25,31 cm até o envelope da FLOWER na pose de tiro. Nos dois lados, o robô vira antes do avanço final e recua na direção de aproximação antes de girar para o PARK.

| Rota (RED e BLUE) | Reta acumulada | Folga mínima FLOWER | Folga mínima aos envelopes sólidos |
|---|---:|---:|---:|
| SCORE_FIRST 1 | 3,793 m | 43,00 cm | 4,89 cm |
| SCORE_FIRST 2 | 4,820 m | 14,42 cm | 4,89 cm |
| SCORE_SECOND 1 | 3,041 m | 14,42 cm | 14,42 cm |
| SCORE_SECOND 2 | 4,555 m | 14,50 cm | 4,89 cm |
| PARK_ONLY 1 | 0,404 m | 51,14 cm | 51,14 cm |
| PARK_ONLY 2 | 0,449 m | 61,40 cm | 61,40 cm |

A tabela inclui os giros, com amostras a cada 0,25° ou 3 mm. As paredes foram verificadas separadamente e têm folga zero no início por projeto. Os 4,89 cm aparecem na travessia do corredor adjacente ao envelope do HIVE. Para duas incertezas combinadas de 2,5 cm de posição e 2,5° de rotação, desconte cerca de 3,86 cm das folgas nominais, antes de considerar a resolução amostral. Isso deixa as menores folgas à FLOWER de SECOND em cerca de 10,6 cm no cenário conservador. O teste em quadra deve medir o erro combinado de largada, odometria e orientação. Na própria pose de tiro de SECOND a folga conservadora à FLOWER continua acima de 10 cm.

Em FIRST 2, a lateral de maior X fica 5,5 cm além da junta X=+1,2192 m. Em SECOND 1, a lateral de menor Y fica 5,5 cm além da junta Y=−1,2192 m. Em SECOND 2, a lateral de menor X fica 8,5 cm para o lado X negativo da junta X=0. As três largadas mantêm a face traseira contra a parede. BLUE aplica as mesmas referências giradas 180°.

## Mira e verificação

Odômetro e IMU conduzem todas as rotas SCORE à estação e calculam o heading traseiro em função da posição estimada. O disparo exige até 2,5 cm de erro de posição, até 2,5° de erro em relação à linha geométrica para a CELL e tempo reservado para estacionamento. A câmera pode corrigir apenas o heading e precisa de dois quadros coerentes do cluster esperado, com correção máxima de 1,5°. A leitura dura até 200 ms, com até 450 ms para o giro e mais 450 ms para recuperar a mira geométrica quando necessário, dentro do prazo de disparo. Sem leitura aproveitável, vale a mira geométrica. O Shooter opera com a mesma rotina.

As 12 configurações passaram em quatro cenários simulados: câmera desconectada, detecção coerente, câmera sem detecção e leitura fora do limite. Foram 48 percursos completos e 32 acionamentos simulados do Shooter. O teste verificou colisões pelos polígonos do chassi, a orientação de tiro, o limite de correção óptica e a pose final. Em SCORE_SECOND sem visão, a escolha da CELL elevada pressupõe que o aliado já virou o HIVE. A planta e a cinemática simulada não confirmam o estado físico do HIVE, o arco dos POLLEN, a calibração da câmera, a movimentação do aliado ou a precisão dos encoders e da IMU sob carga.
