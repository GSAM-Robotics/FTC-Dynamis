# Geometria das rotas BIOBUZZ

Abra index.html para ver as 12 configurações. Cada SVG está em escala no campo nominal de 3,6576 m. A seta curta identifica a frente do chassi; a linha magenta sai pela traseira e termina na abertura. Os retângulos cinza são envelopes de exclusão. Caminhos coincidentes de cores diferentes representam ida e recuo.

| RED | Centro de tiro X, Y (m) | Frente | Traseira | Distância horizontal centro–abertura | Percurso total 1 / 2 |
|---|---|---:|---:|---:|---:|
| SCORE_FIRST | +1,6088; −0,3240 | 0° | 180° | 1,2084 m | 3,942 / 4,991 m |
| SCORE_SECOND | −1,3900; −0,2548 | 176° | 356° | 0,9920 m | 2,549 / 4,236 m |

BLUE gira a planta inteira em 180°. Em SECOND, Y deriva da reta que passa pelo centro da abertura (−0,4004; −0,3240) e forma 4° com X. O quadrado girado tem semiextensão em cada eixo de 0,22 × (cos 4° + sen 4°) = 0,2348 m. A folga nominal à parede Scoring é 20,4 cm. A projeção do chassi termina em X = −1,6248 m, deixando pelo menos 2,5 cm até o envelope conservador da FLOWER que começa em X = −1,65 m. O giro de aproximação ocorre em X = −1,32 m. Depois da aproximação reta de 7,0 cm, a visão verifica o alvo com os motores parados. A catapulta só é acionada quando o cluster da CELL elevada, o ângulo, a pose e a reserva de tempo passam nas verificações.

## Visada e entrada na CELL

A abertura elevada tem cerca de 20 × 14 polegadas e sua borda vai de aproximadamente 53,5 a 65,6 polegadas do piso. A linha horizontal de tiro chega pelo lado aberto, com desvio em planta de 0° em FIRST e 4° em SECOND. A abertura está inclinada. A trajetória do centro do POLLEN precisa atravessar a abertura para dentro, com folga às bordas. O alcance horizontal sozinho não determina se isso ocorre.

Estimativa óptica na pose final, câmera a 0,45 m do piso e 0,22 m para trás do centro: o centro virtual da abertura está a aproximadamente 47° de elevação em FIRST e 54° em SECOND. Os quatro marcadores físicos estão na face inferior. Projetando a faixa dos adesivos a partir da geometria nominal do cluster (centros laterais externos ±6,50 pol., marcadores de 3,25 pol., offsets 7,1874 e 5,622 pol., inclinação de 30°), o enquadramento vertical aproximado das extremidades é 37–41° em FIRST e 43–49° em SECOND. A extensão horizontal é de aproximadamente ±12° e ±16°, respectivamente, na câmera nivelada. São estimativas para especificar o ensaio. O código ainda configura CAMERA_PITCH = 0°. Uma câmera nivelada com campo vertical estreito pode perder todos os marcadores. Medir a inclinação real, verificar no preview em AMBOS os pontos (pré-alinhamento e tiro) e ajustar CAMERA_PITCH à montagem. O teste simulado injeta uma detecção válida; apenas o hardware pode comprovar enquadramento, oclusão, foco e estabilidade do cluster e o disparo real de quatro POLLEN.

[Manual e CAD FIRST](https://ftc-resources.firstinspires.org/ftc/field) · [Clusters de AprilTags e condição da CELL](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html)

## Verificação nominal

Os mapas foram gerados executando o Routes.java da branch com odometria ideal e detector simulado. O traçado registra cada giro e deslocamento, a pose no acionamento do Shooter e a última pose após o retorno. Verificados os 12 traçados contra as paredes e envelopes de obstáculos, com chassi orientado de 44 × 44 cm, amostras de no máximo 3 mm ou 0,25° e teste de interseção por eixos separadores. Foram conferidos o sentido do disparo, o alinhamento com a abertura e os destinos de PARK. Isso não mede derrapagem, tempo real, projeções fora do chassi, obstruções por POLLEN/aliado ou a balística. Ensaiar especialmente a margem da FLOWER, a visibilidade em SECOND e o arco de lançamento sob carga.
