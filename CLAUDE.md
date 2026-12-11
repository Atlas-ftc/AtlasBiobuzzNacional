# Atlas FTC #27184 — contexto para o Claude Code

Robô da equipe **Atlas** (FIRST Tech Challenge, temporada BIOBUZZ, programa Robótica Araçás / SESI-ES).
Quem programa são **alunos do Ensino Médio**, com o técnico. Responda **em português**.

## Como trabalhar com a equipe

- **Explique o porquê** de cada mudança em linguagem simples: os alunos estão aprendendo (controle PID, feedforward, LQR, estatística).
- **Uma mudança por vez.** Se várias coisas mudarem juntas, não dá para saber o que resolveu.
- **Peça commit antes de mexer** em código de competição (TeleOp, autônomos, `MecanismosTimer`, `pedro/Constants`).
- **Coisas novas nascem em `Testes/`** e só vão para o código de competição depois de testadas no robô.
- Você **não consegue compilar nem rodar no robô**: diga sempre o que a equipe deve testar e o que observar. Se der erro de build, peça a mensagem completa.
- Prefira **dados a opinião**: telemetria, FTC Dashboard, CSV em `/sdcard/FIRST/`. Com amostras pequenas (ex.: 10 disparos), avise que a diferença pode ser sorte (teste exato de Fisher).

## Versões

- FTC SDK **12.0** (Gradle 9.1)
- Pedro Pathing **3.0.2** (`core`, `revhub`, `tuning`, `telemetry`) + **Ivy** 1.1.1 (comandos/Scheduler nos autônomos)
- FTC Dashboard 0.6.0 (`192.168.43.1:8080/dash`)

## Estrutura (TeamCode/src/main/java/org/firstinspires/ftc/teamcode)

| Pasta / arquivo | O que é |
|---|---|
| `TeleOp/TeleOpBiobuzz.java` | TeleOp de competição: field-centric com PID de heading, torre com "zero dinâmico" e desenrolamento, shooter, intake, flores |
| `Autonomos/Azul|Vermelho/HiveUp|HiveDown/` | Autônomos (Pedro 3 + Ivy) |
| `Mecanismos/MecanismosTimer.java` | Shooter, intake, transfer, flores e retorno da torre usados nos autônomos |
| `pedro/Constants.java` | Configuração do Pedro: motores, Pinpoint, Foresight |
| `Subsistemas/ShooterControlado.java` | Controle novo do shooter (feedforward + LQR + integral lenta + compensação de bateria). **Ainda não integrado** ao código de competição da V2 |
| `Testes/IdentificacaoShooter.java` | Mede kS, kV, kA do shooter e calcula o ganho do LQR |
| `Testes/TesteShooterControle.java` | Compara 3 controladores do shooter; grava CSV por execução |
| `Testes/MonitorPinpoint.java` | Detecta falhas do Pinpoint (reinício, leitura zerada, congelamento) |
| `Testes/DiagnosticoLocomocao.java` | Mede cada roda suspensa (rotação, corrente) e arrancadas no chão (vel. máx., aceleração, direção real, giro indesejado) |
| `Testes/TeleOpLocomocaoTeste.java` | Drive do TeleOpBiobuzz com as correções (trava inteligente, compensação de strafe, prioridade à translação, curva no stick, loop rápido); BACK alterna original/novo; cronômetro de volta |

## Hardware (nomes na configuração do robô)

- Drive mecanum: `superiorEsquerdo`, `superiorDireito`, `inferiorEsquerdo`, `inferiorDireito`
  - Atenção: as direções no `TeleOpBiobuzz` (FL REV, FR REV, BL FWD, BR FWD) são diferentes das do `pedro/Constants` (FL REV, FR FWD, BL REV, BR FWD), porque o TeleOp tem mixagem própria. Não "corrija" uma pela outra sem testar.
- `shooter` (REVERSE, FLOAT, encoder obrigatório), `intake`, `transfer` (REVERSE), `torre` (encoder), servos `Flower` e `Flower1`
- `pinpoint` (goBILDA Pinpoint): pods 4-Bar, xPodOffset = 0.856 in, yPodOffset = −5.337 in, X FORWARD, Y REVERSED

## O que já sabemos do shooter (testes de 08–09/12/2026)

- Modelo (potência equivalente a 12 V): **kS = 0,115, kV = 0,0004156 por tick/s, τ = 0,786 s**, R² = 0,9998, velocidade máx. ≈ 2130 ticks/s. O modelo muda de um dia para o outro (em 09/12 precisou ~12% menos potência), por isso o controle precisa de feedback/integral.
- A medida de velocidade do encoder tem **resolução de 20 ticks/s**. Tolerâncias menores que ~40 ticks/s só fazem o motor tremer.
- PIDF do hub, FF+P e FF+LQR tiveram **desempenho praticamente igual** nas rajadas: a queda por bola (60–100 ticks/s) é limitada pela inércia da roda.
- **O que mais afeta o acerto é a velocidade escolhida** (teste de disparo único, uma posição só):
  velocidade real ~1133 → 8/10, ~1184 → 8/10, **~1231 → 2/10** (p = 0,004). Existe uma faixa boa, e acima dela o acerto despenca.
- Com o PIDF do hub, a roda roda ~15–17 ticks/s **acima** do alvo. Os valores atuais (TeleOp Y = 1170, X/B = 1190, autônomo 1180) ficam na **borda de cima** da faixa boa.

## Pendências (em ordem de prioridade)

1. **Autônomos podem travar para sempre**: `waitUntil(shooterNaVelocidade)` e `follow()` não têm limite de tempo. Se o encoder do shooter falhar, nenhum mecanismo liga. Adicionar timeouts.
2. Integrar o `ShooterControlado` no `MecanismosTimer` (autônomos) e no `TeleOpBiobuzz`. Tirar o `setPIDFCoefficients` de dentro do loop do TeleOp.
3. Ajustar as velocidades do shooter para o meio da faixa boa (~1150–1160 na posição testada) e montar uma **tabela velocidade × distância** (usar a odometria para escolher a velocidade).
4. **Emendar os paths**: em `HiveUp2Tips`, o path 1 termina em y = 130,8 e o path 2 começa em y = 123,8; o path 2 termina com heading 0° e o path 3 começa com 90°; o path 6 termina em y = 23,2 e o path 7 começa em y = 20,2. Conferir os outros autônomos.
5. **Locomoção (robô ~10 kg):** o piloto relata demora de resposta, tranco ao voltar o heading, robô torto na diagonal e velocidade inconstante. O Pedro mediu 53,9 pol/s (frente) e 38,6 pol/s (lado), ~45% dos ~120 pol/s teóricos. Rodar `DiagnosticoLocomocao`, depois comparar TeleOps com o `TeleOpLocomocaoTeste`.
6. TeleOp não configura o Pinpoint no init (depende do que o autônomo deixou). Avaliar.

## Boas práticas que a equipe adotou

- Bulk caching (`LynxModule.BulkCachingMode.MANUAL` + `clearBulkCache()` a cada ciclo).
- Não enviar comandos repetidos ao hub a cada ciclo (ex.: PIDF).
- Ler a tensão da bateria com pouca frequência (a cada ~10 ciclos).
- Testes com bolas: alvo igual em todos os modos, ordem alternada ou sorteada, mesma posição, bateria acima de 12,2 V.
