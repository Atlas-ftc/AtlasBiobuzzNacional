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
| `TeleOp/TeleOpBiobuzz.java` | TeleOp de competição: field-centric com PID de heading e a movimentação nova do `TeleOpLocomocaoTeste` (desde 14/12: trava inteligente, compensação de strafe, prioridade à translação, curva no stick, bateria; sem o modo precisão e sem o loop rápido), torre com "zero dinâmico" e desenrolamento, shooter, intake, flores |
| `Autonomos/Azul|Vermelho/HiveUp|HiveDown/` | Autônomos (Pedro 3 + Ivy) |
| `Mecanismos/MecanismosTimer.java` | Shooter, intake, transfer, flores e retorno da torre usados nos autônomos |
| `pedro/Constants.java` | Configuração do Pedro: motores, Pinpoint, Foresight |
| `Subsistemas/ShooterControlado.java` | Controle novo do shooter (feedforward + LQR + integral lenta + compensação de bateria + detecção de falha do encoder). Integrado no `MecanismosTimer` e no `TeleOpBiobuzz` atrás da chave `USAR_SHOOTER_CONTROLADO` (**desligada** até testar no robô) |
| `Mecanismos/Esperas.java` | `seguir(path, s)` e `esperarAte(nome, cond, s)`: esperas com timeout (usam `race` da Ivy) para os autônomos |
| `Mecanismos/TabelaShooter.java` | Velocidade do shooter pela distância até o alvo (interpolação linear). **Vazia** até medir; `ALVO_X/ALVO_Y` (72, 72) são estimativa |
| `Testes/TesteTabelaShooter.java` | Mede acerto por distância e velocidade usando a odometria do Pedro; grava CSV com x, y, distância e velocidade real |
| `Testes/IdentificacaoShooter.java` | Mede kS, kV, kA do shooter e calcula o ganho do LQR |
| `Testes/TesteShooterControle.java` | Compara 3 controladores do shooter; grava CSV por execução |
| `Testes/DiagnosticoPinpoint.java` | Mostra o Pinpoint **como está** (não reseta sozinho): status, firmware, yaw scalar, deriva e teste dos 90° (B = marca, X = recalibra IMU, A = reset). Config do `pedro/Constants`. Grava eventos em `/sdcard/FIRST/diagnostico_pinpoint.txt` |
| `Testes/DiagnosticoLocomocao.java` | Mede cada roda suspensa (rotação, corrente) e arrancadas no chão (vel. máx., aceleração, direção real, giro indesejado) |
| `Testes/TeleOpLocomocaoTeste.java` | Drive do TeleOpBiobuzz com as correções (trava inteligente, compensação de strafe, prioridade à translação, curva no stick, loop rápido); BACK alterna original/novo; cronômetro de volta |

## Hardware (nomes na configuração do robô)

- Drive mecanum: `superiorEsquerdo`, `superiorDireito`, `inferiorEsquerdo`, `inferiorDireito`
  - Atenção: as direções no `TeleOpBiobuzz` (FL REV, FR REV, BL FWD, BR FWD) são diferentes das do `pedro/Constants` (FL REV, FR FWD, BL REV, BR FWD), porque o TeleOp tem mixagem própria. Não "corrija" uma pela outra sem testar.
- No `TeleOpBiobuzz` (e no `DiagnosticoLocomocao`, que usa a mesma mixagem) `forwardField = left_stick_x` e `strafeField = left_stick_y`: os nomes estão **trocados**. O comando `forward=1` anda de **lado** e `strafe=1` anda para **frente** (o piloto não percebe porque os sticks também estão trocados). No diagnóstico, B = frente e X = lado já levam isso em conta.
- `shooter` (REVERSE, FLOAT, encoder obrigatório), `intake`, `transfer` (REVERSE), `torre` (encoder), servos `Flower` e `Flower1`
- `pinpoint` (goBILDA Pinpoint): pods 4-Bar, xPodOffset = 0.856 in, yPodOffset = −5.337 in, X FORWARD, Y REVERSED

## O que já sabemos do shooter (testes de 08–09/12/2026)

- Modelo (potência equivalente a 12 V): **kS = 0,115, kV = 0,0004156 por tick/s, τ = 0,786 s**, R² = 0,9998, velocidade máx. ≈ 2130 ticks/s. O modelo muda de um dia para o outro (em 09/12 precisou ~12% menos potência), por isso o controle precisa de feedback/integral.
- A medida de velocidade do encoder tem **resolução de 20 ticks/s**. Tolerâncias menores que ~40 ticks/s só fazem o motor tremer.
- PIDF do hub, FF+P e FF+LQR tiveram **desempenho praticamente igual** nas rajadas: a queda por bola (60–100 ticks/s) é limitada pela inércia da roda.
- **O que mais afeta o acerto é a velocidade escolhida** (teste de disparo único, uma posição só):
  velocidade real ~1133 → 8/10, ~1184 → 8/10, **~1231 → 2/10** (p = 0,004). Existe uma faixa boa, e acima dela o acerto despenca.
- Com o PIDF do hub, a roda roda ~15–17 ticks/s **acima** do alvo. Os valores antigos (TeleOp Y = 1170, X/B = 1190, autônomo 1180) ficavam na **borda de cima** da faixa boa; desde 14/12 todos usam 1150.

## Pendências (em ordem de prioridade) — andamento em 14/12/2026

Todo o código das pendências 1–6 já está na `main` (inclui o novo tuning do Foresight). **Nada disso foi testado no robô ainda** (compila, só). Prioridade de teste: timeouts (1) e Pinpoint no INIT (6).

1. **Timeouts nos autônomos — feito, falta testar.** Todo `follow()`/`waitUntil()` dos 10 autônomos passou a ter limite de tempo (`Esperas`; `TIMEOUT_PATH` = 6 s por padrão, ajustar para ~tempo real + 50%). No `MecanismosTimer`: se o shooter não chega na velocidade em 1,5 s, **lança mesmo assim**; torre com timeout de 2 s; se o encoder do shooter falha (lê ~0 por 0,5 s) ele troca para potência direta pelo modelo (kS, kV, bateria) em vez de ir à potência máxima. A telemetria mostra "Ultimo timeout" e "Encoder shooter falhou". Testar: `SHOOTER_VELOCITY = 3000` no Dashboard, segurar o robô num path, encoder desconectado.
2. **`ShooterControlado` — integrado, desligado.** O `setPIDFCoefficients` saiu do loop do TeleOp (só reenvia se P/I/D/F mudarem). Falta comparar no `TesteShooterControle` (modo 3 contra o 0, ≥10 disparos por modo, Fisher) antes de ligar `USAR_SHOOTER_CONTROLADO` (a escolha é feita no INIT).
3. **Velocidades e tabela — parcial.** TeleOp Y: 1170 → **1150** (com o PIDF do hub a roda fica ~16 acima, real ≈ 1166, dentro da faixa 1133–1184; **supõe** que o teste de 08–09/12 foi na posição do Y, confirmar). Se usar o `ShooterControlado`, que não tem esse desvio, o alvo deve ser ~1158. Em 14/12 a equipe decidiu usar **1150 em todos** (X/B era 1190, D-pad 1170, autônomo 1180), mas essas posições não têm dados: conferir o acerto delas. Falta medir a tabela com o `TesteTabelaShooter` e conferir a posição real do alvo.
4. **Paths emendados — feito, falta testar.** O início de cada path agora é a mesma `Pose` do fim do anterior (`point3Start = point2`). Corrigidos: `HiveUp1Tip` e `RedAllianceHiveUp1Tip` (16 pol), `HiveUp1point5Tip` (3 pol), `HiveUp2Tips`, `RedAllianceHiveUp2Tips` e `RedAllianceHiveDown1Tip` (heading 90° × 270°). Os outros 4 já estavam certos. Atenção: pelo nome e pelos pontos, `RedAllianceHiveUp1Tip` começa no mesmo ponto do azul e alguns pontos de controle dos vermelhos podem não ter sido espelhados — conferir no visualizador do Pedro.
5. **Locomoção — em andamento.** O Foresight foi **refeito em 14/12** (`maxAchievableForwardVelocity` foi de 53,9 para ~77,8 pol/s) e o piloto relata melhora. O diagnóstico de 11/12 mostrou 106 pol/s num eixo e ~61 pol/s no outro, e a roda `inferiorEsquerdo` com 2,7 A e velocidade alta enquanto as outras tinham 4,4 A (suspeita de roda patinando/pouco peso, **não confirmada**: trocar a roda de lugar e repetir). **Sempre testar com bateria carregada (>12,5 V parada)**: nos testes de 10–11/12 ela estava em 10,3–10,9 V (e uma vez 7,2 V). CSVs antigos do diagnóstico têm os rótulos "frente"/"lado" invertidos em relação ao movimento real.
6. **Pinpoint no init do TeleOp — feito, falta testar.** `configurarPinpoint()` aplica offsets, pod e direções de `pedro/Constants` (sem reset, para manter heading e posição do autônomo) e o INIT mostra status, heading, posição e offsets.
7. **Bug dos presets do dpad (LB/RB/LT do gamepad2) — corrigido, falta testar.** O `controlTurret()` mandava `setVelocity(SHOOTER_VELOCITY)`, mas o `intake()` mandava 0 logo depois no mesmo ciclo. Agora só o `intake()` comanda o shooter e inclui os presets (velocidade `SHOOTER_VELOCITY` = 1170, sem dados de acerto dessa posição). Também passou a funcionar com o `ShooterControlado` e com a compensação de bateria.
8. **Ganho de translação lateral muito baixo — conferir.** No tuning do Foresight de 14/12 os ganhos laterais caíram ~200× (4,40 → 0,0208; 0,74 → 0,034). Testar se o robô segura a posição de lado (empurrar no fim de um path).
9. **`RedAllianceHiveUp1Tip` — conferir.** Começa no mesmo ponto do azul; pontos de controle dos vermelhos talvez não espelhados. Ver no visualizador do Pedro.
10. **`TIMEOUT_PATH` por path.** Hoje 6 s para todos; medir o tempo real de cada path e usar ~tempo real + 50%.
11. **Limpar o Sloth do Android Studio.** Remover a tarefa `removeSlothRemote` em Edit Configurations → TeamCode → Before launch (senão o deploy pode falhar).
12. **Heading do Pinpoint passa a contar errado — investigando.** Relato de 14/12: depois de pilotar um tempo (e apertar o Y algumas vezes), girar 90° dá ~1° no heading e o robô gira demais; continua ao reiniciar o código e até no `DiagnosticoPinpoint`; só some desligando o robô. O código não escreve nada que afete o heading (`setYawScalar` não é chamado nem pelo Pedro; offsets/pods só afetam X e Y), então a suspeita é o próprio Pinpoint: IMU em falha (`FAULT_IMU_RUNAWAY`), eletricidade estática, queda de bateria ou firmware antigo. Quando acontecer: abrir o `DiagnosticoPinpoint` **antes de desligar**, anotar status/yaw scalar, fazer o teste dos 90°, tentar X e A, guardar o `.txt`. Fazer antes uma medida de referência com o Pinpoint normal.

## O que já tentamos e não funcionou

- **Sloth** (hot reload, `deploySloth`): o `assembleSloth` falha compilando as classes de `pedro/procedures` ("Attempt at compiling intermediate artifact without its context") e o plugin não tem como excluir pacotes. Foi desinstalado; não tentar de novo sem uma versão nova.

## Boas práticas que a equipe adotou

- Bulk caching (`LynxModule.BulkCachingMode.MANUAL` + `clearBulkCache()` a cada ciclo).
- Não enviar comandos repetidos ao hub a cada ciclo (ex.: PIDF).
- Ler a tensão da bateria com pouca frequência (a cada ~10 ciclos).
- Testes com bolas: alvo igual em todos os modos, ordem alternada ou sorteada, mesma posição, bateria acima de 12,2 V.
