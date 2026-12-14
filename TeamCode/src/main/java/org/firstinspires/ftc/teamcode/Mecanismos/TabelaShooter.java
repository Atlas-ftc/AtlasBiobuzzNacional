package org.firstinspires.ftc.teamcode.Mecanismos;

import com.acmerobotics.dashboard.config.Config;

/**
 * TABELA VELOCIDADE x DISTÂNCIA DO SHOOTER
 *
 * POR QUE ISSO EXISTE:
 * O teste de 08-09/12 mostrou que o acerto depende muito da velocidade
 * (~1133 e ~1184 -> 8/10; ~1231 -> 2/10), mas isso foi medido em UMA
 * posição só. De outra distância, a velocidade boa é outra.
 * Com a odometria sabemos onde o robô está; com esta tabela escolhemos
 * a velocidade pela distância até o alvo.
 *
 * COMO PREENCHER:
 * 1. Rodem o Testes/TesteTabelaShooter em várias distâncias.
 * 2. Para cada distância, achem a faixa de velocidade que acerta e
 *    coloquem o MEIO da faixa em PONTOS (ordenado por distância).
 * 3. Entre dois pontos, a velocidade é interpolada em linha reta.
 *    Fora da tabela, usa o ponto mais próximo (não extrapola).
 *
 * Enquanto PONTOS estiver vazio, velocidadePara() devolve o valor padrão.
 * As velocidades são ALVOS do controlador que estava em uso no teste
 * (PIDF do hub ou ShooterControlado): anotem qual foi.
 */
@Config
public class TabelaShooter {

    // Posição do alvo no campo (coordenadas do Pedro, em polegadas).
    // ATENÇÃO: ESTIMATIVA. Os autônomos lançam de pontos a ~60 pol do
    // centro do campo (72, 72) com a mesma velocidade, o que sugere um
    // alvo central. MEÇAM a posição real do alvo e corrijam aqui.
    public static double ALVO_X = 72.0;
    public static double ALVO_Y = 72.0;

    // { distância até o alvo (pol), velocidade alvo (ticks/s) }
    // Ordenado pela distância. Vazio até termos dados medidos.
    public static final double[][] PONTOS = {
            // exemplo de formato (NÃO são dados reais):
            // { 40.0, 1100.0 },
            // { 60.0, 1150.0 },
    };

    private TabelaShooter() { }

    /** Distância (pol) de (x, y) até o alvo. */
    public static double distanciaAteAlvo(double x, double y) {
        return Math.hypot(x - ALVO_X, y - ALVO_Y);
    }

    /** true se a tabela já tem pelo menos um ponto medido. */
    public static boolean temDados() {
        return PONTOS.length > 0;
    }

    /**
     * Velocidade para a distância dada (interpolação linear).
     * Sem dados na tabela, devolve "padrao".
     */
    public static double velocidadePara(double distancia, double padrao) {

        if (PONTOS.length == 0) return padrao;

        if (distancia <= PONTOS[0][0]) return PONTOS[0][1];

        int ultimo = PONTOS.length - 1;
        if (distancia >= PONTOS[ultimo][0]) return PONTOS[ultimo][1];

        for (int i = 0; i < ultimo; i++) {

            double d0 = PONTOS[i][0], v0 = PONTOS[i][1];
            double d1 = PONTOS[i + 1][0], v1 = PONTOS[i + 1][1];

            if (distancia <= d1) {
                double fracao = (distancia - d0) / (d1 - d0);
                return v0 + fracao * (v1 - v0);
            }
        }

        return padrao;   // não chega aqui
    }
}
