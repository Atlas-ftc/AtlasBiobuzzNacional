package org.firstinspires.ftc.teamcode.Mecanismos;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import java.util.function.BooleanSupplier;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Esperas com limite de tempo (timeout) para os autônomos.
 *
 * POR QUE ISSO EXISTE:
 * Um "waitUntil(condição)" espera ATÉ a condição ser verdadeira.
 * Se ela nunca ficar verdadeira (bateria fraca, robô empurrado,
 * torre presa...), o autônomo fica parado até o fim dos 30 segundos.
 *
 * Aqui usamos o "race" da Ivy: dois comandos rodam ao mesmo tempo
 * e o grupo termina quando o PRIMEIRO deles terminar.
 *   - comando 1: a espera normal (path ou condição)
 *   - comando 2: um cronômetro de N segundos
 * Quem terminar primeiro "ganha a corrida" e o autônomo segue em frente.
 */
public class Esperas {

    private final Follower follower;
    private final MecanismosTimer mecanismos;

    public Esperas(Follower follower, MecanismosTimer mecanismos) {
        this.follower = follower;
        this.mecanismos = mecanismos;
    }

    /**
     * Segue o path, mas desiste depois de "segundos".
     * Se desistir, o robô segura a posição atual (hold) para não
     * continuar tentando terminar o path sozinho.
     */
    public Command seguir(Path path, double segundos) {
        return race(
                follow(follower, path),
                sequential(
                        waitMs(segundos * 1000),
                        instant(() -> {
                            follower.hold(follower.pose());
                            mecanismos.registrarTimeout("path");
                        })
                )
        );
    }

    /**
     * Espera a condição ficar verdadeira, mas no máximo "segundos".
     * "nome" aparece na telemetria se o timeout disparar.
     */
    public Command esperarAte(String nome, BooleanSupplier condicao, double segundos) {
        return race(
                waitUntil(condicao),
                sequential(
                        waitMs(segundos * 1000),
                        instant(() -> mecanismos.registrarTimeout(nome))
                )
        );
    }
}
