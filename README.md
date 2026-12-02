# engenharia-simulador-pid

Bancada interativa no navegador para simulação de controle PID em plantas industriais, com resposta ao degrau, perturbação de carga, ruído de medição, anti-windup e sintonia clássica.

[Abrir o simulador PID interativo](https://codetrius.github.io/engenharia-simulador-pid/)

## Recursos

- **Plantas:** 1ª Ordem + Tempo Morto (FOPDT), 2ª Ordem Subamortecida e Planta Integradora.
- **Controlador:** ganhos `Kp`, `Ki`, `Kd` em tempo real, derivada na medição com filtro passa-baixa e anti-windup na saturação (0–100%).
- **Sintonia automática (FOPDT):** IMC-Lambda, Ziegler-Nichols e Cohen-Coon.
- **Métricas:** Overshoot ($M_p\%$), *Rise Time* ($t_r$), *Settling Time* ($t_s$ ±2%), erro em regime, IAE e ITAE.

## Testes

~~~sh
node --test test_simulador.mjs
~~~
