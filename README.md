# Sistema de Controle de Temperatura para Estufa

**Microcontroladores — ATmega328P | 2026**

**Autores:** Gabriel Demossi P. Machado e Lucas Cechin Mário

## 1. Introdução

Este projeto consiste no desenvolvimento de um sistema embarcado para monitoramento e controle de temperatura de uma estufa experimental, utilizando o microcontrolador **ATmega328P** e o sensor de temperatura **LM35**.

O sistema realiza a aquisição periódica da temperatura, processa as informações por meio de um algoritmo de controle e atua sobre o elemento de aquecimento, buscando manter o ambiente próximo à temperatura desejada.

Além do controle térmico, o projeto contempla mecanismos de supervisão, sinalização de condições anormais e comunicação serial, permitindo o acompanhamento das variáveis de processo e a alteração de parâmetros de operação.

O desenvolvimento foi realizado como parte da disciplina de Microcontroladores (MIC), com foco na aplicação prática de conceitos de sistemas embarcados, conversão analógico-digital, temporizadores, interrupções, PWM e comunicação serial.

## 2. Objetivos

- Desenvolver um sistema embarcado para controle de temperatura.
- Realizar a leitura de temperatura utilizando o sensor LM35.
- Implementar estratégias de controle ON-OFF com histerese e PID.
- Controlar a potência do elemento de aquecimento por PWM.
- Implementar limites operacionais de temperatura.
- Desenvolver sinalização sonora para condições fora dos limites estabelecidos.
- Permitir o monitoramento e a configuração dos parâmetros por comunicação serial.
- Reduzir o ruído de medição por meio de filtragem digital.
- Garantir uma base de tempo periódica por temporizadores e interrupções.
- Permitir o ajuste local do setpoint por botões com debounce.
- Caracterizar a planta térmica por meio de um ensaio de resposta ao degrau.

## 3. Arquitetura do Sistema

A arquitetura é organizada em cinco subsistemas: aquisição e condicionamento digital do sinal, controle térmico, atuação, interface de operação e supervisão. Em malha fechada, a temperatura medida é realimentada ao controlador, que determina o ciclo de trabalho (*duty cycle*) do PWM a partir da referência de temperatura.

```mermaid
flowchart TD
    UART[Terminal serial UART] <-->|Comandos e telemetria| MCU[Interface e processamento]
    BTN[Botões físicos] --> DB[Debounce por Timer2]
    DB --> MCU
    MCU --> SP[Setpoint e parâmetros]
    SP --> CTRL[Controle ON-OFF ou PID]
    MCU --> TEST[Modo de ensaio BASE / STEP]
    CTRL --> SEL[Seleção da saída]
    TEST --> SEL
    SEL --> PWM[Timer0: PWM]
    PWM --> DRV[Estágio de potência]
    DRV --> PL[Estufa e elemento de aquecimento]
    PL --> LM[Sensor LM35]
    LM --> ADC[ADC2: conversão A/D]
    T2[Timer2: 120,19 Hz] --> ADC
    T2 --> DB
    ADC --> FIR[Filtro FIR de média móvel]
    FIR --> TEMP[Temperatura em graus Celsius]
    T1[Timer1: 2 Hz] --> CTRL
    T1 --> TEST
    TEMP --> CTRL
    TEMP --> AL[Supervisão de limites]
    AL --> BUZ[Buzzer]
    TEMP --> MCU
    TEMP --> TEST
    ADC -.->|Leitura bruta para corte no ensaio| TEST
```

No modo normal, o seletor utiliza a saída do controlador ON-OFF ou PID. Durante a caracterização, a realimentação não determina o PWM: a entrada da planta é mantida constante em cada etapa do ensaio, enquanto a temperatura é registrada. A supervisão térmica permanece ativa.

A separação das tarefas entre os três temporizadores permite manter a geração de PWM independente da aquisição e do cálculo da malha de controle. A comunicação serial utiliza filas de recepção e transmissão, reduzindo a interferência do terminal na execução periódica.

## 4. Fluxo de Funcionamento

Na inicialização, são configurados os periféricos, os parâmetros do controlador e o filtro digital. A primeira leitura do ADC preenche o buffer do filtro, evitando que a média comece artificialmente em zero. O sistema inicia em modo ON-OFF.