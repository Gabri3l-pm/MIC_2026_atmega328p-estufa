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
    UART[Monitor PowerShell via UART] <-->|Comandos e telemetria| MCU[Interface e processamento]
    BTN[Botões físicos ativos em nível baixo] --> DB[Leitura direta de PINC e trava]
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
    T2 -->|Rearme após soltura estável| DB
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

```mermaid
flowchart TD
    A([Inicialização]) --> B[Configurar GPIO, UART, ADC e PWM]
    B --> C[Inicializar filtro e PID]
    C --> D[Configurar Timer1 e Timer2 e habilitar interrupções]
    D --> E{Evento de controle a cada 500 ms?}
    E -->|Sim| F[Obter snapshot da leitura filtrada e bruta]
    F --> G[Converter temperatura e atualizar alarme]
    G --> H{Ensaio ativo?}
    H -->|Sim| I{Limite ou falha no ensaio?}
    I -->|Sim| J[Zerar PWM e encerrar ensaio]
    I -->|Não| K[Aplicar ou manter PWM BASE / STEP e registrar CSV]
    H -->|Não| L{Estado parado?}
    L -->|Sim| M[Manter PWM em zero]
    L -->|Não| N{Modo PID?}
    N -->|Sim| O[Calcular PID com saturação e anti-windup]
    N -->|Não| P[Calcular ON-OFF com histerese]
    O --> Q[Atualizar PWM]
    P --> Q
    M --> Q
    Q --> R[Enviar telemetria a cada segundo]
    J --> S[Processar comandos UART e ler PINC]
    K --> S
    R --> S
    E -->|Não| S
    S --> E
```

As interrupções executam em paralelo lógico com o fluxo principal, conforme a tabela abaixo. No ATmega328P, o processamento é sequencial; as ISRs interrompem temporariamente o `main()`.

| Interrupção | Responsabilidade |
| --- | --- |
| `TIMER2_COMPA_vect` | Disparar a conversão ADC e confirmar a soltura estável dos botões. |
| `ADC_vect` | Ler o ADC, atualizar a soma e o buffer circular do filtro. |
| `TIMER1_COMPA_vect` | Capturar a soma do filtro e a leitura bruta, sinalizando a execução do controle. |
| `USART_RX_vect` | Receber caracteres e armazená-los na fila RX. |
| `USART_UDRE_vect` | Enviar caracteres da fila TX conforme a disponibilidade do registrador de transmissão. |

## 5. Hardware Utilizado

| Componente | Descrição |
| --- | --- |
| Microcontrolador | ATmega328P |
| Sensor de temperatura | LM35 |
| Atuador | Elemento de aquecimento (lâmpada) |
| Sinalização | Buzzer |
| Interface de operação | Dois botões |
| Comunicação | UART |
| Alimentação lógica | 5 V |
| Clock | 16 MHz |
| Bancada | Datapool PIC-2377 |
| Alimentação dos atuadores | 12 V, conforme diagrama da bancada |
| Interface no computador | `monitor.ps1` (PowerShell) |

Conforme a página 4 de *Diagramas Datapool.pdf*, a lâmpada e o buzzer da bancada são alimentados em 12 V e acionados por transistores comandados por sinais lógicos. O LM35 recebe alimentação de 5 V. O PWM do microcontrolador fornece somente o sinal de comando ao estágio de potência, não a corrente da lâmpada. Utilizar as conexões da bancada com referência de terra comum e respeitar seus limites elétricos.

## 6. Mapeamento de Pinos

O projeto utiliza os periféricos internos do ATmega328P para realizar a comunicação com os componentes externos.

| Periférico | Pino ATmega328P | Arduino Uno | Função | Conexão na bancada |
| --- | --- | --- | --- | --- |
| LM35 | PC2 / ADC2 | A2 | Entrada analógica de temperatura | CH1-2 (saída do LM35) |
| Botão de incremento | PC0 | A0 | Aumentar o setpoint em 0,1 °C | Conforme ligação testada |
| Botão de decremento | PC1 | A1 | Diminuir o setpoint em 0,1 °C | Conforme ligação testada |
| Elemento de aquecimento | PD6 / OC0A | D6 | Saída PWM para o estágio de potência | CH2-2 (entrada do transistor da lâmpada) |
| Buzzer | PB0 | D8 | Sinalização sonora | CH1-6 (entrada do transistor do buzzer) |
| UART RX | PD0 / RXD | D0 | Recepção de comandos | Interface serial |
| UART TX | PD1 / TXD | D1 | Transmissão de dados | Interface serial |

Os pinos são identificados por seus nomes lógicos, independentemente do encapsulamento. O mapeamento entre ATmega328P e Arduino Uno consta na página 1 do diagrama Datapool. A página 2 apresenta as chaves e o teclado matricial, com resistores externos de 10 kΩ de pull-up nas colunas e resistores de 330 Ω em série. O firmware mantém PC0 e PC1 como entradas com pull-up interno, conforme o teste funcional realizado pela equipe. A pressão é detectada em nível baixo. O diagrama não identifica as teclas e os cabos efetivamente utilizados no ensaio; preservar a montagem já testada, incluindo o caminho para nível baixo. Os terminais CH1/CH2 indicados na tabela correspondem à numeração do lado do circuito na página 4; conferir a identificação do conector físico antes de energizar.

## 7. Núcleo Obrigatório — 4 pontos

### 7.1. Aquisição de temperatura pelo LM35 e ADC

O LM35 apresenta sensibilidade nominal de 10 mV/°C, permitindo converter a tensão de saída em temperatura por uma relação linear. O ADC interno de 10 bits do ATmega328P é utilizado no canal ADC2, com referência AVCC nominal de 5 V e resultado alinhado à direita.

A relação entre a temperatura e a tensão é dada por:

$$
V_{LM35}=0{,}01\,T
$$

Considerando a leitura digital $N_{ADC}$ e os 1024 níveis de quantização:

$$
T=\frac{N_{ADC}\,V_{REF}}{1024\cdot 0{,}01}
=\frac{500\,N_{ADC}}{1024}
$$

A resolução nominal da conversão individual é:

$$
\Delta T=\frac{500}{1024}\approx 0{,}4883\; ^\circ\mathrm{C/LSB}
$$

A referência de 5 V foi escolhida por ser a alimentação lógica disponível na bancada. A exatidão da leitura depende da tensão de referência real, da tolerância do LM35, do ruído e da montagem. A filtragem pode reduzir flutuações, mas não garante exatidão absoluta de 0,1 °C.

O prescaler do ADC é 128, resultando em:

$$
f_{ADC}=\frac{16\,000\,000}{128}=125\;\mathrm{kHz}
$$

Uma conversão normal de 13 ciclos leva aproximadamente 104 µs, abaixo do intervalo de 8,32 ms entre disparos de aquisição. O relógio de 125 kHz está na faixa usual de operação do ADC para resolução máxima, conforme a justificativa presente no código. O buffer digital de PC2 é desabilitado para reduzir consumo e possíveis interferências.

**Implementação:** `config_ADC()`, `ler_ADC_bruto()`, `ISR(ADC_vect)` e cálculo de `temperatura_convertida` em `main()`.

### 7.2. Acionamento por PWM

O Timer0 opera no modo Fast PWM de 8 bits, com TOP igual a 255, prescaler de 64 e saída não inversora OC0A.

$$
f_{PWM}=\frac{f_{CPU}}{64\cdot256}
=\frac{16\,000\,000}{64\cdot256}\approx976{,}56\;\mathrm{Hz}
$$

A variável de controle $u$ é expressa entre 0 e 100%, sendo convertida para o registrador de comparação `OCR0A` conforme a aproximação:

$$
OCR0A=\operatorname{round}\left(\frac{255u}{100}\right)
$$

A escolha do PWM permite modular o aquecimento sem exigir uma saída analógica de potência. Como a dinâmica térmica é lenta em comparação com o período de PWM (1,024 ms), a planta tende a responder à potência média fornecida pelo estágio de acionamento. Para uma carga resistiva ideal alimentada por fonte constante, a potência média é aproximadamente proporcional ao duty cycle; a relação real depende do driver e da carga.

O firmware desconecta OC0A quando o comando é 0%, mantendo PD6 em nível baixo para evitar o pulso residual associado ao extremo inferior do Fast PWM. Em 100%, a saída não inversora permanece em nível alto. O comando percentual é limitado à faixa de operação do atuador.

**Implementação:** `config_PWM()` e `atualizar_PWM()`.

### 7.3. Comunicação serial UART

A UART possibilita monitoramento e ajuste de parâmetros sem necessidade de reprogramar o microcontrolador. Utiliza-se comunicação assíncrona a 9600 baud, 8 bits de dados, sem paridade e um bit de parada (8N1), com `UBRR0 = 103`.

$$
UBRR0\approx\frac{16\,000\,000}{16\cdot9600}-1\approx103{,}17
$$

O valor inteiro 103 produz uma taxa nominal de aproximadamente 9615 baud, com erro de cerca de +0,16% em relação à taxa desejada.

Em operação normal, a temperatura, o setpoint, o PWM e o modo de controle são transmitidos a cada 1 s. O comando `SET=` permite alterar a referência de temperatura. A utilização de filas circulares RX (64 posições) e TX (128 posições), atendidas por interrupções, evita esperas pela transmissão de cada caractere. Comandos incorretos ou longos são descartados sem interromper deliberadamente a malha de controle; o firmware sinaliza erros e perdas de transmissão.

Exemplo ilustrativo de telemetria:

```text
Temp: 25.3 C | Set: 30.0 C | PWM: 100.0% | Modo: ONOFF
```

**Implementação:** `UART_init()`, `ISR(USART_RX_vect)`, `ISR(USART_UDRE_vect)`, `UART_enfileirar_linha()`, `atualizar_limites()`, `processar_comando()` e `enviar_telemetria_UART()`.

### 7.4. Controle ON-OFF com histerese

O controlador ON-OFF constitui a estratégia de controle inicial do sistema. A variável manipulada assume dois estados, 0% e 100% de PWM, de acordo com a temperatura medida $y[k]$ e o setpoint $r[k]$. A histerese possui semilargura $h=0{,}5\;^\circ\mathrm{C}$.

$$
u[k]=\begin{cases}
100, & y[k]<r[k]-h\\
0, & y[k]>r[k]+h\\
u[k-1], & r[k]-h\le y[k]\le r[k]+h
\end{cases}
$$

Para uma referência de 30 °C, o aquecimento é ligado abaixo de 29,5 °C e desligado acima de 30,5 °C. Entre esses valores, mantém-se o estado anterior.

A histerese evita comutações excessivas na proximidade do setpoint devido ao ruído e à quantização. Trata-se de uma solução de baixo custo computacional e adequada como estratégia inicial para uma planta com inércia térmica. Em contrapartida, podem ocorrer oscilações de temperatura em torno da referência e ultrapassagem dos limiares devido à energia térmica acumulada.

**Implementação:** `controle_ON_OFF()`, `HISTERESE_C` e seleção da saída em `main()`.

## 8. Controle PID Completo — 4 pontos

Para obter uma atuação proporcional ao erro térmico, foi implementado um controlador PID digital na forma paralela. Diferentemente do ON-OFF, o PID permite variar continuamente o comando percentual de aquecimento dentro dos limites do PWM.

A definição do erro é:

$$
e[k]=r[k]-y[k]
$$

A saída não saturada é composta pelas ações proporcional, integral e derivativa:

$$
u^*[k]=P[k]+I[k]+D[k]
$$

### 8.1. Ação proporcional

$$
P[k]=K_p e[k]
$$

A ação proporcional reage diretamente ao erro atual. A escolha de $K_p$ afeta a velocidade de resposta e a intensidade da atuação; ganhos excessivos podem provocar oscilações ou saturação.

### 8.2. Ação integral — discretização trapezoidal

O integrador é implementado pela regra trapezoidal (Tustin), com período de controle $T_s=0{,}5\;\mathrm{s}$:

$$
\Delta I[k]=K_i\frac{T_s}{2}\left(e[k]+e[k-1]\right)
$$

$$
I_{cand}[k]=I[k-1]+\Delta I[k]
$$

A integração permite compensar erros persistentes em regime permanente, por exemplo, devido às perdas térmicas para o ambiente. A regra trapezoidal considera o erro atual e o anterior para aproximar a área sob a curva do erro.

### 8.3. Ação derivativa filtrada

A derivada é calculada sobre a medição, e não diretamente sobre o erro, para evitar o *derivative kick* associado a mudanças abruptas de setpoint. O filtro derivativo é discretizado por Euler regressivo:

$$
D[k]=\frac{\tau_dD[k-1]-K_d\left(y[k]-y[k-1]\right)}{\tau_d+T_s}
$$

A constante de tempo $\tau_d=0{,}5\;\mathrm{s}$ reduz a amplificação de componentes rápidas de ruído pela derivação. A derivada é desativada quando $K_d=0$, permitindo operar como controlador PI. Para sistemas térmicos lentos, o PI é uma configuração inicial simples; a necessidade da derivada deverá ser avaliada com os resultados experimentais.

### 8.4. Saturação e anti-windup

Como a lâmpada não pode fornecer potência negativa nem superior à capacidade máxima, a saída é saturada:

$$
u[k]=\min\left(100,\max(0,P[k]+I[k]+D[k])\right)
$$

O anti-windup por *clamping* impede o crescimento do integrador quando a saída candidata ultrapassa um limite e o incremento integral agrava essa saturação. Caso contrário, aceita-se $I_{cand}[k]$. Essa estratégia evita acumulação excessiva de erro durante a saturação, reduzindo o risco de sobre-elevação e recuperação lenta.

### 8.5. Parâmetros iniciais

| Parâmetro | Valor inicial | Unidade |
| --- | ---: | --- |
| $K_p$ | 2,0 | p.p. de PWM/°C |
| $K_i$ | 0,1 | p.p. de PWM/(°C·s) |
| $K_d$ | 0,0 | p.p. de PWM·s/°C |
| $T_s$ | 0,5 | s |
| $\tau_d$ | 0,5 | s |
| Limites da saída | 0 a 100 | % |

Os ganhos podem ser configurados por `KP=`, `KI=` e `KD=` via UART. O comando `MODE=PID` habilita a malha PID/PI e `MODE=ONOFF` retorna à histerese. Ao trocar de modo, os estados internos do PID são reinicializados. Os ganhos iniciais são valores de partida presentes no firmware, não uma sintonia validada experimentalmente.

**Justificativa:** a implementação oferece uma malha ajustável em tempo de execução, adequada para comparar estratégias de controle e estudar o compromisso entre velocidade, estabilidade e erro estacionário. O anti-windup é importante porque o aquecedor possui limites físicos de atuação.

**Implementação:** `PID_Controle`, `PID_init()`, `PID_calcular()`, `resetar_pid()` e `processar_comando()`.

## 9. Caracterização do Sistema — 3 pontos

### 9.1. Ensaio de resposta ao degrau

Para caracterizar a dinâmica da estufa, implementou-se um modo de ensaio em malha aberta. A planta é inicialmente mantida em um patamar constante de PWM ($u_0$) até a estabilização da temperatura. Em seguida, aplica-se um degrau positivo para um novo patamar ($u_1$), registrando a resposta térmica até a estabilização ou até o encerramento do ensaio.

A escolha do ensaio ao degrau permite estimar o ganho estático e a constante de tempo com uma entrada conhecida, sem que a ação do controlador modifique o PWM durante a aquisição dos dados. O método é especialmente útil para sistemas térmicos com comportamento predominantemente de primeira ordem em torno de um ponto de operação.

### 9.2. Modelo matemático

Um modelo térmico concentrado simplificado pode ser obtido pelo balanço de energia:

$$
C_{th}\frac{dT}{dt}=\alpha u-G_{th}(T-T_{amb})
$$

Em que $C_{th}$ representa a capacitância térmica efetiva (J/°C), $G_{th}$ a condutância térmica efetiva (W/°C), $\alpha$ a conversão local do comando PWM em potência térmica (W/p.p.) e $T_{amb}$ a temperatura ambiente. Admite-se ambiente aproximadamente constante e linearização da potência e das perdas na faixa ensaiada.

Em variáveis de desvio em relação ao equilíbrio inicial:

$$
G(s)=\frac{\Delta T(s)}{\Delta U(s)}=\frac{K}{\tau s+1},\qquad
K=\frac{\alpha}{G_{th}},\qquad \tau=\frac{C_{th}}{G_{th}}
$$

A resposta ao degrau, para $t\ge0$, é dada por:

$$
T(t)=T_0+K(u_1-u_0)\left(1-e^{-t/\tau}\right)
$$

O ganho estático experimental é calculado por:

$$
K=\frac{T_f-T_0}{u_1-u_0}
$$

A unidade de $K$ é °C por ponto percentual de PWM. A constante de tempo corresponde, no modelo sem atraso explícito, ao instante em que a temperatura atinge 63,2% da variação total:

$$
T(\tau)=T_0+0{,}63212(T_f-T_0)
$$

Caso a curva apresente atraso de transporte relevante, pode-se considerar um modelo de primeira ordem com atraso $L$: $G(s)=Ke^{-Ls}/(\tau s+1)$. O script atual estima o modelo sem atraso explícito. A identificação inclui o efeito do filtro de medição e vale aproximadamente para a região de operação ensaiada.

### 9.3. Procedimento experimental

1. Conectar os componentes, fechar outros programas que utilizem a porta COM e iniciar `monitor.ps1` em 9600 baud (8N1). O registro serial é salvo automaticamente. Pressionar C para digitar cada comando e Enter para enviá-lo.
2. Definir previamente um limite `MAX=` compatível com a segurança da bancada. A proteção do ensaio utiliza o menor valor entre esse limite e 60 °C. O limite deve ser definido com base no equipamento real, e o ensaio deve ser supervisionado.
3. Definir a duração máxima de cada etapa com `DUR=300`, por exemplo, e iniciar o patamar de referência com `BASE=0`.
4. Aguardar a estabilização térmica antes que a duração da etapa BASE expire. Se necessário, escolher previamente uma duração maior (até 1800 s por etapa).
5. Enviar `STEP=30`, por exemplo, somente se a potência for adequada à bancada. O PWM permanece fixo durante a etapa STEP, sem interferência dos controladores ON-OFF/PID.
6. Registrar a temperatura a cada 0,5 s. O tempo de cada etapa é contado a partir do Timer1; a medição em `t=0` precede a aplicação do novo PWM.
7. Encerrar ao final da duração ou com `STOP` quando necessário. Caso haja sobretemperatura, ADC zero ou falhas de amostragem/transmissão detectadas, o ensaio é abortado. O aquecimento permanece desativado após o encerramento até comando explícito de retomada ou reset.
8. Ao receber o marcador de término do ensaio, o `monitor.ps1` executa a identificação automaticamente. Também é possível pressionar A para analisar o registro atual ou usar `-ApenasAnalisar` posteriormente.

Os valores de PWM e duração acima são exemplos operacionais, não resultados experimentais nem recomendações universais de potência.

### 9.4. Registro e análise dos dados

O firmware envia os dados em CSV, e o `monitor.ps1` concentra a comunicação serial, o registro dos dados e a identificação dos parâmetros da planta. Exemplo apenas ilustrativo de estrutura do registro:

```csv
# INICIO ENSAIO
fase,tempo_s,temperatura_C,pwm_pct
BASE,0.0,25.000,0.000
BASE,0.5,25.000,0.000
STEP,0.0,25.000,30.000
STEP,0.5,25.149,30.000
# FIM STEP: PWM=0; selecione MODE para retomar
```

O trecho é abreviado e não constitui um ensaio completo. O `monitor.ps1` utiliza recursos do PowerShell e do .NET, sem programas ou bibliotecas externas. O script verifica a sequência temporal (intervalo de 0,5 s), os limites numéricos e a constância do PWM, rejeitando ensaios incompletos, abortados ou com patamares não estabilizados. O critério padrão de estabilidade compara as médias das duas metades dos últimos 30 s de cada etapa, admitindo uma diferença máxima de 0,2 °C, e verifica a consistência da temperatura inicial do degrau. Esse critério é heurístico e deve ser acompanhado de inspeção da curva e repetição do ensaio.

Para iniciar o monitor em um terminal interativo do Windows (PowerShell 5.1 ou superior), dentro da pasta do projeto, ajustar a porta COM conforme a conexão:

```powershell
.\monitor.ps1 -Porta COM3 -Baud 9600 -Registro ensaio_serial.txt
```

O log é gravado durante a recepção de linhas completas. Se já existir um arquivo com o mesmo nome, uma cópia de segurança é criada antes de iniciar o novo registro. Os atalhos são:

| Tecla | Ação |
| --- | --- |
| C | Digitar comando; Enter envia e Esc cancela. |
| A | Analisar manualmente o último ensaio registrado. |
| Q | Enviar STOP, aguardar confirmação por até 3 s e fechar a porta. |

A digitação de comandos não interrompe a recepção serial. O término normal ou a parada manual de um ensaio ativo dispara a análise; um ensaio abortado não produz parâmetros válidos. A parada via UART não substitui o desligamento físico de segurança; se não houver confirmação de STOP, verificar o PWM e desligar o aquecimento na bancada. A abertura da porta serial pode provocar reset em placas Arduino Uno devido ao DTR; manter a bancada supervisionada.

Para analisar um arquivo existente sem abrir a porta COM:

```powershell
.\monitor.ps1 -ApenasAnalisar -Registro ensaio_serial.txt
```

Para ajustar o critério de estabilidade, por exemplo:

```powershell
.\monitor.ps1 -ApenasAnalisar -Registro ensaio_serial.txt -Janela 60 -Tolerancia 0.2
```

O script gera `ensaio_serial_limpo.csv` e, se o ensaio atender aos critérios, informa $K$, $\tau$ e a função de transferência estimada. A constante de tempo é obtida por interpolação linear no cruzamento de 63,2% da variação térmica. Para construir o gráfico experimental, selecionar as linhas da fase STEP e plotar `temperatura_C` em função de `tempo_s` em um gráfico XY. Se os patamares não estiverem estabilizados ou a variação térmica for insuficiente, o script não fornece uma estimativa válida. O CSV limpo pode ser gerado antes da validação dos patamares; sua existência não comprova uma identificação válida.

### 9.5. Resultados experimentais

Os parâmetros abaixo deverão ser preenchidos após o ensaio real; não há medições físicas disponíveis nesta versão da documentação.

| Parâmetro | Resultado experimental |
| --- | --- |
| PWM inicial $u_0$ (%) | A medir |
| PWM final $u_1$ (%) | A medir |
| Temperatura inicial $T_0$ (°C) | A medir |
| Temperatura final $T_f$ (°C) | A medir |
| Ganho estático $K$ (°C/p.p.) | A calcular |
| Constante de tempo $\tau$ (s) | A calcular |
| Função de transferência $G(s)$ | A identificar |

A caracterização fornece subsídios para a sintonia posterior do PI/PID e para a avaliação da adequação da frequência de controle e do atraso do filtro digital.

**Implementação:** `Estado_Ensaio`, `executar_ensaio()`, `registrar_ensaio()`, `encerrar_ensaio()`, `processar_comando()` e `monitor.ps1`.

## 10. Filtro Digital no Sinal do LM35 — 2 pontos

### 10.1. Escolha do filtro

O sinal adquirido pelo LM35 pode apresentar flutuações provenientes de ruído eletrônico, interferências da alimentação, comutação do PWM e quantização do ADC. Para o projeto, admite-se como hipótese que parte dessas perturbações possa ser aproximada por ruído branco aditivo, de média zero e amostras não correlacionadas. Essa hipótese não significa que todo o ruído do sensor ou da bancada seja branco: a distribuição espectral deve ser verificada experimentalmente.

Como a temperatura é uma variável de evolução relativamente lenta, optou-se por um filtro FIR (*Finite Impulse Response*) de média móvel, que suaviza variações rápidas preservando a componente contínua da temperatura. O filtro apresenta implementação simples, estabilidade intrínseca e fase linear, permitindo determinar o atraso introduzido pela filtragem.

### 10.2. Formulação matemática

Seja $x[n]$ a leitura bruta do ADC no instante discreto $n$ e $M=120$ o comprimento do filtro. A saída filtrada é dada por:

$$
y[n]=\frac{1}{M}\sum_{k=0}^{M-1}x[n-k]
$$

A função de transferência no domínio Z é:

$$
H(z)=\frac{1}{M}\sum_{k=0}^{M-1}z^{-k}
=\frac{1-z^{-M}}{M(1-z^{-1})}
$$

A singularidade aparente em $z=1$ é removível, com ganho unitário em corrente contínua. A magnitude da resposta em frequência é:

$$
\left|H(e^{j\omega})\right|=\left|\frac{\sin(M\omega/2)}{M\sin(\omega/2)}\right|
$$

Para ruído branco aditivo ideal com variância $\sigma_x^2$, a variância da parcela de ruído após a média é:

$$
\sigma_y^2=\frac{\sigma_x^2}{M},\qquad
\sigma_y=\frac{\sigma_x}{\sqrt{M}}
$$

Para $M=120$, o desvio-padrão do ruído seria reduzido por um fator teórico $\sqrt{120}\approx10{,}95$, ou cerca de 20,79 dB em relação à potência de ruído. Essa redução é ideal e depende da hipótese de amostras não correlacionadas. Erros sistemáticos, deriva lenta e interferências correlacionadas não seguem necessariamente esse resultado.

### 10.3. Dimensionamento

A frequência de aquisição é determinada pelo Timer2:

$$
f_s=\frac{16\,000\,000}{1024(129+1)}\approx120{,}1923\;\mathrm{Hz}
$$

| Parâmetro | Valor teórico nominal |
| --- | ---: |
| Número de amostras $M$ | 120 |
| Frequência de aquisição $f_s$ | 120,1923 Hz |
| Período de aquisição | 8,32 ms |
| Janela nominal $M/f_s$ | 0,9984 s |
| Primeiro zero $f_s/M$ | 1,0016 Hz |
| Frequência de corte aproximada (-3 dB) | 0,444 Hz |
| Atraso de grupo $(M-1)/(2f_s)$ | 0,4950 s |

A janela de aproximadamente 1 s foi escolhida como compromisso entre suavização e atraso. A adequação depende de a dinâmica térmica ser significativamente mais lenta que a janela; a caracterização deverá confirmar essa hipótese. O atraso de cerca de 0,495 s deve ser considerado na sintonia do controlador. O filtro não substitui medidas de condicionamento analógico ou cuidados de montagem contra interferência e aliasing.

### 10.4. Implementação computacional

Utiliza-se um buffer circular de 120 amostras de 16 bits e uma soma acumulada de 32 bits. Em vez de somar todas as amostras a cada aquisição, a soma é atualizada incrementalmente:

$$
S[n]=S[n-1]+x[n]-x[n-M]
$$

$$
y[n]=\frac{S[n]}{M}
$$

Dessa maneira, a atualização é de complexidade constante $O(1)$ e não exige multiplicações por amostra. O cálculo da média e a conversão para graus Celsius são realizados no fluxo principal a cada evento de controle. O buffer utiliza 240 bytes; a soma máxima possível é $120\cdot1023=122760$, o que justifica um acumulador de 32 bits.

O filtro é inicializado com a primeira leitura válida disponível, evitando o transiente artificial produzido por um buffer preenchido com zeros. A redução do ruído pode ser avaliada comparando o desvio-padrão de leituras brutas e filtradas em regime térmico estável. Essa comparação ainda requer aquisição experimental; o firmware padrão registra a temperatura filtrada.

**Implementação:** `Filtro_MediaMovel`, `FILTRO_M`, `filtro_init()`, `filtro_atualizar()`, `filtro_obter_temperatura()` e `ISR(ADC_vect)`.

## 11. Amostragem por Timer e Interrupção — 2 pontos

A execução da malha de controle não utiliza `_delay_ms()` como base de tempo. Os temporizadores internos do ATmega328P operam de forma independente, gerando eventos periódicos por comparação de registradores (modo CTC) ou por hardware PWM.

Para o modo CTC:

$$
f_{int}=\frac{f_{CPU}}{N(1+OCRnA)}
$$

Em que $N$ é o prescaler e $OCRnA$ define o valor de comparação.

| Timer | Modo | Prescaler | TOP | Frequência | Aplicação |
| --- | --- | ---: | ---: | ---: | --- |
| Timer0 (8 bits) | Fast PWM | 64 | 255 | 976,56 Hz | Acionamento da lâmpada |
| Timer1 (16 bits) | CTC | 256 | 31249 | 2 Hz | Malha de controle e caracterização |
| Timer2 (8 bits) | CTC | 1024 | 129 | 120,19 Hz | Disparo ADC e debounce |

Para o Timer1:

$$
OCR1A=\frac{16\,000\,000\cdot0{,}5}{256}-1=31249
$$

O período de controle nominal de 500 ms é adotado considerando a dinâmica relativamente lenta da planta térmica. A caracterização permitirá verificar se essa escolha oferece amostras suficientes ao longo da resposta. A frequência de aquisição é superior à frequência de controle para permitir o processamento de diversas amostras no filtro sem aumentar desnecessariamente a taxa de execução do PID.

Na ISR do Timer1, realiza-se uma captura (*snapshot*) da soma do filtro e da última leitura bruta. O `main()` consome os dados e calcula a saída de controle. O período de referência é determinado por hardware, embora a aplicação efetiva do PWM tenha pequena latência decorrente do processamento. O firmware indica atrasos detectados; em controle normal reinicializa a memória do PID, e durante o ensaio aborta a aquisição comprometida.

O compartilhamento de variáveis de múltiplos bytes entre interrupções e fluxo principal exige seções críticas, pois o AVR é uma arquitetura de 8 bits. O código salva `SREG`, executa `cli()`, realiza o acesso e restaura `SREG`, preservando o estado anterior das interrupções, sem depender de `util/atomic.h`. As rotinas não mantêm as interrupções desabilitadas durante a formatação das mensagens seriais.

**Justificativa:** a utilização de temporizadores fornece uma base de tempo determinística em nível de hardware, indispensável à discretização do PID e ao registro temporal do ensaio. A ausência de esperas por botões ou UART reduz o risco de perda de eventos. A periodicidade efetiva e a latência devem ser confirmadas em bancada.

**Implementação:** `config_Timer1_2Hz()`, `config_Timer2_120Hz()`, `ISR(TIMER1_COMPA_vect)`, `ISR(TIMER2_COMPA_vect)` e `main()`.

## 12. Sistema de Alarme Configurável — 2 pontos

A supervisão térmica utiliza dois limites de temperatura configuráveis pela interface serial: `MIN=` e `MAX=`. Quando a temperatura filtrada está estritamente fora da faixa definida, o pino PB0 é colocado em nível lógico alto, acionando o buzzer conectado à bancada.

$$
Alarme=\begin{cases}
1,&T<T_{min}\;\text{ou}\;T>T_{max}\\
0,&T_{min}\le T\le T_{max}
\end{cases}
$$

| Parâmetro | Valor inicial |
| --- | ---: |
| Temperatura mínima | 20 °C |
| Temperatura máxima | 60 °C |
| Setpoint | 30 °C |

O firmware verifica a coerência dos limites e restringe o setpoint à faixa configurada. Se a alteração dos limites deixar a referência na condição verificada pelo código (`setpoint <= MIN` ou `setpoint >= MAX`), ela é reposicionada no ponto médio da faixa.

A escolha de um buzzer permite a indicação local de uma condição anormal mesmo sem acompanhamento contínuo do terminal serial. O alarme é independente da seleção ON-OFF/PID. Em operação normal ele é uma sinalização, não um desligamento térmico automático; somente no modo de ensaio há a lógica adicional de corte por temperatura bruta ou filtrada, limite de duração e falhas detectadas. Para segurança física, utilizar proteção térmica independente, dimensionada para o equipamento.

**Implementação:** `config_BUZZER()`, `verificar_temperatura()`, `processar_comando()` e, para a proteção adicional durante a caracterização, `executar_ensaio()`.

## 13. Setpoint por Botões Físicos — 1 ponto

Dois botões permitem alterar localmente a referência de temperatura, sem depender do terminal serial. Cada pressão validada altera o setpoint em 0,1 °C, respeitando os limites operacionais.

O contato mecânico dos botões pode apresentar oscilações transitórias (*bounce*) na pressão ou soltura. O código mantém a leitura direta testada na bancada: `!(PINC & (1 << PC0))` identifica a pressão do botão de incremento e `!(PINC & (1 << PC1))` identifica a pressão do botão de decremento. As entradas PC0 e PC1 são configuradas com pull-up interno; portanto, nível baixo indica pressão e nível alto indica soltura.

Para preservar a responsividade, a primeira leitura em nível baixo no `main()` altera o setpoint imediatamente e trava o botão correspondente. Em vez de aguardar a soltura com um `while` bloqueante, a interrupção do Timer2 verifica o nível lógico e somente libera a trava após quatro leituras consecutivas em nível alto. Qualquer leitura em nível baixo reinicia a contagem.

$$
T_{janela}=4\cdot8{,}32\;\mathrm{ms}=33{,}28\;\mathrm{ms}
$$

Esse valor representa a janela nominal de quatro períodos; entre a primeira e a quarta observação decorrem 24,96 ms. O intervalo foi escolhido como compromisso entre a rejeição de oscilações mecânicas e a responsividade. O debounce atua no rearme após a soltura, e não na validação da primeira pressão. Assim, um pulso espúrio em nível baixo pode ser interpretado como uma pressão; essa escolha preserva a leitura direta que funcionou na bancada e deverá ser validada com os botões reais.

Manter o botão pressionado não gera repetição automática. Os botões são independentes, como no teste original; uma pressão simultânea pode produzir um incremento e um decremento, respeitando os limites. Durante a caracterização, as pressões não alteram o setpoint. O buzzer permanece reservado à supervisão de temperatura: seu acionamento no código de teste isolado servia apenas para confirmar a leitura dos botões.

**Justificativa:** a leitura direta de PINC reproduz a lógica de acionamento comprovada no teste da bancada. O debounce por interrupção no rearme reutiliza o Timer2 e evita que a espera pela soltura interrompa a malha de controle, a aquisição ou a comunicação UART.

**Implementação:** `config_BOTOES()`, `DEBOUNCE_TICKS`, `botao_travado`, `debounce_tick()`, `ISR(TIMER2_COMPA_vect)` e `verificar_BOTOES()`.

## 14. Interface de Operação e Comandos Seriais

O `monitor.ps1` configura a comunicação em **9600 baud, 8N1**, com final de linha LF. O firmware também aceita CRLF. Utilizar ponto como separador decimal e comandos em maiúsculas.

| Comando (exemplo) | Descrição                                                            |
| ----------------- | -------------------------------------------------------------------- |
| `SET=30.0`        | Define a referência em 30 °C.                                        |
| `MIN=20.0`        | Configura o limite inferior de alarme.                               |
| `MAX=45.0`        | Configura o limite superior de alarme (valor ilustrativo).           |
| `MODE=ONOFF`      | Seleciona o controle com histerese.                                  |
| `MODE=PID`        | Seleciona o controlador PID/PI.                                      |
| `KP=2.5`          | Ajusta o ganho proporcional.                                         |
| `KI=0.1`          | Ajusta o ganho integral.                                             |
| `KD=0.0`          | Ajusta o ganho derivativo; zero resulta em PI.                       |
| `DUR=300`         | Configura a duração máxima de cada etapa, de 10 a 1800 s inteiros.   |
| `BASE=0`          | Inicia a etapa inicial da caracterização.                            |
| `STEP=30`         | Aplica o novo patamar de PWM, superior ao inicial.                   |
| `STOP`            | Zera o PWM e mantém o estado parado até retomada explícita ou reset. |
|                   |                                                                      |

Durante o ensaio, somente `STEP=` (quando na etapa BASE ativa) e `STOP` são aceitos. Os demais parâmetros devem ser configurados antes de iniciar a caracterização. O reset reinicia o controle ON-OFF e pode reativar o aquecimento; não equivale a uma parada segura.

## 15. Organização do Código e Bibliotecas

O firmware foi desenvolvido em C com acesso direto aos registradores do AVR, utilizando apenas as bibliotecas presentes na versão original:

```c
#include <avr/io.h>
#include <stdlib.h>
#include <string.h>
#include <avr/interrupt.h>
```

| Biblioteca | Aplicação |
| --- | --- |
| `avr/io.h` | Definições de registradores e bits dos periféricos. |
| `stdlib.h` | Conversão de parâmetros numéricos com `strtod()` e formatação com `dtostrf()` no ambiente AVR. |
| `string.h` | Comparação de comandos com `strcmp()` e `strncmp()`. |
| `avr/interrupt.h` | Definição de ISRs e controle de interrupções com `sei()` e `cli()`. |

Não são utilizadas as bibliotecas `util/atomic.h` ou `ctype.h`. O acesso protegido a dados compartilhados é realizado diretamente pelo registrador `SREG`, e a validação de caracteres em branco é feita por comparação explícita de caracteres.

| Arquivo | Finalidade |
| --- | --- |
| `main.c` | Firmware do microcontrolador. |
| `monitor.ps1` | Monitor UART, envio de comandos, registro, tratamento do CSV e identificação dos parâmetros da planta. |
| `README.md` | Documentação técnica do projeto. |

Os comentários do firmware descrevem a função dos registradores, as rotinas de interrupção e a implementação dos desafios extras, sem marcações de revisão.

### Compilação

Configurar o projeto C para o ATmega328P, com clock de 16 MHz e compilador AVR-GCC (por exemplo, no Microchip Studio). Alternativamente, com a toolchain AVR instalada:

```bash
avr-gcc -mmcu=atmega328p -std=gnu11 -Os -Wall -Wextra main.c -o main.elf -lm
avr-size -C --mcu=atmega328p main.elf
avr-objcopy -O ihex -R .eeprom main.elf main.hex
```

O arquivo HEX pode ser gravado com o programador disponível na bancada, respeitando a configuração de clock do microcontrolador. Não se trata de um sketch que utiliza a API do Arduino; o firmware acessa diretamente os registradores.

## 16. Requisitos Atendidos e Pontuação

| Requisito | Pontuação | Situação no firmware |
| --- | ---: | --- |
| Núcleo obrigatório: ADC, PWM, UART e controle ON-OFF | 4 | Implementado |
| Controle PID completo | 4 | Implementado |
| Caracterização da planta | 3 | Aquisição e análise implementadas; ensaio físico pendente |
| Filtro digital | 2 | Implementado e justificado |
| Amostragem por timer/interrupção | 2 | Implementado |
| Display local | 2 | Fora do escopo |
| Log em EEPROM | 2 | Fora do escopo |
| Alarme configurável | 2 | Implementado |
| Setpoint por botão com debounce | 1 | Implementado |
| **Total potencial dos requisitos implementados** | **18** | **Sujeito à demonstração e avaliação** |

O enunciado disponibiliza 22 pontos no total, sendo 4 do núcleo obrigatório e 18 dos desafios extras. A pontuação necessária para a nota máxima é de pelo menos 10 pontos. O projeto contempla um conjunto de funcionalidades que pode totalizar 18 pontos, condicionado à validação e à apresentação; não há implementação de display ou armazenamento persistente em EEPROM.

## 17. Validação e Resultados Esperados

O teste isolado de PC0, PC1 e buzzer apresentado pela equipe funcionou na bancada. A integração completa do firmware e do monitor ainda requer validação no ATmega328P e no Windows PowerShell. A revisão do firmware passou em testes de lógica em C com registradores simulados (GPIO, debounce, UART, modos, ensaio, filtro e alarme). Esses testes não substituem compilação AVR, execução real do monitor nem ensaios térmicos físicos. Para verificar o monitor offline, o arquivo opcional `ensaio_teste_sintetico.txt` contém dados artificiais com $K\approx0{,}4$ °C/p.p. e $\tau\approx40$ s. Executar `.\monitor.ps1 -ApenasAnalisar -Registro ensaio_teste_sintetico.txt` e comparar os valores. Não utilizar esse arquivo como resultado experimental. A validação definitiva deverá incluir:

- Verificação da leitura do LM35 com referência de temperatura conhecida e medição de AVCC.
- Verificação do PWM e dos períodos de amostragem por osciloscópio ou instrumentação equivalente.
- Comparação do ruído das leituras brutas e filtradas em condição térmica estável.
- Teste de setpoint por UART e botões, inclusive durante pressão prolongada.
- Comparação das respostas ON-OFF e PI/PID a alterações de referência.
- Teste do alarme e da lógica de parada do ensaio sob condições controladas.
- Registro de um ensaio ao degrau completo pelo `monitor.ps1` e identificação de $K$ e $\tau$.
- Teste dos atalhos do monitor, da análise offline, do CSV e da confirmação de STOP.
- Verificação do consumo de Flash e SRAM após compilação para o ATmega328P.

## 18. Conclusão

O sistema integra aquisição analógica, filtragem digital, temporização por hardware, controle em malha fechada, acionamento PWM e comunicação serial em uma arquitetura embarcada baseada no ATmega328P. A escolha das estratégias de controle e dos períodos de amostragem considera a natureza lenta da dinâmica térmica, enquanto o filtro FIR e o debounce por interrupção buscam reduzir perturbações na medição e na interface de operação.

A caracterização por resposta ao degrau complementa a implementação ao permitir identificar experimentalmente um modelo aproximado da planta e fundamentar a sintonia do controlador. Os parâmetros definitivos e o desempenho térmico deverão ser determinados em bancada, permitindo avaliar o sistema de forma quantitativa.

## Referências técnicas

- IFSC, Prof. Jacson R. Dreher, *Diagramas Datapool PIC-2377*, 14/04/2023, páginas 1, 2 e 4.
- Enunciado da disciplina de Microcontroladores, *Trabalho.pdf*, seção “Desafios e pontuação”, 2026.
- Firmware do projeto, `main.c`, e script `monitor.ps1` (fontes dos parâmetros e das funcionalidades documentadas).
- Documentação técnica indicada para consulta: Microchip, *ATmega328P Datasheet* (ADC, temporizadores, USART e interrupções); Texas Instruments, *LM35 Precision Centigrade Temperature Sensors* (sensibilidade e características elétricas).

