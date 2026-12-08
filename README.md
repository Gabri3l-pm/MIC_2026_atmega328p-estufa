# 🌱 Sistema de Controle de Temperatura para Estufa

### Microcontroladores — ATmega328P | 2026

<p align="center">
  <strong>Sistema embarcado para monitoramento e controle térmico de uma estufa experimental.</strong>
</p>

---

## 📌 Sobre o Projeto

Este projeto consiste no desenvolvimento de um sistema embarcado para monitoramento e controle de temperatura de uma estufa experimental, utilizando o microcontrolador **ATmega328P** e o sensor de temperatura **LM35**.

O sistema realiza a aquisição periódica da temperatura, processa as informações por meio de um algoritmo de controle e atua sobre o elemento de aquecimento, buscando manter o ambiente próximo à temperatura desejada.

Além do controle térmico, o projeto contempla mecanismos de supervisão, sinalização de condições anormais e comunicação serial, permitindo o acompanhamento das variáveis de processo e a alteração de parâmetros de operação.

O desenvolvimento foi realizado como parte da disciplina de Microcontroladores (MIC), com foco na aplicação prática de conceitos de sistemas embarcados, conversão analógico-digital, temporizadores, interrupções, PWM e comunicação serial.

---

## 🎯 Objetivos

- Desenvolver um sistema embarcado para controle de temperatura.
- Realizar a leitura de temperatura utilizando o sensor LM35.
- Implementar estratégias de controle ON-OFF com histerese e PID.
- Controlar a potência do elemento de aquecimento por PWM.
- Implementar limites operacionais de temperatura.
- Desenvolver sinalização sonora para condições fora dos limites estabelecidos.
- Permitir o monitoramento e a configuração dos parâmetros por comunicação serial.

---

## ⚙️ Arquitetura do Sistema

O funcionamento do sistema é dividido em cinco etapas principais:

1. **Aquisição:** leitura analógica do sensor LM35 por meio do conversor ADC do ATmega328P.
2. **Processamento:** conversão da leitura analógica para temperatura em graus Celsius.
3. **Controle:** comparação entre a temperatura medida e o valor de referência (setpoint).
4. **Atuação:** ajuste da potência do aquecedor utilizando sinal PWM.
5. **Supervisão:** monitoramento dos limites de temperatura e transmissão de informações pela interface serial.

### Fluxo de funcionamento

```text
       SENSOR LM35
            |
            v
     CONVERSOR ADC
            |
            v
   PROCESSAMENTO DA
     TEMPERATURA
            |
            v
     CONTROLADOR
      ON-OFF / PID
            |
            v
       SAÍDA PWM
            |
            v
   ELEMENTO AQUECEDOR

            |
            v
    MONITORAMENTO
            |
      +-----+------+
      |            |
      v            v
    BUZZER      COMUNICAÇÃO
                 SERIAL
```

---

## 🔌 Hardware Utilizado

| Componente | Descrição |
|---|---|
| Microcontrolador | ATmega328P |
| Sensor de temperatura | LM35 |
| Atuador | Elemento de aquecimento |
| Sinalização | Buzzer |
| Interface de operação | Botões |
| Comunicação | UART |
| Alimentação lógica | 5 V |
| Clock | 16 MHz |

---

## 📍 Mapeamento de Pinos

O projeto utiliza os periféricos internos do ATmega328P para realizar a comunicação com os componentes externos.

| Periférico | Pino ATmega328P | Arduino Uno | Função |
|---|---|---|---|
| Sensor LM35 | PC2 / ADC2 | A2 | Entrada analógica |
| PWM | PD6 / OC0A | D6 | Controle do aquecedor |
| Buzzer | PB0 | D8 | Sinalização sonora |
| Botão 1 | PC0 | A0 | Entrada digital |
| Botão 2 | PC1 | A1 | Entrada digital |
| UART RX | PD0 | D0 | Recepção serial |
| UART TX | PD1 | D1 | Transmissão serial |

**Observação:** as saídas do microcontrolador devem ser conectadas aos circuitos de acionamento adequados. O elemento de aquecimento não deve ser alimentado diretamente pelos pinos do ATmega328P.

---

## 🧠 Estratégias de Controle

O firmware contempla duas estratégias de controle térmico, selecionáveis por configuração.

### 1. Controle ON-OFF com Histerese

Estratégia utilizada por padrão no firmware.

O acionamento do aquecedor é realizado de acordo com a diferença entre a temperatura medida e a temperatura desejada.

A histerese evita chaveamentos excessivos do elemento de aquecimento, proporcionando maior estabilidade operacional.

Parâmetro configurado:

```c
#define HISTERESE_C 0.5f
```

### 2. Controle PID

O projeto também contempla uma implementação de controlador PID paralelo, permitindo o ajuste dos ganhos:

- **Kp:** ganho proporcional.
- **Ki:** ganho integral.
- **Kd:** ganho derivativo.

O controlador possui mecanismos de saturação da saída e filtragem da parcela derivativa.

A seleção da estratégia é realizada pela diretiva:

```c
#define USAR_PID 0
```

| Valor | Estratégia |
|---|---|
| 0 | ON-OFF com histerese |
| 1 | PID |

---

## ⏱️ Temporização e Aquisição

O sistema utiliza dois temporizadores internos do ATmega328P.

| Temporizador | Configuração | Aplicação |
|---|---|---|
| Timer0 | Fast PWM, 8 bits | Controle de potência |
| Timer1 | CTC, 16 bits | Base de tempo do controle |

O Timer1 gera uma interrupção a cada **500 ms**, estabelecendo uma frequência de amostragem de 2 Hz para o controlador.

A transmissão da telemetria ocorre a cada 1 segundo.

---

## 📡 Comunicação Serial

O sistema utiliza a interface UART para comunicação com um dispositivo externo.

**Configuração:**

| Parâmetro | Valor |
|---|---|
| Baud Rate | 9600 |
| Data Bits | 8 |
| Stop Bits | 1 |
| Paridade | Nenhuma |

A comunicação permite acompanhar as variáveis de operação e enviar comandos para atualização dos parâmetros.

### Formato da telemetria

O firmware transmite informações no seguinte formato:

```text
Temp: 30.0 C | Set: 30.0 C | PWM: 0.0%
```

### Comandos disponíveis

Os parâmetros podem ser atualizados por meio de comandos enviados pela interface serial:

| Comando | Descrição | Exemplo |
|---|---|---|
| `MIN=` | Define a temperatura mínima | `MIN=20.0` |
| `MAX=` | Define a temperatura máxima | `MAX=50.0` |
| `SET=` | Define a temperatura desejada | `SET=30.0` |

Os valores são informados em graus Celsius.

---

## 🚨 Sistema de Supervisão

O firmware possui monitoramento dos limites operacionais de temperatura.

Quando a temperatura medida fica abaixo do limite mínimo ou acima do limite máximo configurado, o sistema aciona o buzzer para sinalização de uma condição fora da faixa estabelecida.

Essa funcionalidade permite identificar situações que exigem atenção durante a operação da estufa.

---

## 📂 Estrutura do Repositório

```text
MIC_2026_atmega328p-estufa/
│
├── Referência/
│   └── Materiais de referência do projeto
│
├── Retirada_da_planta/
│   └── Arquivos relacionados aos testes de retirada da planta
│
├── Teste_botão/
│   └── Arquivos relacionados aos testes dos botões
│
├── main.c
│   └── Firmware principal do sistema
│
├── main.elf
│   └── Arquivo executável compilado
│
├── main.hex
│   └── Arquivo hexadecimal para gravação
│
├── Monitor.ps1
│   └── Script auxiliar de monitoramento
│
└── README.md
    └── Documentação do projeto
```

---

## 🛠️ Compilação e Gravação

O firmware foi desenvolvido em linguagem C, utilizando os recursos específicos da arquitetura AVR.

### Requisitos

- Toolchain AVR-GCC.
- AVR Libc.
- Programador compatível com ATmega328P.
- Microcontrolador ATmega328P com clock de 16 MHz.

### Compilação

Utilizando o AVR-GCC:

```bash
avr-gcc -mmcu=atmega328p -DF_CPU=16000000UL \
    -Os -o main.elf main.c
```

Geração do arquivo HEX:

```bash
avr-objcopy -O ihex -R .eeprom main.elf main.hex
```

### Gravação

O arquivo `main.hex` pode ser utilizado para programar o microcontrolador por meio de uma ferramenta compatível com a interface de gravação do ATmega328P.

---

## 📊 Conceitos Aplicados

O desenvolvimento envolve a aplicação prática dos seguintes conceitos:

- Arquitetura de microcontroladores AVR.
- Programação em linguagem C embarcada.
- Manipulação direta de registradores.
- Conversão analógico-digital (ADC).
- Modulação por largura de pulso (PWM).
- Temporizadores e contadores.
- Interrupções de hardware.
- Comunicação serial UART.
- Controle ON-OFF com histerese.
- Controle PID.
- Supervisão de variáveis de processo.

---

## 🎓 Contexto Acadêmico

**Disciplina:** Microcontroladores (MIC)  
**Ano:** 2026  
**Plataforma:** ATmega328P  
**Linguagem:** C  
**Aplicação:** Controle térmico de estufa experimental.

---

## 👨‍💻 Autores

**Gabriel Demossi P. Machado**  
**Lucas Cechin Mário**

Projeto acadêmico desenvolvido no contexto da disciplina de Microcontroladores.

---

## 📄 Licença

Projeto desenvolvido para fins acadêmicos e educacionais.

A utilização, reprodução ou modificação do código deve respeitar a autoria e a finalidade original do trabalho.
