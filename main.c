/*
*main.c
*
*Create: 12/06/2026 4:20:15 PM
* Author: Gabriel Demossi P. Machado, Lucas Cechin Mário
*/

#define F_CPU 16000000
#include <avr/io.h> //Mapeamento dos registradores || No microship studio #include <xc.h>
#include <stdlib.h>
#include <string.h>
#include <avr/interrupt.h>

#define TS_CONTROLE   0.5f // Periodo de amostragem do controlador em segundos (2 Hz = 0,5 s)
#define PID_SAIDA_MIN   0.0f // Limite minimo da saida de controle (0% de potencia na lampada)
#define PID_SAIDA_MAX   100.0f // Limite maximo da saida de controle (100% de potencia na lampada)
#define USAR_PID        0      // Modo inicial; MODE=PID ou MODE=ONOFF via UART.
#define DEBOUNCE_TICKS  4      // 4 leituras consecutivas de soltura no Timer2 (~33 ms)
#define RX_TAM          64     // Potencia de 2; fila de recepcao UART.
#define TX_TAM          128    // Potencia de 2; fila TX menor para preservar SRAM do ATmega328P.
#define LINHA_TX_TAM    80     //Monta uma linha antes de enfileirar.
#define LIMITE_LM35_C   150.0f //Limite numerico; confirme a variante do LM35.
#define GANHO_MAX       1000.0f //Limite numerico, nao e recomendacao de sintonia.
#define HISTERESE_C     0.5f   //banda morta (+/- 0,5 °C) para evitar chaveamento rapido no modo ON-OFF
#define ENSAIO_TICKS_MAX 3600u // Ate 1800 s (2 Hz).
#define ENSAIO_TETO_C 60.0f // Teto adicional; usar limite menor se a bancada exigir.
#define FILTRO_M        120    // Comprimento do filtro FIR de Media Movel (120 amostras a ~120 Hz = janela de ~1 s)

// Estrutura que agrupa parametros e estados internos do controlador PID paralelo
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float Ts;   // Periodo de amostragem fixo em segundos
    float tau_d;    // Constante de tempo do filtro derivativo em s (0.0 = sem filtro extra)
    float u_min;    // Limite inferior de saturacao da saida
    float u_max;    // Limite superior de saturacao da saida
    float integrador;   // Estado interno que acumula a parcela integral ja multiplicada por Ki
    float erro_anterior;    // Armazena e[k-1] para integracao trapezoidal (Tustin)
    float y_anterior;   // Armazena y[k-1] para derivada sobre a medicao (evita tranco no setpoint)
    float d_anterior;   // Armazena D[k-1] para o filtro passa-baixas da parcela derivativa
    uint8_t inicializado;   // Flag (0/1) que evita pico derivativo na primeira execucao do controle
} PID_Controle;

typedef struct {//Filtro FIR de media movel; justificativa no README
    uint16_t amostras[FILTRO_M]; // Buffer circular com as ultimas M leituras brutas do ADC
    volatile uint32_t soma;  // Compartilhada pela ISR do ADC e snapshot do Timer1.
    uint8_t pos;    // Posicao atual de escrita no buffer circular (0..FILTRO_M-1)
    uint8_t inicializado;   // Flag para preencher o buffer com a 1a leitura (evita iniciar em 0 °C)
} Filtro_MediaMovel;

char buffer[20];
uint8_t indice = 0;

float temperatura_MIN = 20.0;
float temperatura_MAX = 60.0;
float temperatura_desejada = 30.0;
float temperatura_convertida = 0.0;
float saida_controle = 0.0f;
PID_Controle pid_temp; //instancia global do controlador PID
Filtro_MediaMovel filtro_adc; //instancia global do filtro FIR
volatile uint8_t flag_controle = 0; //flag sinalizada pela ISR do Timer1 a cada 0,5 s

//Estados compartilhados entre interrupcoes e main.
volatile uint32_t soma_controle = 0; // snapshot do FIR a cada tick de 0,5 s
volatile uint8_t falha_prazo = 0;    // indica tick de controle perdido ou ADC ocupado
// Trava cada botao apos uma pressao; a ISR libera a trava apos a soltura estavel.
static volatile uint8_t botao_travado[2] = {0, 0};
static uint8_t cont_botao[2] = {0, 0}; // Contador de leituras consecutivas em nivel alto
static uint8_t modo_pid = USAR_PID;
static volatile uint8_t rx_fila[RX_TAM], tx_fila[TX_TAM];
static volatile uint8_t rx_inicio, rx_fim, rx_falha, tx_inicio, tx_fim;
static char linha_tx[LINHA_TX_TAM];
static uint8_t linha_len, linha_excedida, descartar_rx;
static uint8_t tx_perdas; // contador saturado de linhas nao enfileiradas

//Estados do ensaio; acessados somente no main.
typedef enum { NORMAL, BASE_PENDENTE, BASE_ATIVA, DEGRAU_PENDENTE,
               DEGRAU_ATIVO, ENSAIO_PARADO } Estado_Ensaio;
static Estado_Ensaio estado_ensaio = NORMAL;
static float pwm_base, pwm_degrau;
static uint16_t ticks_ensaio, duracao_ticks = 600u; // 300 s por etapa
static volatile uint16_t adc_ultimo, adc_controle; // leitura bruta para limite termico

void PID_init(PID_Controle *pid, float Kp, float Ki, float Kd, float Ts, float tau_d, float u_min, float u_max) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->Ts = Ts;
    pid->tau_d = tau_d; // Carrega a constante de tempo do filtro derivativo
    pid->u_min = u_min; // Define o piso de saturacao da saida (0%)
    pid->u_max = u_max; // Define o teto de saturacao da saida (100%)
    pid->integrador = 0.0f; // Zera o acumulador integral
    pid->erro_anterior = 0.0f;  // Zera o erro anterior e[k-1]
    pid->y_anterior = 0.0f; // Zera a medicao anterior y[k-1]
    pid->d_anterior = 0.0f; // Zera a saida derivativa anterior D[k-1]
    pid->inicializado = 0;  // Marca que a 1a amostra ainda nao foi lida
}

float PID_calcular(PID_Controle *pid, float setpoint, float medicao) {
    float erro = setpoint - medicao;    // Calcula o erro atual e[k] = r[k] - y[k]

    if (!pid->inicializado) {// Verifica se e a primeira execucao apos ligar/resetar
        pid->y_anterior = medicao;// Iguala y[k-1] a medicao atual para evitar degrau falso na derivada
        pid->erro_anterior = 0.0f; // Mantem e[k-1] zerado na partida
        pid->inicializado = 1; // Marca o controlador como inicializado
    }

    float P = pid->Kp * erro; // Calcula a acao proporcional P[k] = Kp * e[k]

    float delta_I = pid->Ki * (pid->Ts * 0.5f) * (erro + pid->erro_anterior); // Calcula o incremento da area do erro
    float I_candidato = pid->integrador + delta_I;// Calcula o valor candidato do integrador antes do anti-windup

    float D = 0.0f;// Inicia a parcela derivativa zerada (garante PI puro se Kd == 0)
    if (pid->Kd > 0.0f) {// So calcula a derivada se o ganho Kd for maior que zero
        float denom = pid->tau_d + pid->Ts;// Denominador comum (tau_d + Ts), sempre maior que zero pois Ts > 0
        D = ((pid->tau_d * pid->d_anterior) - (pid->Kd * (medicao - pid->y_anterior))) / denom; // Derivada filtrada em -y[k]
    }

    //Anti-Windup por Clamping
    float u_candidato = P + I_candidato + D;// Avalia quanto seria a saida sem saturacao
    uint8_t saturando_acima  = (u_candidato > pid->u_max) && (delta_I > 0.0f); // Verdadeiro se saturou em 100% e integrador quer subir mais
    uint8_t saturando_abaixo = (u_candidato < pid->u_min) && (delta_I < 0.0f); // Verdadeiro se saturou em 0% e integrador quer descer mais

    if (!saturando_acima && !saturando_abaixo) {// So atualiza o integrador se ele nao estiver agravando a saturacao
        pid->integrador = I_candidato;// Aceita o novo valor acumulado do integrador
    }

    float u = P + pid->integrador + D; // Soma final das tres parcelas com o integrador protegido
    if (u > pid->u_max) { // Verifica se ultrapassou o limite superior
        u = pid->u_max;// Trava a saida no teto
    } else if (u < pid->u_min) {// Verifica se ficou abaixo do limite inferior (0%)
        u = pid->u_min;// Trava a saida no piso
    }

    pid->erro_anterior = erro;// Salva e[k] para ser usado como e[k-1] na proxima iteracao
    pid->y_anterior = medicao;// Salva y[k] para ser usado como y[k-1] na proxima iteracao
    pid->d_anterior = D; // Salva D[k] para ser usado como D[k-1] na proxima iteracao

    return u;// Retorna a potencia de controle
}


float controle_ON_OFF(float setpoint, float medicao) { // Malha simples ON-OFF com histerese
    if (medicao < (setpoint - HISTERESE_C)) { // temperatura abaixo do limite inferior da banda
        return PID_SAIDA_MAX; //liga a lampada em 100%
    } else if (medicao > (setpoint + HISTERESE_C)) { //temperatura acima do limite superior da banda
        return PID_SAIDA_MIN; //desliga a lampada (0%)
    }
    return saida_controle; //dentro da faixa de histerese mantem o estado anterior
}

void filtro_init(Filtro_MediaMovel *f) {
    f->soma = 0;
    f->pos = 0;
    f->inicializado = 0;
}

void filtro_atualizar(Filtro_MediaMovel *f, uint16_t amostra) {
    if (!f->inicializado) { // Na 1a leitura, preenche todo o buffer com a amostra atual (sem transiente saindo de 0 °C)
        for (uint8_t i = 0; i < FILTRO_M; i++) {
            f->amostras[i] = amostra;
        }
        f->soma = (uint32_t)amostra * FILTRO_M;
        f->pos = 0;
        f->inicializado = 1;
        return;
    }

    f->soma -= f->amostras[f->pos]; // Remove a amostra mais antiga (x[n-M])
    f->amostras[f->pos] = amostra;  // Grava a amostra nova (x[n])
    f->soma += amostra;             // Soma a amostra nova no acumulador

    f->pos++;
    if (f->pos >= FILTRO_M) {
        f->pos = 0;
    }
}

float filtro_obter_temperatura(const Filtro_MediaMovel *f) {
    float adc_medio = (float)f->soma / (float)FILTRO_M;
    return (adc_medio * 500.0f) / 1024.0f; // LM35: 10 mV/°C, AVCC=5 V, ADC de 1024 niveis
}

// ADC no canal ADC2 (PC2 / A2): clock de 125 kHz (Datasheet Secao 23.4 exige 50 kHz a 200 kHz)
void config_ADC(void) { // fADC = 16.000.000 / 128 = 125 kHz
    ADMUX = (1 << REFS0) | (1 << MUX1); //REFS1:0=01 (AVCC=5V, Tab. 23-3); ADLAR=0 (dir.); MUX3:0=0010 seleciona ADC2/PC2
    DIDR0 = (1 << ADC2D); // desabilita buffer digital no pino PC2 para reduzir ruido/consumo
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // ADEN=1 liga ADC; ADPS2:0=111 prescaler 128
    //PC2 é o pino A2 do arduíno, para chegar no LM35 da bancada PIC-2377, é necessário realizar a conexão no pino CH1-2
    
    ADCSRA |= (1 << ADSC); //dispara 1a conversao de inicializacao
    while (ADCSRA & (1 << ADSC)); //aguarda ADSC voltar a 0 indicando fim da conversao
    (void)ADC; //le ADCL/ADCH e descarta a primeira amostra de estabilizacao
}

uint16_t ler_ADC_bruto(void) {
    ADCSRA |= (1 << ADSC);        // inicia conversao unica no canal ADC2
    while (ADCSRA & (1 << ADSC)); // aguarda 13 ciclos do ADC
    return ADC;                   // retorna contagem bruta 0..1023
}

// Timer0 em Fast PWM 8 bits (Modo 3, TOP = 0xFF) no pino OC0A (PD6 / pino 6 do Arduino Uno)
// Prescaler 64: fPWM = 16.000.000 / (64 * 256) = 976,56 Hz
void config_PWM(void) {
    DDRD |= (1 << DDD6); //Configura PD6 (OC0A) como saida digital
    PORTD &= ~(1 << PORTD6); //Inicia pino PD6 em nivel baixo (0V, lampada desligada)
    TCCR0A = (1 << WGM01) | (1 << WGM00); // WGM02:0=011 seleciona Fast PWM 8 bits; COM0A1:0=00 inicia desligado em 0V
    TCCR0B = (1 << CS01) | (1 << CS00); //CS02:0=011 define prescaler 64 para fPWM = 976,56 Hz
    OCR0A = 0; //zera o registrador de comparacao do PWM
    //PD6 é o pino D6 do arduíno, para chegar na lâmpada da bancada PIC-2377, é necessário realizar a conexão no pino CH2-2
}

void atualizar_PWM(float potencia_percent) {// Aplica potencia de 0,0% a 100,0% no PWM da lampada (trata 0% real sem pulso residual do Fast PWM
    if (potencia_percent <= 0.0f) { //Se 0%, desconecta OC0A para evitar pulso de 1/256 proprio do Fast PWM
        TCCR0A &= ~(1 << COM0A1); //COM0A1:0=00 devolve controle do pino PD6 para PORTD (Secao 14.9.1)
        PORTD &= ~(1 << PORTD6); //Garante 0V fixo na saida da lampada
        OCR0A = 0;
        return;
    }

    if (potencia_percent > 100.0f) {//limita teto em 100%
        potencia_percent = 100.0f; //satura em 100%
    }

    OCR0A = (uint8_t)((potencia_percent * 255.0f) / 100.0f + 0.5f); //converte 0..100% para 0..255 com arredondamento
    TCCR0A |= (1 << COM0A1); //COM0A1:0=10 ativa Fast PWM nao-inversor no pino OC0A/PD6
}
// Timer1 (16 bits) em Modo CTC (Modo 4, TOP = OCR1A) para base de tempo exata de 0,5 s (2 Hz)
// Prescaler 256: OCR1A = [(16.000.000 * 0,5) / 256] - 1 = 31249 (erro = 0,000%)
void config_Timer1_2Hz(void) {
    TCCR1A = 0x00; //desconecta pinos OC1A/OC1B e define WGM11:0=00
    TCCR1B = (1 << WGM12) | (1 << CS12); //WGM13:0=0100 ativa modo CTC (Tab. 15-5); CS12:0=100 prescaler 256
    TCNT1 = 0; // Reinicia o contador antes de habilitar a interrupcao
    OCR1A = 31249; // conta de 0 a 31249 (31250 pulsos * 16 us = 0,500000 s exatos)
    TIFR1 = (1 << OCF1A); // Limpa compare pendente.
    TIMSK1 = (1 << OCIE1A); //habilita interrupcao de Compare Match A no Timer1
}


ISR(TIMER1_COMPA_vect) { // Rotina de interrupcao do Timer1 Compare Match A, frequencia de 2 hz
    // Copia a soma de 32 bits e o ADC bruto no instante da interrupcao, sem acesso simultaneo.
    if (flag_controle) falha_prazo = 1;
    soma_controle = filtro_adc.soma;
    adc_controle = adc_ultimo; //Snapshot da leitura bruta.
    flag_controle = 1; // Avisa o main para calcular o controle com as amostras capturadas
}

// Timer2 (8 bits) em Modo CTC (Modo 2, TOP = OCR2A) para amostragem do filtro em ~120 Hz
// Prescaler 1024: OCR2A = [(16.000.000 / (1024 * 120)) - 1] = 129 -> f = 120,19 Hz
void config_Timer2_120Hz(void) {
    TCCR2A = (1 << WGM21); // WGM22:0=010 ativa modo CTC; pinos OC2A/OC2B desconectados
    TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20); // CS22:0=111 define prescaler 1024 no Timer2
    OCR2A = 129; // conta de 0 a 129 (130 pulsos * 64 us = 8,32 ms -> ~120,19 Hz)
    TCNT2 = 0; //Reinicia base de tempo.
    TIFR2 = (1 << OCF2A); // Limpa compare pendente.
    TIMSK2 = (1 << OCIE2A); // habilita interrupcao de Compare Match A no Timer2
}

// Debounce na soltura: o main detecta a pressao diretamente em PINC.
// A interrupcao conta quatro leituras em nivel alto para permitir uma nova pressao.
static void debounce_tick(uint8_t i, uint8_t solto) {
    if (!botao_travado[i] || !solto) { // Botao ainda pressionado ou ja liberado
        cont_botao[i] = 0; // Reinicia a contagem se houver oscilacao do contato
        return;
    }
    if (++cont_botao[i] >= DEBOUNCE_TICKS) {
        cont_botao[i] = 0;
        botao_travado[i] = 0; // Soltura confirmada; permite o proximo acionamento
    }
}

ISR(TIMER2_COMPA_vect) { // Rotina de interrupcao do Timer2 Compare Match A, frequencia de ~120 Hz
    if (!(ADCSRA & (1 << ADSC))) {
        // A conversao termina em ~104 us e o resultado chega pela ISR ADC.
        // ADIF e W1C: escrever 0 nele preserva eventual flag pendente.
        ADCSRA = (ADCSRA & ~(1 << ADIF)) | (1 << ADSC);
    } else {
        falha_prazo = 1;
    }
    uint8_t pinos = PINC;
    debounce_tick(0, (pinos & (1 << PC0)) != 0); // Nivel alto: botao de incremento solto
    debounce_tick(1, (pinos & (1 << PC1)) != 0); // Nivel alto: botao de decremento solto
}

ISR(ADC_vect) {
    adc_ultimo = ADC; //Ultima amostra bruta.
    filtro_atualizar(&filtro_adc, adc_ultimo); // atualiza FIR sem depender do main
}

void config_BUZZER(void){
    DDRB |= (1 << PB0); //Configura PB0 como saída
    PORTB &= ~(1 << PB0); // Coloca PB0 em nível lógico LOW (0)
    //PB0 é o pino D8 do arduíno, para chegar ao buzzer da bancada PIC-2377, é necessário realizar a conexão no pino CH1-6
}

void config_BOTOES(void){
    // Configura PC0 e PC1 como entradas
    DDRC &= ~((1 << PC0) | (1 << PC1));

    // Habilita os resistores internos de pull-up
    PORTC |= (1 << PC0) | (1 << PC1);
    //PC0 é o pino A0 do arduíno, para chegar no botão 0 da bancada PIC-2377, é necessário realizar a conexão no pino CH5-1 e fechar o GND no pino CH3-1
    //PC1 é o pino A1 do arduíno, para chegar no botão 1 da bancada PIC-2377, é necessário realizar a conexão no pino CH5-2 e fechar o GND no pino CH3-1
}

void UART_init(void){
    //Baud rate 9600
    UBRR0H = 0;
    UBRR0L = 103;

    // Habilita transmissao, recepcao e interrupcao de recepcao da UART
    UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);

    //Configuração 8 bits, 1 stop bit
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void verificar_temperatura(void){
    if((temperatura_convertida < temperatura_MIN) || (temperatura_convertida > temperatura_MAX)){
        PORTB |= (1 << PB0); // Liga o Buzzer caso esteja fora dos limites
    }
    else{
        PORTB &= ~(1 << PB0);
    }
}

// UART nao bloqueante; RX e TX por interrupcao.
ISR(USART_RX_vect) {
    uint8_t status = UCSR0A;
    uint8_t dado = UDR0;
    uint8_t proximo = (rx_fim + 1) & (RX_TAM - 1);
    if (rx_falha || (status & ((1 << FE0) | (1 << DOR0) | (1 << UPE0))) || proximo == rx_inicio) {
        rx_falha = 1; // main ressincroniza no proximo fim de linha
        return;
    }
    rx_fila[rx_fim] = dado;
    rx_fim = proximo;
}

ISR(USART_UDRE_vect) {
    if (tx_inicio == tx_fim) {
        UCSR0B &= ~(1 << UDRIE0);
    } else {
        UDR0 = tx_fila[tx_inicio]; // Transmite o byte mais antigo
        tx_inicio = (tx_inicio + 1) & (TX_TAM - 1); // Retorna ao inicio da fila circular
    }
}

static void UART_enfileirar_linha(void) {
    uint8_t livre = ((uint8_t)(tx_inicio - tx_fim - 1) & (TX_TAM - 1));
    if (linha_excedida || livre < linha_len) {
        if (tx_perdas < 255) tx_perdas++;
    } else {
        // Copia sem bloquear ISRs; publica o fim somente apos copiar a linha.
        uint8_t fim = tx_fim;
        for (uint8_t i = 0; i < linha_len; i++) {
            tx_fila[fim] = linha_tx[i];
            fim = (fim + 1) & (TX_TAM - 1); // Avanca na fila circular
        }
        {
            uint8_t sreg_anterior = SREG;
            cli();
            tx_fim = fim;
            UCSR0B |= (1 << UDRIE0);
            SREG = sreg_anterior; // restaura inclusive o estado anterior de interrupcao
        }
    }
    linha_len = 0;
    linha_excedida = 0;
}

void UART_transmitir(char dado) {
    if (linha_len < LINHA_TX_TAM) linha_tx[linha_len++] = dado;
    else linha_excedida = 1;
    if (dado == '\n') UART_enfileirar_linha();
}

void UART_texto(const char *texto) {
    while (*texto) UART_transmitir(*texto++);
}

void enviar_telemetria_UART(void) { // Envia periodicamente temperatura atual, setpoint e potencia PWM pela UART
    char texto[12]; // buffer temporario para formatar floats com dtostrf()

    UART_texto("Temp: ");
    dtostrf(temperatura_convertida, 5, 1, texto); //formata temperatura em °C com 1 casa decimal
    UART_texto(texto);
    UART_texto(" C | Set: ");
    dtostrf(temperatura_desejada, 5, 1, texto); // Formata setpoint atual em °C
    UART_texto(texto);
    UART_texto(" C | PWM: ");
    dtostrf(saida_controle, 5, 1, texto); //formata duty cycle atual em %
    UART_texto(texto);
    UART_texto("% | Modo: "); //Mostra a malha realmente ativa.
    UART_texto(estado_ensaio == ENSAIO_PARADO ? "PARADO\r\n" :
               (modo_pid ? "PID/PI\r\n" : "ONOFF\r\n"));
}

//Parser nao bloqueante e selecao de modo pela UART.
static uint8_t ler_numero(const char *s, float maximo, float *valor) {
    char *fim;
    float v = (float)strtod(s, &fim);
    if (fim == s) return 0;
    // Ignora espacos em branco apos o numero e rejeita caracteres restantes.
    while (*fim == ' ' || *fim == '\t' || *fim == '\r' || *fim == '\n' ||
           *fim == '\v' || *fim == '\f') fim++;
    if (*fim || !(v >= 0.0f && v <= maximo)) return 0; // rejeita NaN/Inf
    *valor = v;
    return 1;
}

static void resetar_pid(void) {
    PID_init(&pid_temp, pid_temp.Kp, pid_temp.Ki, pid_temp.Kd, TS_CONTROLE,
             pid_temp.tau_d, PID_SAIDA_MIN, PID_SAIDA_MAX);
}

//Caracterizacao da planta em malha aberta.
static uint8_t ensaio_ativo(void) {
    return estado_ensaio == BASE_PENDENTE || estado_ensaio == BASE_ATIVA ||
           estado_ensaio == DEGRAU_PENDENTE || estado_ensaio == DEGRAU_ATIVO;
}

static void encerrar_ensaio(const char *motivo) {
    saida_controle = 0.0f;
    atualizar_PWM(saida_controle);
    estado_ensaio = ENSAIO_PARADO; // nao volta a aquecer automaticamente
    resetar_pid();
    UART_texto(motivo);
}

// Registro CSV a cada 0,5 s. Tempo derivado do Timer1, nao do terminal.
static void registrar_ensaio(const char *fase, uint16_t ticks, float pwm) {
    char texto[16];
    UART_texto(fase); UART_transmitir(',');
    dtostrf(ticks * TS_CONTROLE, 1, 1, texto); UART_texto(texto); UART_transmitir(',');
    dtostrf(temperatura_convertida, 1, 3, texto); UART_texto(texto); UART_transmitir(',');
    dtostrf(pwm, 1, 3, texto); UART_texto(texto); UART_texto("\r\n");
}

static void executar_ensaio(uint16_t adc_bruto) {
    float limite = temperatura_MAX < ENSAIO_TETO_C ? temperatura_MAX : ENSAIO_TETO_C;
    float t_bruta = adc_bruto * 500.0f / 1024.0f;
    // Corte por temperatura filtrada ou bruta; ADC zero indica leitura suspeita.
    // Nao substitui protecao termica independente nem supervisao da bancada.
    if (temperatura_convertida >= limite || t_bruta >= limite || adc_bruto == 0) {
        encerrar_ensaio("# ABORTADO: limite termico ou ADC zero\r\n");
        return;
    }
    if (estado_ensaio == BASE_PENDENTE || estado_ensaio == DEGRAU_PENDENTE) {
        uint8_t base = estado_ensaio == BASE_PENDENTE;
        estado_ensaio = base ? BASE_ATIVA : DEGRAU_ATIVO;
        ticks_ensaio = 0;
        saida_controle = base ? pwm_base : pwm_degrau;
        // A medicao de t=0 antecede a aplicacao do novo PWM.
        atualizar_PWM(saida_controle);
        registrar_ensaio(base ? "BASE" : "STEP", ticks_ensaio, saida_controle);
    } else {
        ++ticks_ensaio;
        registrar_ensaio(estado_ensaio == BASE_ATIVA ? "BASE" : "STEP",
                         ticks_ensaio, saida_controle);
        if (tx_perdas) {
            encerrar_ensaio("# ABORTADO: perda de dados\r\n");
            return;
        }
        if (ticks_ensaio >= duracao_ticks) {
            if (estado_ensaio == DEGRAU_ATIVO)
                encerrar_ensaio("# FIM STEP: PWM=0; selecione MODE para retomar\r\n");
            else
                encerrar_ensaio("# ABORTADO: tempo da base esgotado\r\n");
        }
    }
}

static void informar_setpoint(void) {
    char texto[20];
    UART_texto("Setpoint atualizado para: ");
    dtostrf(temperatura_desejada, 5, 1, texto);
    UART_texto(texto);
    UART_texto(" C\r\n");
}

static void processar_comando(void) {
    float v;
    char texto[20];
    //Comandos do ensaio.
    if (!strcmp(buffer, "STOP")) {
        encerrar_ensaio("# STOP: PWM=0; selecione MODE para retomar\r\n");
        return;
    }
    if (!strncmp(buffer, "STEP=", 5)) {
        if (estado_ensaio != BASE_ATIVA || ticks_ensaio == 0 ||
            !ler_numero(buffer+5, 100.0f, &v) || v <= pwm_base) goto invalido;
        pwm_degrau = v;
        estado_ensaio = DEGRAU_PENDENTE; // aplica no proximo tick do Timer1
        return;
    }
    // Nao permite alterar parametros ou voltar ao PID durante o ensaio.
    if (ensaio_ativo()) {
        UART_texto("# Ensaio ativo: use STEP ou STOP\r\n");
        return;
    }
    if (!strncmp(buffer, "DUR=", 4)) {
        if (!ler_numero(buffer+4, ENSAIO_TICKS_MAX * TS_CONTROLE, &v) ||
            v < 10.0f || v != (uint16_t)v) goto invalido;
        duracao_ticks = (uint16_t)v * 2u;
        UART_texto("# DUR atualizada (s por etapa)\r\n");
        return;
    }
    if (!strncmp(buffer, "BASE=", 5)) {
        if (!ler_numero(buffer+5, 100.0f, &v) || v >= 100.0f) goto invalido;
        pwm_base = v;
        estado_ensaio = BASE_PENDENTE;
        UART_texto("# INICIO ENSAIO\r\n");
        UART_texto("fase,tempo_s,temperatura_C,pwm_pct\r\n");
        return;
    }
    if (!strcmp(buffer, "MODE=PID") || !strcmp(buffer, "MODE=ONOFF")) {
        uint8_t novo = !strcmp(buffer, "MODE=PID");
        if (novo != modo_pid || estado_ensaio == ENSAIO_PARADO) {
            estado_ensaio = NORMAL;
            resetar_pid(); // evita memoria integral/derivativa de modo anterior
            modo_pid = novo;
            if (!modo_pid) { // Retorna a um estado binario valido para a histerese.
                saida_controle = PID_SAIDA_MIN;
                atualizar_PWM(saida_controle);
            }
        }
        UART_texto(modo_pid ? "Modo PID/PI ativo\r\n" : "Modo ON-OFF ativo\r\n");
        return;
    }
    if (!strncmp(buffer, "MIN=", 4)) {
        if (!ler_numero(buffer+4, LIMITE_LM35_C, &v) || v >= temperatura_MAX) goto invalido;
        temperatura_MIN = v;
        UART_texto("MIN atualizado!\r\n");
        if (temperatura_desejada <= temperatura_MIN) {
            temperatura_desejada = (temperatura_MIN + temperatura_MAX) * 0.5f;
            informar_setpoint();
        }
    } else if (!strncmp(buffer, "MAX=", 4)) {
        if (!ler_numero(buffer+4, LIMITE_LM35_C, &v) || v <= temperatura_MIN) goto invalido;
        temperatura_MAX = v;
        UART_texto("MAX atualizado!\r\n");
        if (temperatura_desejada >= temperatura_MAX) {
            temperatura_desejada = (temperatura_MIN + temperatura_MAX) * 0.5f;
            informar_setpoint();
        }
    } else if (!strncmp(buffer, "SET=", 4)) {
        if (!ler_numero(buffer+4, LIMITE_LM35_C, &v) || v < temperatura_MIN || v > temperatura_MAX) goto invalido;
        temperatura_desejada = v;
        informar_setpoint();
    } else if (!strncmp(buffer, "KP=", 3) || !strncmp(buffer, "KI=", 3) || !strncmp(buffer, "KD=", 3)) {
        if (!ler_numero(buffer+3, GANHO_MAX, &v)) goto invalido;
        if (buffer[1] == 'P') pid_temp.Kp = v;
        else if (buffer[1] == 'I') {
            pid_temp.Ki = v;
            if (v == 0.0f) pid_temp.integrador = 0.0f;
        } else {
            pid_temp.Kd = v;
            if (v == 0.0f) pid_temp.d_anterior = 0.0f;
        }
        UART_transmitir('K'); UART_transmitir(buffer[1]);
        UART_texto(" atualizado para: ");
        dtostrf(v, 6, 3, texto);
        UART_texto(texto); UART_texto("\r\n");
    } else goto invalido;
    return;
    invalido:
    UART_texto("Comando ou valor invalido!\r\n");
}

void atualizar_limites(void){
    // falha: indica overflow/erro na fila de RX
    // tem_dado: indica que um byte válido foi retirado da fila
    // dado: guarda o byte retirado
    uint8_t falha = 0, tem_dado = 0, dado = 0;

    // Guarda o estado global de interrupções (para restaurar ao final)
    uint8_t sreg_anterior = SREG;

    cli();  // desabilita interrupções: garante acesso atômico à fila RX

    if (rx_falha) {
        // Overflow na fila: descarta tudo o que estava pendente
        rx_inicio = rx_fim;
        rx_falha  = 0;
        falha     = 1;
    } else if (rx_inicio != rx_fim) {
        // Há dados disponíveis: retira o byte mais antigo da fila circular
        dado      = rx_fila[rx_inicio];
        rx_inicio = (rx_inicio + 1) & (RX_TAM - 1);  // avança com wrap-around
        tem_dado  = 1;
    }

    // Restaura o estado anterior das interrupções (habilita se estava ligado)
    SREG = sreg_anterior;

    if (falha) {
        // Em caso de overflow: zera o estado do comando e avisa o usuário
        indice      = 0;          // limpa o acumulador do comando
        descartar_rx = 1;         // descarta bytes até o próximo '\n'
        UART_texto("Erro RX: reenvie apos ENTER\r\n");
        if (ensaio_ativo()) encerrar_ensaio("# ABORTADO: falha de recepcao UART\r\n");
    }

    // Nada para processar, ou é '\r' (retorno de carro ignorado) → sai
    if (!tem_dado || dado == '\r') return;

    if (dado == '\n') {
        // Fim de linha: comando completo → processa se for válido
        if (!descartar_rx && indice) {
            buffer[indice] = '\0';   // termina a string
            processar_comando();     // executa o comando acumulado
        }
        // Reinicia o acumulador para o próximo comando
        indice       = 0;
        descartar_rx = 0;
    } else if (!descartar_rx) {
        // Caractere comum: verifica se é inválido ou se passou do buffer
        if (dado == 0 || indice >= sizeof(buffer) - 1) {
            descartar_rx = 1;  // marca para descartar o resto do comando
            indice       = 0;  // zera o acumulador
            UART_texto("Erro: comando muito grande ou invalido!\r\n");
        } else {
            buffer[indice++] = (char)dado;  // acumula o caractere
        }
    }
}

void verificar_BOTOES(void){
    // Verifica PC0 exatamente como no teste de botoes da bancada (nivel baixo = pressionado).
    if (!(PINC & (1 << PC0)) && !botao_travado[0]) {
        botao_travado[0] = 1; // Uma unica alteracao ate a soltura confirmada pelo Timer2
        if (!ensaio_ativo()) { // Durante o ensaio, o setpoint nao deve interferir na planta
            float novo = temperatura_desejada + 0.1f;
            if (temperatura_desejada < temperatura_MAX) {
                temperatura_desejada = novo > temperatura_MAX ? temperatura_MAX : novo;
                informar_setpoint(); // Envia o novo setpoint pela UART
            }
        }
    }
    // Verifica PC1 para diminuir o setpoint, mantendo a mesma logica do teste original.
    if (!(PINC & (1 << PC1)) && !botao_travado[1]) {
        botao_travado[1] = 1;
        if (!ensaio_ativo()) {
            float novo = temperatura_desejada - 0.1f;
            if (temperatura_desejada > temperatura_MIN) {
                temperatura_desejada = novo < temperatura_MIN ? temperatura_MIN : novo;
                informar_setpoint();
            }
        }
    }
    // Nao utiliza while aguardando a soltura: ADC, UART e controle continuam funcionando.
}

int main(void) {
    uint8_t contador_envio = 0; // Divide os ticks de 0,5 s para enviar telemetria a cada 1 s
    config_BUZZER();
    config_BOTOES();
    config_PWM();
    UART_init();
    config_ADC();
    filtro_init(&filtro_adc);
    adc_ultimo = ler_ADC_bruto();
    filtro_atualizar(&filtro_adc, adc_ultimo);
    temperatura_convertida = filtro_obter_temperatura(&filtro_adc);
    verificar_temperatura();
    PID_init(&pid_temp, 2.0f, 0.1f, 0.0f, TS_CONTROLE, 0.5f, PID_SAIDA_MIN, PID_SAIDA_MAX);

    // Limpa ADIF da leitura inicial (W1C), habilita interrupcao do ADC.
    ADCSRA |= (1 << ADIF) | (1 << ADIE);
    config_Timer2_120Hz();
    config_Timer1_2Hz();
    sei();
    UART_texto("Pronto: MODE=PID ou MODE=ONOFF; DUR=300; BASE=0; STEP=30; STOP\r\n");

    while (1) { // Loop principal: controle prioritario, depois UART e botoes
        uint8_t executar, atraso; // Copias locais das flags de controle e falha de prazo
        uint32_t soma = 0;
        uint16_t bruto = 0;
        {
            uint8_t sreg_anterior = SREG; // Salva estado anterior das interrupcoes
            cli(); // Protege a leitura dos dados compartilhados com as ISRs
            executar = flag_controle;
            if (executar) {
                soma = soma_controle;
                bruto = adc_controle;
                flag_controle = 0;
            }
            atraso = falha_prazo;
            falha_prazo = 0;
            SREG = sreg_anterior; // restaura inclusive o estado anterior de interrupcao
        }
        // Interrompe ensaio se a serie temporal perder integridade.
        if (ensaio_ativo() && (atraso || tx_perdas))
            encerrar_ensaio("# ABORTADO: atraso ou perda de dados\r\n");
        if (executar) {
            temperatura_convertida = ((float)soma / FILTRO_M) * 500.0f / 1024.0f;
            verificar_temperatura();
            // Em ensaio, o PWM independe do setpoint e do PID.
            if (ensaio_ativo()) {
                executar_ensaio(bruto);
                contador_envio = 0;
            } else {
                if (estado_ensaio == ENSAIO_PARADO) {
                    saida_controle = 0.0f;
                } else if (modo_pid) {
                    saida_controle = PID_calcular(&pid_temp, temperatura_desejada, temperatura_convertida);
                } else {
                    saida_controle = controle_ON_OFF(temperatura_desejada, temperatura_convertida);
                }
                atualizar_PWM(saida_controle);
                if (++contador_envio >= 2) {
                    contador_envio = 0;
                    enviar_telemetria_UART();
                }
            }
        }
        if (atraso) {
            // Nao inventa amostras perdidas; reinicializa a memoria do PID.
            resetar_pid();
            UART_texto("AVISO: atraso de amostragem\r\n");
        }
        atualizar_limites();
        verificar_BOTOES();
        // Indica congestionamento sem bloquear as tarefas de controle.
        if (tx_perdas && ((uint8_t)(tx_inicio - tx_fim - 1) & (TX_TAM - 1)) >= 48) {
            tx_perdas = 0;
            UART_texto("AVISO: fila TX cheia, linhas perdidas\r\n");
        }
    }
}
